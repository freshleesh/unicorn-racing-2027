//! Closed-loop bench for the A* local planner (diagnosis, not part of the stack): a kinematic car follows each plan
//! with pure pursuit, a 270 deg / 1500 beam lidar is ray-cast against the map's occupied cells and round obstacles,
//! and the scan goes through the obstacle map and the planner exactly as in the astar_planner node (input
//! obstacle_map). Switches for what Gazebo adds: TF noise on the scan pose and the car's front wheels in the scan.
//! Run it with run_bench.sh (next to this file); by hand: osc_lab <map yaml> <global_waypoints.json> <out.jsonl>
//! env: DUR [s], VMAX [m/s], START_S, SEED, OBST "s,d,r;s,d,r", TF_XY [m], TF_YAW [deg], SELF=1,
//!      P "name=value,..." planner parameters, M "name=value,..." obstacle map parameters, LD0, LDK (pure pursuit)
use std::io::Write;
use unicorn_astar::{Params, Planner, Track};
use unicorn_core::wpnt::Wpnt;
use unicorn_obsmap::{ObstacleMap, Params as MapParams, Scan, WallField};

struct Grid {
    w: usize,
    h: usize,
    res: f64,
    ox: f64,
    oy: f64,
    data: Vec<i8>,
}

impl Grid {
    fn load(yaml: &str) -> Grid {
        let y = std::fs::read_to_string(yaml).unwrap();
        let get = |k: &str| y.lines().find(|l| l.starts_with(k)).unwrap().split_once(':').unwrap().1.trim().to_string();
        let res: f64 = get("resolution").parse().unwrap();
        let o: Vec<f64> = get("origin").trim_matches(|c| c == '[' || c == ']').split(',').map(|v| v.trim().parse().unwrap()).collect();
        let img = std::path::Path::new(yaml).parent().unwrap().join(get("image"));
        let b = std::fs::read(img).unwrap();
        let mut tok = Vec::new();
        let mut i = 2;
        while tok.len() < 3 {
            while b[i].is_ascii_whitespace() {
                i += 1;
            }
            if b[i] == b'#' {
                while b[i] != b'\n' {
                    i += 1;
                }
                continue;
            }
            let st = i;
            while !b[i].is_ascii_whitespace() {
                i += 1;
            }
            tok.push(std::str::from_utf8(&b[st..i]).unwrap().parse::<usize>().unwrap());
        }
        let (w, h) = (tok[0], tok[1]);
        let px = &b[i + 1..i + 1 + w * h];
        let mut data = vec![0i8; w * h];
        for r in 0..h {
            for c in 0..w {
                let occ = (255.0 - f64::from(px[r * w + c])) / 255.0;
                data[(h - 1 - r) * w + c] = if occ > 0.65 { 100 } else if occ < 0.196 { 0 } else { -1 };
            }
        }
        Grid { w, h, res, ox: o[0], oy: o[1], data }
    }

    fn occupied(&self, cx: i64, cy: i64) -> bool {
        cx < 0 || cy < 0 || cx >= self.w as i64 || cy >= self.h as i64 || self.data[cy as usize * self.w + cx as usize] >= 50
    }

    /// Distance along the ray to the first occupied cell (grid DDA), at most rmax.
    fn cast(&self, x: f64, y: f64, a: f64, rmax: f64) -> f64 {
        let (dx, dy) = (a.cos(), a.sin());
        let (gx, gy) = ((x - self.ox) / self.res, (y - self.oy) / self.res);
        let (mut cx, mut cy) = (gx.floor() as i64, gy.floor() as i64);
        let (sx, sy) = (if dx > 0.0 { 1 } else { -1 }, if dy > 0.0 { 1 } else { -1 });
        let tdx = if dx.abs() < 1e-12 { f64::INFINITY } else { (1.0 / dx).abs() };
        let tdy = if dy.abs() < 1e-12 { f64::INFINITY } else { (1.0 / dy).abs() };
        let mut tx = if dx > 0.0 { (cx as f64 + 1.0 - gx) * tdx } else { (gx - cx as f64) * tdx };
        let mut ty = if dy > 0.0 { (cy as f64 + 1.0 - gy) * tdy } else { (gy - cy as f64) * tdy };
        let tmax = rmax / self.res;
        loop {
            let t;
            if tx < ty {
                t = tx;
                tx += tdx;
                cx += sx;
            } else {
                t = ty;
                ty += tdy;
                cy += sy;
            }
            if t > tmax {
                return rmax;
            }
            if self.occupied(cx, cy) {
                return t * self.res;
            }
        }
    }
}

/// Ray (origin o, unit direction u) against a circle: distance or infinity.
fn ray_circle(o: (f64, f64), u: (f64, f64), c: (f64, f64), r: f64) -> f64 {
    let (fx, fy) = (o.0 - c.0, o.1 - c.1);
    let b = fx * u.0 + fy * u.1;
    let cc = fx * fx + fy * fy - r * r;
    let disc = b * b - cc;
    if disc < 0.0 {
        return f64::INFINITY;
    }
    let t = -b - disc.sqrt();
    if t > 0.0 { t } else { f64::INFINITY }
}

/// Ray against an oriented rectangle (centre c, heading th, half sizes hx, hy), all in the car frame.
fn ray_rect(o: (f64, f64), u: (f64, f64), c: (f64, f64), th: f64, hx: f64, hy: f64) -> f64 {
    let (s, k) = th.sin_cos();
    let (px, py) = (o.0 - c.0, o.1 - c.1);
    let (lo, ld) = ((k * px + s * py, -s * px + k * py), (k * u.0 + s * u.1, -s * u.0 + k * u.1));
    let (mut t0, mut t1) = (0.0f64, f64::INFINITY);
    for (p, d, h) in [(lo.0, ld.0, hx), (lo.1, ld.1, hy)] {
        if d.abs() < 1e-12 {
            if p.abs() > h {
                return f64::INFINITY;
            }
        } else {
            let (a, b) = ((-h - p) / d, (h - p) / d);
            t0 = t0.max(a.min(b));
            t1 = t1.min(a.max(b));
        }
    }
    if t0 <= t1 && t0 > 0.0 { t0 } else { f64::INFINITY }
}

struct Rng(u64);
impl Rng {
    fn u(&mut self) -> f64 {
        self.0 ^= self.0 << 13;
        self.0 ^= self.0 >> 7;
        self.0 ^= self.0 << 17;
        (self.0 >> 11) as f64 / (1u64 << 53) as f64
    }
    fn n(&mut self) -> f64 {
        let (a, b) = (self.u().max(1e-12), self.u());
        (-2.0 * a.ln()).sqrt() * (std::f64::consts::TAU * b).cos()
    }
}

fn envf(k: &str, d: f64) -> f64 {
    std::env::var(k).ok().map_or(d, |v| v.parse().unwrap())
}

fn kv(k: &str) -> Vec<(String, f64)> {
    std::env::var(k).ok().map_or(vec![], |s| {
        s.split(',').filter(|x| !x.is_empty()).map(|x| {
            let (a, b) = x.split_once('=').unwrap();
            (a.trim().to_string(), b.trim().parse().unwrap())
        }).collect()
    })
}

fn set_param(p: &mut Params, k: &str, v: f64) {
    match k {
        "ds" => p.ds = v,
        "dd" => p.dd = v,
        "half_width" => p.half_width = v,
        "obstacle_margin" => p.obstacle_margin = v,
        "tail_in" => p.tail_in = v,
        "tail_out" => p.tail_out = v,
        "tail_time_in" => p.tail_time_in = v,
        "tail_time_out" => p.tail_time_out = v,
        "wall_margin" => p.wall_margin = v,
        "bound_extra" => p.bound_extra = v,
        "wall_ignore" => p.wall_ignore = v,
        "w_near_wall" => p.w_near_wall = v,
        "min_points" => p.min_points = v as usize,
        "max_lateral_slope" => p.max_lateral_slope = v,
        "w_offset" => p.w_offset = v,
        "w_terminal" => p.w_terminal = v,
        "w_lateral" => p.w_lateral = v,
        "w_soft" => p.w_soft = v,
        "soft_sigma" => p.soft_sigma = v,
        "w_prev" => p.w_prev = v,
        "w_start" => p.w_start = v,
        "w_offset_qp" => p.w_offset_qp = v,
        "w_curv" => p.w_curv = v,
        "w_jerk" => p.w_jerk = v,
        "w_prev_qp" => p.w_prev_qp = v,
        "curv_speed_ref" => p.curv_speed_ref = v,
        "near_tight" => p.near_tight = v,
        "heading_cone" => p.heading_cone = v,
        "front" => p.front = v,
        "behind" => p.behind = v,
        "horizon_min" => p.horizon_min = v,
        "horizon_max" => p.horizon_max = v,
        _ => panic!("unknown planner parameter {k}"),
    }
}

fn set_map_param(p: &mut MapParams, k: &str, v: f64) {
    match k {
        "confirm_frames" => p.confirm_frames = v as u32,
        "confirm_radius" => p.confirm_radius = v,
        "clear_frames" => p.clear_frames = v as u32,
        "wall_margin" => p.wall_margin = v,
        "pos_sigma" => p.pos_sigma = v,
        "yaw_sigma" => p.yaw_sigma = v,
        "dyn_keep" => p.dyn_keep = v,
        _ => panic!("unknown map parameter {k}"),
    }
}

fn main() {
    let a: Vec<String> = std::env::args().collect();
    let wj: serde_json::Value = serde_json::from_str(&std::fs::read_to_string(&a[2]).unwrap()).unwrap();
    let wpnts: Vec<Wpnt> = serde_json::from_value(wj["global_traj_wpnts_iqp"]["wpnts"].clone()).unwrap();
    let track = Track::new(&wpnts).unwrap();
    let lap = track.length();
    let grid = Grid::load(&a[1]);
    let mut wf = WallField::new(grid.w, grid.h, grid.res, grid.ox, grid.oy, &grid.data);
    wf.set_track(&wpnts.iter().map(|w| (w.x_m, w.y_m)).collect::<Vec<_>>());
    let mut prm = Params::default();
    for (k, v) in kv("P") {
        set_param(&mut prm, &k, v);
    }
    let mut mp = MapParams::default();
    for (k, v) in kv("M") {
        set_map_param(&mut mp, &k, v);
    }
    let mut obsmap = ObstacleMap::new(mp);
    let mut planner = Planner::new(prm);
    let mut out = std::fs::File::create(&a[3]).unwrap();

    let (dur, vmax) = (envf("DUR", 30.0), envf("VMAX", 4.0));
    let (tf_xy, tf_yaw) = (envf("TF_XY", 0.0), envf("TF_YAW", 0.0).to_radians());
    let self_hits = std::env::var("SELF").is_ok_and(|v| v == "1");
    let (ld0, ldk) = (envf("LD0", 0.5), envf("LDK", 0.25));
    let mut rng = Rng(envf("SEED", 7.0) as u64 * 2654435761 + 1);
    let obst: Vec<(f64, f64, f64)> = std::env::var("OBST").ok().map_or(vec![], |s| {
        s.split(';').filter(|x| !x.is_empty()).map(|o| {
            let v: Vec<f64> = o.split(',').map(|x| x.parse().unwrap()).collect();
            let (x, y) = track.cartesian(v[0], v[1]);
            (x, y, v[2])
        }).collect()
    });
    // car geometry (config/SIM): wheelbase, front track, wheel radius / width; lidar 0.27 ahead at 0.087 m
    let (wb, t2f, lx) = (0.33, 0.2032 / 2.0, 0.27);
    let (whx, why) = ((0.05f64.powi(2) - (0.087f64 - 0.05).powi(2)).sqrt(), 0.02);
    let s0 = envf("START_S", 6.0);
    let (x0, y0) = track.cartesian(s0, 0.0);
    let (x1, y1) = track.cartesian(s0 + 0.05, 0.0);
    let (mut x, mut y, mut yaw, mut v, mut delta) = (x0, y0, (y1 - y0).atan2(x1 - x0), 2.0f64, 0.0f64);
    let (n_beams, fov, rmax) = (1500usize, 270f64.to_radians(), 25.0);
    let inc = fov / (n_beams - 1) as f64;
    let dt_scan = 0.025;
    let mut seed_s = s0;
    let mut cmd_delta = 0.0;
    let mut cmd_v = 2.0;
    let mut t = 0.0;
    let mut hits = 0usize;
    while t < dur {
        // lidar at the true pose
        let (sy, cy) = yaw.sin_cos();
        let (lxw, lyw) = (x + lx * cy, y + lx * sy);
        let mut ranges = vec![0f32; n_beams];
        let mut n_self = 0;
        for (i, r) in ranges.iter_mut().enumerate() {
            let ab = -fov / 2.0 + i as f64 * inc;
            let aw = yaw + ab;
            let mut d = grid.cast(lxw, lyw, aw, rmax);
            for &(ox, oy, orad) in &obst {
                d = d.min(ray_circle((lxw, lyw), (aw.cos(), aw.sin()), (ox, oy), orad));
            }
            if self_hits {
                let u = (ab.cos(), ab.sin());
                for side in [1.0, -1.0] {
                    let dw = ray_rect((lx, 0.0), u, (wb, side * t2f), delta, whx, why);
                    if dw < d {
                        d = dw;
                        n_self += 1;
                    }
                }
            }
            *r = (d + 0.01 * rng.n()) as f32;
        }
        // the scan's pose in the map as TF gives it (localization error)
        let (ex, ey, eyaw) = (tf_xy * rng.n(), tf_xy * rng.n(), tf_yaw * rng.n());
        let lyaw = yaw + eyaw;
        let laser = (x + ex + lx * lyaw.cos(), y + ey + lx * lyaw.sin(), lyaw);
        let scan = Scan {
            t,
            laser,
            angle_min: -fov / 2.0,
            angle_inc: inc,
            ranges: &ranges,
            range_min: 0.05,
            range_max: 12.0,
            speed: v,
            scan_time: dt_scan,
        };
        let walls = obsmap.update(&scan, Some(&wf));
        let (st, dy) = (obsmap.static_points(), obsmap.dynamic_points());
        let mut pts: Vec<(f64, f64)> = st.iter().chain(&dy).map(|&(px, py)| track.frenet(px, py)).collect();
        let n_obst = pts.len();
        pts.extend(walls.iter().map(|&(px, py)| track.frenet(px, py)));
        let (cs, cd) = track.frenet_seeded(x, y, seed_s);
        seed_s = cs;
        let plan = planner.plan_split(&track, cs, cd, Some(yaw), v, &pts, Some(n_obst));
        // pure pursuit on the plan from the rear axle
        let ld = ld0 + ldk * v;
        let mut tgt = None;
        let mut v_plan = vmax;
        for w in &plan.wpnts {
            let (px, py) = (w.x_m - x, w.y_m - y);
            let (fx, fy) = (cy * px + sy * py, -sy * px + cy * py);
            if fx > 0.0 && (fx * fx + fy * fy).sqrt() >= ld {
                tgt = Some((fx, fy));
                break;
            }
        }
        if let Some(w) = plan.wpnts.first() {
            v_plan = w.vx_mps.min(vmax);
        }
        if let Some((fx, fy)) = tgt {
            let l2 = fx * fx + fy * fy;
            cmd_delta = (2.0 * wb * fy / l2).atan().clamp(-0.4, 0.4);
        }
        cmd_v = if plan.blocked_at.is_some() { v_plan.min(cmd_v) } else { v_plan };
        // plan sample for the log: (s along the raceline from the car, d) every 0.2 m up to 6 m
        let mut ps = Vec::new();
        for w in plan.wpnts.iter().step_by(2) {
            let u = (w.s_m - cs + lap / 2.0).rem_euclid(lap) - lap / 2.0;
            if u > 6.0 {
                break;
            }
            ps.push(format!("[{:.2},{:.3}]", u, w.d_m));
        }
        let clear = obst.iter().map(|&(ox, oy, orad)| (x - ox).hypot(y - oy) - orad).fold(f64::INFINITY, f64::min);
        writeln!(
            out,
            "{{\"t\":{t:.3},\"s\":{cs:.3},\"d\":{cd:.4},\"x\":{x:.3},\"y\":{y:.3},\"yaw\":{yaw:.4},\"v\":{v:.3},\"delta\":{delta:.4},\"cmd\":{cmd_delta:.4},\"blocked\":{},\"n_obst\":{n_obst},\"n_self\":{n_self},\"clear\":{clear:.3},\"plan\":[{}]}}",
            plan.blocked_at.is_some(),
            ps.join(",")
        )
        .unwrap();
        if clear < 0.13 {
            hits += 1;
        }
        // car: steering lag 50 ms, speed lag 0.2 s, kinematic bicycle, 5 substeps
        for _ in 0..5 {
            let h = dt_scan / 5.0;
            delta += (cmd_delta - delta) * (h / 0.05);
            v += ((cmd_v - v) * (h / 0.2)).clamp(-6.0 * h, 4.0 * h);
            x += v * yaw.cos() * h;
            y += v * yaw.sin() * h;
            yaw += v / wb * delta.tan() * h;
        }
        t += dt_scan;
    }
    eprintln!("done: {:.0} s, {} frames within 13 cm of an obstacle (body)", dur, hits);
}
