"""Car-side process manager for the RViz System panel.

Starts/stops launch profiles (low_level, localization, ...) as child process groups,
watches sensor topic rates, lists maps, and reports everything as JSON.

  cmd    : /unicorn_manager/cmd     std_msgs/String  {"op": "start"|"stop"|"kill_external", "profile": ..., "args": {...}}
  status : /unicorn_manager/status  std_msgs/String  JSON, 1 Hz (reliable, transient_local depth 1)

Profiles are defined in config/manager.yaml. Logs: ~/.ros/unicorn_manager/<profile>.log
"""
import json
import os
import re
import shlex
import shutil
import signal
import socket
import subprocess
import time
from collections import deque

import rclpy
import yaml
from ament_index_python.packages import get_package_share_directory
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
from std_msgs.msg import String

try:
    from vesc_msgs.msg import VescStateStamped
except ImportError:  # vesc_msgs not built
    VescStateStamped = None

LOG_DIR = os.path.expanduser('~/.ros/unicorn_manager')
STOP_TERM_AFTER = 8.0   # s after SIGINT
STOP_KILL_AFTER = 12.0  # s after SIGINT


def _tail(path, n=40):
    try:
        with open(path, 'rb') as f:
            f.seek(0, 2)
            size = f.tell()
            f.seek(max(0, size - 16384))
            lines = f.read().decode('utf-8', 'replace').splitlines()
        return [l for l in lines if l.strip()][-n:]
    except OSError:
        return []


def _alive(pid):
    try:
        with open(f'/proc/{pid}/stat') as f:
            return f.read().rsplit(')', 1)[1].split()[0] != 'Z'
    except (OSError, IndexError):
        return False


_PROC = {'t': 0.0, 'cmd': {}, 'ppid': {}}


def _proc_snapshot(max_age=0.3):
    """pid -> cmdline / ppid for all processes, re-read at most every max_age s. publish_status checks
    ~25 detect patterns every second; scanning /proc once per pattern cost the manager ~25 % CPU (2026-11-21)."""
    now = time.monotonic()
    if now - _PROC['t'] > max_age:
        cmd, ppid = {}, {}
        for d in os.listdir('/proc'):
            if not d.isdigit():
                continue
            try:
                with open(f'/proc/{d}/cmdline', 'rb') as f:
                    cmd[int(d)] = f.read().replace(b'\0', b' ').decode('utf-8', 'replace')
                with open(f'/proc/{d}/stat') as f:
                    ppid[int(d)] = int(f.read().rsplit(')', 1)[1].split()[1])
            except (OSError, IndexError, ValueError):
                continue
        _PROC.update(t=now, cmd=cmd, ppid=ppid)
    return _PROC


def _pgrep(pattern, max_age=0.3):
    """PIDs whose cmdline contains pattern (excluding this process)."""
    me = os.getpid()
    return [pid for pid, cmd in _proc_snapshot(max_age)['cmd'].items() if pid != me and pattern in cmd]


def _groups(spec):
    """A profile's group(s) as a set: group: slam  or  group: [locest, slam]."""
    g = spec.get('group') or []
    return {g} if isinstance(g, str) else set(g)


class Proc:
    def __init__(self, name, spec):
        self.name = name
        self.spec = spec
        self.popen = None
        self.args = {}
        self.t_start = 0.0
        self.t_stop = None  # time SIGINT was sent
        self.exit_code = None
        self.log = os.path.join(LOG_DIR, name + '.log')
        self.adopted = None  # pid of a running group leader found at manager start

    @property
    def pid(self):
        if self.popen is not None:
            return self.popen.pid
        return self.adopted

    def running(self):
        if self.popen is not None:
            return self.popen.poll() is None
        return self.adopted is not None and _alive(self.adopted)


class Manager(Node):
    def __init__(self):
        super().__init__('unicorn_manager')
        try:
            default_cfg = os.path.join(get_package_share_directory('unicorn_bringup'), 'config', 'manager.yaml')
        except Exception:  # noqa: BLE001  (laptop simulator: package not installed)
            default_cfg = ''
        cfg_path = self.declare_parameter('config', default_cfg).value
        with open(cfg_path) as f:
            cfg = yaml.safe_load(f)
        self.maps_dir = os.path.expanduser(cfg.get('maps_dir', '~/unicorn_ws/maps'))
        self.procs = {n: Proc(n, s) for n, s in cfg['profiles'].items()}
        self.order = list(cfg['profiles'].keys())
        self.topics = cfg.get('topics', [])
        self.vesc_yaml = os.path.expanduser(cfg.get('vesc_yaml', '~/unicorn_ws/src/unicorn_bringup/config/vesc.yaml'))
        self.bags_root = os.path.expanduser(cfg.get('bags_root', '~/bags'))
        self.gate_yaml = os.path.expanduser(cfg.get('cmd_gate_yaml', '~/unicorn_ws/src/unicorn_bringup/config/cmd_gate.yaml'))
        os.makedirs(LOG_DIR, exist_ok=True)

        self.last_msg = ''
        bat = cfg.get('battery', {})
        self.bat_cells = int(bat.get('cells', 4))
        self.bat_warn = float(bat.get('cell_warn', 3.6))
        self.bat_crit = float(bat.get('cell_crit', 3.4))
        self.vesc = None          # latest VescState
        self.t_vesc = 0.0
        self.cpu_prev = None      # (idle, total) from /proc/stat
        if VescStateStamped is not None:
            self.create_subscription(VescStateStamped, '/vesc/sensors/core', self.on_vesc, qos_profile_sensor_data)
        self.pending_kill = []  # (deadline, pids) from kill_external
        self.counts = {t['topic']: deque() for t in self.topics}
        self.subs = {}
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.pub = self.create_publisher(String, '/unicorn_manager/status', qos)
        self.create_subscription(String, '/unicorn_manager/cmd', self.on_cmd, 10)
        self.create_timer(1.0, self.publish_status)
        self.create_timer(0.5, self.supervise)
        self.create_timer(2.0, self.ensure_subs)
        self.adopt()
        self.get_logger().info(f'unicorn_manager ready: profiles {self.order}, maps {self.maps_dir}')

    def adopt(self):
        """Take over profiles already running as their own process group (started by a previous
        manager or by hand with setsid), so Stop works after a manager restart."""
        try:
            uptime = float(open('/proc/uptime').read().split()[0])
            hz = os.sysconf('SC_CLK_TCK')
        except (OSError, ValueError):
            uptime, hz = None, 100
        for p in self.procs.values():
            pats = p.spec.get('detect', [])
            if not pats:
                continue
            for pid in _pgrep(pats[0]):
                try:
                    if os.getpgid(pid) != pid:
                        continue
                    with open(f'/proc/{pid}/cmdline', 'rb') as f:
                        cmd = f.read().replace(b'\0', b' ').decode('utf-8', 'replace')
                    if 'bash -c' in cmd:   # our own shell wrapper line, not the real process
                        continue
                    with open(f'/proc/{pid}/stat') as f:
                        start = int(f.read().rsplit(')', 1)[1].split()[19]) / hz
                except (OSError, ValueError, IndexError):
                    continue
                p.adopted = pid
                p.t_start = time.time() - (uptime - start) if uptime else time.time()
                m = re.search(r'map:=(\S+)', cmd)
                if m:
                    p.args = {'map': m.group(1)}
                m = re.search(r' -o (\S+)', cmd)
                if m:
                    p.args = {'dir': os.path.dirname(m.group(1)), 'name': os.path.basename(m.group(1))}
                self.get_logger().info(f'adopted running {p.name} (pid {pid})')
                break

    # ---------------- topic health ----------------
    def ensure_subs(self):
        types = dict(self.get_topic_names_and_types())
        for t in self.topics:
            name = t['topic']
            if name in self.subs or name not in types:
                continue
            try:
                mtype = get_message(types[name][0])
            except Exception:  # noqa: BLE001
                continue
            dq = self.counts[name]
            self.subs[name] = self.create_subscription(
                mtype, name, lambda _m, dq=dq: dq.append(time.monotonic()), qos_profile_sensor_data, raw=True)

    def rates(self):
        now = time.monotonic()
        out = []
        for t in self.topics:
            dq = self.counts[t['topic']]
            while dq and dq[0] < now - 2.0:
                dq.popleft()
            out.append({'topic': t['topic'], 'label': t.get('label', t['topic']),
                        'hz': len(dq) / 2.0, 'expected': t.get('hz', 0), 'group': t.get('group', '')})
        return out

    # ---------------- battery / computer ----------------
    def on_vesc(self, msg):
        self.vesc = msg.state
        self.t_vesc = time.monotonic()

    def system(self):
        out = {'cells': self.bat_cells, 'cell_warn': self.bat_warn, 'cell_crit': self.bat_crit}
        if self.vesc is not None and time.monotonic() - self.t_vesc < 2.0:
            v = self.vesc
            out.update({'battery_v': v.voltage_input, 'cell_v': v.voltage_input / max(1, self.bat_cells),
                        'current_in': v.current_input, 'power_w': v.voltage_input * v.current_input,
                        'temp_fet': v.temp_fet, 'temp_motor': v.temp_motor, 'vesc_fault': v.fault_code})
        # CPU package temperature (coretemp)
        for h in sorted(os.listdir('/sys/class/hwmon')):
            d = os.path.join('/sys/class/hwmon', h)
            try:
                if open(os.path.join(d, 'name')).read().strip() == 'coretemp':
                    out['cpu_temp'] = int(open(os.path.join(d, 'temp1_input')).read()) / 1000.0
                    break
            except OSError:
                continue
        # CPU usage since last call
        try:
            f = [int(x) for x in open('/proc/stat').readline().split()[1:]]
            idle, total = f[3] + f[4], sum(f)
            if self.cpu_prev:
                di, dt = idle - self.cpu_prev[0], total - self.cpu_prev[1]
                if dt > 0:
                    out['cpu_pct'] = 100.0 * (1.0 - di / dt)
            self.cpu_prev = (idle, total)
        except (OSError, ValueError, IndexError):
            pass
        try:
            mi = {l.split(':')[0]: int(l.split()[1]) for l in open('/proc/meminfo')}
            out['mem_pct'] = 100.0 * (1.0 - mi['MemAvailable'] / mi['MemTotal'])
            out['mem_total_gb'] = mi['MemTotal'] / 1048576.0
        except (OSError, KeyError, ValueError):
            pass
        try:
            du = shutil.disk_usage(os.path.expanduser('~'))
            out['disk_free_gb'] = du.free / 1e9
            out['disk_pct'] = 100.0 * du.used / du.total
        except OSError:
            pass
        try:
            out['load1'] = float(open('/proc/loadavg').read().split()[0])
            out['ncpu'] = os.cpu_count()
        except (OSError, ValueError):
            pass
        return out

    # ---------------- maps ----------------
    def maps(self):
        out = []
        try:
            names = sorted(os.listdir(self.maps_dir))
        except OSError:
            return out
        for n in names:
            d = os.path.join(self.maps_dir, n)
            if not os.path.isdir(d):
                continue
            files = []
            for root, _dirs, fs in os.walk(d):
                for f in sorted(fs):
                    p = os.path.join(root, f)
                    try:
                        st = os.stat(p)
                    except OSError:
                        continue
                    files.append({'path': os.path.relpath(p, d), 'size': st.st_size, 'mtime': st.st_mtime})
            out.append({
                'name': n,
                'cells': os.path.isfile(os.path.join(d, 'locest', 'map.npz')),
                'curve': os.path.isfile(os.path.join(d, 'locest', 'curves.npz')),
                'raceline': os.path.isfile(os.path.join(d, 'raceline', 'raceline.csv')),
                'mtime': max([f['mtime'] for f in files], default=os.path.getmtime(d)),
                'files': files,
            })
        return out

    # ---------------- processes ----------------
    def external_pids(self, p):
        own = set()
        if p.running():
            own = set(_pgrep_children(p.pid))
        pids = set()
        for pat in p.spec.get('detect', []):
            pids.update(_pgrep(pat))
        return sorted(pids - own)

    NAME_RE = re.compile(r'^[A-Za-z0-9_.-]+$')
    DIR_RE = re.compile(r'^[^\x00-\x1f\'"`$\\;&|<>*?]+$')   # paths are shell-quoted; no metachars

    @staticmethod
    def mount_of(path):
        """Mount point that contains path (longest prefix in /proc/mounts)."""
        best = '/'
        try:
            with open('/proc/mounts') as f:
                for line in f:
                    mp = line.split()[1].replace('\\040', ' ')
                    if (path == mp or path.startswith(mp.rstrip('/') + '/')) and len(mp) > len(best):
                        best = mp
        except OSError:
            pass
        return best

    def check_args(self, p, args):
        """Validate/complete args. Returns (display values, shell-quoted values)."""
        for a in p.spec.get('args', []):
            name = a['name']
            v = str(args.get(name, '') or '').strip() or str(a.get('default', '')).strip()
            if a.get('type') == 'name' and not v:
                v = time.strftime(a.get('auto', 'rec_%m%d_%H%M'))
            if a.get('required') and not v:
                raise ValueError(f'{p.name}: "{name}" 필요')
            if a.get('type') in ('map', 'name') and v and not self.NAME_RE.match(v):
                raise ValueError(f'{p.name}: {name} 에는 영문/숫자/_ . - 만 ({v})')
            if a.get('type') == 'dir':
                if not self.DIR_RE.match(v):
                    raise ValueError(f'{p.name}: 폴더 경로에 쓸 수 없는 문자 ({v})')
                full = os.path.normpath(os.path.expanduser(v))
                if not os.path.isabs(full):
                    raise ValueError(f'{p.name}: 폴더는 절대경로나 ~/... 로 ({v})')
                # an unplugged external drive leaves an empty mount-point folder on the internal disk
                if full.startswith(('/media/', '/mnt/', '/run/media/')) and self.mount_of(full) == '/':
                    raise ValueError(f'{p.name}: 외장 드라이브가 연결(마운트)되지 않음: {v}')
                probe = full
                while not os.path.exists(probe) and probe != '/':
                    probe = os.path.dirname(probe)
                if not os.access(probe, os.W_OK):
                    raise ValueError(f'{p.name}: 쓰기 권한 없음: {probe}')
            if a.get('type') == 'float':
                try:
                    f = float(v)
                except ValueError:
                    raise ValueError(f'{p.name}: {name} 는 숫자 ({v})')
                if ('min' in a and f < float(a['min'])) or ('max' in a and f > float(a['max'])):
                    raise ValueError(f'{p.name}: {name} 범위 {a.get("min")}..{a.get("max")} ({v})')
                v = repr(f)
            if a.get('type') == 'map' and v:
                need = a.get('need', '')
                path = os.path.join(self.maps_dir, v, need.format(map=v)) if need else os.path.join(self.maps_dir, v)
                if not os.path.exists(path):
                    raise ValueError(f'{p.name}: 맵 파일 없음 {path}')
            args[name] = v
        expanded = {k: os.path.expanduser(v) if v.startswith('~') else v for k, v in args.items()}
        mne = p.spec.get('must_not_exist')
        if mne:
            path = os.path.expanduser(mne.format(maps=self.maps_dir, **expanded))
            if os.path.exists(path):
                raise ValueError(f'{p.name}: 이미 있음 {path} — 이름 바꾸기')
        return args, {k: shlex.quote(v) for k, v in expanded.items()}

    def start(self, name, args):
        p = self.procs[name]
        if p.running():
            raise ValueError(f'{name} 이미 실행 중')
        ext = self.external_pids(p)
        if ext:
            raise ValueError(f'{name}: 관리 밖에서 이미 실행 중 (pid {ext[:5]}) — "외부 종료" 먼저')
        grp = _groups(p.spec)
        if grp:
            for o in self.procs.values():
                common = grp & _groups(o.spec)
                if o is not p and common and o.running():
                    raise ValueError(f'{name}: {o.name} 와 동시에 못 켬 (같은 그룹 {",".join(sorted(common))})')
        for req in p.spec.get('requires', []):
            if not self.procs[req].running() and not self.external_pids(self.procs[req]):
                raise ValueError(f'{name}: {req} 먼저 켜야 함')
        any_req = p.spec.get('requires_any', [])   # at least one of these must run (e.g. locest_cells | locest_curve)
        if any_req and not any(self.procs[r].running() or self.external_pids(self.procs[r]) for r in any_req):
            raise ValueError(f'{name}: {" 또는 ".join(any_req)} 먼저 켜야 함')
        args, quoted = self.check_args(p, dict(args or {}))
        cmd = p.spec['cmd'].format(**quoted)
        logf = open(p.log, 'w')
        logf.write(f'$ {cmd}\n')
        logf.flush()
        p.popen = subprocess.Popen(['bash', '-c', cmd], stdout=logf, stderr=subprocess.STDOUT,
                                   stdin=subprocess.DEVNULL, start_new_session=True,
                                   env=dict(os.environ, RCUTILS_COLORIZED_OUTPUT='0',
                                            PYTHONUNBUFFERED='1'))
        logf.close()
        p.args, p.t_start, p.t_stop, p.exit_code = args, time.time(), None, None
        p.adopted = None
        self.get_logger().info(f'start {name}: {cmd} (pid {p.popen.pid})')
        return f'{name} 시작 (pid {p.popen.pid})'

    def stop(self, name):
        p = self.procs[name]
        if not p.running():
            raise ValueError(f'{name} 실행 중 아님')
        os.killpg(p.pid, signal.SIGINT)
        p.t_stop = time.time()
        return f'{name} 종료 중'

    def kill_external(self, name):
        """SIGINT every matching process and its descendants; SIGKILL leftovers after 4 s."""
        p = self.procs[name]
        pids = set()
        for pid in self.external_pids(p):
            pids.update(_pgrep_children(pid))
        for pid in pids:
            try:
                os.kill(pid, signal.SIGINT)
            except OSError:
                pass
        self.pending_kill.append((time.time() + 4.0, sorted(pids)))
        return f'{name}: 외부 프로세스 {len(pids)}개 종료 중'

    VESC_KEYS = ('steering_angle_to_servo_gain', 'steering_angle_to_servo_offset', 'servo_min', 'servo_max',
                 'speed_to_erpm_gain', 'speed_to_erpm_offset')
    GATE_KEYS = ('max_steering_left', 'max_steering_right')

    @staticmethod
    def read_keys(path, keys):
        out = {}
        try:
            with open(path) as f:
                for line in f:
                    m = re.match(r'^\s*(\w+):\s*([-+0-9.eE]+)', line)
                    if m and m.group(1) in keys:
                        out[m.group(1)] = float(m.group(2))
        except OSError:
            pass
        return out

    def read_vesc(self):
        return self.read_keys(self.vesc_yaml, self.VESC_KEYS)

    def write_keys(self, path, vals):
        """Rewrite 'key: number' lines in place (comments kept); append missing keys
        under ros__parameters with the same indent."""
        with open(path) as f:
            lines = f.readlines()
        stamp = time.strftime('%Y-%m-%d %H:%M')
        done = set()
        for i, line in enumerate(lines):
            m = re.match(r'^(\s*)(\w+):\s*[-+0-9.eE]+', line)
            if m and m.group(2) in vals:
                lines[i] = f'{m.group(1)}{m.group(2)}: {vals[m.group(2)]:.4f}   # saved from RViz {stamp}\n'
                done.add(m.group(2))
        missing = [k for k in vals if k not in done]
        if missing:
            idx = next((i for i, l in enumerate(lines) if l.strip() == 'ros__parameters:'), None)
            if idx is None:
                raise ValueError(f'{os.path.basename(path)}: ros__parameters 없음')
            indent = re.match(r'^(\s*)', lines[idx]).group(1) + '  '
            for k in reversed(missing):
                lines.insert(idx + 1, f'{indent}{k}: {vals[k]:.4f}   # saved from RViz {stamp}\n')
        tmp = path + '.tmp'
        with open(tmp, 'w') as f:
            f.writelines(lines)
        os.replace(tmp, path)
        self.get_logger().info(f'{path} saved: {vals}')

    def save_vesc(self, values):
        vals = {k: float(values[k]) for k in self.VESC_KEYS if k in values}
        if not vals:
            raise ValueError('저장할 값 없음')
        if 'steering_angle_to_servo_offset' in vals and not 0.0 < vals['steering_angle_to_servo_offset'] < 1.0:
            raise ValueError('offset 범위 이상 (0~1)')
        if 'steering_angle_to_servo_gain' in vals and not 0.1 < abs(vals['steering_angle_to_servo_gain']) < 5.0:
            raise ValueError('gain 범위 이상')
        if 'speed_to_erpm_gain' in vals and not 1000.0 < vals['speed_to_erpm_gain'] < 20000.0:
            raise ValueError('speed_to_erpm_gain 범위 이상 (1000~20000)')
        if 'speed_to_erpm_offset' in vals and abs(vals['speed_to_erpm_offset']) > 2000.0:
            raise ValueError('speed_to_erpm_offset 범위 이상 (|x| <= 2000)')
        cur = self.read_vesc()
        lo = vals.get('servo_min', cur.get('servo_min', 0.0))
        hi = vals.get('servo_max', cur.get('servo_max', 1.0))
        if not 0.0 <= lo < hi <= 1.0:
            raise ValueError(f'서보 범위 이상: {lo} .. {hi} (0 <= min < max <= 1)')
        self.write_keys(self.vesc_yaml, vals)
        short = {'steering_angle_to_servo_gain': 'gain', 'steering_angle_to_servo_offset': 'offset',
                 'speed_to_erpm_gain': 'erpm_gain', 'speed_to_erpm_offset': 'erpm_offset'}
        return 'vesc.yaml 저장: ' + ', '.join(f'{short.get(k, k)} {v:.4f}' for k, v in vals.items())

    def save_cmd_gate(self, values):
        vals = {k: float(values[k]) for k in self.GATE_KEYS if k in values}
        if not vals:
            raise ValueError('저장할 값 없음')
        if any(not 0.0 < v <= 0.6 for v in vals.values()):
            raise ValueError('조향 한계 범위 이상 (0~0.6 rad)')
        self.write_keys(self.gate_yaml, vals)
        return 'cmd_gate.yaml 저장: ' + ', '.join(f'{k.split("_")[-1]} {v:.4f}' for k, v in vals.items())

    def bag_dirs(self):
        home = os.path.expanduser('~')
        out = [self.bags_root]
        try:
            for d in sorted(os.listdir(self.bags_root)):
                full = os.path.join(self.bags_root, d)
                # a folder of bags, not a bag itself (bags contain metadata.yaml)
                if os.path.isdir(full) and not os.path.exists(os.path.join(full, 'metadata.yaml')):
                    out.append(full)
        except OSError:
            pass
        return [('~' + x[len(home):]) if x.startswith(home) else x for x in out]

    def bag_tree(self, max_depth=4, refresh_s=5.0):
        """Folders and bags under bags_root for the System panel's folder browser (cached).
        A bag = a folder that contains metadata.yaml (size, duration and date are reported)."""
        now = time.monotonic()
        if getattr(self, '_tree_t', -1e9) > now - refresh_s:
            return self._tree
        home = os.path.expanduser('~')
        tilde = lambda x: ('~' + x[len(home):]) if x.startswith(home) else x
        out = []

        def bag_info(d):
            size, dur = 0, None
            for f in os.listdir(d):
                try:
                    size += os.path.getsize(os.path.join(d, f))
                except OSError:
                    pass
            try:
                with open(os.path.join(d, 'metadata.yaml')) as fh:
                    txt = fh.read(4096)
                m = re.search(r'duration:\s*\n\s*nanoseconds:\s*(\d+)', txt)
                if m:
                    dur = int(m.group(1)) / 1e9
            except OSError:
                pass
            return size, dur

        def walk(d, depth):
            try:
                names = sorted(os.listdir(d))
            except OSError:
                return 0
            n_bags = 0
            for nm in names:
                full = os.path.join(d, nm)
                if nm.startswith('.') or nm == '__pycache__' or not os.path.isdir(full):
                    continue
                try:
                    mt = os.path.getmtime(full)
                except OSError:
                    mt = 0
                if os.path.exists(os.path.join(full, 'metadata.yaml')):
                    size, dur = bag_info(full)
                    out.append({'path': tilde(full), 'parent': tilde(d), 'kind': 'bag',
                                'size': size, 'duration': dur, 'mtime': mt})
                    n_bags += 1
                elif depth < max_depth:
                    entry = {'path': tilde(full), 'parent': tilde(d), 'kind': 'dir', 'mtime': mt}
                    out.append(entry)
                    entry['n_bags'] = walk(full, depth + 1)
            return n_bags

        root = {'path': tilde(self.bags_root), 'parent': '', 'kind': 'dir',
                'mtime': os.path.getmtime(self.bags_root) if os.path.isdir(self.bags_root) else 0}
        out.insert(0, root)
        root['n_bags'] = walk(self.bags_root, 1) if os.path.isdir(self.bags_root) else 0
        self._tree, self._tree_t = out, now
        return out

    def drives(self):
        """Mounted user storage (external drives) with free space."""
        out = []
        try:
            with open('/proc/mounts') as f:
                lines = f.read().splitlines()
        except OSError:
            return out
        for line in lines:
            dev, mp, fs = line.split()[:3]
            mp = mp.replace('\\040', ' ')
            if not mp.startswith(('/media/', '/mnt/', '/run/media/')):
                continue
            try:
                st = os.statvfs(mp)
            except OSError:
                continue
            out.append({'path': mp, 'label': os.path.basename(mp), 'device': dev, 'fs': fs,
                        'size': st.f_blocks * st.f_frsize, 'free': st.f_bavail * st.f_frsize,
                        'writable': os.access(mp, os.W_OK)})
        return out

    def list_dir(self, path):
        """Folders (and bags) in path for the panel's folder browser."""
        home = os.path.expanduser('~')
        full = os.path.normpath(os.path.expanduser(path or '~'))
        res = {'path': ('~' + full[len(home):]) if full == home or full.startswith(home + '/') else full,
               'abs': full, 'entries': [], 'error': ''}
        try:
            names = sorted(os.listdir(full), key=str.lower)
        except OSError as e:
            res['error'] = str(e)
            return res
        for nm in names[:2000]:
            p = os.path.join(full, nm)
            if nm.startswith('.') or nm == '__pycache__' or not os.path.isdir(p):
                continue
            try:
                mt = os.path.getmtime(p)
            except OSError:
                mt = 0
            if os.path.exists(os.path.join(p, 'metadata.yaml')):
                size, dur = 0, None
                try:
                    for f in os.listdir(p):
                        size += os.path.getsize(os.path.join(p, f))
                    m = re.search(r'duration:\s*\n\s*nanoseconds:\s*(\d+)', open(os.path.join(p, 'metadata.yaml')).read(4096))
                    dur = int(m.group(1)) / 1e9 if m else None
                except OSError:
                    pass
                res['entries'].append({'name': nm, 'kind': 'bag', 'size': size, 'duration': dur, 'mtime': mt})
            else:
                res['entries'].append({'name': nm, 'kind': 'dir', 'mtime': mt})
        try:
            st = os.statvfs(full)
            res['free'] = st.f_bavail * st.f_frsize
        except OSError:
            res['free'] = None
        res['writable'] = os.access(full, os.W_OK)
        res['mount'] = self.mount_of(full)
        return res

    def supervise(self):
        now = time.time()
        for item in list(self.pending_kill):
            deadline, pids = item
            if now < deadline:
                continue
            self.pending_kill.remove(item)
            for pid in pids:
                if os.path.exists(f'/proc/{pid}'):
                    try:
                        os.kill(pid, signal.SIGKILL)
                    except OSError:
                        pass
        for p in self.procs.values():
            if p.adopted is not None and p.popen is None:
                if not _alive(p.adopted):
                    self.get_logger().info(f'{p.name} (adopted pid {p.adopted}) exited')
                    p.adopted, p.t_stop = None, None
                elif p.t_stop is not None:
                    el = now - p.t_stop
                    t_term = float(p.spec.get('stop_timeout', STOP_TERM_AFTER))
                    try:
                        if el > t_term + (STOP_KILL_AFTER - STOP_TERM_AFTER):
                            os.killpg(p.adopted, signal.SIGKILL)
                        elif el > t_term:
                            os.killpg(p.adopted, signal.SIGTERM)
                    except OSError:
                        pass
                continue
            if p.popen is None:
                continue
            rc = p.popen.poll()
            if rc is None and p.t_stop is not None:
                el = now - p.t_stop
                # profiles that save / post-process on stop set a longer stop_timeout
                t_term = float(p.spec.get('stop_timeout', STOP_TERM_AFTER))
                try:
                    if el > t_term + (STOP_KILL_AFTER - STOP_TERM_AFTER):
                        os.killpg(p.popen.pid, signal.SIGKILL)
                    elif el > t_term:
                        os.killpg(p.popen.pid, signal.SIGTERM)
                except OSError:
                    pass
            elif rc is not None and p.exit_code is None:
                p.exit_code = rc
                # reap leftovers of the process group
                try:
                    os.killpg(p.popen.pid, signal.SIGKILL)
                except OSError:
                    pass
                self.get_logger().info(f'{p.name} exited rc={rc}')

    def on_cmd(self, msg):
        try:
            c = json.loads(msg.data)
            op, name = c.get('op'), c.get('profile')
            if op not in ('refresh', 'save_vesc', 'save_cmd_gate', 'list_dir') and name not in self.procs:
                raise ValueError(f'알 수 없는 프로필: {name}')
            if op == 'start':
                self.last_msg = self.start(name, c.get('args'))
            elif op == 'stop':
                self.last_msg = self.stop(name)
            elif op == 'kill_external':
                self.last_msg = self.kill_external(name)
            elif op == 'save_vesc':
                self.last_msg = self.save_vesc(c.get('args') or {})
            elif op == 'list_dir':
                self.listing = self.list_dir((c.get('args') or {}).get('path', '~'))
                self.last_msg = ''
            elif op == 'save_cmd_gate':
                self.last_msg = self.save_cmd_gate(c.get('args') or {})
            elif op == 'refresh':
                self.last_msg = '새로고침'
            else:
                raise ValueError(f'알 수 없는 명령: {op}')
        except Exception as e:  # noqa: BLE001
            self.last_msg = '오류: ' + str(e)
            self.get_logger().warn(self.last_msg)
        self.publish_status()

    def publish_status(self):
        now = time.time()
        profs = []
        for n in self.order:
            p = self.procs[n]
            ext = self.external_pids(p)
            if p.running():
                state = 'stopping' if p.t_stop else 'running'
            elif ext:
                state = 'external'
            elif p.popen is not None and p.exit_code not in (None, 0, -2, 130) and p.t_stop is None:
                state = 'crashed'
            else:
                state = 'stopped'
            profs.append({
                'name': n, 'label': p.spec.get('label', n), 'state': state,
                'pid': p.pid if p.running() else None,
                'uptime': now - p.t_start if p.running() else 0.0,
                'exit_code': p.exit_code, 'args': p.args, 'external_pids': ext[:10],
                'arg_spec': p.spec.get('args', []), 'group': ','.join(sorted(_groups(p.spec))),
                'log': _tail(p.log),
            })
        st = {'stamp': now, 'host': socket.gethostname(), 'profiles': profs,
              'topics': self.rates(), 'maps': self.maps(), 'maps_dir': self.maps_dir,
              'bag_dirs': self.bag_dirs(), 'bag_tree': self.bag_tree(), 'vesc_yaml': self.read_vesc(),
              'drives': self.drives(), 'dir_listing': getattr(self, 'listing', None),
              'cmd_gate_yaml': self.read_keys(self.gate_yaml, self.GATE_KEYS),
              'system': self.system(), 'msg': self.last_msg}
        self.pub.publish(String(data=json.dumps(st, ensure_ascii=False)))

    def shutdown_children(self):
        for p in self.procs.values():
            if p.running():
                try:
                    os.killpg(p.popen.pid, signal.SIGINT)
                except OSError:
                    pass


def _pgrep_children(root):
    """All descendant PIDs of root (inclusive)."""
    kids = {}
    for pid, pp in _proc_snapshot()['ppid'].items():
        kids.setdefault(pp, []).append(pid)
    out, stack = [], [root]
    while stack:
        x = stack.pop()
        out.append(x)
        stack.extend(kids.get(x, []))
    return out


def main():
    rclpy.init()
    node = Manager()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, rclpy.executors.ExternalShutdownException):
        pass
    # Children run in their own sessions and keep running if the manager restarts;
    # they show up as "external" until stopped from the panel.
    node.destroy_node()
    rclpy.try_shutdown()


if __name__ == '__main__':
    main()
