"""Lanes that share out the track between its two walls: lines of equal distance ratio. No steering limit."""
import numpy as np

from unicorn_lane_changer.transition import smoothstep

STEP = 0.05     # [m] between the points of a line
FRONT, REAR, HALF_WIDTH = 0.455, 0.125, 0.122   # [m] car outline from the rear axle centre
SMALL_STEPS = 25
NARROW, WIDE = 1.5, 2.2     # [m] track widths between which the outer lanes leave the walls


def resample(line, step=STEP):
    closed = np.vstack([line, line[:1]])
    s = np.concatenate([[0.0], np.cumsum(np.hypot(*np.diff(closed, axis=0).T))])
    at = np.linspace(0.0, s[-1], max(int(s[-1] / step), 8), endpoint=False)
    return np.column_stack([np.interp(at, s, closed[:, 0]), np.interp(at, s, closed[:, 1])])


def smooth(line, sigma):
    from scipy.ndimage import gaussian_filter1d
    return gaussian_filter1d(resample(line), sigma / STEP, axis=0, mode='wrap')


class Track:
    """Distances to the left and to the right wall anywhere on a ring-shaped track.

    free[row 0] is the bottom row of the map. The outside of the track is one wall, the biggest blocked
    piece inside it the other; smaller pieces are counted to the wall they are closer to.
    """

    def __init__(self, free, resolution, origin, direction):
        from scipy.interpolate import RegularGridInterpolator
        from scipy.ndimage import distance_transform_edt, label
        blocked = ~np.pad(free, 1)
        pieces, count = label(blocked, np.ones((3, 3)))
        sizes = np.bincount(pieces.ravel())
        outside = pieces[0, 0]
        inside = [k for k in range(1, count + 1) if k != outside]
        if not inside:
            raise RuntimeError('the track is not a ring: the outside and the inside are connected in the mask')
        island = max(inside, key=lambda k: sizes[k])
        to_island, to_outside = (distance_transform_edt(pieces != k) for k in (island, outside))
        of_island = (pieces == island) | (blocked & (pieces != outside) & (to_island <= to_outside))
        area = np.sum(direction[:, 0] * np.roll(direction[:, 1], -1) - direction[:, 1] * np.roll(direction[:, 0], -1))
        self.ccw = area > 0.0
        walls = (of_island, blocked & ~of_island)
        self.x = origin[0] + (np.arange(blocked.shape[1]) - 0.5) * resolution
        self.y = origin[1] + (np.arange(blocked.shape[0]) - 0.5) * resolution
        # half a cell: the transform measures to the centre of the blocked cell
        self.grids = [distance_transform_edt(~w) * resolution - 0.5 * resolution
                      for w in (walls if self.ccw else walls[::-1])]
        self.fields = [RegularGridInterpolator((self.y, self.x), g, bounds_error=False, fill_value=0.0)
                       for g in self.grids]

    def distances(self, points):
        return [f(points[:, ::-1]) for f in self.fields]

    def contour(self, values):
        """The longest closed line on which `values` (rows y, columns x) is 0, in driving direction."""
        import contourpy
        lines = contourpy.contour_generator(self.x, self.y, values).lines(0.0)
        closed = [c for c in lines if np.allclose(c[0], c[-1])]
        if not closed:
            raise RuntimeError('a lane does not run around the track')
        c = max(closed, key=lambda k: np.hypot(*np.diff(k, axis=0).T).sum())[:-1]
        x, y = c.T
        return c if (np.sum(x * np.roll(y, -1) - y * np.roll(x, -1)) > 0.0) == self.ccw else c[::-1]


def wanted_distance(width, share, wall_gap, count):
    """[m] from the nearer wall, for a lane `share` (0 outermost .. 1 centre) of the way to the centerline.

    Where the track is wide the lanes share it out evenly. Where it is narrow the outer ones keep only `wall_gap`:
    every centimetre is needed to pass an obstacle there."""
    half = width / 2.0
    even = smoothstep((width - NARROW) / (WIDE - NARROW))
    outer = np.minimum(np.maximum(wall_gap + even * (width / (count + 1.0) - wall_gap), wall_gap), half)
    return outer + share * (half - outer)


def lane_lines(track, count, body_gap, sigma, rounds=80, keep=0.85):
    """Closed lines, leftmost first. Smoothing cuts corners, so points that came closer to a wall than `keep` of
    their distance are pushed back, and the correction itself is smoothed so that it leaves no kink."""
    left, right = track.grids
    middle = (count - 1) / 2.0
    out = []
    for i in range(count):
        share = 1.0 - abs(middle - i) / middle
        near, far = (left, right) if i <= middle else (right, left)
        even = track.contour(near - wanted_distance(near + far, share, HALF_WIDTH + body_gap, count))
        # Smoothing at once can jump into the end of a thin island, where no wall pushes the line back out.
        for steps in (1, SMALL_STEPS):
            line = even
            for _ in range(steps):
                line = smooth(line, sigma / steps ** 0.5)
                if steps > 1:
                    line = push(track, line, share, body_gap, count, keep, 0.1)
            for _ in range(rounds):
                line = push(track, line, share, body_gap, count, keep, sigma / 2.0)
            line = smooth(line, 0.05)
            if min(d.min() for d in track.distances(line)) > 0.5 * HALF_WIDTH:
                break
        out.append(line)
    return out


def push(track, line, share, body_gap, count, keep, sigma):
    from scipy.ndimage import gaussian_filter1d
    distances = track.distances(line)
    need = keep * wanted_distance(sum(distances), share, HALF_WIDTH + body_gap, count)
    move = np.zeros_like(line)
    for field, distance in zip(track.fields, distances):
        move += np.maximum(need - distance, 0.0)[:, None] * _away(field, line)
    along = np.roll(line, -1, axis=0) - np.roll(line, 1, axis=0)
    along /= np.hypot(*along.T)[:, None]
    across = np.column_stack([-along[:, 1], along[:, 0]])
    corners = [line + a * along + b * across for a in (FRONT, FRONT / 2.0, -REAR) for b in (-HALF_WIDTH, HALF_WIDTH)]
    for field in track.fields:
        gaps = np.array([field(c[:, ::-1]) for c in corners])
        worst = np.argmin(gaps, axis=0)
        short = np.maximum(body_gap - gaps[worst, np.arange(len(line))], 0.0)
        # a corner inside the wall has no usable gradient; the axle's points the same way
        move += short[:, None] * _away(field, line)
    return resample(line + gaussian_filter1d(move, sigma / STEP, axis=0, mode='wrap'))


def _away(field, points, h=0.03):
    """Unit vectors away from the wall of `field`."""
    at = points[:, ::-1]
    out = np.column_stack([field(at + [0.0, h]) - field(at - [0.0, h]), field(at + [h, 0.0]) - field(at - [h, 0.0])])
    return out / np.maximum(np.hypot(*out.T), 1e-9)[:, None]
