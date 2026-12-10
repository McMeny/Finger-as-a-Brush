"""
Turn a finger-drawn stroke into a path the fab_sim car can follow.

A raw stroke is small (drawn on paper), jittery (webcam noise) and starts
wherever your finger landed. The car needs the opposite: a path at car scale,
smooth, evenly spaced (2 cm, like the fab_sim paths), starting at its rear
axle and heading +x. build_car_path() does exactly that:

    1. drop repeated points (the finger resting still)
    2. scale so the drawing's largest side is `size` metres
    3. resample evenly along the stroke, smooth, resample again
    4. move the start to the rear axle and rotate so it starts heading +x
    5. report the tightest turn, so you know if the car can drive it

Input can be:
    * a CSV saved by brush_bridge.py   (columns: stroke, x_m, y_m)
    * a CSV saved by python/eval.py    (columns: stroke, x_px, y_px, ...)
      Pixels are fine because step 2 rescales anyway; image y is flipped.

Preview a stroke (no ROS needed, run from src/fab_brush):
    python3 -m fab_brush.path_builder strokes/my_stroke.csv
    python3 -m fab_brush.path_builder --demo
"""

import csv

import numpy as np

REAR_AXLE = (-0.08, 0.0)       # car's rear axle at start (see ackermann_car.xml)
CAR_MIN_RADIUS = 0.16 / np.tan(0.5)   # wheelbase / tan(max steer) = 0.29 m


# ---------------------------------------------------------------- loading

def load_strokes(csv_file):
    """
    Read a stroke CSV. Returns {stroke_id: (N, 2) array}, in a y-up frame.

    Works with brush_bridge.py files (x_m, y_m) and eval.py files (x_px, y_px).
    """
    strokes = {}
    with open(csv_file, newline='') as f:
        reader = csv.DictReader(f)
        cols = reader.fieldnames or []
        if 'x_m' in cols:
            xk, yk, flip = 'x_m', 'y_m', 1.0
        elif 'x_px' in cols:
            xk, yk, flip = 'x_px', 'y_px', -1.0   # image y points down
        else:
            raise ValueError(f'{csv_file}: expected x_m/y_m or x_px/y_px columns, got {cols}')
        for row in reader:
            sid = int(row.get('stroke', 0) or 0)
            strokes.setdefault(sid, []).append((float(row[xk]), flip * float(row[yk])))
    return {k: np.array(v) for k, v in strokes.items()}


def pick_stroke(strokes, stroke_id=None):
    """Pick one stroke: the requested id, or else the longest one."""
    if stroke_id is not None:
        return strokes[stroke_id]
    return max(strokes.values(), key=lambda p: _arc_length(p)[-1])


def make_demo_stroke(seed=0):
    """A hand-drawn-looking S-curve on a 15 cm sheet, with ~0.3 mm webcam jitter."""
    rng = np.random.default_rng(seed)
    s = np.linspace(0, 1, 250)
    x = 0.12 * s + 0.01 * np.sin(2 * np.pi * s)
    y = 0.02 * np.sin(2 * np.pi * 0.9 * s) + 0.03 * s ** 2
    return np.column_stack([x, y]) + rng.normal(0, 0.0003, (len(s), 2))


# ---------------------------------------------------------------- processing

def _arc_length(points):
    seg = np.hypot(*np.diff(points, axis=0).T)
    return np.concatenate([[0.0], np.cumsum(seg)])


def _resample(points, spacing):
    s = _arc_length(points)
    n = max(int(round(s[-1] / spacing)) + 1, 2)
    s_new = np.linspace(0.0, s[-1], n)
    return np.column_stack([np.interp(s_new, s, points[:, 0]),
                            np.interp(s_new, s, points[:, 1])])


def _smooth(points, window):
    """Moving average along the stroke; the ends are padded so they don't shrink."""
    if window < 3:
        return points
    window |= 1   # odd
    pad = window // 2
    kernel = np.ones(window) / window
    out = np.empty_like(points)
    for k in range(2):
        padded = np.pad(points[:, k], pad, mode='edge')
        out[:, k] = np.convolve(padded, kernel, mode='valid')
    out[0], out[-1] = points[0], points[-1]   # keep the true start and end
    return out


def turn_radius(path, baseline=0.10):
    """
    Signed turn radius (m) along the path, measured over `baseline` metres.

    Measuring over ~10 cm rather than between neighbouring 2 cm points keeps
    leftover jitter from looking like impossibly tight turns. inf = straight.
    """
    coarse = _resample(path, baseline)
    if len(coarse) < 3:
        return np.array([np.inf])
    d = np.diff(coarse, axis=0)
    heading = np.unwrap(np.arctan2(d[:, 1], d[:, 0]))
    kappa = np.diff(heading) / baseline
    with np.errstate(divide='ignore'):
        return 1.0 / kappa


def build_car_path(points, size=1.5, smooth=0.25, spacing=0.02, start=REAR_AXLE,
                   heading_from=0.10, fit=True, margin=1.3, max_size=3.0, max_smooth_frac=0.35):
    """
    Turn a raw stroke into a car-ready path.

    Parameters
    ----------
    points : (N, 2) array
        Raw stroke, any units, y up.
    size : float
        The drawing's largest side becomes this many metres (a starting
        point: `fit` may enlarge it). Bigger = gentler turns.
    smooth : float
        Smoothing window (m, at car scale). Larger irons out more jitter but
        also rounds off deliberate corners.
    spacing : float
        Distance between output waypoints (m). 0.02 matches fab_sim.
    start : (x, y)
        Where the path begins (default: the car's rear axle).
    heading_from : float
        The first this-many metres set the starting direction that is
        rotated onto +x (the way the car faces).
    fit : bool
        If the tightest turn is sharper than the car can manage (aim: `margin`
        times the car's minimum radius), first scale the drawing up to at most
        `max_size` m. Sharp corners don't get gentler by scaling, so after
        that it rounds them off more, up to a smoothing window of
        `max_smooth_frac` of the drawing size.

    Returns
    -------
    path : (M, 2) ndarray
        Waypoints in world metres, in driving order.
    info : dict
        'min_radius' (m), 'length' (m), 'size' (m), 'scale', 'drivable' (bool).

    """
    pts = np.asarray(points, dtype=float)
    keep = np.concatenate([[True], np.any(np.diff(pts, axis=0) != 0, axis=1)])
    pts = pts[keep]
    if len(pts) < 3:
        raise ValueError('stroke has fewer than 3 distinct points')
    extent = np.ptp(pts, axis=0).max()
    if extent == 0:
        raise ValueError('stroke has no extent')

    path, min_r = _shape(pts, size / extent, smooth, spacing, start, heading_from)
    want = margin * CAR_MIN_RADIUS
    for _ in range(10):
        if not fit or min_r >= want:
            break
        grow = min(want / max(min_r, 1e-3), 2.0)
        if size < max_size:                       # 1) make the drawing bigger
            size = min(size * grow, max_size)
        elif smooth < max_smooth_frac * size:     # 2) then round the corners more
            smooth = min(smooth * grow, max_smooth_frac * size)
        else:
            break
        path, min_r = _shape(pts, size / extent, smooth, spacing, start, heading_from)

    info = {
        'min_radius': min_r,
        'length': float(_arc_length(path)[-1]),
        'size': size,
        'smooth': smooth,
        'scale': size / extent,
        'drivable': min_r >= CAR_MIN_RADIUS,
    }
    return path, info


def _shape(pts, scale, smooth, spacing, start, heading_from):
    """Scale, resample, smooth, then rotate/move the stroke onto the car."""
    pts = (pts - pts[0]) * scale
    win = int(round(smooth / spacing))
    pts = _resample(pts, spacing)
    pts = _smooth(_smooth(pts, win), win)
    pts = _resample(pts, spacing)

    n_head = max(int(round(heading_from / spacing)), 1)
    v = pts[min(n_head, len(pts) - 1)] - pts[0]
    a = -np.arctan2(v[1], v[0])
    rot = np.array([[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]])
    path = pts @ rot.T + np.asarray(start)
    return path, float(np.min(np.abs(turn_radius(path))))


def describe(info):
    ok = 'OK' if info['drivable'] else 'TOO TIGHT for the car - try a bigger --smooth'
    return (f"drawing scaled to {info['size']:.2f} m (smoothing {info['smooth']:.2f} m), path {info['length']:.2f} m long, tightest turn radius "
            f"{info['min_radius']:.2f} m (car minimum {CAR_MIN_RADIUS:.2f} m): {ok}")


# ---------------------------------------------------------------- preview

def main():
    import argparse

    import matplotlib.pyplot as plt

    ap = argparse.ArgumentParser(description='Preview a finger stroke as a car path.')
    ap.add_argument('csv', nargs='?', help='stroke CSV (brush_bridge.py or eval.py)')
    ap.add_argument('--demo', action='store_true', help='use a built-in demo stroke')
    ap.add_argument('--stroke', type=int, help='stroke id (default: the longest)')
    ap.add_argument('--size', type=float, default=1.5)
    ap.add_argument('--smooth', type=float, default=0.25)
    ap.add_argument('--no-fit', action='store_true', help="don't auto-enlarge tight drawings")
    args, _ = ap.parse_known_args()

    if args.demo or not args.csv:
        raw = make_demo_stroke()
    else:
        raw = pick_stroke(load_strokes(args.csv), args.stroke)
    path, info = build_car_path(raw, size=args.size, smooth=args.smooth, fit=not args.no_fit)
    print(describe(info))

    fig, ax = plt.subplots(1, 2, figsize=(11, 4.5), constrained_layout=True)
    ax[0].plot(raw[:, 0], raw[:, 1], color='#8a8a8a', lw=1)
    ax[0].set_title('Raw stroke (as drawn)', loc='left', fontweight='bold')
    ax[1].plot(path[:, 0], path[:, 1], color='#257de0', lw=2)
    ax[1].plot(*path[0], 'o', color='#257de0', mec='white', mew=2, ms=8)
    ax[1].set_title('Car path (smoothed, scaled, starts at car)', loc='left', fontweight='bold')
    ax[1].set_xlabel(describe(info), fontsize=9)
    for a in ax:
        a.set_aspect('equal', adjustable='datalim')
        a.grid(color='#ececec')
        for side in ('top', 'right'):
            a.spines[side].set_visible(False)
    plt.show()


if __name__ == '__main__':
    main()
