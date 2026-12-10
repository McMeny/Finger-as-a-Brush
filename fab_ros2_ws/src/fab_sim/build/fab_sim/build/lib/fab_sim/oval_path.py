"""
Oval reference path: two straights joined by two half-circles, as one closed loop.

Use it like the paths in reference_path.py:
    from fab_sim.oval_path import make_oval_path
    model, data, path = load_model_with_path(make_oval_path())

It is drawn with reference_path.add_path_to_spec, so it is the same thin red
line as your other paths.

View the car with the oval:
    python3 -m fab_sim.oval_path          # from src/fab_sim, no build needed
"""

import numpy as np

from fab_sim.reference_path import REAR_AXLE_X


def make_oval_path(straight=2.0, radius=0.75, spacing=0.02, start=(REAR_AXLE_X, 0.0),
                   laps=1, end_gap=0.05):
    """
    Oval, anticlockwise, as an (N, 2) array of waypoints `spacing` m apart.

    Starts at `start` (the rear axle) in the middle of the bottom straight,
    heading +x, so the car is already lined up with it.

    laps     how many times round. The laps are one long path (the loop
             repeated), so a controller that follows a path to its end can do
             several laps without any wrap-around.
    end_gap  laps=1 only: the path stops this far (m) before the start line,
             so a check like "stop within 2 cm of the last waypoint" doesn't
             fire at the start, where the car is sitting.
    For laps > 1 the car passes every point of the loop on each lap, so such a
    check would fire after lap 1. Instead the path ends with a short exit lane
    that leaves the oval to the right after the last lap (1 m long, 0.3 m
    over), so the last waypoint is off the loop.
    Keep radius above the car's minimum turn radius (0.16 / tan(0.5) = 0.29 m).
    """
    cx, cy = start[0], start[1] + radius      # centre of the oval
    half = straight / 2
    perimeter = 2 * straight + 2 * np.pi * radius
    if laps > 1:
        s = np.arange(0.0, laps * perimeter, spacing)
    else:
        s = np.arange(0.0, perimeter - end_gap, spacing)

    # ends of the five pieces, starting from the middle of the bottom straight
    seg = np.cumsum([half, np.pi * radius, straight, np.pi * radius, half])
    pts = np.empty((len(s), 2))
    for k, d in enumerate(np.mod(s, perimeter)):
        if d < seg[0]:                                    # bottom straight, right half
            pts[k] = cx + d, cy - radius
        elif d < seg[1]:                                  # right half-circle
            a = -np.pi / 2 + (d - seg[0]) / radius
            pts[k] = cx + half + radius * np.cos(a), cy + radius * np.sin(a)
        elif d < seg[2]:                                  # top straight, right to left
            pts[k] = cx + half - (d - seg[1]), cy + radius
        elif d < seg[3]:                                  # left half-circle
            a = np.pi / 2 + (d - seg[2]) / radius
            pts[k] = cx - half + radius * np.cos(a), cy + radius * np.sin(a)
        else:                                             # bottom straight, left half
            pts[k] = cx - half + (d - seg[3]), cy - radius

    if laps > 1:   # exit lane: smooth 0.3 m step to the right over 1 m, off the oval
        u = np.arange(spacing, 1.0 + spacing / 2, spacing)
        t = u / 1.0
        exit_lane = np.column_stack([start[0] + u, start[1] - 0.3 * (3 * t ** 2 - 2 * t ** 3)])
        pts = np.vstack([pts, exit_lane])
    return pts


def main():
    import mujoco.viewer

    from fab_sim.reference_path import load_model_with_path

    model, data, path = load_model_with_path(make_oval_path())
    print(f'Oval: {len(path)} points, lap {len(path) * 0.02:.2f} m')
    mujoco.viewer.launch(model, data)


if __name__ == '__main__':
    main()
