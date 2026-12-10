"""
Reference path for the Ackermann car to follow.

The path is defined ONCE here as an array of (x, y) waypoints. The same array is
used to:
  * draw the line in MuJoCo (added to the model as non-colliding capsules), and
  * feed the controllers later (pure pursuit looks ahead along these points,
    the PID / cross-track error is measured against them).

Default path: a quarter circle of radius 1.0 m that starts at the rear axle,
tangent to the car's heading (+x), and turns left (see make_arc_path).
1.0 m is well above the car's minimum turning radius
(wheelbase / tan(max_steer) = 0.16 / tan(0.5) = 0.29 m).
make_curved_path() gives a longer S-shaped alternative.

View the car with the path (opening ackermann_car.xml directly will NOT show it):
    python3 -m fab_sim.reference_path          # from src/fab_sim, no build needed
    ros2 run fab_sim reference_path            # after colcon build + source
"""

import os

import mujoco
import numpy as np

def _find_model_path(filename='ackermann_car.xml'):
    """Find the car XML in the source tree, else in the colcon install."""
    src = os.path.join(os.path.dirname(os.path.abspath(__file__)),
                       '..', 'models', filename)
    if os.path.exists(src):
        return os.path.normpath(src)
    from ament_index_python.packages import get_package_share_directory
    return os.path.join(get_package_share_directory('fab_sim'), 'models', filename)


MODEL_PATH = _find_model_path()

# Rear axle sits 0.08 m behind the chassis centre (see ackermann_car.xml).
REAR_AXLE_X = -0.08


def make_arc_path(radius=1.0, arc_angle=np.pi / 2, start=(REAR_AXLE_X, 0.0),
                  spacing=0.02):
    """
    Return a single circular arc that starts at the car and turns left.

    The arc begins at `start` (default: the rear axle), tangent to the car's
    heading (+x), and curves towards +y around the centre
    (start_x, start_y + radius), i.e. the ICR of a constant-steer turn.

    Constant curvature 1/radius means a perfect bicycle model tracks it with
    a constant steering angle delta = atan(L / radius)
    (0.16 m wheelbase, 1.0 m radius -> 0.159 rad, ~9.1 deg).

    Parameters
    ----------
    radius : float
        Turn radius (m). Must be above the car's minimum of ~0.29 m.
        Use a negative radius to turn right instead.
    arc_angle : float
        How much of the circle to draw (rad). pi/2 = quarter circle.
    start : (float, float)
        Where the arc begins, in world x, y.
    spacing : float
        Approximate distance between waypoints (m).

    Returns
    -------
    path : (N, 2) ndarray
        Waypoints [x, y] in world coordinates, in driving order.

    """
    x0, y0 = start
    n = max(int(abs(radius) * arc_angle / spacing), 2)
    phi = np.linspace(0.0, arc_angle, n)
    xs = x0 + abs(radius) * np.sin(phi)
    ys = y0 + radius * (1.0 - np.cos(phi))
    return np.column_stack([xs, ys])


def make_curved_path(length=2.2, amplitude=0.25, wavelength=2.5,
                     lead_in=0.3, start=(REAR_AXLE_X, 0.0), spacing=0.02):
    """
    Return a smooth curved reference path.

    Parameters
    ----------
    length : float
        Length of the curved section along x (m).
    amplitude : float
        Half of the total sideways swing of the curve (m).
    wavelength : float
        Distance along x of one full left-and-back wave (m).
    lead_in : float
        Straight section in front of the car before the curve starts (m).
        Gives the speed controller a moment before steering is needed.
    start : (float, float)
        Where the path begins, in world x, y (default: the rear axle).
    spacing : float
        Approximate distance between waypoints (m).

    Returns
    -------
    path : (N, 2) ndarray
        Waypoints [x, y] in world coordinates, in driving order.

    """
    x0, y0 = start
    n_straight = max(int(lead_in / spacing), 1)
    xs_straight = np.linspace(0.0, lead_in, n_straight, endpoint=False)
    ys_straight = np.zeros_like(xs_straight)

    n_curve = max(int(length / spacing), 2)
    xs_curve = np.linspace(0.0, length, n_curve)
    k = 2.0 * np.pi / wavelength
    ys_curve = amplitude * (1.0 - np.cos(k * xs_curve))

    xs = np.concatenate([xs_straight, xs_curve + lead_in]) + x0
    ys = np.concatenate([ys_straight, ys_curve]) + y0
    return np.column_stack([xs, ys])


# Corner points of a kinked path like the green "path" in the book's pure
# pursuit figure (Fig. 28): it starts just behind the car, slightly to its
# right, and runs mostly straight ahead with a few gentle kinks to the left.
# World coordinates (m).
KINKED_CORNERS = [
    (-0.20, -0.03),   # just behind the rear axle, slightly right
    (0.15, 0.05),     # crosses the car's centreline, drifting left
    (0.55, 0.10),
    (0.95, 0.22),
    (1.35, 0.30),
    (1.75, 0.45),
]


def make_polyline_path(corners=KINKED_CORNERS, spacing=0.02):
    """
    Return a path made of straight segments joining the given corner points.

    Each segment is filled with waypoints about `spacing` apart, so the
    controller sees the same 2 cm spacing as the smooth paths. The corners are
    sharp (infinite curvature exactly at the corner); pure pursuit rounds them
    off because it aims `lookahead` metres ahead.

    Parameters
    ----------
    corners : list of (x, y)
        Corner points in world coordinates, in driving order.
    spacing : float
        Approximate distance between waypoints (m).

    Returns
    -------
    path : (N, 2) ndarray
        Waypoints [x, y] in world coordinates, in driving order.

    """
    corners = np.asarray(corners, dtype=float)
    pieces = []
    for p0, p1 in zip(corners[:-1], corners[1:]):
        n = max(int(np.ceil(np.linalg.norm(p1 - p0) / spacing)), 1)
        t = np.linspace(0.0, 1.0, n, endpoint=False)[:, None]
        pieces.append(p0 + t * (p1 - p0))
    pieces.append(corners[-1:])
    return np.vstack(pieces)


def path_heading_and_curvature(path):
    """
    Return heading (rad) and signed curvature (1/m) at every waypoint.

    Useful later for feed-forward steering (delta = atan(L * kappa)) and for
    checking the path stays within the car's turning limit.
    """
    dx = np.gradient(path[:, 0])
    dy = np.gradient(path[:, 1])
    ddx = np.gradient(dx)
    ddy = np.gradient(dy)
    heading = np.arctan2(dy, dx)
    curvature = (dx * ddy - dy * ddx) / np.power(dx * dx + dy * dy, 1.5)
    return heading, curvature


def _ribbon_mesh(path, width, thickness):
    """Build a closed, flat ribbon (vertices, faces) that follows the path."""
    heading, _ = path_heading_and_curvature(path)
    normal = np.column_stack([-np.sin(heading), np.cos(heading)])  # left of path
    left = path + 0.5 * width * normal
    right = path - 0.5 * width * normal
    n = len(path)

    # Vertex layout per waypoint i: 4i+0 left-bottom, 4i+1 right-bottom,
    #                               4i+2 left-top,    4i+3 right-top
    verts = np.zeros((4 * n, 3))
    verts[0::4, :2], verts[1::4, :2] = left, right
    verts[2::4, :2], verts[3::4, :2] = left, right
    verts[2::4, 2] = verts[3::4, 2] = thickness

    faces = []
    for i in range(n - 1):
        lb, rb, lt, rt = 4 * i, 4 * i + 1, 4 * i + 2, 4 * i + 3
        lb2, rb2, lt2, rt2 = lb + 4, rb + 4, lt + 4, rt + 4
        faces += [[lt, rt, rt2], [lt, rt2, lt2],      # top (faces +z)
                  [lb, lb2, rb2], [lb, rb2, rb],      # bottom (faces -z)
                  [lb, lt, lt2], [lb, lt2, lb2],      # left side
                  [rb, rb2, rt2], [rb, rt2, rt]]      # right side
    e = 4 * (n - 1)
    faces += [[0, 1, 3], [0, 3, 2],                   # start cap
              [e, e + 2, e + 3], [e, e + 3, e + 1]]   # end cap
    return verts, np.array(faces)


def add_path_to_spec(spec, path, width=0.012, thickness=0.001,
                     rgba=(0.9, 0.1, 0.1, 1.0), name='ref_path'):
    """
    Draw the path in the MuJoCo world as ONE thin ribbon mesh.

    A single geom keeps rendering fast (one geom per segment was ~20x slower
    to draw). contype=conaffinity=0, so the car drives over it without
    touching it. Call before spec.compile().
    """
    verts, faces = _ribbon_mesh(path, width, thickness)
    spec.add_mesh(name=name, uservert=verts.flatten().tolist(),
                  userface=faces.flatten().tolist())
    spec.worldbody.add_geom(
        name=name,
        type=mujoco.mjtGeom.mjGEOM_MESH,
        meshname=name,
        rgba=list(rgba),
        contype=0,
        conaffinity=0,
        group=1,
    )
    return spec


def load_model_with_path(path=None, model_path=MODEL_PATH):
    """Load the car model with the reference path drawn in. Returns (model, data, path)."""
    if path is None:
        path = make_arc_path()
    spec = mujoco.MjSpec.from_file(model_path)
    add_path_to_spec(spec, path)
    model = spec.compile()
    data = mujoco.MjData(model)
    return model, data, path


def main():
    import sys

    import mujoco.viewer

    # python3 -m fab_sim.reference_path          -> quarter-circle arc
    # python3 -m fab_sim.reference_path kinked   -> green-style kinked path
    kinked = len(sys.argv) > 1 and sys.argv[1] == 'kinked'
    path = make_polyline_path() if kinked else make_arc_path()

    model, data, path = load_model_with_path(path)
    print(f'Path: {len(path)} points, from {path[0]} to {path[-1]}')
    if not kinked:
        _, curvature = path_heading_and_curvature(path)
        print(f'Tightest radius: {1.0 / np.max(np.abs(curvature)):.2f} m '
              f'(car minimum ~{0.16 / np.tan(0.5):.2f} m)')
    mujoco.viewer.launch(model, data)


if __name__ == '__main__':
    main()
