"""
Cost function shared by the fab_brush drive scripts.

Same definition and weights as fab_sim/bicycle_model.py:

    cost = 100 * tracking + 1 * speed + 10 * smoothness

    tracking   = RMS cross-track error (m)
    speed      = RMS speed error against the target speed (m/s)
    smoothness = RMS change in steering angle per physics step (rad/step)

The running RMS of each term over time is plotted, so each curve ends at the
value that goes into the cost.
"""

import numpy as np

W_TRACK, W_SPEED, W_SMOOTH = 100.0, 1.0, 10.0

C_TRACK, C_STEER, C_SPEED = '#257de0', '#f47230', '#00a888'


def compute_cost(err, vel, delta, vel_ref):
    """Return a dict with the three terms, the total cost and the running RMS curves."""
    err, vel, delta = (np.asarray(a, dtype=float) for a in (err, vel, delta))
    d_delta = np.r_[0.0, np.diff(delta)]
    n = np.arange(1, len(err) + 1)
    c = {
        'tracking': float(np.sqrt(np.mean(err ** 2))),
        'speed': float(np.sqrt(np.mean((vel - vel_ref) ** 2))),
        'smoothness': float(np.sqrt(np.mean(np.diff(delta) ** 2))) if len(delta) > 1 else 0.0,
        'run_track': np.sqrt(np.cumsum(err ** 2) / n),
        'run_speed': np.sqrt(np.cumsum((vel - vel_ref) ** 2) / n),
        'run_smooth': np.sqrt(np.cumsum(d_delta ** 2) / n),
    }
    c['cost'] = W_TRACK * c['tracking'] + W_SPEED * c['speed'] + W_SMOOTH * c['smoothness']
    return c


def cost_title(c):
    return (f"cost {c['cost']:.3f} = track {W_TRACK * c['tracking']:.3f} + "
            f"speed {W_SPEED * c['speed']:.3f} + smooth {W_SMOOTH * c['smoothness']:.3f}")


def plot_cost_column(axes, t, c):
    """Draw the three running-RMS cost terms on three axes (top to bottom)."""
    ax_track, ax_speed, ax_smooth = axes
    for ax, y, colour, title, unit, scale in [
            (ax_track, c['run_track'], C_TRACK, 'Tracking term', 'mm', 1000),
            (ax_speed, c['run_speed'], C_SPEED, 'Speed term', 'm/s', 1),
            (ax_smooth, c['run_smooth'], C_STEER, 'Steering smoothness term', 'rad/step', 1)]:
        ax.plot(t, scale * y, color=colour)
        ax.plot(t[-1], scale * y[-1], 'o', ms=6, color=colour, mec='white', mew=1.5)
        ax.annotate(f'{scale * y[-1]:.3g}', (t[-1], scale * y[-1]), xytext=(-6, 8),
                    textcoords='offset points', ha='right', color='#666666', fontsize=9)
        ax.set_title(title)
        ax.set_ylabel(f'running RMS ({unit})')
        ax.set_ylim(bottom=0)
    ax_smooth.set_xlabel('time (s)')
    for ax in (ax_track, ax_speed):
        ax.tick_params(labelbottom=False)


def run_summary(t, err, vel, delta, vel_ref, **extra):
    """Plain-number summary of a run (for the MATLAB bridge): cost terms + error stats."""
    if len(err) == 0:
        return {'steps': 0, **extra}
    c = compute_cost(err, vel, delta, vel_ref)
    e = 1000 * np.asarray(err, dtype=float)
    return {
        'steps': int(len(err)), 'duration': float(t[-1]),
        'cost': c['cost'], 'tracking': c['tracking'], 'speed': c['speed'],
        'smoothness': c['smoothness'],
        'w_track': W_TRACK, 'w_speed': W_SPEED, 'w_smooth': W_SMOOTH,
        'err_mean_mm': float(e.mean()), 'err_rms_mm': float(np.sqrt(np.mean(e ** 2))),
        'err_max_mm': float(e.max()),
        **extra,
    }
