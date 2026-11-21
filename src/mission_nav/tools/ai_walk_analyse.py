#!/usr/bin/env python3
"""
Fit the AI gait's response to the remote sticks from a part W recording.

Usage:
    python3 ai_walk_analyse.py <signals.npz> <events.csv> <out_dir>
        [--lidar lidar_traj.npz]

<signals.npz> comes from bag_extract.py. Body velocity comes from the lidar
trajectory (lidar_odom.py) when --lidar is given; otherwise from leg
odometry pose differences (the reported twist holds its last value when the
robot stops). Use --lidar for the AI gait: its leg odometry is wrong.

The model per axis (forward from stick lx, lateral from ly, yaw rate from
az) is a dead time d followed by a first-order lag tau with
gain K:

    v'(t) = (K * stick(t - d) - v(t)) / tau

fitted by simulation over the AI-mode period, leaving out a margin around
the odometry jumps at AI enter/exit and the stairs period from the event
log. Without --lidar, forward and lateral are fitted only away from turns (yaw stick
pushed, plus TURN_MARGIN_S after): in the AI gait, leg odometry reports
metres of false translation during turns on the spot (checked against the
lidar, 2026-11-22). Writes fit.json and response.png to <out_dir>.
"""

import argparse
import csv
import json
import os
import sys

import numpy as np

RATE_HZ = 50.0                 # resampling rate for the fit
VEL_WINDOW_S = 0.2             # central difference window for velocity
JUMP_MARGIN_S = 2.0            # excluded around the AI enter/exit jumps
TURN_STICK = 0.05              # |yaw stick| above this counts as turning
TURN_MARGIN_S = 1.5            # excluded after a turn for forward/lateral
AXES = [('forward', 1, 'vx'), ('lateral', 2, 'vy'), ('yaw', 3, 'wz')]
DEADTIMES = np.arange(0.0, 0.62, 0.02)
TAUS = np.arange(0.04, 1.51, 0.02)


def _events(path):
    with open(path) as f:
        return [(float(r['wall_time']), r['step'], r['kind'], r['detail'])
                for r in csv.DictReader(f)]


def body_velocity(leg: np.ndarray, t: np.ndarray) -> np.ndarray:
    """Return (vx, vy, wz) in the body frame at times t from leg poses."""
    tl, x, y = leg[:, 0], leg[:, 1], leg[:, 2]
    yaw = np.unwrap(leg[:, 4])
    h = VEL_WINDOW_S / 2

    def at(tt, v):
        return np.interp(tt, tl, v)
    dx = at(t + h, x) - at(t - h, x)
    dy = at(t + h, y) - at(t - h, y)
    yw = at(t, yaw)
    vx = (np.cos(yw) * dx + np.sin(yw) * dy) / VEL_WINDOW_S
    vy = (-np.sin(yw) * dx + np.cos(yw) * dy) / VEL_WINDOW_S
    wz = (at(t + h, yaw) - at(t - h, yaw)) / VEL_WINDOW_S
    return np.stack([vx, vy, wz], axis=1)


def lidar_velocity(lt: dict, t: np.ndarray) -> np.ndarray:
    """Return (vx, vy, wz) in the body frame from a lidar trajectory."""
    yaw = np.unwrap(lt['yaw'])
    pose = np.stack([lt['t'], lt['x'], lt['y'], np.zeros_like(yaw), yaw],
                    axis=1)
    return body_velocity(pose, t)


def simulate(u: np.ndarray, d: float, tau: float, dt: float) -> np.ndarray:
    """First-order lag with dead time, unit gain, input u sampled at dt."""
    n = int(round(d / dt))
    ud = np.concatenate([np.zeros(n), u[:len(u) - n]]) if n else u
    a = dt / (tau + dt)
    out = np.empty_like(u)
    v = 0.0
    for i, ui in enumerate(ud):
        v += a * (ui - v)
        out[i] = v
    return out


def fit_axis(u, v, mask, dt):
    """Grid-search d and tau; K by least squares. Return the best fit."""
    best = None
    for d in DEADTIMES:
        for tau in TAUS:
            s = simulate(u, d, tau, dt)
            den = np.dot(s[mask], s[mask])
            if den < 1e-9:
                continue
            k = np.dot(s[mask], v[mask]) / den
            err = np.mean((k * s[mask] - v[mask]) ** 2)
            if best is None or err < best[0]:
                best = (err, d, tau, k)
    err, d, tau, k = best
    pred = k * simulate(u, d, tau, dt)
    var = np.var(v[mask])
    return {'dead_time_s': round(float(d), 3), 'tau_s': round(float(tau), 3),
            'gain': round(float(k), 4),
            'rmse': round(float(np.sqrt(err)), 4),
            'r2': round(float(1 - err / var), 3) if var > 0 else None,
            'max_abs_observed': round(float(np.max(np.abs(v[mask]))), 3)}, \
        pred


def main() -> int:
    """Fit, write fit.json and response.png."""
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[1])
    ap.add_argument('signals')
    ap.add_argument('events')
    ap.add_argument('out')
    ap.add_argument('--lidar', default=None)
    a = ap.parse_args()
    sig = np.load(a.signals)
    events = _events(a.events)
    out = a.out
    os.makedirs(out, exist_ok=True)

    code = sig['code']
    ai_on = code[code[:, 1] == 0x21010528, 0]
    ai_off = code[code[:, 1] == 0x2101052B, 0]
    if not len(ai_on) or not len(ai_off):
        print('no AI enter/exit codes in the recording')
        return 1
    t0, t1 = ai_on[0] + JUMP_MARGIN_S, ai_off[-1] - JUMP_MARGIN_S
    stairs = [e[0] for e in events if e[2] in ('note', 'cell')
              and ('0,2' in e[3] or 'stairs' in e[3])]
    after = [e[0] for e in events if e[2] == 'cell' and e[3] == '1,2'
             and stairs and e[0] > stairs[0]]
    stair_win = (stairs[0], after[0]) if stairs and after else None

    dt = 1.0 / RATE_HZ
    t = np.arange(t0, t1, dt)
    stick = sig['stick']
    u = np.stack([np.interp(t, stick[:, 0], stick[:, i])
                  for _, i, _ in AXES], axis=1)
    source = 'lidar' if a.lidar else 'leg_odometry'
    v = lidar_velocity(np.load(a.lidar), t) if a.lidar \
        else body_velocity(sig['leg'], t)
    mask = np.ones(len(t), bool)
    if stair_win:
        mask &= ~((t > stair_win[0] - 1.0) & (t < stair_win[1] + 1.0))

    result = {'recording_s': [float(t0), float(t1)],
              'stairs_excluded_s': list(stair_win) if stair_win else None,
              'model': "v' = (gain * stick(t - dead_time) - v) / tau",
              'velocity_source': source,
              'axes': {}}
    turning = np.abs(u[:, 2]) > TURN_STICK
    n = int(round(TURN_MARGIN_S / dt))
    near_turn = np.convolve(turning.astype(float), np.ones(n + 1),
                            'full')[:len(t)] > 0
    result['turn_excluded_fraction'] = round(float(near_turn.mean()), 3)
    preds = []
    for k, (name, _, unit) in enumerate(AXES):
        m = mask if name == 'yaw' or a.lidar else mask & ~near_turn
        fit, pred = fit_axis(u[:, k], v[:, k], m, dt)
        fit['unit'] = 'rad/s' if unit == 'wz' else 'm/s'
        result['axes'][name] = fit
        preds.append(pred)
        print(f'{name:8s} dead {fit["dead_time_s"]:.2f} s  tau '
              f'{fit["tau_s"]:.2f} s  gain {fit["gain"]:+.3f} '
              f'{fit["unit"]} per full stick  r2 {fit["r2"]}  rmse '
              f'{fit["rmse"]:.3f}')
    suffix = '' if a.lidar else '_legodom'
    with open(os.path.join(out, f'fit{suffix}.json'), 'w') as f:
        json.dump(result, f, indent=2)

    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    fig, axs = plt.subplots(3, 1, figsize=(14, 9), sharex=True)
    for k, (name, _, unit) in enumerate(AXES):
        ax = axs[k]
        ax.plot(t - t0, v[:, k], lw=0.8, label=f'measured {unit}')
        ax.plot(t - t0, preds[k], lw=0.8, label='model')
        ax.plot(t - t0, u[:, k] * result['axes'][name]['gain'], lw=0.6,
                alpha=0.5, label='stick x gain')
        if stair_win:
            ax.axvspan(stair_win[0] - t0, stair_win[1] - t0, color='grey',
                       alpha=0.2, label='stairs (excluded)')
        ax.set_ylabel(f'{name} ({result["axes"][name]["unit"]})')
        ax.legend(loc='upper right', fontsize=7)
    axs[-1].set_xlabel('time since AI entered + margin (s)')
    fig.tight_layout()
    fig.savefig(os.path.join(out, f'response{suffix}.png'), dpi=110)
    print(f'wrote {out}/fit{suffix}.json and response{suffix}.png')
    return 0


if __name__ == '__main__':
    sys.exit(main())
