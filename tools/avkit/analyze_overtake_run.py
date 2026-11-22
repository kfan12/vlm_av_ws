#!/usr/bin/env python3
"""analyze_overtake_run.py - overtake metrics for one recorded session.

  python3 tools/avkit/analyze_overtake_run.py latest [--plots]
  python3 tools/avkit/analyze_overtake_run.py <session dir or name> [--plots]

Reads the record_aeb_scenario.py streams odom_truth, lead_truth, overtake,
aeb_status, binding and meta.json, and the course centerline of
maps/<world>.json. The ego and the truck are projected onto the centerline:
s along the road, lateral + left of it (right-lane centre -lane_width/2, left
-lane centre +lane_width/2), so lanes and gaps mean the same in the bends.
Footprints are rectangles in (s, lateral): ego +-EGO_FRONT x +-EGO_HALF_W,
truck +-LEAD_LENGTH/2 x +-LEAD_WIDTH/2.

Writes overtake_metrics.json (+ overtake.png with --plots) into the session.
"""
import argparse
import json
import os
import sys

import numpy as np

EGO_FRONT = 2.25      # sedan.urdf.xacro ch_l / 2
EGO_HALF_W = 0.9      # sedan.urdf.xacro ch_w / 2
LEAD_LENGTH = 6.0     # lead_vehicle.py LENGTH
LEAD_WIDTH = 2.1      # lead_vehicle.py WIDTH
LEAD_V_MAX = 20.0     # m/s; the spawn teleport shows up as faster rows
MANOEUVRE = ('PULL_OUT', 'PASS', 'PULL_IN', 'ABORT')
WS = os.path.expanduser('~/vlm_av_ws')


def load(sess, name):
    p = os.path.join(sess, name + '.jsonl')
    if not os.path.exists(p):
        return []
    with open(p) as f:
        return [r for r in (json.loads(line) for line in f if line.strip()) if r.get('t', 1.0) > 0]


def r3(x):
    return None if x is None else round(float(x), 3)


def resolve_session(arg, root):
    if arg == 'latest':
        names = sorted(d for d in os.listdir(root) if os.path.isdir(os.path.join(root, d)))
        if not names:
            sys.exit(f'no sessions in {root}')
        return os.path.join(root, names[-1])
    return arg if os.path.isdir(arg) else os.path.join(root, arg)


def project(cl, x, y):
    """(s, lateral-left) of points (x, y) on the polyline cl (N x 2)."""
    a, b = cl[:-1], cl[1:]
    d = b - a
    seg_len = np.hypot(d[:, 0], d[:, 1])
    s0 = np.concatenate([[0.0], np.cumsum(seg_len)])[:-1]
    p = np.stack([x, y], axis=1)[:, None, :]                       # M x 1 x 2
    t = np.clip(((p - a) * d).sum(-1) / np.maximum(seg_len ** 2, 1e-12), 0.0, 1.0)
    foot = a + t[..., None] * d                                    # M x N-1 x 2
    dist2 = ((p - foot) ** 2).sum(-1)
    k = dist2.argmin(axis=1)
    i = np.arange(len(x))
    rel = p[:, 0, :] - foot[i, k]
    cross = d[k, 0] * rel[:, 1] - d[k, 1] * rel[:, 0]
    lat = np.sign(cross) * np.sqrt(dist2[i, k])
    return s0[k] + t[i, k] * seg_len[k], lat


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument('session')
    ap.add_argument('--sessions-root', default=os.path.join(WS, 'data', 'aeb_scenarios'))
    ap.add_argument('--plots', action='store_true')
    a = ap.parse_args()
    sess = os.path.normpath(resolve_session(a.session, a.sessions_root))

    meta = {}
    if os.path.exists(os.path.join(sess, 'meta.json')):
        with open(os.path.join(sess, 'meta.json')) as f:
            meta = json.load(f)
    world = meta.get('world', 'urban_course')
    with open(os.path.join(WS, 'maps', world + '.json')) as f:
        mapj = json.load(f)
    cl = np.array(mapj['course']['centerline'], dtype=float)
    half_lane = mapj.get('lane_width', 3.5) / 2.0

    ego = load(sess, 'odom_truth')
    lead = [r for r in load(sess, 'lead_truth') if r['v'] < LEAD_V_MAX]
    ot, status, binding = load(sess, 'overtake'), load(sess, 'aeb_status'), load(sess, 'binding')
    if not ego:
        sys.exit(f'{sess}: no odom_truth rows')

    t = np.array([r['t'] for r in ego])
    ex, ey = np.array([r['x'] for r in ego]), np.array([r['y'] for r in ego])
    v = np.array([r['v'] for r in ego])
    s_e, lat_e = project(cl, ex, ey)
    in_left = lat_e > 0.0

    m = {'session': os.path.basename(sess), 'world': world, 'set_speed_mps': meta.get('target_speed_mps')}
    dt = np.diff(t, prepend=t[0])
    m['left_lane_sec'] = r3(dt[in_left].sum())
    m['left_lane_m'] = r3((v * dt)[in_left].sum())
    m['max_left_offset_m'] = r3(lat_e.max() + half_lane)   # relative to the right-lane centre

    # overtake states over time
    states = []
    if ot:
        to = np.array([r['t'] for r in ot])
        names = [r['state'] for r in ot]
        for i, n in enumerate(names):
            if i == 0 or n != names[i - 1]:
                states.append((round(float(to[i]), 2), n, ot[i]['reason']))
        m['states'] = states
        m['started'] = any(n == 'PULL_OUT' for _, n, _ in states)
        m['aborted'] = any(n == 'ABORT' for _, n, _ in states)
        # left-lane time outside a manoeuvre = an invasion nobody asked for
        st_at = np.array(names)[np.clip(np.searchsorted(to, t) - 1, 0, len(to) - 1)]
        unasked = in_left & ~np.isin(st_at, MANOEUVRE)
        m['left_lane_outside_manoeuvre_sec'] = r3(dt[unasked].sum())

    if lead:
        tl = np.array([r['t'] for r in lead])
        w = (t >= tl[0]) & (t <= tl[-1])
        lx = np.interp(t, tl, [r['x'] for r in lead])
        ly = np.interp(t, tl, [r['y'] for r in lead])
        s_t, lat_t = project(cl, lx, ly)
        ego_f, ego_r = s_e + EGO_FRONT, s_e - EGO_FRONT
        tr_f, tr_r = s_t + LEAD_LENGTH / 2.0, s_t - LEAD_LENGTH / 2.0
        overlap_long = w & (ego_f > tr_r) & (ego_r < tr_f)
        lat_gap = np.abs(lat_e - lat_t) - EGO_HALF_W - LEAD_WIDTH / 2.0
        m['contact'] = bool((overlap_long & (lat_gap <= 0.0)).any())
        if overlap_long.any():
            m['min_lateral_clearance_m'] = r3(lat_gap[overlap_long].min())
        behind = w & (ego_f <= tr_r) & (lat_gap <= 0.0)
        if behind.any():
            m['min_gap_behind_m'] = r3((tr_r - ego_f)[behind].min())
        # completed: back in the right lane with the ego's rear ahead of the truck's front
        done = w & ~in_left & (ego_r > tr_f)
        m['completed'] = bool(done.any())
        if m['completed']:
            # merge gap: when the ego's centre crosses back over the centerline
            back = np.nonzero(w[1:] & in_left[:-1] & ~in_left[1:])[0]
            if back.size:
                i = back[0] + 1
                m['merge_gap_m'] = r3(ego_r[i] - tr_f[i])
            first_left = np.nonzero(in_left & w)[0]
            if first_left.size:
                m['manoeuvre_m'] = r3(s_e[np.nonzero(done)[0][0]] - s_e[first_left[0]])
        # dead reckoning: the node's truck rear vs the truth, seen and unseen
        if ot:
            rel_true = np.interp(to, t, tr_r - s_e)
            rel_est = np.array([r['truck_rear_rel_m'] for r in ot])
            tracked = np.array([r['truck_tracked'] for r in ot])
            seen = np.array([r['truck_visible'] for r in ot])
            inside = (to >= tl[0]) & (to <= tl[-1])
            for key, sel in (('seen', tracked & seen & inside), ('blind', tracked & ~seen & inside)):
                if sel.any():
                    m[f'truck_rear_error_{key}_m'] = {
                        'mean': r3((rel_est - rel_true)[sel].mean()),
                        'max_abs': r3(np.abs(rel_est - rel_true)[sel].max())}
            blind = np.array([r['truck_blind_sec'] for r in ot])
            m['max_blind_sec'] = r3(blind[tracked].max()) if tracked.any() else None

    # extra lateral acceleration: ego yaw rate x speed minus what the road's own curvature needs
    yaw = np.unwrap([r['yaw'] for r in ego])
    k = max(1, int(round(0.5 / max(np.median(np.diff(t)), 1e-3))))   # 0.5 s window
    if len(t) > 2 * k:
        yr = (yaw[2 * k:] - yaw[:-2 * k]) / np.maximum(t[2 * k:] - t[:-2 * k], 1e-3)
        a_lat = yr * v[k:-k]
        h = np.unwrap(np.arctan2(np.diff(cl[:, 1]), np.diff(cl[:, 0])))
        s_cl = np.concatenate([[0.0], np.cumsum(np.hypot(np.diff(cl[:, 0]), np.diff(cl[:, 1])))])
        kappa = np.gradient(h, s_cl[:-1])
        a_road = np.interp(s_e[k:-k], s_cl[:-1], kappa) * v[k:-k] ** 2
        m['peak_extra_lateral_accel_mps2'] = r3(np.abs(a_lat - a_road).max())

    # a static box in the left lane (left_blocked): closest approach of the two footprints
    for o in meta.get('obstacles', []):
        if 'x' in o and 'y' in o:
            so, lo = project(cl, np.array([o['x']]), np.array([o['y']]))
            d_long = np.maximum(0.0, np.abs(s_e - so[0]) - EGO_FRONT - 0.3)
            d_lat = np.maximum(0.0, np.abs(lat_e - lo[0]) - EGO_HALF_W - 0.3)
            m.setdefault('obstacle_min_distance_m', {})[o.get('name', 'box')] = r3(np.hypot(d_long, d_lat).min())

    states_aeb = [r['state'] for r in status]
    m['aeb_braking_ticks'] = states_aeb.count('BRAKING')
    if binding:
        first_ok = next((r['t'] for r in binding if not r['binding'].startswith('hold')), None)
        m['hold_after_start_ticks'] = 0 if first_ok is None else sum(
            1 for r in binding if r['t'] > first_ok and r['binding'].startswith('hold'))
        m['overtake_binding_ticks'] = sum(1 for r in binding if r['binding'].startswith('overtake'))

    with open(os.path.join(sess, 'overtake_metrics.json'), 'w') as f:
        json.dump(m, f, indent=1)
    print(json.dumps(m, indent=1))

    if a.plots:
        import matplotlib
        matplotlib.use('Agg')
        import matplotlib.pyplot as plt
        t0 = t[0]
        fig, ax = plt.subplots(3, 1, figsize=(10, 9), sharex=True)
        ax[0].plot(t - t0, lat_e, 'k', label='ego lateral (left +)')
        if lead:
            ax[0].plot(t[w] - t0, lat_t[w], 'b', label='truck lateral')
        ax[0].axhline(0.0, color='y', lw=1.0, label='lane divider')
        ax[0].set_ylabel('lateral [m]')
        ax[0].legend(fontsize=8)
        if lead:
            ax[1].plot(t[w] - t0, (s_t - s_e)[w], 'b', label='truck centre - ego centre (truth)')
        if ot:
            ax[1].plot(to - t0, np.array([r['truck_rear_rel_m'] for r in ot]) + LEAD_LENGTH / 2.0, 'g.', ms=2,
                       label='node estimate (rear + L/2)')
        ax[1].set_ylabel('along road [m]')
        ax[1].legend(fontsize=8)
        ax[2].plot(t - t0, v, 'k', label='ego speed')
        if ot:
            ax[2].plot(to - t0, np.minimum([r['cap_mps'] for r in ot], 5.0), 'r--', label='overtake cap (clipped 5)')
            for ts, n, _ in states:
                ax[2].axvline(ts - t0, color='0.7', lw=0.6)
                ax[2].text(ts - t0, 4.6, n, rotation=90, fontsize=6, va='top')
        ax[2].set_ylabel('speed [m/s]')
        ax[2].set_xlabel('sim time since recording start [s]')
        ax[2].legend(fontsize=8)
        fig.suptitle(m['session'])
        fig.tight_layout()
        fig.savefig(os.path.join(sess, 'overtake.png'), dpi=110)


if __name__ == '__main__':
    main()
