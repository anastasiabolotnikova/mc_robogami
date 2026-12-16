#!/usr/bin/env python3
"""Robogami arm workspaces: generate, query and plot (configuration: workspace/workspaces.yaml).

A configuration of an arm (a chain of modules, base to tip) is feasible when it is
  - kinematically feasible: every module's leg chains close and its joints are within their limits (URDF; the three
    top hinges within l1topBase's range, as mc_robogami sets them), at least joint_security_fraction of each range
    away from them (the controllers' kinematics damper security distance),
  - geometrically feasible: the leg corner distances and the top plate height respect mc_robogami's distance limits
    (sDistMin, maxDistTipFraction, sDistTopMotor, read from src/robogami.h),
  - mechanically feasible: every motor's static torque (own weight, modules above, payload) is within
    stall_fraction of its stall torque, for the case's gravity direction in the arm base frame.
The workspace of a case is the set of end-effector (last module's topCenter) positions of its feasible
configurations, as a voxel grid in the first module's base frame. Case "geometric" has no torque limit.

    robogami_workspace.py build [--arms B B-M ...]
    robogami_workspace.py query --arm B-M-S --case x_up --position 0.05 0.0 0.30 [--axis 0 0 1]
    robogami_workspace.py plot  [--arms ...]
    robogami_workspace.py check                     # data still made with the current limits and URDFs?

Files per arm in data/: <arm>.ws (read by include/mc_robogami/workspace.h), <arm>.npz (this script: also the
end-effector directions per cell and sampled configurations), <arm>.json (summary), <arm>.png.

Python:  from robogami_workspace import Workspace;  ws = Workspace.load('data/B-M-S.npz')
         ws.contains([x, y, z], case='x_up');  ws.case_for_gravity([-9.81, 0, 0])
"""
import argparse
import hashlib
import json
import os
import re
import sys
import time

import numpy as np
import yaml

HERE = os.path.dirname(os.path.abspath(__file__))
WS_DIR = os.path.dirname(HERE)                       # mc_robogami/workspace
REPO = os.path.dirname(WS_DIR)                       # mc_robogami
sys.path.insert(0, HERE)
from robogami_kinematics import G, Module, urdf_dir  # noqa: E402

FORMAT = 1
MAGIC = b'RBGMWS\0\0'
SIZE_LETTER = {'big': 'B', 'medium': 'M', 'small': 'S'}


def arm_name(modules):
    """[big, medium, small] -> 'B-M-S'"""
    return '-'.join(SIZE_LETTER[m] for m in modules)


# ------------------------------------------------------------------------------------------------ configuration
def robogami_constants(header=os.path.join(REPO, 'src', 'robogami.h')):
    """The `static constexpr double` constants of RobogamiRobotModule"""
    txt = open(header).read()
    return {m.group(1): float(m.group(2))
            for m in re.finditer(r'static constexpr double (\w+)\s*=\s*([-+0-9.eE]+)\s*;', txt)}


def load_config(path):
    with open(path) as f:
        cfg = yaml.safe_load(f)
    for k in ('cache_dir', 'data_dir'):
        if not os.path.isabs(cfg[k]):
            cfg[k] = os.path.join(WS_DIR, cfg[k])
    cfg['urdf_dir'] = urdf_dir(cfg.get('urdf_dir') or None)
    c = robogami_constants()
    cfg['limits'] = dict(sDistMin=c['sDistMin'], maxDistTipFraction=c['maxDistTipFraction'],
                         sDistTopMotor=c['sDistTopMotor'])
    cfg['joint_security_fraction'] = float(cfg.get('joint_security_fraction', 0.0))
    cfg['cases'] = {n: [float(x) for x in np.asarray(g, float) / np.linalg.norm(g)] for n, g in cfg['cases'].items()}
    return cfg


def urdf_sha1(cfg, variant):
    with open(os.path.join(cfg['urdf_dir'], f'robogami_{variant}.urdf'), 'rb') as f:
        return hashlib.sha1(f.read()).hexdigest()


def direction_bins(n):
    """n roughly uniform unit vectors (Fibonacci sphere)"""
    i = np.arange(n) + 0.5
    phi = np.arccos(1 - 2 * i / n)
    theta = np.pi * (1 + 5 ** 0.5) * i
    return np.stack([np.cos(theta) * np.sin(phi), np.sin(theta) * np.sin(phi), np.cos(phi)], 1)


# ------------------------------------------------------------------------------------------------ module sizes
def module_set(cfg, variant):
    """Feasible configurations of one module size and their statics, cached"""
    os.makedirs(cfg['cache_dir'], exist_ok=True)
    lim = cfg['limits']
    key = f"{variant}_G{cfg['module_grid']}_min{lim['sDistMin']}_f{lim['maxDistTipFraction']}" \
          f"_tb{lim['sDistTopMotor']}_js{cfg['joint_security_fraction']}_v4"
    path = os.path.join(cfg['cache_dir'], f'module_{key}.npz')
    sha = urdf_sha1(cfg, variant)
    if os.path.exists(path):
        d = dict(np.load(path))
        if str(d.get('urdf_sha1', sha)) == sha:
            return d
    t0 = time.time()
    m = Module(os.path.join(cfg['urdf_dir'], f'robogami_{variant}.urdf'))
    js = cfg['joint_security_fraction']
    lo, hi = m.lim['l1']
    g = np.linspace(lo + js * (hi - lo), hi - js * (hi - lo), cfg['module_grid'])    # the motors' usable range
    mot = np.stack(np.meshgrid(g, g, g, indexing='ij'), -1).reshape(-1, 3)
    s = m.solve(mot, margin=js)
    kin = s['ok']
    mot, p = mot[kin], s['p'][kin]
    X = m.fk(m._q(mot, p), all_links=True)
    dist = m.leg_corner_distances(X)
    dmax = 2.0 * m.leg_tip_length() * lim['maxDistTipFraction']
    leg_ok = (dist.min(1) >= lim['sDistMin']) & (dist.max(1) <= dmax)
    hbox = m.motor_box_height()
    top_ok = m.top_height_above_base(X) >= hbox + lim['sDistTopMotor'] if hbox > 0 else np.ones(len(mot), bool)
    geo = leg_ok & top_ok
    st = m.statics(mot[geo], p[geo])
    d = dict(motors=mot[geo], T_top=st['T_top'], mc=st['mc'], dmc=st['dmc'], J_top=st['J_top'],
             mass=np.float64(m.mass), stall=m.stall, n_grid=np.int64(len(g) ** 3), n_kin=np.int64(kin.sum()),
             n_leg=np.int64(leg_ok.sum()), n_geo=np.int64(geo.sum()), max_corner_distance=np.float64(dmax),
             motor_box_height=np.float64(hbox), urdf_sha1=np.array(sha))
    np.savez(path, **d)
    print(f'  {variant}: {d["n_grid"]} grid configurations, {d["n_kin"]} closed within joint limits, '
          f'{d["n_geo"]} also within the distance limits ({time.time() - t0:.0f} s, cached)')
    return d


# ------------------------------------------------------------------------------------------------ arms
def arm_samples(cfg, arm, sets, rng):
    """Index arrays into each module's feasible set: random combinations (all combinations for one module) plus
    every 'all modules bent alike' combination, which reaches the outer boundary"""
    n = len(arm['modules'])
    sizes = [len(sets[v]['motors']) for v in arm['modules']]
    if n == 1:
        return [np.arange(sizes[0])]
    N = int(arm.get('samples', 400000))
    idx = [rng.integers(0, s, N) for s in sizes]
    keys = [{tuple(np.round(m, 6)): i for i, m in enumerate(sets[v]['motors'])} for v in arm['modules']]
    alike = [tuple(k[t] for k in keys) for t in keys[0] if all(t in k for k in keys[1:])]
    if alike:
        a = np.array(alike).T
        idx = [np.concatenate([i, a[k]]) for k, i in enumerate(idx)]
    return idx


def connection_yaws(arm):
    """Per connection (module k's topCenter to module k+1's base), the rotation about the connection axis (z) of the
    arm's 'yaw' list (deg, default 0: the bases aligned with the tops)"""
    yaw = list(arm.get('yaw', [0.0] * (len(arm['modules']) - 1)))
    if len(yaw) != len(arm['modules']) - 1:
        raise ValueError(f"yaw: one angle per connection ({len(arm['modules']) - 1})")
    out = []
    for y in yaw:
        a = np.radians(float(y))
        T = np.eye(4)
        T[:2, :2] = [[np.cos(a), -np.sin(a)], [np.sin(a), np.cos(a)]]
        out.append(T)
    return out


def arm_poses_and_torques(cfg, arm, sets, idx, gravities, chunk=200000):
    """End-effector (last topCenter) poses and, per gravity (m/s^2, base frame), the largest |torque| / stall ratio
    over all motors"""
    mods = [sets[v] for v in arm['modules']]
    tq = cfg['torque']
    N = len(idx[0])
    pos = np.empty((N, 3))
    axis = np.empty((N, 3))
    ratio = np.empty((len(gravities), N))
    for s0 in range(0, N, chunk):
        sl = slice(s0, min(N, s0 + chunk))
        B = sl.stop - sl.start
        X = [np.broadcast_to(np.eye(4), (B, 4, 4))]
        yaw = connection_yaws(arm)
        for k, m in enumerate(mods):
            X.append(X[-1] @ m['T_top'][idx[k][sl]])
            if k < len(yaw):
                X[-1] = X[-1] @ yaw[k]
        pos[sl], axis[sl] = X[-1][:, :3, 3], X[-1][:, :3, 2]
        for gi, g0 in enumerate(gravities):
            M_up = float(tq['payload_mass'])
            mc_up = M_up * (X[-1][:, :3, :3] @ np.asarray(tq['payload_offset'], float) + X[-1][:, :3, 3])
            worst = np.zeros(B)
            for k in reversed(range(len(mods))):
                m, i = mods[k], idx[k][sl]
                R, o = X[k][:, :3, :3], X[k][:, :3, 3]
                g = np.einsum('bji,j->bi', R, g0)                                   # gravity, module frame
                tau = -np.einsum('bi,bik->bk', g, m['dmc'][i])                       # own weight
                if M_up > 0:
                    c_up = np.einsum('bji,bj->bi', R, mc_up / M_up - o)              # COM above, module frame
                    f = M_up * g
                    n = np.cross(c_up - m['T_top'][i][:, :3, 3], f)
                    tau -= np.einsum('bi,bik->bk', np.concatenate([n, f], 1), m['J_top'][i])
                worst = np.maximum(worst, (np.abs(tau) / m['stall']).max(1))
                mc_up = mc_up + np.einsum('bij,bj->bi', R, m['mc'][i]) + float(m['mass']) * o
                M_up += float(m['mass'])
            ratio[gi, sl] = worst
    return pos, axis, ratio


def grid_neighbours(motors):
    """Per configuration, the feasible configurations one grid step away in motor space (26-neighbourhood),
    padded with -1"""
    from scipy.spatial import cKDTree
    step = np.min(np.diff(np.unique(motors[:, 0])))
    nb = cKDTree(motors / step).query_ball_point(motors / step, r=np.sqrt(3) * 1.01)
    out = -np.ones((len(motors), 27), np.int64)
    for i, n in enumerate(nb):
        n = [j for j in n if j != i]
        out[i, :len(n)] = n
    return out


def refine_boundary(cfg, arm, sets, idx, pos, axis, ratio, gravities, rng):
    """Random sampling leaves the boundary under-sampled (it is reached by rare, aligned combinations): grow it by
    perturbing configurations in boundary cells by one grid step (one module or all of them), for each case, until a
    round adds fewer than refine_tolerance new cells (fraction)"""
    from scipy import ndimage
    rounds = int(arm.get('refine_rounds', cfg.get('refine_rounds', 0)))
    tol = float(cfg.get('refine_tolerance', 0.002))
    n_new = int(arm.get('refine_samples', arm.get('samples', 0) // 2))
    if rounds <= 0 or len(arm['modules']) == 1 or n_new <= 0:
        return idx, pos, axis, ratio
    nbs = [grid_neighbours(sets[v]['motors']) for v in arm['modules']]
    size = float(arm.get('voxel', 0.005))
    frac = cfg['torque']['stall_fraction']
    for r in range(rounds):
        origin = pos.min(0) - 2 * size
        ijk = np.floor((pos - origin) / size).astype(int)
        shape = tuple(ijk.max(0) + 3)
        seeds = []
        for ok in [np.ones(len(pos), bool)] + [ratio[gi] <= frac for gi in range(len(gravities))]:
            occ = np.zeros(shape, bool)
            occ[tuple(ijk[ok].T)] = True
            edge = occ & ~ndimage.binary_erosion(occ)
            seeds.append(np.nonzero(ok & edge[tuple(ijk.T)])[0])
        # seeds evenly over boundary cells (not over samples, which pile up in already dense cells)
        seeds = np.concatenate(seeds)
        _, inv, cnt = np.unique(ijk[seeds], axis=0, return_inverse=True, return_counts=True)
        w = 1.0 / cnt[inv.ravel()]
        pick = seeds[rng.choice(len(seeds), n_new, p=w / w.sum())]
        new = [i[pick].copy() for i in idx]
        one = rng.random(n_new) < 0.5          # half: move one random module, half: move every module
        which = rng.integers(0, len(new), n_new)
        for k in range(len(new)):
            move = ~one | (which == k)
            cand = nbs[k][new[k][move]]
            col = rng.integers(0, 27, move.sum())
            for _ in range(4):                 # retry padded (-1) picks
                bad = cand[np.arange(len(cand)), col] < 0
                col[bad] = rng.integers(0, 27, bad.sum())
            c = cand[np.arange(len(cand)), col]
            new[k][move] = np.where(c >= 0, c, new[k][move])
        p2, a2, r2 = arm_poses_and_torques(cfg, arm, sets, new, gravities)
        before = len({tuple(c) for c in ijk})
        idx = [np.concatenate([i, j]) for i, j in zip(idx, new)]
        pos, axis, ratio = np.vstack([pos, p2]), np.vstack([axis, a2]), np.hstack([ratio, r2])
        after = len({tuple(c) for c in np.floor((pos - origin) / size).astype(int)})
        print(f'    refine round {r + 1}: {len(cnt)} boundary cells, +{n_new} samples, {after - before} new cells')
        if after - before < tol * after:
            break
    return idx, pos, axis, ratio


def voxelize(points, axes, size, origin, shape, bins, closing):
    """Occupancy and per-cell direction bitmask (uint64, bins <= 64)"""
    ijk = np.floor((points - origin) / size).astype(int)
    occ = np.zeros(shape, bool)
    dirs = np.zeros(shape, np.uint64)
    if len(points):
        occ[tuple(ijk.T)] = True
        b = np.argmax(axes @ bins.T, 1).astype(np.uint64)
        np.bitwise_or.at(dirs, tuple(ijk.T), np.left_shift(np.uint64(1), b))
    if closing:
        from scipy import ndimage
        filled = ndimage.binary_closing(occ, iterations=closing) & ~occ
        if filled.any():   # filled cells take the directions of their occupied neighbours (grid is padded)
            nb = np.zeros(shape, np.uint64)
            for ax in range(3):
                for sh in (-1, 1):
                    nb |= np.roll(dirs, sh, axis=ax)
            dirs[filled] = nb[filled]
            occ |= filled
    return occ, dirs


def build(cfg, arm_names):
    os.makedirs(cfg['data_dir'], exist_ok=True)
    rng = np.random.default_rng(cfg.get('seed', 0))
    variants = sorted({v for a in arm_names for v in cfg['arms'][a]['modules']})
    print('module sizes:')
    sets = {v: module_set(cfg, v) for v in variants}
    names = list(cfg['cases'])
    gravities = [G * np.asarray(cfg['cases'][n]) for n in names]
    bins = direction_bins(int(cfg.get('direction_bins', 64)))
    frac = cfg['torque']['stall_fraction']
    for name in arm_names:
        arm = cfg['arms'][name]
        t0 = time.time()
        idx = arm_samples(cfg, arm, sets, rng)
        pos, axis, ratio = arm_poses_and_torques(cfg, arm, sets, idx, gravities)
        idx, pos, axis, ratio = refine_boundary(cfg, arm, sets, idx, pos, axis, ratio, gravities, rng)
        size = float(arm.get('voxel', 0.005))
        # whole micrometres: the origin goes through the JSON header, whose parsers may round it differently, and an
        # origin derived exactly from a sample would put that sample on a cell boundary
        origin = np.floor((pos.min(0) - 2 * size) * 1e6) / 1e6
        shape = tuple(np.floor((pos.max(0) + 2 * size - origin) / size).astype(int) + 1)
        closing = int(cfg.get('voxel_closing', 1))
        header = dict(format=FORMAT, arm=name, modules=list(arm['modules']),
                      yaw=[float(y) for y in arm.get('yaw', [0.0] * (len(arm['modules']) - 1))], voxel=size, origin=origin.tolist(),
                      shape=[int(n) for n in shape], stall_fraction=frac, payload_mass=cfg['torque']['payload_mass'],
                      payload_offset=list(cfg['torque']['payload_offset']), limits=cfg['limits'],
                      joint_security_fraction=cfg['joint_security_fraction'],
                      urdf_sha1={v: urdf_sha1(cfg, v) for v in sorted(set(arm['modules']))},
                      samples=int(len(pos)), generated=time.strftime('%Y-%m-%d'), cases=[])
        out = dict(bins=bins)
        cases = []
        for ci, cname in enumerate(['geometric'] + names):
            ok = np.ones(len(pos), bool) if ci == 0 else ratio[ci - 1] <= frac
            occ, dirs = voxelize(pos[ok], axis[ok], size, origin, shape, bins, closing)
            out[f'occ_{cname}'], out[f'dirs_{cname}'] = occ, dirs
            hull = _hull_points(pos[ok])
            info = dict(name=cname, gravity=None if ci == 0 else cfg['cases'][cname],
                        feasible_fraction=float(ok.mean()), volume_cm3=float(occ.sum() * size ** 3 * 1e6),
                        max_torque_stall_ratio=None if ci == 0 else float(ratio[ci - 1].max()),
                        max_reach_m=float(np.linalg.norm(pos[ok], axis=1).max()) if ok.any() else 0.0,
                        extremes=_extremes(pos[ok]))
            cases.append((info, occ, hull))
        header['cases'] = [c[0] for c in cases]
        meshes = [_display_mesh(cfg, occ, origin, size) for _, occ, _ in cases]
        for (info, _, hull), (v, t) in zip(cases, meshes):
            info.update(hull_points=int(len(hull)), mesh_vertices=int(len(v)), mesh_triangles=int(len(t)))
        write_ws(os.path.join(cfg['data_dir'], f'{name}.ws'), header, [(c[1], c[2], m) for c, m in zip(cases, meshes)])
        # a subsample of the configurations, for plots and controller targets
        sub = rng.choice(len(pos), min(len(pos), 60000), replace=False)
        out.update(sample_pos=pos[sub], sample_axis=axis[sub], sample_ratio=ratio[:, sub],
                   header=np.array(json.dumps(header)))
        np.savez_compressed(os.path.join(cfg['data_dir'], f'{name}.npz'), **out)
        with open(os.path.join(cfg['data_dir'], f'{name}.json'), 'w') as f:
            json.dump(header, f, indent=2)
        msg = ', '.join(f'{c["name"]}: {c["volume_cm3"]:.0f} cm3' for c in header['cases'])
        print(f'{name}: {len(pos)} configurations | {msg} ({time.time() - t0:.0f} s)')


def _extremes(points):
    """Sampled end-effector positions with the smallest / largest coordinate along each base-frame axis"""
    if not len(points):
        return {}
    return {f'{m}_{a}': [float(v) for v in points[f(points[:, i])]]
            for i, a in enumerate('xyz') for m, f in (('min', np.argmin), ('max', np.argmax))}


def _hull_points(points):
    """Sampled positions on the convex hull: the extreme point along any direction is one of them"""
    if len(points) < 10:
        return points
    from scipy.spatial import ConvexHull
    return points[ConvexHull(points).vertices]


# ------------------------------------------------------------------------------------------------ meshes, .ws file
def boundary_mesh(occ, origin, voxel, smooth=20):
    """Triangle mesh of the workspace boundary: the occupied cells' outer faces, smoothed (Taubin, which keeps the
    volume). Returns vertices (N, 3) in m and triangles (M, 3) indices, counterclockwise seen from outside."""
    from scipy import sparse
    o = np.pad(occ, 1)
    quads = []
    for ax in range(3):
        e = np.eye(3, dtype=int)[ax]
        u, w = np.eye(3, dtype=int)[(ax + 1) % 3], np.eye(3, dtype=int)[(ax + 2) % 3]
        for sign in (1, -1):
            nb = np.roll(o, -sign, axis=ax)
            cells = np.argwhere(o & ~nb)
            base = cells + (e if sign > 0 else 0)
            corners = [base, base + u, base + u + w, base + w]   # counterclockwise about +e
            if sign < 0:
                corners = corners[::-1]
            quads.append(np.stack(corners, 1))
    if not quads or not sum(len(q) for q in quads):
        return np.zeros((0, 3)), np.zeros((0, 3), int)
    quads = np.concatenate(quads)                                  # (Q, 4, 3) lattice points
    lattice, idx = np.unique(quads.reshape(-1, 3), axis=0, return_inverse=True)
    idx = idx.reshape(-1, 4)
    tri = np.concatenate([idx[:, [0, 1, 2]], idx[:, [0, 2, 3]]])
    # Taubin smoothing on the quad edges
    edges = np.concatenate([idx[:, [0, 1]], idx[:, [1, 2]], idx[:, [2, 3]], idx[:, [3, 0]]])
    n = len(lattice)
    A = sparse.coo_matrix((np.ones(2 * len(edges)), (np.r_[edges[:, 0], edges[:, 1]], np.r_[edges[:, 1], edges[:, 0]])),
                          shape=(n, n)).tocsr()
    A.data[:] = 1.0
    deg = np.asarray(A.sum(1)).ravel()
    v = lattice.astype(float)
    for _ in range(smooth):
        for f in (0.5, -0.53):
            v = v + f * (A @ v / deg[:, None] - v)
    return origin + (v - 1.0) * voxel, tri                           # - 1: padding


def _display_mesh(cfg, occ, origin, voxel):
    """Boundary mesh for the GUI: the grid coarsened (blocks of f^3 cells, occupied when at least half full) until
    it has at most mesh_max_triangles triangles"""
    max_tri = int(cfg.get('mesh_max_triangles', 7000))
    for f in range(1, 9):
        pad = [(0, (-n) % f) for n in occ.shape]
        o = np.pad(occ, pad).astype(float)
        o = o.reshape(o.shape[0] // f, f, o.shape[1] // f, f, o.shape[2] // f, f).mean((1, 3, 5)) >= 0.5
        v, t = boundary_mesh(o, origin, voxel * f, int(cfg.get('mesh_smoothing', 20)))
        if len(t) <= max_tri:
            break
    return v, t


def write_ws(path, header, cases):
    """Binary workspace file for C++ (include/mc_robogami/workspace.h), little endian:
        magic 'RBGMWS\\0\\0', uint32 format, uint32 header length, header (JSON, UTF-8)
        per case, in header['cases'] order:
            occupancy: header['shape'] cells, C order (x slowest), 1 bit each, most significant bit first
            hull points: hull_points x 3 float64 [m]
            mesh: mesh_vertices x 3 float32 [m], mesh_triangles x 3 uint32
    All positions are in the first module's base frame."""
    h = json.dumps(header).encode()
    with open(path, 'wb') as f:
        f.write(MAGIC)
        f.write(np.array([FORMAT, len(h)], '<u4').tobytes())
        f.write(h)
        for occ, hull, (v, t) in cases:
            f.write(np.packbits(occ.ravel(order='C')).tobytes())
            f.write(np.asarray(hull, '<f8').tobytes())
            f.write(np.asarray(v, '<f4').tobytes())
            f.write(np.asarray(t, '<u4').tobytes())


# ------------------------------------------------------------------------------------------------ queries
class Workspace:
    """A generated workspace (data/<arm>.npz). Positions and axes are in the first module's base frame."""

    def __init__(self, data):
        self.d = data
        self.header = json.loads(str(data['header']))
        self.voxel = float(self.header['voxel'])
        self.origin = np.asarray(self.header['origin'])
        self.cases = [c['name'] for c in self.header['cases']]
        self.bins = data['bins']
        self.stall_fraction = float(self.header['stall_fraction'])

    @classmethod
    def load(cls, path):
        return cls(dict(np.load(path)))

    def case_for_gravity(self, gravity, tolerance_deg=5.0):
        """Name of the case whose gravity direction is within tolerance_deg of gravity (base frame)"""
        g = np.asarray(gravity, float)
        g /= np.linalg.norm(g)
        best = max((c for c in self.header['cases'] if c['gravity']), key=lambda c: np.dot(c['gravity'], g))
        if np.degrees(np.arccos(np.clip(np.dot(best['gravity'], g), -1, 1))) > tolerance_deg:
            raise ValueError(f'no case for gravity {g.round(3)} in the base frame; cases: '
                             + ', '.join(f'{c["name"]} {c["gravity"]}' for c in self.header['cases'] if c['gravity']))
        return best['name']

    def case_index(self, case):
        return self.cases.index(case or 'geometric')

    def _grids(self, case):
        c = case or 'geometric'
        if c not in self.cases:
            raise ValueError(f'case {c} not generated; cases: {self.cases}')
        return self.d[f'occ_{c}'], self.d[f'dirs_{c}']

    def occupancy(self, case=None):
        """Occupancy grid (header['shape'] bool, cell ijk spans origin + ijk * voxel .. + voxel) of the case
        (None: geometric)"""
        return self._grids(case)[0]

    def cell_centres(self, case=None):
        """Centres (n, 3) of the occupied cells of the case (None: geometric), in np.argwhere(occupancy) order"""
        return self.origin + (np.argwhere(self.occupancy(case)) + 0.5) * self.voxel

    def sample_feasible(self, case):
        """Mask of the subsampled configurations (sample_pos) feasible in the case"""
        if not case or case == 'geometric':
            return np.ones(len(self.d['sample_pos']), bool)
        return self.d['sample_ratio'][self.case_index(case) - 1] <= self.stall_fraction

    def contains(self, position, axis=None, case=None, tolerance_deg=15.0):
        """Is the end-effector position (and, if given, the direction of its module axis, within tolerance_deg)
        reachable in the case (None: geometric)?"""
        occ, dirs = self._grids(case)
        ijk = np.floor((np.asarray(position, float) - self.origin) / self.voxel).astype(int)
        if np.any(ijk < 0) or np.any(ijk >= occ.shape) or not occ[tuple(ijk)]:
            return False
        if axis is None:
            return True
        a = np.asarray(axis, float)
        a /= np.linalg.norm(a)
        near = np.nonzero(self.bins @ a >= np.cos(np.radians(tolerance_deg)))[0]
        mask = np.uint64(0)
        for b in near:
            mask |= np.left_shift(np.uint64(1), np.uint64(b))
        return bool(dirs[tuple(ijk)] & mask)

    def distance_to_boundary(self, position, case=None):
        """Signed distance (m) from the position to the workspace boundary, negative inside (cell resolution)"""
        from scipy import ndimage
        occ, _ = self._grids(case)
        key = ('_edt', case)
        if key not in self.d:
            self.d[key] = (ndimage.distance_transform_edt(~occ) - ndimage.distance_transform_edt(occ)) * self.voxel
        position = np.asarray(position, float)
        ijk = np.floor((position - self.origin) / self.voxel).astype(int)
        if np.any(ijk < 0) or np.any(ijk >= occ.shape):   # outside the grid: to the nearest boundary cell
            pts = self.boundary_points(case)
            return float(np.linalg.norm(pts - position, axis=1).min()) if len(pts) else float('inf')
        return float(self.d[key][tuple(ijk)])

    def boundary_points(self, case=None):
        """Centres of the occupied cells that touch an empty one"""
        from scipy import ndimage
        occ, _ = self._grids(case)
        edge = occ & ~ndimage.binary_erosion(occ)
        return self.origin + (np.argwhere(edge) + 0.5) * self.voxel


# ------------------------------------------------------------------------------------------------ plots, check
def plot(cfg, arm_names):
    import matplotlib
    matplotlib.use('Agg')
    import matplotlib.pyplot as plt
    for name in arm_names:
        ws = Workspace.load(os.path.join(cfg['data_dir'], f'{name}.npz'))
        n = len(ws.cases)
        fig = plt.figure(figsize=(5 * n, 9.5))
        for c, case in enumerate(ws.cases):
            pts = ws.boundary_points(case) * 1000
            occ = ws.occupancy(case)
            g = ws.header['cases'][c]['gravity']
            label = case + ('' if g is None else f'\ngravity {np.round(g, 3).tolist()}')
            ax = fig.add_subplot(2, n, c + 1, projection='3d')
            if len(pts):
                ax.scatter(pts[:, 0], pts[:, 1], pts[:, 2], s=1, c=pts[:, 2], cmap='viridis', alpha=0.4)
            ax.set_title(f'{name}: {label}, {occ.sum() * ws.voxel ** 3 * 1e6:.0f} cm3')
            ax.set_xlabel('x [mm]'); ax.set_ylabel('y [mm]'); ax.set_zlabel('z [mm]')
            ax.set_box_aspect((1, 1, 1))
            ax2 = fig.add_subplot(2, n, n + c + 1)
            if occ.any():
                ext = [ws.origin[0] * 1000, (ws.origin[0] + occ.shape[0] * ws.voxel) * 1000,
                       ws.origin[2] * 1000, (ws.origin[2] + occ.shape[2] * ws.voxel) * 1000]
                ax2.imshow(occ.any(1).T, origin='lower', extent=ext, cmap='Greys', aspect='equal')
            ax2.set_xlabel('x [mm]'); ax2.set_ylabel('z [mm]'); ax2.set_title('side view (x-z projection)')
        fig.suptitle(f'{name} workspace (arm base frame), torque limit {ws.stall_fraction * 100:.0f}% of stall, '
                     f'payload {ws.header["payload_mass"]:g} kg')
        fig.tight_layout()
        out = os.path.join(cfg['data_dir'], f'{name}.png')
        fig.savefig(out, dpi=110)
        plt.close(fig)
        print('wrote', out)


def check(cfg):
    """Were the data files made with the current limits (robogami.h), URDFs and torque settings?"""
    stale = 0
    for name in cfg['arms']:
        path = os.path.join(cfg['data_dir'], f'{name}.json')
        if not os.path.exists(path):
            print(f'{name}: missing')
            stale += 1
            continue
        h = json.load(open(path))
        why = []
        if h['limits'] != cfg['limits']:
            why.append(f'limits {h["limits"]} != {cfg["limits"]}')
        if h.get('joint_security_fraction', 0.0) != cfg['joint_security_fraction']:
            why.append(f'joint_security_fraction {h.get("joint_security_fraction", 0.0)} != {cfg["joint_security_fraction"]}')
        for v, s in h['urdf_sha1'].items():
            if s != urdf_sha1(cfg, v):
                why.append(f'robogami_{v}.urdf changed')
        if h['stall_fraction'] != cfg['torque']['stall_fraction'] or h['payload_mass'] != cfg['torque']['payload_mass']:
            why.append('torque settings changed')
        if [c['name'] for c in h['cases'][1:]] != list(cfg['cases']) or \
                any(not np.allclose(c['gravity'], cfg['cases'][c['name']]) for c in h['cases'][1:]):
            why.append('cases changed')
        yaw = [float(y) for y in cfg['arms'][name].get('yaw', [0.0] * (len(cfg['arms'][name]['modules']) - 1))]
        if h.get('yaw', [0.0] * (len(h['modules']) - 1)) != yaw or h['modules'] != cfg['arms'][name]['modules']:
            why.append('modules or yaw changed')
        print(f'{name}: ' + ('up to date' if not why else 'STALE: ' + '; '.join(why)))
        stale += bool(why)
    return stale


# ------------------------------------------------------------------------------------------------ main
def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('command', choices=['build', 'query', 'plot', 'check'])
    ap.add_argument('--config', default=os.path.join(WS_DIR, 'workspaces.yaml'))
    ap.add_argument('--arms', nargs='*', help='arm names from the configuration (default: all)')
    ap.add_argument('--arm', help='query: arm name')
    ap.add_argument('--case', help='query: case name (default: geometric)')
    ap.add_argument('--position', type=float, nargs=3, help='query: end-effector position (m), arm base frame')
    ap.add_argument('--axis', type=float, nargs=3, help='query: direction of the end-effector module axis')
    a = ap.parse_args()
    cfg = load_config(a.config)
    arms = a.arms or list(cfg['arms'])
    if a.command == 'build':
        build(cfg, arms)
        plot(cfg, arms)
    elif a.command == 'plot':
        plot(cfg, arms)
    elif a.command == 'check':
        sys.exit(1 if check(cfg) else 0)
    else:
        ws = Workspace.load(os.path.join(cfg['data_dir'], f'{a.arm}.npz'))
        tol = float(cfg.get('query_direction_tolerance_deg', 15))
        inside = ws.contains(a.position, a.axis, a.case, tol)
        print(f'{a.arm}, {a.case or "geometric"}: {"REACHABLE" if inside else "not reachable"}; distance to boundary '
              f'{ws.distance_to_boundary(a.position, a.case) * 1000:+.1f} mm (negative: inside)')


if __name__ == '__main__':
    main()
