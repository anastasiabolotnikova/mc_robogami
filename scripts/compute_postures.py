#!/usr/bin/env python3
"""Compute the named postures of each Robogami module size and write src/robogami_postures.h.

    python3 scripts/compute_postures.py --extension <Reconfiguration_SRL>/extension --urdf-dir <robogami_description>/urdf

Uses the closed-chain model of one module from Reconfiguration_SRL/extension (robogami_urdf.py, robogami_constraints.py),
which applies the constraints of mc_robogami and of the controller and reproduces the reachable motor targets of a
controller sweep. All postures have the three motors at the same angle (straight extension, top plate parallel to
the base plate).

  valid range   motor angles where every joint keeps the controller's security margin (kinematics damper, 1 % of its
                range) from its limits and the leg-corner and plate distances stay within their security distances
  compact       smallest motor angle of the valid range: the most compact the controller allows
  mid-compact   smallest motor angle at which nothing is near a limit: every joint at least recommendedMarginFraction
  stretched     largest such angle                              (10 %) of its range from its limits, leg-corner and
                                                                plate distances outside their interaction distances
                                                                (iDistMin, maxDistInteractionMargin, iDistTopMotor)
  middle        motor angle at which the top plate is halfway in height between mid-compact and stretched
  mid-stretched motor angle at which the top plate is halfway in height between middle and stretched

Each posture is stored as a full joint vector: motors, the 10 passive joints of the leg chains, and the top hinges of
legs 2 and 3 (l2TopMove / l3TopMove, same frame and range as l1topBase). As a check, the script recomputes
mc_robogami's default stance (stanceTopHeight), where l2TopMove = l3TopMove = l1topBase.

Rerun after any change of robogami_description or of the constants in robogami.h.
"""
import argparse
import os
import sys

import numpy as np

MARGIN = 0.10           # recommendedMarginFraction: the controllers' kinematics damper interaction distance (10 %)
STEP = 0.0005           # rad, scan step of the motor angle
VARIANTS = ('robogami_big', 'robogami_medium', 'robogami_small')
NAMES = ('compact', 'mid-compact', 'middle', 'mid-stretched', 'stretched')
JOINT_ORDER = ['l1', 'l2', 'l3', 'x_l1rotx', 'x_l1roty', 'x_l1top', 'x_l2rotx', 'x_l2roty', 'x_l2top', 'x_l3rotx',
               'x_l3roty', 'x_l3top', 'l1topBase', 'l2TopMove', 'l3TopMove']


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument('--extension', required=True, help='Reconfiguration_SRL/extension')
    ap.add_argument('--urdf-dir', required=True, help='robogami_description/urdf')
    ap.add_argument('--out', default=os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'src',
                                                  'robogami_postures.h'))
    a = ap.parse_args()
    sys.path.insert(0, a.extension)
    import robogami_constraints as rc
    from robogami_urdf import PASSIVE

    consts = rc.load_constants(check=False)
    R = consts['mc_robogami']
    th = np.round(np.arange(0.0, 1.4 + 1e-9, STEP), 6)
    out = {}
    for v in VARIANTS:
        path = os.path.join(a.urdf_dir, v + '.urdf')
        m = rc.module(path)

        def ev(angles):
            angles = np.atleast_1d(np.asarray(angles, float))
            return rc.evaluate(path, np.stack([angles] * 3, 1), consts, m=m)

        e = ev(th)
        h0 = e['limits']['stance_hinge']
        joints = {n: th for n in ('l1', 'l2', 'l3')}
        joints.update({n: e['sol']['p'][:, k] for k, n in enumerate(PASSIVE)})
        joints['l2TopMove'], joints['l3TopMove'] = e['hinge23'][:, 0], e['hinge23'][:, 1]
        ok_rec = e['sol']['closed'] & e['sol']['coincide']
        for n, val in joints.items():
            lo, hi = m.lim[n]
            ok_rec &= (val >= lo + MARGIN * (hi - lo)) & (val <= hi - MARGIN * (hi - lo))
        smax = e['limits']['corner_max']
        ok_rec &= (e['corner_min'] >= R['iDistMin']) & (e['corner_max'] <= smax - R['maxDistInteractionMargin'])
        ok_rec &= e['clearance'] >= rc.motor_box_height(path) + R['iDistTopMotor']
        valid = np.where(e['ok_constrained'])[0]
        rec = np.where(ok_rec)[0]
        if len(rec) == 0 or np.any(np.diff(rec) > 1) or np.any(np.diff(valid) > 1):
            raise SystemExit(f'{v}: range not contiguous or empty')
        height = lambda k: float(e['X']['topCenter'][k][2, 3])
        kc, ks = rec[0], rec[-1]
        hc, hs = height(kc), height(ks)
        def at_height(lo, hi, target):
            """Motor angle in [lo, hi] at which the top plate is at target height (bisection)"""
            for _ in range(60):
                mid = 0.5 * (lo + hi)
                lo, hi = (mid, hi) if float(ev(mid)['X']['topCenter'][0][2, 3]) < target else (lo, mid)
            return 0.5 * (lo + hi)

        tm = at_height(th[kc], th[ks], 0.5 * (hc + hs))
        hm = float(ev(tm)['X']['topCenter'][0][2, 3])
        tms = at_height(tm, th[ks], 0.5 * (hm + hs))

        def vector(angle):
            s = ev(angle)
            q = {n: float(angle) for n in ('l1', 'l2', 'l3')}
            q.update({n: float(s['sol']['p'][0, k]) for k, n in enumerate(PASSIVE)})
            q['l2TopMove'], q['l3TopMove'] = float(s['hinge23'][0, 0]), float(s['hinge23'][0, 1])
            return q, float(s['X']['topCenter'][0][2, 3])

        post = {}
        for name, angle in zip(NAMES, (th[valid[0]], th[kc], tm, tms, th[ks])):
            post[name] = vector(angle)
        # check against mc_robogami's default stance: l2TopMove = l3TopMove = l1topBase at stanceTopHeight
        _, stance_leg = rc.stance_hinge(m, R['stanceTopHeight'])
        sq, sh = vector(stance_leg)
        out[v] = dict(valid=(th[valid[0]], th[valid[-1]]), post=post, stance=(stance_leg, sq, sh))
        print(f'{v}: valid {th[valid[0]]:.4f}-{th[valid[-1]]:.4f} rad; '
              + ', '.join(f'{n} {post[n][0]["l1"]:.4f} rad ({1000 * post[n][1]:.1f} mm)' for n in NAMES) + '; '
              f'stance {stance_leg:.4f} rad ({1000 * sh:.1f} mm), stance l2TopMove {sq["l2TopMove"]:.4f} '
              f'l1topBase {sq["l1topBase"]:.4f} x_l1roty {sq["x_l1roty"]:.4f}')

    write_header(a.out, out, consts)
    print('wrote', os.path.normpath(a.out))


def write_header(path, out, consts):
    L = []
    w = L.append
    w('#pragma once')
    w('')
    w('// Generated by scripts/compute_postures.py (robogami_description ' + consts['robogami_description']['commit']
      + ', mc_robogami constants of ' + consts['mc_robogami']['commit'] + ').')
    w('// Do not edit by hand: rerun the script after a change of the URDFs or of the constants in robogami.h.')
    w('//')
    w('// Named postures of the Robogami modules: the three motors at the same angle (straight extension), with the')
    w('// passive joints that close the leg chains, and the top hinges of legs 2 and 3 (l2TopMove, l3TopMove: same frame')
    w('// and range as l1topBase). A posture can be used as a posture-task target or as an initial configuration.')
    w('//   compact        smallest motor angle of validMotorRange: the most compact the controller allows (inside the')
    w('//                  dampers\' slow-down zone, close to the limits)')
    w('//   mid-compact    smallest motor angle at which no joint is within recommendedMarginFraction (10 %) of its')
    w('//                  range from a limit and no leg-corner or plate distance is within its interaction distance')
    w('//   stretched      largest such motor angle')
    w('//   middle         top plate halfway in height between mid-compact and stretched')
    w('//   mid-stretched  top plate halfway in height between middle and stretched')
    w('// validMotorRange: motor angles (all three equal) allowed with the controller\'s 1 % joint security margin and the')
    w('// distance limits; all postures but compact lie away from the limits the dampers slow down to.')
    w('')
    w('#include <map>')
    w('#include <stdexcept>')
    w('#include <string>')
    w('#include <utility>')
    w('#include <vector>')
    w('')
    w('namespace mc_robogami')
    w('{')
    w('')
    w('/** Share of each joint range kept free around a recommended posture (the controllers\' damper interaction distance) */')
    w(f'constexpr double recommendedMarginFraction = {MARGIN};')
    w('')
    w('struct Posture')
    w('{')
    w('  /** Motor angle of l1, l2 and l3 [rad] */')
    w('  double motorAngle;')
    w('  /** Height of the top plate center (topCenter) above the module base [m] */')
    w('  double topHeight;')
    w('  /** Full joint vector: joint name -> value (single-DoF joints) */')
    w('  std::map<std::string, std::vector<double>> joints;')
    w('};')
    w('')
    w('struct ModulePostures')
    w('{')
    w('  /** Motor angles (all three equal) allowed by the joint security margin and the distance limits [rad] */')
    w('  std::pair<double, double> validMotorRange;')
    w('  /** "compact", "mid-compact", "middle", "mid-stretched", "stretched" */')
    w('  std::map<std::string, Posture> postures;')
    w('};')
    w('')
    w('/** Postures of a module size: "robogami_big", "robogami_medium" or "robogami_small" */')
    w('inline const ModulePostures & modulePostures(const std::string & module)')
    w('{')
    w('  static const std::map<std::string, ModulePostures> all = {')
    for v, d in out.items():
        w(f'      {{"{v}",')
        w(f'       {{{{{d["valid"][0]:.4f}, {d["valid"][1]:.4f}}},')
        w('        {')
        for name in NAMES:
            q, h = d['post'][name]
            w(f'            {{"{name}",')
            w(f'             {{{q["l1"]:.6f}, {h:.6f},')
            w('              {' + ', '.join(f'{{"{n}", {{{q[n]:.6f}}}}}' for n in JOINT_ORDER[:6]) + ',')
            w('               ' + ', '.join(f'{{"{n}", {{{q[n]:.6f}}}}}' for n in JOINT_ORDER[6:12]) + ',')
            w('               ' + ', '.join(f'{{"{n}", {{{q[n]:.6f}}}}}' for n in JOINT_ORDER[12:]) + '}}},')
        w('        }}},')
    w('  };')
    w('  auto it = all.find(module);')
    w('  if(it == all.end()) { throw std::out_of_range("mc_robogami: no postures for module " + module); }')
    w('  return it->second;')
    w('}')
    w('')
    w('/** One posture ("compact", "mid-compact", "middle", "mid-stretched" or "stretched") of a module size */')
    w('inline const Posture & posture(const std::string & module, const std::string & name)')
    w('{')
    w('  const auto & p = modulePostures(module).postures;')
    w('  auto it = p.find(name);')
    w('  if(it == p.end())')
    w('  {')
    w('    throw std::out_of_range("mc_robogami: no posture " + name + " (' + ', '.join(NAMES) + ')");')
    w('  }')
    w('  return it->second;')
    w('}')
    w('')
    w('} // namespace mc_robogami')
    w('')
    with open(path, 'w') as f:
        f.write('\n'.join(L))


if __name__ == '__main__':
    main()
