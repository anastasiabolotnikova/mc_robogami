"""Closed-chain kinematics and statics of one Robogami module, read from its robogami_description URDF (numpy only).

The loop closures are the ones the controllers enforce as contacts: surface "Leg2" (leg 2's top leg plate,
link leg2TopPlate) on "TopLeg2" (where it attaches under the top plate, link topleg2), and the same for leg 3; here the
hinge points coincide (3 equations) and the hinge axes are parallel (2 equations) per leg, 10 equations for the 10
passive joints of the tree (3 x {rotx, roty, top} + l1topBase). The hinges l2TopMove / l3TopMove (same frame and range
as l1topBase) are recovered afterwards.

Conventions: homogeneous transforms (R, p) map link coordinates to the module's base frame; twists are [omega; v] and
wrenches [moment; force], both expressed in the module's base frame.
"""
import math
import os
import subprocess
import xml.etree.ElementTree as ET

import numpy as np

MOTORS = ['l1', 'l2', 'l3']
PASSIVE = ['x_l1rotx', 'x_l1roty', 'x_l1top', 'x_l2rotx', 'x_l2roty', 'x_l2top',
           'x_l3rotx', 'x_l3roty', 'x_l3top', 'l1topBase']
CLOSURES = (('topleg2', 'leg2TopPlate'), ('topleg3', 'leg3TopPlate'))
CORNERS = [(f'leg{i}lower{s}Conner', f'leg{i}top{s}Conner') for i in (1, 2, 3) for s in ('Left', 'Right')]
G = 9.80665


def urdf_dir(override=None):
    """robogami_description's urdf folder: argument, $ROBOGAMI_URDF_DIR, or `ros2 pkg prefix robogami_description`"""
    if override:
        return override
    if os.environ.get('ROBOGAMI_URDF_DIR'):
        return os.environ['ROBOGAMI_URDF_DIR']
    try:
        prefix = subprocess.run(['ros2', 'pkg', 'prefix', 'robogami_description'], capture_output=True, text=True,
                                check=True).stdout.strip()
        return os.path.join(prefix, 'share', 'robogami_description', 'urdf')
    except Exception as e:
        raise RuntimeError('robogami_description not found: set ROBOGAMI_URDF_DIR or pass --urdf-dir') from e


def rpy_to_R(r, p, y):
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def _vec(s):
    return np.array([float(v) for v in (s or '0 0 0').split()])


def _origin(elem):
    T = np.eye(4)
    if elem is not None:
        T[:3, :3] = rpy_to_R(*_vec(elem.get('rpy')))
        T[:3, 3] = _vec(elem.get('xyz'))
    return T


def read_hull(path):
    """Vertices of a qhull 'o' output file (dimension, counts, then the points)"""
    lines = open(path).read().split('\n')
    n = int(lines[1].split()[0])
    return np.array([[float(x) for x in l.split()] for l in lines[2:2 + n]])


class Module:
    def __init__(self, urdf_path):
        self.urdf_path = urdf_path
        self.name = os.path.splitext(os.path.basename(urdf_path))[0]
        root = ET.parse(urdf_path).getroot()
        self.joints = {}
        for j in root.findall('joint'):
            ax, lim = j.find('axis'), j.find('limit')
            self.joints[j.get('name')] = dict(
                type=j.get('type'), parent=j.find('parent').get('link'), child=j.find('child').get('link'),
                T=_origin(j.find('origin')), axis=_vec(ax.get('xyz')) if ax is not None else None,
                lim=(float(lim.get('lower')), float(lim.get('upper'))) if lim is not None else None,
                effort=float(lim.get('effort')) if lim is not None else None)
        self.origins = {n: j['T'][:3, 3] for n, j in self.joints.items()}
        self.inertial, self.visual_origin = {}, {}
        for l in root.findall('link'):
            i = l.find('inertial')
            if i is not None:
                self.inertial[l.get('name')] = (float(i.find('mass').get('value')), _origin(i.find('origin'))[:3, 3],
                                                i.find('inertia'))
            v = l.find('visual')
            if v is not None:
                self.visual_origin[l.get('name')] = _origin(v.find('origin'))
        # collision sphere radius per link (the leg corners): mc_rtc's distance limits are between sphere surfaces
        self.sphere_radius = {l.get('name'): float(sph.get('radius')) for l in root.findall('link')
                              for sph in l.findall('collision/geometry/sphere')}
        self.mass = sum(m for m, _, _ in self.inertial.values())
        parent_joint = {j['child']: n for n, j in self.joints.items()}
        keep = ('topCenter', 'endEffector', 'topleg2', 'topleg3', 'leg2TopPlate', 'leg3TopPlate')
        self.order_kin = self._order(parent_joint, keep)
        self.order_all = self._order(parent_joint, [j['child'] for j in self.joints.values()])
        self.lim = {n: self.joints[n]['lim'] for n in MOTORS + PASSIVE + ['l2TopMove', 'l3TopMove']}
        self.stall = np.array([self.joints[m]['effort'] for m in MOTORS])
        convex_dir = os.path.join(os.path.dirname(urdf_path), '..', 'convex', self.name)
        self.hulls = {f[:-7]: read_hull(os.path.join(convex_dir, f)) for f in os.listdir(convex_dir)
                      if f.endswith('-ch.txt')} if os.path.isdir(convex_dir) else {}

    def _order(self, parent_joint, links):
        out = []
        for l in links:
            chain = []
            while l in parent_joint:
                chain.append(parent_joint[l])
                l = self.joints[parent_joint[l]]['parent']
            for n in reversed(chain):
                if n not in out:
                    out.append(n)
        return out

    # ---------------------------------------------------------------- geometry constants (as mc_robogami)
    def leg_tip_length(self):
        """leg_length - leg_side_length, from the corner and ball-joint positions (mc_robogami's maxDist basis)"""
        return abs(self.origins['leg1lowerLeftConner_joint'][0] - self.origins['x_l1rotx'][0])

    def motor_box_height(self):
        """Vertical size of the motor boxes from the motor link's inertia (uniform box), 0 if there are none"""
        if 'motor1' not in self.inertial:
            return 0.0
        m, c, I = self.inertial['motor1']
        ixx, iyy, izz = (float(I.get(k)) for k in ('ixx', 'iyy', 'izz'))
        d = np.sqrt(np.maximum(0.0, 6.0 / m * np.array([iyy + izz - ixx, ixx + izz - iyy, ixx + iyy - izz])))
        E = self.joints['motor1_joint']['T'][:3, :3]
        return float(np.abs(E[2, :]) @ d)

    # ---------------------------------------------------------------- kinematics
    def fk(self, q, all_links=False):
        """q: dict joint -> (B,) array. Returns dict link -> (B,4,4), base at identity."""
        B = len(next(iter(q.values())))
        X = {'base': np.broadcast_to(np.eye(4), (B, 4, 4))}
        for n in (self.order_all if all_links else self.order_kin):
            j = self.joints[n]
            T = X[j['parent']] @ j['T']
            if j['type'] == 'revolute' and n in q:
                a = j['axis'] / np.linalg.norm(j['axis'])
                K = np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])
                t = np.asarray(q[n])[:, None, None]
                R = np.eye(3) + np.sin(t) * K + (1 - np.cos(t)) * (K @ K)
                Rh = np.zeros((B, 4, 4))
                Rh[:, :3, :3] = R
                Rh[:, 3, 3] = 1
                T = T @ Rh
            X[j['child']] = T
        return X

    def _q(self, motors, p):
        q = {n: motors[:, k] for k, n in enumerate(MOTORS)}
        q.update({n: p[:, k] for k, n in enumerate(PASSIVE)})
        return q

    def _residual(self, motors, p):
        X = self.fk(self._q(motors, p))
        r = []
        for a, b in CLOSURES:
            A, Bm = X[a], X[b]
            r.append(A[:, :3, 3] - Bm[:, :3, 3])
            yb = Bm[:, :3, 1]
            r.append(np.stack([np.einsum('bi,bi->b', yb, A[:, :3, 0]), np.einsum('bi,bi->b', yb, A[:, :3, 2])], 1) * 0.05)
        return np.concatenate(r, 1), X

    def stance(self, leg):
        """Closed-form symmetric closed stance for a common motor angle"""
        p0, o, tp = self.origins['l1'], self.origins['leg1_joint'], self.origins['leg1TopPlate_joint']
        L = math.hypot(*self.origins['l1topBase'])
        d = math.hypot(*self.origins['topCenter']) - math.hypot(p0[0], p0[1])
        arm = L - o[0]
        cos_b = (d - arm * math.cos(leg) + o[2] * math.sin(leg)) / L
        if abs(cos_b) > 1.0:
            return None
        b = math.acos(cos_b)
        return {'x_l1roty': b - leg, 'x_l2roty': b - leg, 'x_l3roty': b - leg, 'l1topBase': math.pi - b}

    def solve(self, motors, steps=12, iters=25, tol=1e-10, margin=0.0):
        """motors (B,3) rad -> passive joints by homotopy from the symmetric stance at the mean angle.
        margin: fraction of each joint's range kept clear of its limits (the controllers' kinematics damper security
        distance). Returns dict(p, hinge, closed, inlim, ok)."""
        motors = np.asarray(motors, float)
        B = len(motors)
        mean = motors.mean(1)
        p = np.zeros((B, len(PASSIVE)))
        seeded = np.ones(B, bool)
        for i, m in enumerate(mean):
            s = self.stance(m)
            if s is None:
                seeded[i] = False
                continue
            for k, n in enumerate(PASSIVE):
                p[i, k] = s.get(n, 0.0)
        h = 1e-7
        for s in np.linspace(0, 1, steps + 1):
            mot = mean[:, None] + s * (motors - mean[:, None])
            for _ in range(iters):
                r, _ = self._residual(mot, p)
                if np.abs(r).max() < tol:
                    break
                J = np.zeros((B, r.shape[1], len(PASSIVE)))
                for k in range(len(PASSIVE)):
                    pp = p.copy()
                    pp[:, k] += h
                    J[:, :, k] = (self._residual(mot, pp)[0] - r) / h
                JT = np.transpose(J, (0, 2, 1))
                dp = np.linalg.solve(JT @ J + 1e-12 * np.eye(len(PASSIVE)), -(JT @ r[:, :, None]))[:, :, 0]
                nrm = np.linalg.norm(dp, axis=1, keepdims=True)
                p = p + dp * np.minimum(1.0, 0.3 / np.maximum(nrm, 1e-12))
        r, X = self._residual(motors, p)
        closed = seeded & (np.abs(r).max(1) < 1e-7)
        hinge, coincide = {}, np.ones(B, bool)
        for (a, b), n in zip(CLOSURES, ['l2TopMove', 'l3TopMove']):
            Rrel = np.transpose(X[b][:, :3, :3], (0, 2, 1)) @ X[a][:, :3, :3]
            hinge[n] = np.arctan2(Rrel[:, 0, 2], Rrel[:, 0, 0])
            coincide &= Rrel[:, 1, 1] > 0.999
        def within(v, n):
            lo, hi = self.lim[n]
            m = margin * (hi - lo)
            return (v >= lo + m - 1e-9) & (v <= hi - m + 1e-9)
        inlim = np.ones(B, bool)
        for k, n in enumerate(MOTORS):
            inlim &= within(motors[:, k], n)
        for k, n in enumerate(PASSIVE):
            inlim &= within(p[:, k], n)
        # legs 2/3 top hinges: the joint values l2TopMove / l3TopMove, in their own range (l1topBase's)
        for n in hinge:
            inlim &= within(hinge[n], n)
        return dict(p=p, hinge=hinge, closed=closed, inlim=inlim, ok=closed & coincide & inlim)

    def dpdm(self, motors, p, h=1e-6):
        """d(passive)/d(motors) on the closed chain, (B, 10, 3)"""
        r0, _ = self._residual(motors, p)
        Jp = np.stack([(self._residual(motors, p + h * np.eye(10)[k])[0] - r0) / h for k in range(10)], 2)
        Jm = np.stack([(self._residual(motors + h * np.eye(3)[k], p)[0] - r0) / h for k in range(3)], 2)
        return -np.linalg.solve(Jp, Jm)

    # ---------------------------------------------------------------- per-configuration quantities
    def com_weighted(self, X):
        """sum of mass * link COM (B,3), base frame"""
        out = 0.0
        for l, (m, c, _) in self.inertial.items():
            out = out + m * (X[l][:, :3, :3] @ c + X[l][:, :3, 3])
        return out

    def leg_corner_distances(self, X):
        """Distance between the lower and top corner collision spheres' surfaces (what mc_rtc limits), (B, 6)"""
        return np.stack([np.linalg.norm(X[a][:, :3, 3] - X[b][:, :3, 3], axis=1)
                         - self.sphere_radius.get(a, 0.0) - self.sphere_radius.get(b, 0.0) for a, b in CORNERS], 1)

    def top_height_above_base(self, X):
        """Lowest point of the top plate hull above the base plate's upper face (B,), as a stand-in for the top/base
        hull distance of mc_robogami's top plate limit (hull placed at the link's visual origin, as mc_rtc does)"""
        top = self.hulls['top']
        Tv = self.visual_origin.get('top', np.eye(4))
        P = top @ Tv[:3, :3].T + Tv[:3, 3]
        W = np.einsum('bij,nj->bni', X['top'][:, :3, :3], P) + X['top'][:, None, :3, 3]
        return W[:, :, 2].min(1) - self.hulls['base'][:, 2].max()

    def statics(self, motors, p, h=1e-6):
        """Per configuration, for static torques:
        T_top (B,4,4): base -> topCenter;  mc (B,3): mass * COM;  dmc (B,3,3): d(mass*COM)/d(motor k) in column k;
        J_top (B,6,3): twist of topCenter [omega; v] per unit motor velocity (base frame)."""
        dp = self.dpdm(motors, p)
        X0 = self.fk(self._q(motors, p), all_links=True)
        mc0, T0 = self.com_weighted(X0), X0['topCenter']
        dmc = np.zeros((len(motors), 3, 3))
        J = np.zeros((len(motors), 6, 3))
        for k in range(3):
            X = self.fk(self._q(motors + h * np.eye(3)[k], p + h * dp[:, :, k]), all_links=True)
            dmc[:, :, k] = (self.com_weighted(X) - mc0) / h
            T = X['topCenter']
            dR = (T[:, :3, :3] @ np.transpose(T0[:, :3, :3], (0, 2, 1)) - np.eye(3)) / h   # [omega]x
            J[:, 0, k], J[:, 1, k], J[:, 2, k] = dR[:, 2, 1], dR[:, 0, 2], dR[:, 1, 0]
            J[:, 3:, k] = (T[:, :3, 3] - T0[:, :3, 3]) / h
        return dict(T_top=T0, mc=mc0, dmc=dmc, J_top=J)
