"""Independent check: dense KKT constrained dynamics written from scratch in numpy.

Shared with the library: only the URDF files and the numbers in the dump (states and torques).
Everything else (URDF reading, kinematics, mass matrix, bias force, loop Jacobians) is own code.
"""
import sys
import xml.etree.ElementTree as ET  # nosec B405 - reads only the repository's own URDF files

import numpy as np


def skew(a):
    return np.array([[0, -a[2], a[1]], [a[2], 0, -a[0]], [-a[1], a[0], 0]])


def vec(node, key, default="0 0 0"):
    return np.array([float(x) for x in (node.get(key, default) if node is not None else default).split()])


def rpy(r):
    (cr, cp, cy), (sr, sp, sy) = np.cos(r), np.sin(r)
    rx = np.array([[1, 0, 0], [0, cr, -sr], [0, sr, cr]])
    ry = np.array([[cp, 0, sp], [0, 1, 0], [-sp, 0, cp]])
    rz = np.array([[cy, -sy, 0], [sy, cy, 0], [0, 0, 1]])
    return rz @ ry @ rx


class Robot:
    def __init__(self, path, order):
        root = ET.parse(path).getroot()  # nosec B314
        links = {x.get("name"): x for x in root.findall("link")}
        joints = [j for j in root.findall("joint")]
        self.child = {j.find("child").get("link"): j for j in joints}
        self.idx = {n: (p, np_, v, nv) for n, p, np_, v, nv in order}
        self.nv = sum(o[4] for o in order)
        self.links = [n for n in links if n in self.child]
        done, todo = [], list(self.links)
        while todo:
            for n in list(todo):
                par = self.child[n].find("parent").get("link")
                if par in done or par not in self.child:
                    done.append(n)
                    todo.remove(n)
        self.links = done
        self.inertia = {n: self.spatial_inertia(links[n]) for n in done}
        self.root = root

    @staticmethod
    def spatial_inertia(link):
        i = link.find("inertial")
        if i is None:
            return np.zeros((3, 3)), 0.0, np.zeros(3)
        o, t = i.find("origin"), i.find("inertia")
        g = {k: float(t.get(k)) for k in ("ixx", "ixy", "ixz", "iyy", "iyz", "izz")}
        ic = np.array([[g["ixx"], g["ixy"], g["ixz"]], [g["ixy"], g["iyy"], g["iyz"]], [g["ixz"], g["iyz"], g["izz"]]])
        rot = rpy(vec(o, "rpy"))
        return rot @ ic @ rot.T, float(i.find("mass").get("value")), vec(o, "xyz")

    def kinematics(self, q, v):
        """World-frame pose, Jacobians (Jw, Jo at the body origin) and their bias accelerations."""
        out = {}
        for n in self.links:
            j = self.child[n]
            par = j.find("parent").get("link")
            r0, p0, w0, jw0, jo0, aw0, ao0, vo0 = out.get(par, (
                np.eye(3), np.zeros(3), np.zeros(3), np.zeros((3, self.nv)), np.zeros((3, self.nv)),
                np.zeros(3), np.zeros(3), np.zeros(3)))
            org = j.find("origin")
            rj = r0 @ rpy(vec(org, "rpy"))
            d = r0 @ vec(org, "xyz")
            p = p0 + d
            jw, jo = jw0.copy(), jo0 - skew(d) @ jw0
            aw, ao = aw0.copy(), ao0 + np.cross(aw0, d) + np.cross(w0, np.cross(w0, d))
            kind = j.get("type")
            if kind == "floating":
                ip, _, iv, _ = self.idx[j.get("name")]
                w_, x, y, z = q[ip + 3:ip + 7] / np.linalg.norm(q[ip + 3:ip + 7])
                rot = np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w_ * z), 2 * (x * z + w_ * y)],
                                [2 * (x * y + w_ * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w_ * x)],
                                [2 * (x * z - w_ * y), 2 * (y * z + w_ * x), 1 - 2 * (x * x + y * y)]])
                p = p + rj @ q[ip:ip + 3]
                r = rj @ rot
                jw[:, iv:iv + 3] = r
                jo[:, iv + 3:iv + 6] = r
                w = jw @ v
                # velocities are body-frame components: d/dt(R v) = R vdot + w x (R v)
                ao = np.cross(w, r @ v[iv + 3:iv + 6])
            else:
                r = rj
                w = w0.copy()
                if kind in ("revolute", "continuous"):
                    ip, _, iv, _ = self.idx[j.get("name")]
                    ax = vec(j.find("axis"), "xyz")
                    ax = ax / np.linalg.norm(ax)
                    s = skew(ax)
                    r = rj @ (np.eye(3) + np.sin(q[ip]) * s + (1 - np.cos(q[ip])) * s @ s)
                    axw = rj @ ax
                    jw[:, iv] += axw
                    w = w0 + axw * v[iv]
                    aw = aw + np.cross(w0, axw * v[iv])
                elif kind != "fixed":
                    raise ValueError(kind)
            out[n] = (r, p, w, jw, jo, aw, ao, jo @ v)
        return out

    def dynamics(self, kin):
        m, h = np.zeros((self.nv, self.nv)), np.zeros(self.nv)
        grav = np.array([0, 0, -9.81])
        for n in self.links:
            ic, mass, com = self.inertia[n]
            r, _, w, jw, jo, aw, ao, _ = kin[n]
            c, iw = r @ com, r @ ic @ r.T
            jc = jo - skew(c) @ jw
            ac = ao + np.cross(aw, c) + np.cross(w, np.cross(w, c))
            m += mass * jc.T @ jc + jw.T @ iw @ jw
            h += mass * jc.T @ (ac - grav) + jw.T @ (iw @ aw + np.cross(w, iw @ w))
        return m, h

    def path(self, link):
        out = []
        while link in self.child:
            out.append(link)
            link = self.child[link].find("parent").get("link")
        return out

    def constraints(self, q, v, kin):
        """Rows K qdd = k and the position error of every coupling and loop."""
        rows, rhs, err = [], [], []
        for c in self.root.findall("coupling"):
            a, b = (self.path(c.find(t).get("link")) for t in ("predecessor", "successor"))
            ratio = float(c.find("ratio").get("value"))
            row, e = np.zeros(self.nv), 0.0
            for side, other, gain in ((a, b, ratio), (b, a, -1.0)):
                for n in side:
                    if n not in other:
                        ip, _, iv, _ = self.idx[self.child[n].get("name")]
                        row[iv] += gain
                        e += gain * q[ip]
            rows.append(row)
            rhs.append(0.0)
            err.append(e)
        for c in self.root.findall("loop"):
            side = []
            for t in ("predecessor", "successor"):
                node = c.find(t)
                r, p, w, jw, jo, aw, ao, _ = kin[node.get("link")]
                d = r @ vec(node.find("origin"), "xyz")
                side.append((p + d, jo - skew(d) @ jw, ao + np.cross(aw, d) + np.cross(w, np.cross(w, d))))
            rows.extend(side[0][1] - side[1][1])
            rhs.extend(side[1][2] - side[0][2])
            err.extend(side[0][0] - side[1][0])
        return np.array(rows), np.array(rhs), np.array(err)


def main():
    systems, cur = [], None
    with open(sys.argv[1], encoding="utf-8") as f:
        for line in f:
            t = line.split()
            if t[0] == "system":
                cur = {"path": t[1], "order": [], "samples": []}
                systems.append(cur)
            elif t[0] == "joint":
                cur["order"].append((t[1], *map(int, t[2:])))
            else:
                if t[0] == "q":
                    cur["samples"].append({})
                cur["samples"][-1][t[0]] = np.array(t[1:], float)
    ok = True
    print(f"{'system':38s} {'nv':>3s} {'m':>3s} {'N':>3s} {'pos.err':>9s} {'K v':>9s} {'qdd rel':>9s} {'tau rel':>9s} {'own ID':>9s}")
    for s in systems:
        rob = Robot(s["path"], s["order"])
        worst = np.zeros(5)
        for x in s["samples"]:
            kin = rob.kinematics(x["q"], x["v"])
            m, h = rob.dynamics(kin)
            kk, k, e = rob.constraints(x["q"], x["v"], kin)
            # orthonormal rows: planar loops have one redundant 3D row each
            u, sv, vt = np.linalg.svd(kk, full_matrices=True)
            rank = int((sv > 1e-9 * sv[0]).sum())
            kr, rhs = vt[:rank], (u[:, :rank].T @ k) / sv[:rank]
            a = np.block([[m, -kr.T], [kr, np.zeros((rank, rank))]])
            qdd = np.linalg.solve(a, np.concatenate([x["tau_span"] - h, rhs]))[:rob.nv]
            null = vt[rank:]
            own_id = null @ (m @ x["qdd"] + h - x["tau_span"])
            worst = np.maximum(worst, [
                np.abs(e).max(), np.abs(kk @ x["v"]).max(),
                np.linalg.norm(qdd - x["qdd"]) / np.linalg.norm(qdd),
                np.linalg.norm(x["tau_id"] - x["tau"]) / np.linalg.norm(x["tau"]),
                np.linalg.norm(own_id) / np.linalg.norm(x["tau_span"])])
        good = worst[2] < 1e-6 and worst[3] < 1e-8
        ok &= good
        name = "/".join(s["path"].split("/")[-2:])[-38:]
        print(f"{name:38s} {rob.nv:3d} {rank:3d} {len(s['samples']):3d} " + " ".join(f"{w:9.1e}" for w in worst), "ok" if good else "FAIL")
    print("[kkt] independent dynamics check:", "PASS" if ok else "FAIL")
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main())
