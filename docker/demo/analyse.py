"""Tables, PASS/FAIL checks and one figure from the benchmark CSV files.

Usage: analyse.py <directory with the CSV files> <figure file>
Only the checks whose data is present are made. Thresholds are those of the replication's
criterion, written before the first run; "paper" values were read from Figs. 8, 10 and 12.
"""
import os
import sys

import matplotlib
import numpy as np

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402

FIG8 = {  # file: (title, {branches: (C-ABA, Pinocchio) at the largest depth})
    "revolute_chain": ("Link and rotor", 10, {1: (1.6e3, 6.5e3), 2: (3.3e3, 13.0e3), 4: (6.8e3, 26.0e3), 6: (10.1e3, 38.8e3)}),
    "revolute_pair_chain": ("Parallel belt", 7, {1: (4.3e3, 15.6e3), 4: (17.4e3, 62.7e3), 6: (26.4e3, 94.2e3)}),
    "four_bar_chain": ("Four-bar", 7, {1: (6.9e3, 16.7e3), 4: (27.5e3, 66.3e3), 6: (41.3e3, 99.3e3)}),
}
CROSS = {"Explicit": {5: 1.9, 10: 2.9, 20: 6.1, 40: 11.6}, "Implicit": {5: 2.4, 10: 2.9, 20: 4.9, 40: 8.9}}
CROSS_TOL = {5: 1.0, 10: 1.0, 20: 1.5, 40: 2.5}
ENDS = {"Explicit": {10: (21e3, 3.8e3), 20: (127e3, 14.2e3), 40: (300e3, 68e3)},
        "Implicit": {10: (49e3, 14.4e3), 20: (280e3, 42e3), 40: (670e3, 113e3)}}
FIG12 = {"mini_cheetah": 38.8, "mit_humanoid": 49.4, "tello_humanoid": 55.1, "jvrc1_humanoid": 31.5}
RED, BLUE, GOLD = "#d95319", "#0072bd", "#edb120"
CHECKS = []


def check(name, ok, detail):
    CHECKS.append(bool(ok))
    print(f"  [{'ok' if ok else 'MISS'}] {name}: {detail}")


def load(folder, name):
    path = os.path.join(folder, f"InstructionPinocchioFD_{name}.csv")
    if not os.path.exists(path) or os.path.getsize(path) == 0:
        return None
    data = np.atleast_2d(np.loadtxt(path, delimiter=","))
    # columns kept: group, x, C-ABA, Pinocchio (2024 files: 4th column; current files: 5th of 10)
    data = data[:, [0, 1, 2, 4 if data.shape[1] == 10 else 3]]
    return data[np.lexsort((data[:, 1], data[:, 0]))]


def fig8(folder, axes):
    for ax, (name, (title, dmax, paper)) in zip(axes, FIG8.items()):
        data = load(folder, name)
        if data is None:
            continue
        print(f"Fig. 8, {title}: branches | C-ABA slope/cluster, R2 | exponent of Pinocchio (upper half) | end values")
        for b in np.unique(data[:, 0]):
            d = data[data[:, 0] == b]
            x, c, p = d[:, 1], d[:, 2], d[:, 3]
            ax.plot(x, c, "o-", color=RED)
            ax.plot(x, p, "s--", color=BLUE)
            if len(x) < 4:
                continue
            fit = np.polyfit(x, c, 1)
            r2 = 1 - np.sum((np.polyval(fit, x) - c) ** 2) / np.sum((c - c.mean()) ** 2)
            up = x >= x.max() / 2
            expo = np.polyfit(np.log(x[up]), np.log(p[up]), 1)[0]
            expo_c = np.polyfit(np.log(x[up]), np.log(c[up]), 1)[0]
            check(f"b={b:.0f} shape", r2 >= 0.99 and expo >= 1.3 and np.all(c[x >= 3] < p[x >= 3]),
                  f"slope {fit[0] / b:.0f}, R2 {r2:.5f}, exponents P {expo:.2f} / C {expo_c:.2f}")
            if b in paper and x.max() == dmax:
                rc, rp = c[-1] / paper[b][0], p[-1] / paper[b][1]
                check(f"b={b:.0f} end values", abs(rc - 1) <= .15 and abs(rp - 1) <= .15,
                      f"C {c[-1]:.0f} (paper {paper[b][0]:.0f}, x{rc:.2f}); P {p[-1]:.0f} (paper {paper[b][1]:.0f}, x{rp:.2f})")
        ax.set(title=f"Fig. 8: {title}", xlabel="depth $d_a$", ylabel="instructions")


def fig10(folder, axes):
    for ax, kind in zip(axes, ("Explicit", "Implicit")):
        data = load(folder, kind)
        if data is None:
            continue
        label = "transmission" if kind == "Explicit" else "connecting rod"
        print(f"Fig. 10, {label}")
        prev = 0.0
        for i, dt in enumerate(np.unique(data[:, 0]).astype(int)):
            d = data[data[:, 0] == dt]
            x, c, p = d[:, 1] // 2, d[:, 2], d[:, 3]
            ax.semilogy(x, c, "o-", color=RED, alpha=.4 + .2 * i)
            ax.semilogy(x, p, "s--", color=BLUE, alpha=.4 + .2 * i)
            print("   d_t", dt, "d_l", x.astype(int).tolist(), "C", c.astype(int).tolist(), "P", p.astype(int).tolist())
            diff = np.log(c) - np.log(p)
            k = np.where((diff[:-1] < 0) & (diff[1:] >= 0))[0]
            cross = x[k[0]] - diff[k[0]] * (x[k[0] + 1] - x[k[0]]) / (diff[k[0] + 1] - diff[k[0]]) if len(k) else np.nan
            want = CROSS[kind][dt]
            check(f"d_t={dt} crossing", (dt < 10 or diff[0] < 0) and diff[-1] > 0 and cross >= prev
                  and abs(cross - want) <= CROSS_TOL[dt], f"d_l {cross:.1f} (paper {want})")
            prev = cross
            if dt in ENDS[kind]:
                rc, rp = c[-1] / ENDS[kind][dt][0], p[-1] / ENDS[kind][dt][1]
                check(f"d_t={dt} end values", abs(rc - 1) <= .2 and abs(rp - 1) <= .2, f"C x{rc:.2f}, P x{rp:.2f} of the paper")
        ax.set(title=f"Fig. 10: {label}", xlabel="loop depth $d_l$", ylabel="instructions")


def fig12(folder, ax):
    path = next((os.path.join(folder, n) for n in sorted(os.listdir(folder)) if n.startswith("InstructionPinocchioFD_Approx")), None)
    if path is None or os.path.getsize(path) == 0:
        return
    print("Fig. 12: robot, approximate ABA, C-ABA, Pinocchio")
    with open(path, encoding="utf-8") as f:
        rows = [r.strip().split(",") for r in f if r.strip()]
    for i, r in enumerate(rows):
        c, a, p = map(float, r[1:4])
        want = FIG12[r[0]]
        red = 100 * (1 - a / c)
        check(r[0], abs(red - want) <= 3, f"{a:.0f} / {c:.0f} / {p:.0f}, reduction {red:.1f} % (paper {want} %)")
        for off, val, col in ((-.25, a, GOLD), (0, c, RED), (.25, p, BLUE)):
            ax.bar(i + off, val, .25, color=col)
    ax.set_xticks(range(len(rows)), [r[0].split("_h")[0] for r in rows], fontsize=8)
    ax.set(title="Fig. 12: approximate / C-ABA / Pinocchio", ylabel="instructions")


def fig13(folder, ax):
    path = os.path.join(folder, "fig13_torque.csv")
    if not os.path.exists(path):
        return
    data = np.loadtxt(path)
    d = data[np.isclose(data[:, 0], 1.5 * 2 * np.pi, rtol=1e-4)]
    t, exact, diag, none = d[:, 1], d[:, 2:7], d[:, 7:12], d[:, 12:17]
    print("Fig. 13: ankle torque, omega = 1.5 Hz, the paper has q = A sin(2 pi omega t)")
    j = 3  # joint 4 in the authors' MATLAB script; the paper calls it the ankle
    top = np.abs(exact[:, j]).max()
    for name, tau, want, pct in (("unconstrained", none, 4.31, 39.2), ("approximate", diag, 1.04, 9.5)):
        rms = np.sqrt(np.mean((tau[:, j] - exact[:, j]) ** 2))
        check(name, abs(rms / want - 1) <= .05, f"RMS {rms:.3f} N m (paper {want}), {100 * rms / top:.1f} % of max {top:.2f} (paper {pct} %)")
    ax.plot(t, exact[:, j], color="#cc9900", label="constraint-embedding RNEA")
    ax.plot(t, diag[:, j], color="green", label="approximate")
    ax.plot(t, none[:, j], color="purple", label="unconstrained")
    ax.set(title="Fig. 13: ankle torque", xlabel="time (s)", ylabel="N m", xlim=(0, 2))
    ax.legend(fontsize=7)


def main():
    folder, out = sys.argv[1], sys.argv[2]
    fig, axes = plt.subplots(2, 4, figsize=(17, 8))
    fig8(folder, axes[0, :3])
    fig10(folder, axes[1, :2])
    fig12(folder, axes[1, 2])
    fig13(folder, axes[1, 3])
    axes[0, 3].plot([], [], "o-", color=RED, label="constraint-embedding ABA")
    axes[0, 3].plot([], [], "s--", color=BLUE, label="proximal and sparse (Pinocchio)")
    axes[0, 3].legend(loc="center")
    axes[0, 3].axis("off")
    for ax in axes.flat:
        if not ax.has_data() and ax is not axes[0, 3]:
            ax.axis("off")
        else:
            ax.grid(alpha=.3)
    fig.tight_layout()
    fig.savefig(out, dpi=110)
    print(f"[analyse] {sum(CHECKS)}/{len(CHECKS)} checks within the criterion; figure {out}")
    return 0 if CHECKS and all(CHECKS) else 1


if __name__ == "__main__":
    sys.exit(main())
