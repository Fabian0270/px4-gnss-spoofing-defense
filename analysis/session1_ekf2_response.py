"""Session 1: how EKF2 responds to the simulated spoofing attacks.

Reads the hover-test logs written by scripts/spoof_hover_test.sh
(logs/session1/<mode>_<rate>_r<ramp>.ulg) and produces
  results/session1_ekf2_response.png   true position error + GNSS test ratios over time
  results/session1_ekf2_response.md    per-run metrics table

Usage: python3 analysis/session1_ekf2_response.py [log_dir]
"""
import re
import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from pyulog import ULog  # noqa: E402

REPO = Path(__file__).resolve().parents[1]
LOG_DIR = Path(sys.argv[1]) if len(sys.argv) > 1 else REPO / "logs" / "session1"
OUT_PNG = REPO / "results" / "session1_ekf2_response.png"
OUT_MD = REPO / "results" / "session1_ekf2_response.md"

# Reference categorical palette (slots 1-3), fixed order by drift rate
RATE_COLORS = {0.1: "#257de0", 0.5: "#f47230", 2.0: "#00b894"}
TEXT, TEXT2, GRID = "#191919", "#666666", "#e6e6e6"

PANELS = [  # (mode, ramp) -> panel title
    ("naive", 0, "Naive attacker (position only)"),
    ("consistent", 0, "Consistent attacker, no ramp"),
    ("consistent", 30, "Consistent attacker, 30 s ramp"),
]


def topic(ulog, name, instance=0):
    for d in ulog.data_list:
        if d.name == name and d.multi_id == instance:
            return d.data
    raise KeyError(name)


def interp(src, key, ts):
    return np.interp(ts, src["timestamp"], src[key])


def analyse(path):
    m = re.match(r"(naive|consistent)_(\d+)p(\d+)_r(\d+)$", path.stem)
    mode, rate, ramp = m.group(1), float(f"{m.group(2)}.{m.group(3)}"), int(m.group(4))
    u = ULog(str(path))
    sp = topic(u, "gnss_spoof_status")
    active = sp["active"].astype(bool)
    t0, t1 = sp["timestamp"][active][0], sp["timestamp"][active][-1]

    # True vs estimated horizontal position (local frames; remove the small
    # constant offset between the EKF and ground-truth origins measured before the attack)
    est, gt = topic(u, "vehicle_local_position"), topic(u, "vehicle_local_position_groundtruth")
    ts = np.arange(t0 - 10e6, t1, 0.2e6)
    dx = interp(est, "x", ts) - interp(gt, "x", ts)
    dy = interp(est, "y", ts) - interp(gt, "y", ts)
    pre = ts < t0
    err = np.hypot(dx - dx[pre].mean(), dy - dy[pre].mean())
    spoof_off = np.hypot(interp(sp, "offset_n_m", ts), interp(sp, "offset_e_m", ts))

    def during(d):
        return (d["timestamp"] >= t0) & (d["timestamp"] <= t1)

    pos, vel = topic(u, "estimator_aid_src_gnss_pos"), topic(u, "estimator_aid_src_gnss_vel")
    mp, mv = during(pos), during(vel)
    pos_tr = np.maximum(pos["test_ratio[0]"], pos["test_ratio[1]"])
    vel_tr = np.maximum.reduce([vel[f"test_ratio[{i}]"] for i in range(3)])

    lp = topic(u, "vehicle_local_position")
    ml = during(lp)
    resets = int(lp["xy_reset_counter"][ml].max() - lp["xy_reset_counter"][ml].min())

    flags = topic(u, "estimator_status_flags")
    # flags are published on change: take the state at attack start plus all changes during it
    k = (flags["timestamp"] <= t0)
    idx = np.concatenate([np.where(k)[0][-1:], np.where(during(flags))[0]])
    gnss_pos_dropped = bool((flags["cs_gnss_pos"][idx] == 0).any())

    status = topic(u, "vehicle_status")
    nav_states = sorted(set(status["nav_state"][during(status)].tolist()))
    failsafe = bool(status["failsafe"][during(status)].any())

    return dict(
        mode=mode, rate=rate, ramp=ramp,
        t=(ts - t0) / 1e6, err=err, spoof_off=spoof_off,
        tr_t=(pos["timestamp"][mp] - t0) / 1e6, pos_tr=pos_tr[mp],
        pos_rej=100 * pos["innovation_rejected"][mp].mean(),
        vel_rej=100 * vel["innovation_rejected"][mv].mean(),
        pos_tr_max=pos_tr[mp].max(), vel_tr_max=vel_tr[mv].max(),
        err_end=err[-1], off_end=spoof_off[-1], resets=resets,
        gnss_pos_dropped=gnss_pos_dropped, failsafe=failsafe, nav_states=nav_states,
        dur=(t1 - t0) / 1e6,
    )


def style(ax):
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    for s in ("left", "bottom"):
        ax.spines[s].set_color(TEXT2)
    ax.tick_params(colors=TEXT2, labelsize=8)
    ax.grid(True, color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)


def plot(runs):
    fig, axes = plt.subplots(2, 3, figsize=(13, 7), sharex=True)
    fig.patch.set_facecolor("white")
    for ax in axes[0, 1:]:
        ax.sharey(axes[0, 0])  # same error scale in every panel, so they compare directly
    for col, (mode, ramp, title) in enumerate(PANELS):
        ax_err, ax_tr = axes[0, col], axes[1, col]
        for ax in (ax_err, ax_tr):
            style(ax)
        ax_err.set_title(title, color=TEXT, fontsize=10, loc="left")
        for r in sorted((r for r in runs if r["mode"] == mode and r["ramp"] == ramp), key=lambda r: r["rate"]):
            c = RATE_COLORS[r["rate"]]
            ax_err.plot(r["t"], r["err"], color=c, linewidth=2, label=f'{r["rate"]:g} m/s')
            ax_err.annotate(f'{r["rate"]:g} m/s', (r["t"][-1], r["err"][-1]), xytext=(4, 0),
                            textcoords="offset points", va="center", fontsize=8, color=TEXT)
            ax_tr.plot(r["tr_t"], np.clip(r["pos_tr"], 1e-5, None), color=c, linewidth=1.2)
        ax_tr.axhline(1.0, color=TEXT2, linewidth=1, linestyle="--")
        ax_tr.set_yscale("log")
        ax_tr.set_ylim(1e-5, 1e3)
        if col == 0:
            ax_tr.text(0, 1.6, "gate (rejected above)", fontsize=8, color=TEXT2)
            ax_err.set_ylabel("True position error (m)\n(estimate vs. ground truth)", color=TEXT, fontsize=9)
            ax_tr.set_ylabel("GNSS position test ratio\n(log scale)", color=TEXT, fontsize=9)
        ax_tr.set_xlabel("Time since attack start (s)", color=TEXT, fontsize=9)
        ax_err.set_xlim(-10, 100)
    handles, labels = axes[0, 2].get_legend_handles_labels()
    fig.legend(handles, labels, title="Drift rate", loc="upper right", frameon=False, fontsize=9, title_fontsize=9)
    fig.suptitle("EKF2 under simulated GNSS spoofing (hover, PX4 v1.18.0 SITL)", x=0.01, ha="left",
                 color=TEXT, fontsize=12)
    fig.tight_layout(rect=(0, 0, 0.93, 0.96))
    OUT_PNG.parent.mkdir(exist_ok=True)
    fig.savefig(OUT_PNG, dpi=130)


def table(runs):
    lines = [
        "| Attacker | Rate (m/s) | Ramp (s) | Attack (s) | GNSS pos rejected | GNSS vel rejected | Max pos test ratio | "
        "Max vel test ratio | EKF pos resets | GNSS pos fusion stopped | Failsafe | Spoof offset at end (m) | "
        "True error at end (m) |",
        "|---|---|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for r in sorted(runs, key=lambda r: (r["mode"] != "naive", r["ramp"], r["rate"])):
        lines.append(
            f'| {r["mode"]} | {r["rate"]:g} | {r["ramp"]} | {r["dur"]:.0f} | {r["pos_rej"]:.1f}% | {r["vel_rej"]:.1f}% | '
            f'{r["pos_tr_max"]:.3g} | {r["vel_tr_max"]:.3g} | {r["resets"]} | {"yes" if r["gnss_pos_dropped"] else "no"} | '
            f'{"yes" if r["failsafe"] else "no"} | {r["off_end"]:.1f} | {r["err_end"]:.1f} |')
    OUT_MD.write_text(
        "# Session 1: EKF2 response to simulated spoofing (hover)\n\n"
        "Generated by `analysis/session1_ekf2_response.py` from `scripts/spoof_hover_test.sh` logs.\n"
        "Test ratio > 1 means the sample is rejected by EKF2's innovation gate.\n\n"
        f"![EKF2 response to simulated GNSS spoofing]({OUT_PNG.name})\n\n" + "\n".join(lines) + "\n")
    print("\n".join(lines))


if __name__ == "__main__":
    logs = sorted(LOG_DIR.glob("*.ulg"))
    runs = [analyse(p) for p in logs if re.match(r"(naive|consistent)_\d+p\d+_r\d+$", p.stem)]
    print(f"{len(runs)} runs from {LOG_DIR}")
    table(runs)
    plot(runs)
    print(f"wrote {OUT_PNG.relative_to(REPO)} and {OUT_MD.relative_to(REPO)}")
