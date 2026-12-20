#!/usr/bin/env python3
"""Per run statistics of the SLAM features and their comparison across code
variants, from the CSV records Basalt writes under /ws/logs/slam/<run>.

Only numpy and the csv module are used, so the script runs where pandas and
scipy are absent. Every record is optional, a missing one leaves its metrics
blank, so runs of older code that write fewer records compare on what they
share.

Usage
    compare_variants.py --manifest runs.csv [--out table.md]
        runs.csv holds the columns label,run,log_dir, as written by
        run_replay_comparison.sh.
    compare_variants.py --since 2026-11-21 [--logs /ws/logs/slam]
        groups every run with ground truth and a take-off by code version,
        read from its config.json, and by take-off class.
"""

import argparse
from typing import Any
import csv
import json
import math
import os
import sys

import numpy as np


def read_csv(path):
    if not os.path.exists(path) or os.path.getsize(path) == 0:
        return None
    with open(path, newline="") as f:
        rows = list(csv.DictReader(f))
    return rows or None


def col(rows, name, cast=float):
    out = []
    for r in rows:
        v = r.get(name, "")
        try:
            out.append(cast(v))
        except (TypeError, ValueError):
            out.append(np.nan)
    return np.array(out, dtype=float)


def yaw(q):
    x, y, z, w = q.T
    return np.arctan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def up_in_body(q):
    x, y, z, w = q.T
    return np.stack([2 * (x * z - w * y), 2 * (y * z + w * x),
                     1 - 2 * (x * x + y * y)], axis=1)


def umeyama_scale(src, dst):
    mu_s, mu_d = src.mean(0), dst.mean(0)
    s, d = src - mu_s, dst - mu_d
    cov = d.T @ s / len(src)
    U, D, Vt = np.linalg.svd(cov)
    S = np.eye(3)
    if np.linalg.det(U) * np.linalg.det(Vt) < 0:
        S[2, 2] = -1
    var = (s ** 2).sum() / len(src)
    scale = np.trace(np.diag(D) @ S) / var if var > 0 else np.nan
    R = U @ S @ Vt
    t = mu_d - scale * R @ mu_s
    err = dst - (scale * (R @ src.T).T + t)
    return scale, float(np.sqrt((err ** 2).sum(1).mean()))


def run_metrics(d):
    """Returns a dict of scalar metrics for the run directory d, or None when
    it has no ground truth or no take-off."""
    gt = read_csv(os.path.join(d, "gt_eval.csv"))
    if not gt:
        return None
    gt = [r for r in gt if r.get("p_w_i_0", "") != "" and r.get("p_gt_0", "") != ""]
    if len(gt) < 100:
        return None
    t = col(gt, "t_ns") * 1e-9
    O = np.stack([col(gt, f"p_w_i_{k}") for k in range(3)], 1)
    G = np.stack([col(gt, f"p_gt_{k}") for k in range(3)], 1)
    qg = np.stack([col(gt, f"q_gt_{k}") for k in range(4)], 1)
    z0 = G[0, 2]
    up = np.nonzero(G[:, 2] - z0 > 0.5)[0]
    if len(up) == 0:
        return None
    T0 = t[up[0]]
    # Evaluation stops at a ground truth anomaly, a jump faster than 30 m/s
    # or a height more than 1 m below the start, which a crash or a simulator
    # reset produces.
    dz = np.linalg.norm(np.diff(G, axis=0), axis=1) / np.maximum(np.diff(t), 1e-3)
    bad = np.nonzero((dz > 30) | (G[1:, 2] - z0 < -1.0))[0]
    bad = bad[t[bad + 1] > T0]
    if len(bad):
        n = bad[0] + 1
        gt, t, O, G, qg = gt[:n], t[:n], O[:n], G[:n], qg[:n]
    x = t - T0
    tmax = x[-1]
    m: dict[str, Any] = {"t_end": float(x[-1]), "truncated": float(len(bad) > 0)}

    def idx(s):
        return int(np.argmin(np.abs(x - s)))

    def speed(P, i, h=2):
        j, k = max(i - h, 0), min(i + h, len(x) - 1)
        return np.linalg.norm(P[k] - P[j]) / max(x[k] - x[j], 1e-9)

    m["vz_gt_2s"] = float((G[idx(2.2), 2] - G[idx(1.8), 2]) / 0.4)
    m["class"] = ("fast" if m["vz_gt_2s"] > 3.5 else
                  "mid" if m["vz_gt_2s"] > 1.5 else "slow")

    # The window's own state, before Tmw.
    st = read_csv(os.path.join(d, "vio_state.csv"))
    W = qw = ba = None
    if st:
        sd = {r["t_ns"]: r for r in st}
        keep = [i for i, r in enumerate(gt) if r["t_ns"] in sd]
        if len(keep) > 100:
            rows = [sd[gt[i]["t_ns"]] for i in keep]
            W = np.full_like(O, np.nan)
            W[keep] = np.stack([col(rows, f"p_w_i_{k}") for k in range(3)], 1)
            qw = np.full((len(gt), 4), np.nan)
            qw[keep] = np.stack([col(rows, f"q_w_i_{k}") for k in range(4)], 1)
            ba = np.full(len(gt), np.nan)
            ba[keep] = col(rows, "ba_norm")

    def ratio(P, a, b):
        i, j = idx(a), idx(b)
        g = np.linalg.norm(G[j] - G[i])
        return float(np.linalg.norm(P[j] - P[i]) / g) if g > 0.05 else np.nan

    for a, b in [(-1, 2), (2, 5), (5, 10), (10, 20), (20, 40)]:
        m[f"R_out[{a},{b}]"] = ratio(O, a, b)
        if W is not None:
            m[f"R_win[{a},{b}]"] = ratio(W, a, b)

    fl = x >= -1
    eo = np.linalg.norm(O - G, axis=1)
    m["out_err_rms"] = float(np.sqrt(np.nanmean(eo[fl] ** 2)))
    m["out_err_max"] = float(np.nanmax(eo[fl]))
    m["out_err_end"] = float(eo[-1])
    w30 = (x >= -1) & (x <= 30)
    if w30.sum() > 50:
        s, rms = umeyama_scale(O[w30], G[w30])
        m["sim3_scale_30s"], m["sim3_rms_30s"] = float(s), rms
    if W is not None and qw is not None and ba is not None:
        ew = np.linalg.norm(W - G, axis=1)
        m["win_err_rms"] = float(np.sqrt(np.nanmean(ew[fl] ** 2)))
        m["win_err_max"] = float(np.nanmax(ew[fl]))
        m["out_over_win_rms"] = m["out_err_rms"] / max(m["win_err_rms"], 1e-9)
        dy = np.degrees(yaw(qw) - yaw(qg))
        dy = (dy - dy[0] + 180) % 360 - 180
        for s5 in (5, 15):
            if x[-1] > s5:
                m[f"win_yaw_err_{s5}s"] = float(dy[idx(s5)])
        tl = np.degrees(np.arccos(np.clip(
            (up_in_body(qw) * up_in_body(qg)).sum(1), -1, 1)))
        m["win_tilt_err_5s"] = float(tl[idx(5)])
        m["win_ba_max"] = float(np.nanmax(ba[fl]))
        # Window displacement over truth on 4 s intervals of real motion.
        rs = []
        for a in np.arange(0, x[-1] - 4, 4.0):
            r = ratio(W, a, a + 4)
            if np.isfinite(r) and np.linalg.norm(G[idx(a + 4)] - G[idx(a)]) > 2:
                rs.append(abs(math.log(r)))
        if rs:
            m["win_4s_abs_log_ratio_med"] = float(np.median(rs))

    # Stationary detection.
    sta = read_csv(os.path.join(d, "vio_stationary.csv"))
    if sta:
        ts = col(sta, "t_ns") * 1e-9 - T0
        f = col(sta, "is_stationary")
        ch = np.nonzero(np.diff(f) != 0)[0]
        m["flag_changes_before_T0"] = int(sum(ts[ch + 1] < 0))
        on = np.nonzero((f == 1) & (ts < 3))[0]
        if len(on):
            m["release_s"] = float(ts[on[-1]])
        m["ground_resets"] = int(sum((np.diff(f) < 0) & (ts[1:] < 0)))

    # Coarse phase and gravity scale period.
    dm = read_csv(os.path.join(d, "vio_delayed_marg.csv"))
    rel = m.get("release_s", -5)
    if dm:
        td = col(dm, "t_ns") * 1e-9 - T0
        inst = (col(dm, "coarse") == 1) & (col(dm, "installed") == 1) & (td > rel)
        if inst.any():
            m["first_coarse_after_release_s"] = float(td[inst][0] - rel)
            free = inst & (col(dm, "coarse_scale_free") == 1)
            if free.any():
                m["first_free_coarse_s"] = float(td[free][0])
            m["coarse_ba_max"] = float(np.nanmax(col(dm, "coarse_ba")[inst]))
            m["coarse_bg_max"] = float(np.nanmax(col(dm, "coarse_bg")[inst]))
            m["coarse_cost0_max"] = float(np.nanmax(col(dm, "coarse_cost0")[inst]))
        ended = (col(dm, "coarse_phase") == 0) & (td > rel)
        if ended.any():
            m["coarse_end_s"] = float(td[ended][0])
    gs = read_csv(os.path.join(d, "vio_gravity_scale.csv"))
    if gs:
        tg = col(gs, "t_ns") * 1e-9 - T0
        ev = col(gs, "swap_event")
        step = np.abs(col(gs, "sigma_step"))
        c5 = (ev == 5) & (tg > rel)
        if c5.any():
            m["coarse_applied_step_max"] = float(np.nanmax(step[c5]))
        e6 = np.nonzero(ev == 6)[0]
        if len(e6):
            m["first_delayed_step"] = float(col(gs, "sigma_step")[e6[0]])
        m["period_end_s"] = float(tg[-1])

    # Mapper scale agreement and load.
    lm = read_csv(os.path.join(d, "vio_local_map.csv"))
    if lm:
        tl = col(lm, "t_ns") * 1e-9 - T0
        pairs = col(lm, "pairs")
        gap = col(lm, "scale_gap")
        ms = col(lm, "map_speed")
        ok = (pairs >= 6) & (tl > 2) & (tl <= tmax)
        if ok.any():
            m["gap_abs_med"] = float(np.median(np.abs(gap[ok])))
            m["gap_within_0.05"] = float(np.mean(np.abs(gap[ok]) < 0.05))
            vg = np.array([speed(G, idx(s), 3) for s in tl[ok]])
            good = vg > 1.0
            if good.any():
                r = ms[ok][good] / vg[good]
                m["map_over_gt_med"] = float(np.median(r))
                m["map_abs_log_ratio_med"] = float(np.median(np.abs(np.log(np.clip(r, 1e-3, None)))))
    cy = read_csv(os.path.join(d, "map_cycle_timing.csv"))
    if cy:
        cy = [r for r in cy if float(r["t_ns"]) * 1e-9 - T0 <= tmax]
    if cy and len(cy) > 20:
        busy = col(cy, "total")[10:] - col(cy, "queue_wait")[10:]
        m["map_busy_ms_med"] = float(np.median(busy))
        m["map_busy_ms_p95"] = float(np.percentile(busy, 95))
        tc = col(cy, "t_ns") * 1e-9
        per = np.median(np.diff(tc)) * 1e3
        m["map_rt_load_med"] = float(np.median(busy) / per) if per > 0 else np.nan
    ing = read_csv(os.path.join(d, "vio_imu_ingest.csv"))
    if ing:
        m["sim_over_real"] = float(np.median(col(ing, "wall_rate_hz")) /
                                   np.median(col(ing, "stamp_rate_hz")))
    vt = read_csv(os.path.join(d, "vio_timing.csv"))
    if vt and "measure" in vt[0]:
        meas = col(vt, "measure")
        m["vio_measure_ms_med"] = float(np.nanmedian(meas))
        m["vio_measure_ms_p95"] = float(np.nanpercentile(meas, 95))

    # Tmw.
    dr = read_csv(os.path.join(d, "vio_global_map_drift.csv"))
    if dr:
        dr = [r for r in dr if float(r["t_ns"]) * 1e-9 - T0 <= tmax]
    if dr:
        tdr = col(dr, "t_ns") * 1e-9 - T0
        p = np.stack([col(dr, f"p_m_w_{k}") for k in range(3)], 1)
        pn = np.linalg.norm(p, axis=1)
        act = np.nonzero(pn > 0)[0]
        if len(act):
            m["tmw_start_s"] = float(tdr[act[0]])
            m["tmw_trans_max"] = float(np.nanmax(pn))
            m["tmw_trans_end"] = float(pn[-1])

    # Prior record, from Change 10 of stationary_warm_start.md.
    pr = read_csv(os.path.join(d, "vio_prior.csv"))
    if pr:
        pr = [r for r in pr if float(r["t_ns"]) * 1e-9 - T0 <= tmax]
    if pr:
        m["prior_full_cost_max"] = float(np.nanmax(col(pr, "cost_full")))
        m["prior_pose_dp_max"] = float(np.nanmax(col(pr, "pose_dp_max")))
    return m


def version_of(d):
    try:
        c = json.load(open(os.path.join(d, "config.json")))
    except (OSError, ValueError):
        return "unknown"
    c = c.get("value0", c)
    if "config.local_mapper_type" not in c:
        return "A_master"
    if "config.local_mapper_vi_vel_prior_std" in c:
        return "F_wt_mapper_gate"
    if "config.vio_gs_dm_coarse_converge_count" in c:
        return "E_wt_coarse_limits"
    if "config.vio_gs_dm_fold_settle_count" in c:
        return "B_VI_pre10"
    return "C_VI_post10"


# Metrics shown in the summary, grouped by feature.
SUMMARY = [
    ("Run", ["t_end", "truncated"]),
    ("Take-off detection", ["flag_changes_before_T0", "ground_resets", "release_s"]),
    ("Coarse phase", ["first_coarse_after_release_s", "first_free_coarse_s",
                      "coarse_applied_step_max", "coarse_end_s", "coarse_ba_max",
                      "coarse_bg_max", "coarse_cost0_max", "first_delayed_step",
                      "period_end_s"]),
    ("Window scale", ["R_win[-1,2]", "R_win[2,5]", "R_win[5,10]", "R_win[10,20]",
                      "win_4s_abs_log_ratio_med", "win_ba_max"]),
    ("Window attitude", ["win_yaw_err_5s", "win_yaw_err_15s", "win_tilt_err_5s"]),
    ("Window accuracy", ["win_err_rms", "win_err_max"]),
    ("Output accuracy", ["R_out[-1,2]", "R_out[2,5]", "R_out[5,10]", "R_out[10,20]",
                         "sim3_scale_30s", "sim3_rms_30s", "out_err_rms",
                         "out_err_max", "out_err_end", "out_over_win_rms"]),
    ("Local mapper", ["map_over_gt_med", "map_abs_log_ratio_med", "gap_abs_med",
                      "gap_within_0.05"]),
    ("Tmw", ["tmw_start_s", "tmw_trans_max", "tmw_trans_end"]),
    ("Compute", ["sim_over_real", "vio_measure_ms_med", "vio_measure_ms_p95",
                 "map_busy_ms_med", "map_busy_ms_p95", "map_rt_load_med"]),
    ("Prior", ["prior_full_cost_max", "prior_pose_dp_max"]),
]


def fmt(v):
    if v is None or (isinstance(v, float) and not np.isfinite(v)):
        return "–"
    a = abs(v)
    return f"{v:.3g}" if a < 1000 else f"{v:.0f}"


def summarise(groups):
    labels = sorted(groups)
    lines = ["| Feature | Metric | " + " | ".join(
        f"{l} (n={len(groups[l])})" for l in labels) + " |",
             "|---|---|" + "---|" * len(labels)]
    for feat, keys in SUMMARY:
        for k in keys:
            cells = []
            for l in labels:
                v = np.array([r[k] for r in groups[l] if k in r and r[k] is not None
                              and np.isfinite(r[k])], float)
                if len(v) == 0:
                    cells.append("–")
                elif len(v) == 1:
                    cells.append(fmt(v[0]))
                else:
                    cells.append(f"{fmt(np.median(v))} [{fmt(np.percentile(v, 25))}, "
                                 f"{fmt(np.percentile(v, 75))}]")
            lines.append(f"| {feat} | `{k}` | " + " | ".join(cells) + " |")
            feat = ""
    return "\n".join(lines)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--manifest")
    ap.add_argument("--since")
    ap.add_argument("--logs", default="/ws/logs/slam")
    ap.add_argument("--by-class", action="store_true")
    ap.add_argument("--out")
    ap.add_argument("--per-run")
    a = ap.parse_args()

    entries = []
    if a.manifest:
        for r in csv.DictReader(open(a.manifest)):
            entries.append((r["label"], r["log_dir"]))
    else:
        for name in sorted(os.listdir(a.logs)):
            d = os.path.join(a.logs, name)
            if os.path.isdir(d) and (not a.since or name >= a.since):
                entries.append((version_of(d), d))

    groups, per_run = {}, []
    for label, d in entries:
        m = run_metrics(d)
        if m is None:
            continue
        key = f"{label} {m['class']}" if a.by_class else label
        groups.setdefault(key, []).append(m)
        per_run.append((key, os.path.basename(d), m))

    table = ("Median and interquartile range per group, from "
             f"{sum(len(v) for v in groups.values())} runs.\n\n" + summarise(groups))
    print(table)
    if a.out:
        open(a.out, "w").write(table + "\n")
    if a.per_run:
        keys = sorted({k for _, _, m in per_run for k in m})
        with open(a.per_run, "w", newline="") as f:
            w = csv.writer(f)
            w.writerow(["group", "run"] + keys)
            for g, r, m in per_run:
                w.writerow([g, r] + [m.get(k, "") for k in keys])


if __name__ == "__main__":
    sys.exit(main())
