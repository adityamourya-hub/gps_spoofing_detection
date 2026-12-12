#!/usr/bin/env python3
"""Offline demo of the IMU-vs-GPS spoof detector (no ROS, no PX4).

What is real here
  * the detector: drone_spoof_detection.dead_reckoning.SpoofDetector with the values in
    config/detector.yaml (k_sigma 4, consecutive 3, accel_sigma 0.10 m/s^2, window 5 s ...)
  * the attacks: drone_spoof_detection.attacks.attack_offset with the injector defaults
    (start after 60 s, push east, jump 50 m, ramp 2 m/s, drag 1 m/s^2, velocity spoofed too)
  * the flight shape: the 40 m box at up to 6 m/s that mission.py flies in PX4 SITL

What is synthetic (this is NOT PX4 SITL + Gazebo)
  * the vehicle motion and sensors: 200 Hz IMU with a constant bias (0.03, -0.02) m/s^2 and
    0.05 m/s^2 white noise, 10 Hz GPS with 0.3 m / 0.05 m/s noise, the same error model as
    test/test_detector.py

Usage:  python3 demo/spoof_sim.py --out docs/demo
"""
import argparse
import math
import os
import random
import sys

import matplotlib
matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
sys.path.insert(0, os.path.join(ROOT, "drone_ws/src/drone_spoof_detection"))
from drone_spoof_detection.attacks import attack_offset  # noqa: E402
from drone_spoof_detection.dead_reckoning import DetectorConfig, SpoofDetector, Status  # noqa: E402

IMU_HZ, GPS_HZ = 200, 10
INJ = dict(start_after_s=60.0, direction_deg=90.0, jump_m=50.0, ramp_speed_ms=2.0, drag_accel_ms2=1.0)
CFG = DetectorConfig(window_s=5.0, gps_pos_sigma_m=0.5, gps_vel_sigma_ms=0.1, accel_sigma_ms2=0.10,
                     k_sigma=4.0, consecutive=3, jump_threshold_m=10.0)


def box_trajectory(side=40.0, vmax=6.0, amax=1.5, laps=2, dt=1.0 / IMU_HZ):
    """Stop-and-go box flight like mission.py: accelerate, cruise, brake at every corner."""
    corners = [(0, 0), (side, 0), (side, side), (0, side), (0, 0)] * laps
    pts = []
    for (n0, e0), (n1, e1) in zip(corners, corners[1:]):
        if (n0, e0) == (n1, e1):
            continue
        L = math.hypot(n1 - n0, e1 - e0)
        un, ue = (n1 - n0) / L, (e1 - e0) / L
        ta = vmax / amax
        da = 0.5 * amax * ta * ta
        tc = (L - 2 * da) / vmax
        T = 2 * ta + tc
        for k in range(int(T / dt)):
            t = k * dt
            if t < ta:
                s, v, a = 0.5 * amax * t * t, amax * t, amax
            elif t < ta + tc:
                s, v, a = da + vmax * (t - ta), vmax, 0.0
            else:
                tt = t - ta - tc
                s, v, a = da + vmax * tc + vmax * tt - 0.5 * amax * tt * tt, vmax - amax * tt, -amax
            pts.append((n0 + un * s, e0 + ue * s, un * v, ue * v, un * a, ue * a))
        pts += [(n1, e1, 0.0, 0.0, 0.0, 0.0)] * int(2.0 / dt)   # 2 s hover at the corner
    return np.array(pts)


def run(profile, traj, seed=3, drag_accel=None):
    rng = random.Random(seed)
    det = SpoofDetector(CFG)
    p = dict(INJ)
    if drag_accel is not None:
        p["drag_accel_ms2"] = drag_accel
    bias = (0.03, -0.02)
    th = math.radians(p["direction_deg"])
    dn_dir, de_dir = math.cos(th), math.sin(th)
    log = []
    for i, (n, e, vn, ve, an, ae) in enumerate(traj):
        t = i / IMU_HZ
        det.on_imu(t, [an + bias[0] + rng.gauss(0, 0.05), ae + bias[1] + rng.gauss(0, 0.05), 0.0])
        if i % (IMU_HZ // GPS_HZ):
            continue
        off, offv = attack_offset(profile, t - p["start_after_s"], p)
        gn = n + rng.gauss(0, 0.3) + off * dn_dir
        ge = e + rng.gauss(0, 0.3) + off * de_dir
        gvn = vn + rng.gauss(0, 0.05) + offv * dn_dir
        gve = ve + rng.gauss(0, 0.05) + offv * de_dir
        out = det.on_gps(t, [gn, ge, -15.0], [gvn, gve, 0.0], eph_m=0.5)
        log.append((t, n, e, gn, ge, off, out.z, out.status.value, out.reason))
    return log, det


def first_alarm(log):
    for row in log:
        if row[7] == Status.SPOOFED.value:
            return row
    return None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=os.path.join(ROOT, "docs/demo"))
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)
    traj = box_trajectory()
    T = len(traj) / IMU_HZ
    print(f"flight: 40 m box x2 laps at <= 6 m/s, {T:.0f} s, IMU {IMU_HZ} Hz, GPS {GPS_HZ} Hz; attack starts at t = 60 s")
    print(f"detector: k_sigma={CFG.k_sigma} consecutive={CFG.consecutive} accel_sigma={CFG.accel_sigma_ms2} m/s^2 window={CFG.window_s} s")
    print("-" * 96)
    runs = {}
    for prof in ["none", "jump", "ramp", "drag"]:
        log, det = run(prof, traj)
        runs[prof] = log
        al = first_alarm(log)
        if al is None:
            print(f"{prof:5s}  no alarm in {T:.0f} s of flight   (max z = {max(r[6] for r in log if r[0] > 1):.2f})")
        else:
            print(f"{prof:5s}  SPOOFED at t = {al[0]:6.1f} s  ({al[0] - 60:5.1f} s after attack start, fake offset {al[5]:5.1f} m)  {al[8]}")

    # ---- figure 1: tracks + z(t) for each attack
    fig, axs = plt.subplots(2, 4, figsize=(17, 7.6), gridspec_kw={"height_ratios": [1.25, 1]})
    for j, prof in enumerate(["none", "jump", "ramp", "drag"]):
        log = np.array([r[:7] for r in runs[prof]], dtype=float)
        st = [r[7] for r in runs[prof]]
        al = first_alarm(runs[prof])
        ax = axs[0, j]
        cut = log[:, 0] <= (al[0] + 8 if al else T)
        ax.plot(log[cut, 2], log[cut, 1], color="#2b6cb0", lw=2, label="true path")
        ax.plot(log[cut, 4], log[cut, 3], color="#e53e3e", lw=1, alpha=0.8, label="GPS reports")
        if al:
            ax.plot(al[4], al[3], "X", ms=13, color="black", label=f"alarm t={al[0]:.1f}s")
        ax.set_title(f"attack: {prof}", fontsize=12, loc="left")
        ax.set_xlabel("east (m)"); ax.set_aspect("equal"); ax.grid(alpha=0.3)
        if j == 0:
            ax.set_ylabel("north (m)")
        ax.legend(fontsize=8, loc="lower right")
        ax = axs[1, j]
        ax.semilogy(log[:, 0], np.maximum(log[:, 6], 1e-2), color="#4a5568", lw=0.9)
        ax.axhline(CFG.k_sigma, color="#e53e3e", ls="--", lw=1, label="k = 4 threshold")
        ax.axvline(60, color="#dd6b20", ls=":", lw=1.2, label="attack starts")
        if al:
            ax.axvline(al[0], color="black", lw=1.2, label="SPOOFED")
        sus = [r[0] for r in runs[prof] if r[7] == "SUSPECT"]
        ax.plot(sus, [CFG.k_sigma * 1.4] * len(sus), "|", color="#d69e2e", ms=6)
        ax.set_xlim(40, min(T, (al[0] + 15) if al else T)); ax.set_ylim(1e-2, 1e3)
        ax.set_xlabel("time (s)"); ax.grid(alpha=0.3, which="both")
        if j == 0:
            ax.set_ylabel("normalised residual z")
        ax.legend(fontsize=8, loc="upper left")
    fig.suptitle("SpoofDetector on a simulated 40 m box flight: GPS is attacked at t = 60 s, IMU is not", fontsize=13, x=0.01, ha="left")
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "attacks_overview.png"), dpi=110)

    # ---- figure 2: detection latency vs drag acceleration (the fundamental limit)
    accs = [0.1, 0.15, 0.2, 0.3, 0.4, 0.6, 0.8, 1.0, 1.5, 2.0]
    lat, offs = [], []
    print("-" * 96)
    print("drag-off sweep (time from attack start to alarm, 5 seeds each):")
    for acc in accs:
        ls, os_ = [], []
        for s in range(5):
            log, _ = run("drag", traj, seed=10 + s, drag_accel=acc)
            al = first_alarm(log)
            ls.append(al[0] - 60 if al else np.nan)
            os_.append(al[5] if al else np.nan)
        lat.append(ls); offs.append(os_)
        nd = int(np.sum(~np.isnan(ls)))
        if nd == 0:
            print(f"  drag {acc:4.2f} m/s^2 : NOT detected in the remaining {T - 60:.0f} s of flight (0/5 seeds)")
        else:
            print(f"  drag {acc:4.2f} m/s^2 : latency {np.nanmedian(ls):5.1f} s, offset at alarm {np.nanmedian(os_):5.1f} m, "
                  f"detected {nd}/5")
    fig, ax = plt.subplots(1, 2, figsize=(12, 4.2))
    lat, offs = np.array(lat), np.array(offs)
    det_ok = ~np.all(np.isnan(lat), 1)
    med_lat = np.array([np.nanmedian(r) if ok else np.nan for r, ok in zip(lat, det_ok)])
    med_off = np.array([np.nanmedian(r) if ok else np.nan for r, ok in zip(offs, det_ok)])
    accs = np.array(accs)
    ax[0].plot(accs[det_ok], med_lat[det_ok], "o-", color="#2b6cb0", label="detected")
    ax[0].plot(accs[~det_ok], [T - 60] * int((~det_ok).sum()), "x", ms=10, mew=2, color="#a0aec0",
               label=f"missed for the rest of the flight ({T - 60:.0f} s)")
    ax[0].set_xscale("log"); ax[0].set_xlabel("drag-off acceleration (m/s²)"); ax[0].set_ylabel("time to alarm (s)")
    ax[0].axvline(CFG.k_sigma * CFG.accel_sigma_ms2, color="#e53e3e", ls="--", lw=1, label="k·σ_acc = 0.4 m/s²")
    ax[0].grid(alpha=0.3, which="both"); ax[0].legend(fontsize=8)
    ax[1].plot(accs[det_ok], med_off[det_ok], "o-", color="#c05621")
    ax[1].set_xscale("log"); ax[1].set_xlabel("drag-off acceleration (m/s²)"); ax[1].set_ylabel("fake offset when alarm fires (m)")
    ax[1].axvline(CFG.k_sigma * CFG.accel_sigma_ms2, color="#e53e3e", ls="--", lw=1)
    ax[1].grid(alpha=0.3, which="both")
    fig.suptitle("Drag-off attacks gentler than k·σ_acc look like IMU drift: the documented detection floor (median of 5 seeds)", x=0.01, ha="left", fontsize=11)
    fig.tight_layout()
    fig.savefig(os.path.join(a.out, "drag_sweep.png"), dpi=110)

    # ---- animation of the default drag attack
    log = runs["drag"]
    al = first_alarm(log)
    t_end = al[0] + 6
    frames_t = np.arange(52, t_end, 0.25)
    arr = np.array([r[:7] for r in log], dtype=float)
    from PIL import Image
    imgs = []
    fig, ax = plt.subplots(figsize=(7.0, 5.4), dpi=90)
    for tf in frames_t:
        ax.clear()
        k = np.nonzero(arr[:, 0] <= tf)[0][-1]
        m = (arr[:, 0] <= tf) & (arr[:, 0] >= 45)
        status = log[k][7]
        ax.plot(arr[m, 2], arr[m, 1], color="#2b6cb0", lw=2, label="true path (what the IMU feels)")
        ax.plot(arr[m, 4], arr[m, 3], color="#e53e3e", lw=1.2, label="GPS-reported path")
        ax.plot(arr[k, 2], arr[k, 1], "o", color="#2b6cb0", ms=10)
        ax.plot(arr[k, 4], arr[k, 3], "o", color="#e53e3e", ms=8)
        col = {"OK": "#2f855a", "SUSPECT": "#d69e2e", "SPOOFED": "#c53030"}.get(status, "#4a5568")
        ax.text(0.40, 0.62, f"t = {tf:5.1f} s   {status}", transform=ax.transAxes, fontsize=14, va="top",
                color="white", bbox=dict(boxstyle="round", fc=col, ec="none"))
        ax.text(0.40, 0.50, f"z = {arr[k, 6]:.1f}  (alarm when z > 4 for 3 fixes)\nfake offset {arr[k, 5]:.1f} m east",
                transform=ax.transAxes, fontsize=10, va="top")
        ax.set_xlim(-8, 52); ax.set_ylim(8, 50); ax.set_aspect("equal"); ax.grid(alpha=0.3)
        ax.set_xlabel("east (m)"); ax.set_ylabel("north (m)")
        ax.set_title("drag-off attack (1 m/s², from t = 60 s)", loc="left", fontsize=11)
        ax.legend(loc="lower right", fontsize=8)
        fig.tight_layout()
        fig.canvas.draw()
        imgs.append(Image.fromarray(np.asarray(fig.canvas.buffer_rgba())[..., :3].copy()))
    imgs += [imgs[-1]] * 10
    imgs[0].save(os.path.join(a.out, "drag_attack.gif"), save_all=True, append_images=imgs[1:], duration=110, loop=0)
    print("-" * 96)
    print(f"wrote attacks_overview.png, drag_sweep.png, drag_attack.gif ({len(imgs)} frames) -> {a.out}")


if __name__ == "__main__":
    main()
