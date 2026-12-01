"""part2_analysis.py - Offline analysis & plotting for ECE 437 Final Project Part 2 (2a & 2b).

Usage:
    python part2_analysis.py 2a         -> analyze part2a_run30s.npz & part2a_temp100hz.npz
    python part2_analysis.py 2b         -> analyze actuator, 3 tracking trials, latency & error budget
    python part2_analysis.py all        -> run both
"""
import os
import sys
import numpy as np

try:
    import matplotlib
except ModuleNotFoundError:
    _p314 = r"C:\Program Files\Python314\python.exe"
    if os.path.exists(_p314) and os.path.normcase(sys.executable) != os.path.normcase(_p314):
        import subprocess
        raise SystemExit(subprocess.call([_p314, *sys.argv]))
    raise

if "MPLBACKEND" not in os.environ and not sys.stdout.isatty():
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from part2_system import SENSORS, TS_TICK_S

# Measured Midterm 2 I2C bus parameters (Midterm_part2/midterm_report2.tex)
BUS_MEAS = {
    0: {"name": "Bus 0 (ADT7420, HTS221, LPS35HW)", "r_pull_ohm": 10000.0, "tr_ns": 3454.49, "tf_ns": 7.03, "c_pf": 157.22, "c_std_pf": 2.15},
    1: {"name": "Bus 1 (AD7156, LSM303DLHC)",       "r_pull_ohm": 10000.0, "tr_ns": 3419.62, "tf_ns": 6.65, "c_pf": 155.63, "c_std_pf": 1.31},
}


def print_bus_spec_analysis(scl_khz=150.0):
    """Part 2a acceptance: compare actual SCL speed against I2C specification using measured t_r and C_bus."""
    print("\n" + "=" * 76)
    print(f"PART 2a I2C BUS SPECIFICATION ANALYSIS (Sequencer running at {scl_khz:.1f} kHz)")
    print("=" * 76)
    for b, m in BUS_MEAS.items():
        tau_us = m["r_pull_ohm"] * m["c_pf"] * 1e-12 * 1e6
        tr_30_70_ns = tau_us * np.log(7.0 / 3.0) * 1e3
        t_vih_us = tau_us * np.log(1.0 / (1.0 - 0.70))   # time to reach 0.7*Vdd (2.31 V)
        t_mid_us = tau_us * np.log(2.0)                  # time to reach 0.5*Vdd (1.65 V)
        t_scl_us = 1e3 / scl_khz
        t_high_us = 0.5 * t_scl_us
        t_tick_us = 0.25 * t_scl_us
        print(f"  {m['name']}:")
        print(f"    Measured R_pullup = {m['r_pull_ohm']/1e3:.2f} kOhm, C_bus = {m['c_pf']:.2f} +/- {m['c_std_pf']:.2f} pF, tau = {tau_us:.3f} us")
        print(f"    Measured t_r(10-90%) = {m['tr_ns']:.1f} ns  =>  t_r(30-70% I2C spec) = {tr_30_70_ns:.0f} ns")
        print(f"    I2C Spec Limits: Standard (<=100 kHz) t_r <= 1000 ns | Fast (<=400 kHz) t_r <= 300 ns")
        print(f"    Within spec at {scl_khz:.1f} kHz?  NO! ({tr_30_70_ns:.0f} ns is {tr_30_70_ns/300.0:.1f}x above Fast Mode 300 ns spec;")
        print(f"      even Standard Mode is exceeded, and theoretical F_max = 82.5 kHz Std / 187.8 kHz Fast).")
        print(f"    Why it works anyway at {scl_khz:.1f} kHz (T_SCL = {t_scl_us:.2f} us, t_high = {t_high_us:.2f} us, 1 FSM tick = {t_tick_us:.2f} us):")
        print(f"      1. Time to reach V_IH=0.7*Vdd is {t_vih_us:.2f} us (and 0.5*Vdd is {t_mid_us:.2f} us) — both fit inside")
        print(f"         the SDA setup window (1 low tick + 2 high ticks = {3*t_tick_us:.2f} us before sampling in State 2).")
        print(f"      2. Without a 15 pF scope probe attached, real C_bus drops to ~{m['c_pf']-15:.0f} pF (tau ~ {tau_us*(m['c_pf']-15)/m['c_pf']:.2f} us).")
        print(f"      3. Modern CMOS Schmitt inputs on these chips switch near ~0.55*Vdd with <50 ns setup/hold,")
        print(f"         matching our Midterm 2 empirical ACK ceiling of ~175 kHz (safe margin at {scl_khz:.1f} kHz).")


def analyze_2a(run_path=None, temp100_path=None, hist_sensor_id=5):
    """Analyze Part 2a 30-second simultaneous run + 100 Hz ADT7420 experiment."""
    run_path = run_path or os.path.join(HERE, "part2a_run30s.npz")
    temp100_path = temp100_path or os.path.join(HERE, "part2a_temp100hz.npz")

    if os.path.exists(run_path):
        d = np.load(run_path, allow_pickle=True)
        sids = d["sid"]
        seqs = d["seq"]
        flags = d["flags"]
        ts_s = d["ts"].astype(np.float64) * TS_TICK_S
        dt_run = float(d["duration_s"])
        cam_frames = int(d["cam_frames"])
        cam_fps = float(d["cam_fps"])
        dropped = int(d["seq_dropped"])
        scl_khz = float(d["scl_khz"]) if "scl_khz" in d.files else 150.0

        print("\n" + "=" * 76)
        print(f"PART 2a 30-SECOND RUN ANALYSIS ({dt_run:.2f} s, SCL = {scl_khz:.1f} kHz)")
        print("=" * 76)
        print(f"  Camera delivered : {cam_frames} frames in {dt_run:.2f} s = {cam_fps:.2f} fps  (target >= 350 fps)")
        print(f"  Telemetry FIFO   : {len(sids)} total records, dropped = {dropped}, total ACK/err flags != 0: {int((flags != 0).sum())}")
        print(f"  {'ID':>2s}  {'Sensor':15s}  {'Count':>6s}  {'Meas Hz':>8s}  {'Target Hz':>9s}  {'Err %':>7s}  {'Mean dt (ms)':>12s}  {'Jitter (us)':>11s}  {'ACK err':>7s}")
        print("  " + "-" * 86)

        all_ok = True
        hist_dts_ms = None
        for sid in range(7):
            mask = (sids == sid)
            t_i = ts_s[mask]
            n_i = len(t_i)
            err_i = int((flags[mask] != 0).sum())
            if n_i >= 2:
                dts = np.diff(t_i)
                mean_dt = float(dts.mean())
                jitter_us = float(dts.std() * 1e6)
                meas_hz = (n_i - 1) / (t_i[-1] - t_i[0])
            else:
                dts = np.array([])
                mean_dt = 0.0
                jitter_us = 0.0
                meas_hz = 0.0
            tgt = SENSORS[sid]["target_hz"] if sid < 6 else cam_fps
            pct = ((meas_hz - tgt) / tgt * 100.0) if tgt > 0 else 0.0
            if sid < 6 and (abs(pct) > 0.5 or err_i > 0):
                all_ok = False
            if sid == hist_sensor_id and len(dts) > 0:
                hist_dts_ms = dts * 1e3
            print(f"  {sid:2d}  {SENSORS[sid]['name']:15s}  {n_i:6d}  {meas_hz:8.3f}  {tgt:9.3f}  {pct:+6.3f}%  {mean_dt*1e3:12.4f}  {jitter_us:11.2f}  {err_i:7d}")

        print(f"  Verdict: {'ALL 6 SENSORS WITHIN 0.5% + ZERO ERRORS + CAMERA >= 350 FPS!' if (all_ok and dropped == 0 and cam_fps >= 350.0) else 'CHECK TARGETS ABOVE'}")

        # Plot 1: Consecutive-interval histogram of the chosen sensor (default: LSM303 accel 400 Hz)
        if hist_dts_ms is not None and len(hist_dts_ms) > 5:
            mu = float(hist_dts_ms.mean())
            sd_us = float(hist_dts_ms.std() * 1e3)
            fig, ax = plt.subplots(figsize=(7.5, 4.2))
            ax.hist(hist_dts_ms, bins=50, color="#2563eb", alpha=0.82, edgecolor="white")
            ax.axvline(mu, color="red", ls="--", lw=1.6, label=f"Mean = {mu:.4f} ms ({1000.0/mu:.2f} Hz)")
            ax.set_xlabel("Consecutive sample interval dt (ms)")
            ax.set_ylabel("Count")
            ax.set_title(f"{SENSORS[hist_sensor_id]['name']} Inter-Sample Interval Histogram (N={len(hist_dts_ms)}, jitter σ = {sd_us:.1f} µs)")
            ax.legend()
            ax.grid(alpha=0.25)
            fig.tight_layout()
            out_hist = os.path.join(HERE, "part2a_interval_hist.png")
            fig.savefig(out_hist, dpi=150)
            plt.close(fig)
            print(f"  Saved {out_hist}")

        # Plot 2: Common timeline raster (first 0.5 s) showing all 6 sensors + camera frame markers on one clock
        fig, ax = plt.subplots(figsize=(9, 4.2))
        t_win = 0.5
        t0 = ts_s[0] if len(ts_s) else 0.0
        colors = ["#dc2626", "#d97706", "#16a34a", "#0891b2", "#2563eb", "#7c3aed", "#111827"]
        for sid in range(7):
            t_i = ts_s[sids == sid] - t0
            t_i = t_i[(t_i >= 0) & (t_i <= t_win)]
            ax.eventplot([t_i * 1e3], lineoffsets=sid, linelengths=0.65, colors=colors[sid], linewidths=0.9)
        ax.set_yticks(range(7))
        ax.set_yticklabels([SENSORS[i]["name"] for i in range(7)])
        ax.set_xlabel("Common FPGA Hardware Timestamp (ms, first 500 ms window)")
        ax.set_title("Part 2a Common-Clock Timeline: Six I2C Sensors + LVDS Camera Frame Markers")
        ax.grid(axis="x", alpha=0.25)
        fig.tight_layout()
        out_tl = os.path.join(HERE, "part2a_timeline.png")
        fig.savefig(out_tl, dpi=150)
        plt.close(fig)
        print(f"  Saved {out_tl}")

        print_bus_spec_analysis(scl_khz=scl_khz)
    else:
        print(f"  (No {run_path} found yet — run Option [1] in part2_host.py)")

    if os.path.exists(temp100_path):
        d = np.load(temp100_path)
        t_s = d["ts"].astype(np.float64) * TS_TICK_S
        t_s = t_s - t_s[0]
        raw = d["raw"]
        temp_c = raw / 128.0
        changes = np.flatnonzero(np.diff(raw) != 0) + 1
        n_rep = int((np.diff(raw) == 0).sum())
        meas_hz = (len(t_s) - 1) / max(t_s[-1], 1e-6)
        step_dts_ms = np.diff(t_s[changes]) * 1e3 if len(changes) >= 2 else np.array([])
        print("\n" + "=" * 76)
        print("PART 2a ADT7420 100 Hz OVERSAMPLING EXPERIMENT")
        print("=" * 76)
        print(f"  Polled {len(raw)} samples in {t_s[-1]:.2f} s = {meas_hz:.2f} Hz")
        print(f"  Consecutive IDENTICAL readings: {n_rep} / {len(raw)-1} ({100.0*n_rep/max(1,len(raw)-1):.1f}%)")
        print(f"  Distinct value transitions:     {len(changes)}")
        if len(step_dts_ms) > 0:
            print(f"  Mean interval between real ADC updates: {step_dts_ms.mean():.1f} ms (ADT7420 conversion period = 240 ms)")
        print("  Explanation: The ADT7420 ADC only finishes one temperature conversion every ~240 ms (~4.17 Hz).")
        print("  Polling at 100 Hz (every 10 ms) simply re-reads the SAME latched temperature register ~24 times")
        print("  in a row (staircase plateaus) — zero new physical information is gained, only wasted bus traffic.")

        fig, ax = plt.subplots(figsize=(8, 3.8))
        ax.step(t_s, temp_c, where="post", lw=1.6, label="Polled at 100 Hz (10 ms interval)")
        if len(changes) > 0:
            ax.plot(t_s[changes], temp_c[changes], "ro", ms=4, label=f"Actual ADC updates ({len(changes)} steps, ~240 ms apart)")
        ax.set_xlabel("Time (s, common FPGA clock)")
        ax.set_ylabel("ADT7420 Temperature (°C)")
        ax.set_title("ADT7420 Polled at 100 Hz: Repeated-Value Staircase Plateaus (~24x oversampling)")
        ax.legend()
        ax.grid(alpha=0.25)
        fig.tight_layout()
        out_t100 = os.path.join(HERE, "part2a_temp100hz.png")
        fig.savefig(out_t100, dpi=150)
        plt.close(fig)
        print(f"  Saved {out_t100}")
    else:
        print(f"  (No {temp100_path} found yet — run Option [2] in part2_host.py)")


def analyze_2b():
    """Analyze Part 2b actuator characterization, 3 tracking trials, loop latency, and error budget."""
    act_path = os.path.join(HERE, "part2b_actuator.npz")
    lat_path = os.path.join(HERE, "part2b_latency.npz")

    print("\n" + "=" * 76)
    print("PART 2b ANALYSIS: ACTUATOR, TRACKING TRIALS, LOOP LATENCY & ERROR BUDGET")
    print("=" * 76)

    act_repeat_std_px = np.nan
    backlash_px = np.nan
    min_cmd_desc = "not yet measured"
    deg_per_px = np.nan
    deg_per_px_unc = np.nan

    # 1. Actuator characterization
    if os.path.exists(act_path):
        d = np.load(act_path, allow_pickle=True)
        duties = d["duty"]
        durs = d["dur_ms"]
        dirs = d["direction"]
        disps = d["disp_px"]
        is_rev = d["is_reversal"]
        accel_deg = d["accel_delta_deg"]
        pwm_hz = float(d["pwm_hz"])

        print(f"\n--- 1. Actuator Characterization (PWM = {pwm_hz:.0f} Hz) ---")
        conds = sorted(set(zip(dirs.tolist(), duties.tolist(), durs.tolist())))
        means_cw, stds_cw, labels_cw = [], [], []
        means_ccw, stds_ccw, labels_ccw = [], [], []
        detect_thresh = 1.5  # px reliably above stationary image shift noise
        reliable_cmds = []
        repeat_stds = []

        print(f"  {'Dir':>4s}  {'Duty':>4s}  {'Dur(ms)':>7s}  {'N':>2s}  {'Mean(px)':>9s}  {'Std(px)':>8s}  {'SameDir(px)':>11s}  {'Reversal(px)':>12s}")
        for dr, du, dm in conds:
            m = (dirs == dr) & (duties == du) & (np.isclose(durs, dm))
            vals = np.abs(disps[m])
            mu, sd = float(vals.mean()), float(vals.std(ddof=1)) if len(vals) > 1 else 0.0
            same_v = np.abs(disps[m & (~is_rev)])
            rev_v = np.abs(disps[m & is_rev])
            s_mu = float(same_v.mean()) if len(same_v) else np.nan
            r_mu = float(rev_v.mean()) if len(rev_v) else np.nan
            print(f"  {'CW' if dr==0 else 'CCW':>4s}  {du:4d}  {dm:7.1f}  {len(vals):2d}  {mu:9.2f}  {sd:8.2f}  {s_mu:11.2f}  {r_mu:12.2f}")
            if mu > detect_thresh and (mu - 2 * sd) > 0.5:
                reliable_cmds.append((du * dm, dr, du, dm, mu, sd))
                repeat_stds.append(sd)
            lbl = f"d{du}/{dm:.0f}ms"
            if dr == 0:
                means_cw.append(mu); stds_cw.append(sd); labels_cw.append(lbl)
            else:
                means_ccw.append(mu); stds_ccw.append(sd); labels_ccw.append(lbl)

        if reliable_cmds:
            reliable_cmds.sort()
            _, dr0, du0, dm0, mu0, sd0 = reliable_cmds[0]
            min_cmd_desc = f"duty={du0}/255 ({du0/255*100:.0f}%), dur={dm0:.1f} ms -> {mu0:.2f} +/- {sd0:.2f} px"
            act_repeat_std_px = float(np.median(repeat_stds))
        print(f"  Smallest reliably detectable command: {min_cmd_desc}")

        # Matched same-direction vs reversal difference (backlash / deadband)
        same_all = np.abs(disps[~is_rev])
        rev_all = np.abs(disps[is_rev])
        if len(same_all) and len(rev_all):
            backlash_px = float(max(0.0, same_all.mean() - rev_all.mean()))
            print(f"  Same-direction mean |disp| = {same_all.mean():.2f} px vs Reversal mean |disp| = {rev_all.mean():.2f} px => reversal deficit (backlash) = {backlash_px:.2f} px")

        # Accelerometer deg/px calibration if gravity rotated noticeably
        valid_acc = np.isfinite(accel_deg) & (np.abs(disps) > 3.0) & (np.abs(accel_deg) > 0.2)
        if valid_acc.sum() >= 3:
            ratios = np.abs(accel_deg[valid_acc]) / np.abs(disps[valid_acc])
            deg_per_px = float(ratios.mean())
            deg_per_px_unc = float(ratios.std(ddof=1) / np.sqrt(len(ratios)))
            print(f"  Accelerometer angle calibration: {deg_per_px:.4f} +/- {deg_per_px_unc:.4f} deg/px (N={valid_acc.sum()})")

        fig, ax = plt.subplots(figsize=(8.5, 4.2))
        x = np.arange(len(labels_cw))
        w = 0.36
        if len(means_cw):
            ax.bar(x - w / 2, means_cw, w, yerr=stds_cw, capsize=4, label="CW (dir=0)", color="#2563eb", alpha=0.85)
        if len(means_ccw) == len(means_cw):
            ax.bar(x + w / 2, means_ccw, w, yerr=stds_ccw, capsize=4, label="CCW (dir=1)", color="#dc2626", alpha=0.85)
        ax.axhline(detect_thresh, color="k", ls="--", lw=1.0, label=f"Detectability threshold ({detect_thresh} px)")
        ax.set_xticks(x)
        ax.set_xticklabels(labels_cw, rotation=20, ha="right")
        ax.set_ylabel("Settled Image Displacement |Δpx| (pixels)")
        ax.set_title(f"Part 2b Actuator Characterization (PWM = {pwm_hz:.0f} Hz, both directions)")
        ax.legend()
        ax.grid(axis="y", alpha=0.25)
        fig.tight_layout()
        out_act = os.path.join(HERE, "part2b_actuator.png")
        fig.savefig(out_act, dpi=150)
        plt.close(fig)
        print(f"  Saved {out_act}")
    else:
        print("  (No part2b_actuator.npz yet — run Option [5] in part2_host.py)")

    # 2. Tracking trials (stationary, moving_slow, moving_fast)
    trial_stats = {}
    print("\n--- 2. Closed-Loop Tracking Trials ---")
    for name in ("stationary", "moving_slow", "moving_fast"):
        p = os.path.join(HERE, f"part2b_trial_{name}.npz")
        if not os.path.exists(p):
            print(f"  {name:12s}: (not recorded yet — run Option [6] in part2_host.py)")
            continue
        d = np.load(p, allow_pickle=True)
        err = d["err_px"].astype(float)
        valid = d["valid"].astype(bool)
        t_s = d["ts_s"].astype(float)
        dur = float(d["duration_s"])
        trav = float(d["traversal_s"]) if "traversal_s" in d.files else np.nan
        cam_fps = float(d["cam_fps"]) if "cam_fps" in d.files else len(t_s) / max(dur, 1e-6)
        ctrl_hz = float(d["ctrl_hz"]) if "ctrl_hz" in d.files else len(t_s) / max(dur, 1e-6)

        v_err = err[valid]
        rms = float(np.sqrt(np.mean(v_err ** 2))) if len(v_err) else np.nan
        p95 = float(np.percentile(np.abs(v_err), 95)) if len(v_err) else np.nan
        loss = float(1.0 - valid.mean()) * 100.0
        jitter = float(np.std(v_err)) if len(v_err) else np.nan
        trial_stats[name] = {"rms": rms, "p95": p95, "loss": loss, "jitter": jitter, "dur": dur, "trav": trav, "t_s": t_s - t_s[0], "err": err, "valid": valid}
        deg_str = f" ({rms*deg_per_px:.2f} deg)" if np.isfinite(deg_per_px) else ""
        print(f"  {name:12s}: dur={dur:5.2f}s trav={trav:5.2f}s | RMS={rms:6.2f} px{deg_str} | P95={p95:6.2f} px | "
              f"loss={loss:4.1f}% | cam={cam_fps:5.1f} fps, ctrl={ctrl_hz:5.1f} Hz")

    if trial_stats:
        fig, axes = plt.subplots(len(trial_stats), 1, figsize=(9, 2.8 * len(trial_stats)), sharex=False)
        if len(trial_stats) == 1:
            axes = [axes]
        for ax, (name, st) in zip(axes, trial_stats.items()):
            v = st["valid"]
            ax.plot(st["t_s"][v], st["err"][v], "-", lw=1.1, label=f"{name}: RMS={st['rms']:.1f} px, P95={st['p95']:.1f} px, loss={st['loss']:.1f}%")
            ax.axhline(0, color="k", ls="--", lw=0.8)
            ax.set_ylabel("Error (px)")
            ax.set_xlabel("Time (s)")
            ax.legend(loc="upper right")
            ax.grid(alpha=0.25)
        fig.suptitle("Part 2b Closed-Loop Tracking Error Along Controlled Axis")
        fig.tight_layout()
        out_tr = os.path.join(HERE, "part2b_tracking.png")
        fig.savefig(out_tr, dpi=150)
        plt.close(fig)
        print(f"  Saved {out_tr}")

    # 3. Loop Latency
    lat_total_ms = np.nan
    if os.path.exists(lat_path):
        d = np.load(lat_path)
        dt1_ms = d["dt_frame_to_cmd_ms"]
        dt2_ms = d["dt_cmd_to_motion_ms"]
        dt_sum = dt1_ms + dt2_ms
        thresh = float(d["motion_thresh_px"])
        lat_total_ms = float(dt_sum.mean())
        print("\n--- 3. Loop Latency Measurement (Hardware Common Clock, 158.7 ns tick) ---")
        print(f"  Trials N = {len(dt_sum)}, motion detection threshold = {thresh:.2f} px")
        print(f"  Frame -> Applied Motor Cmd (dt1): {dt1_ms.mean():.2f} +/- {dt1_ms.std():.2f} ms")
        print(f"  Motor Cmd -> First Motion  (dt2): {dt2_ms.mean():.2f} +/- {dt2_ms.std():.2f} ms")
        print(f"  Total Loop Latency    (dt1+dt2):  {dt_sum.mean():.2f} +/- {dt_sum.std():.2f} ms")

        fig, ax = plt.subplots(figsize=(7.5, 4.0))
        idx = np.arange(1, len(dt_sum) + 1)
        ax.bar(idx, dt1_ms, label=f"Frame -> Cmd ({dt1_ms.mean():.1f} +/- {dt1_ms.std():.1f} ms)", color="#2563eb")
        ax.bar(idx, dt2_ms, bottom=dt1_ms, label=f"Cmd -> Motion ({dt2_ms.mean():.1f} +/- {dt2_ms.std():.1f} ms)", color="#f59e0b")
        ax.set_xlabel("Step Trial #")
        ax.set_ylabel("Latency (ms)")
        ax.set_title(f"Part 2b Loop Latency Breakdown (Total = {dt_sum.mean():.1f} +/- {dt_sum.std():.1f} ms)")
        ax.legend()
        ax.grid(axis="y", alpha=0.25)
        fig.tight_layout()
        out_lat = os.path.join(HERE, "part2b_latency.png")
        fig.savefig(out_lat, dpi=150)
        plt.close(fig)
        print(f"  Saved {out_lat}")
    else:
        print("\n  (No part2b_latency.npz yet — run Option [7] in part2_host.py)")

    # 4. Pixel Error Budget Summary
    print("\n--- 4. Measured Pixel Error Budget ---")
    stat_jitter = trial_stats["stationary"]["jitter"] if "stationary" in trial_stats else np.nan
    print(f"  (a) Stationary centroid jitter : {stat_jitter:.2f} px")
    print(f"  (b) Actuator repeat spread     : {act_repeat_std_px:.2f} px  (min reliable cmd: {min_cmd_desc})")
    print(f"  (c) Reversal backlash deficit  : {backlash_px:.2f} px")
    if np.isfinite(lat_total_ms):
        for name in ("moving_slow", "moving_fast"):
            if name in trial_stats and np.isfinite(trial_stats[name]["trav"]) and trial_stats[name]["trav"] > 0:
                # Fixed-camera target image speed estimate: full-frame span (~400 px mark-to-mark) / traversal time
                v_px_s = 400.0 / trial_stats[name]["trav"]
                lag_px = v_px_s * (lat_total_ms * 1e-3)
                budget_rss = np.sqrt(np.nan_to_num(stat_jitter) ** 2 + np.nan_to_num(act_repeat_std_px) ** 2 + lag_px ** 2)
                print(f"  (d) {name:11s} lag est    : v~{v_px_s:.0f} px/s * {lat_total_ms:.1f} ms = {lag_px:.1f} px  "
                      f"(RSS budget ~ {budget_rss:.1f} px vs measured RMS = {trial_stats[name]['rms']:.1f} px)")


if __name__ == "__main__":
    mode = sys.argv[1].lower() if len(sys.argv) > 1 else "all"
    if mode in ("2a", "all"):
        analyze_2a()
    if mode in ("2b", "all"):
        analyze_2b()
