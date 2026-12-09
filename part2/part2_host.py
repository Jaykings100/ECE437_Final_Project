"""part2_host.py - Interactive menu & CLI for ECE 437 Final Project Part 2: The System.

Usage:
    python part2_host.py                  -> interactive menu
    python part2_host.py run30s           -> Part 2a: 30 s simultaneous 6-sensor + >=350 fps camera run
    python part2_host.py temp100          -> Part 2a: 100 Hz ADT7420 oversampling experiment
    python part2_host.py live2a [sec] [ms] -> Part 2a: live camera video + 6-sensor dashboard
    python part2_host.py bus              -> Part 2a: I2C bus rise-time/capacitance spec analysis
    python part2_host.py actuator         -> Part 2b: repeatable PWM burst & backlash characterization
    python part2_host.py repeat           -> Part 2b: run one single repeatable PWM burst command
    python part2_host.py track [trial]    -> Part 2b: closed-loop bright-target tracking + live display
    python part2_host.py latency          -> Part 2b: common-clock loop latency measurement
    python part2_host.py analyze          -> run offline Part 2a & 2b analysis + plots
"""
import argparse
import os
import sys
import time
import math
import threading
from collections import deque

import numpy as np

import matplotlib
if "MPLBACKEND" not in os.environ and not sys.stdout.isatty():
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))

from part2_system import Part2System, SENSORS, TS_TICK_S, OK_CLK_HZ
from part2_analysis import analyze_2a, analyze_2b, print_bus_spec_analysis

W, H = 648, 488


# ==============================================================================
# Image Processing Helpers (Part 2b: Phase Correlation & Bright Target Detector)
# ==============================================================================
def phase_shift_px(img_ref, img_cur):
    """Sub-pixel 2D translation (dx, dy) in pixels between two images via FFT phase correlation.
    Positive dx means scene shifted right; positive dy means scene shifted down."""
    a = img_ref.astype(np.float64)
    b = img_cur.astype(np.float64)
    # Remove mean and apply Hann window to suppress border leakage
    wy = np.hanning(a.shape[0])[:, None]
    wx = np.hanning(a.shape[1])[None, :]
    win = wy * wx
    a = (a - a.mean()) * win
    b = (b - b.mean()) * win
    fa = np.fft.rfft2(a)
    fb = np.fft.rfft2(b)
    cps = fb * np.conj(fa)
    mag = np.abs(cps)
    cps /= np.maximum(mag, 1e-12)
    corr = np.fft.irfft2(cps, s=a.shape)
    iy, ix = np.unravel_index(np.argmax(corr), corr.shape)
    h, w = a.shape
    # Parabolic sub-pixel peak refinement
    def _sub(idx, n, arr1d):
        p = arr1d[(idx - 1) % n]
        c = arr1d[idx]
        q = arr1d[(idx + 1) % n]
        denom = (p - 2.0 * c + q)
        delta = 0.5 * (p - q) / denom if abs(denom) > 1e-12 else 0.0
        val = idx + np.clip(delta, -0.5, 0.5)
        if val > n / 2.0:
            val -= n
        return float(val)

    dy = _sub(iy, h, corr[:, ix])
    dx = _sub(ix, w, corr[iy, :])
    peak_ratio = float(corr[iy, ix] / (corr.std() + 1e-12))
    return dx, dy, peak_ratio


TARGET_MIN_PEAK_DN = 3000
TARGET_MIN_CONTRAST_DN = 500


def detect_bright_target(img, prev_xy=None, min_contrast=TARGET_MIN_CONTRAST_DN,
                         min_peak=TARGET_MIN_PEAK_DN, min_area=4, max_area=300,
                         max_jump_px=None):
    """Find a compact bright spot using raw 12-bit pixels and local contrast."""
    f = img.astype(np.float32)
    radius = 15
    padded = np.pad(f, radius, mode="edge")
    height, width = f.shape
    # A flashlight spot needs darker surroundings in all four directions.
    surround = np.maximum(
        np.maximum(padded[:height, radius:radius + width], padded[2 * radius:, radius:radius + width]),
        np.maximum(padded[radius:radius + height, :width], padded[radius:radius + height, 2 * radius:]),
    )
    candidates = (f >= min_peak) & (f - surround >= min_contrast)
    peak = float(f.max())
    if not candidates.any():
        return False, np.nan, np.nan, peak, 0, 0.0

    # Search bright candidates in order. Reject the whole patch after a failed
    # size check so a bright reflection cannot hide a dimmer flashlight spot.
    while candidates.any():
        iy, ix = np.unravel_index(np.argmax(np.where(candidates, f, 0)), f.shape)
        peak = float(f[iy, ix])
        y0, y1 = max(0, iy - radius), min(height, iy + radius + 1)
        x0, x1 = max(0, ix - radius), min(width, ix + radius + 1)
        patch = f[y0:y1, x0:x1]
        background = float(np.median(patch))
        threshold = max(peak - min_contrast, (background + peak) / 2)
        weights = np.maximum(patch - threshold, 0)
        area = int(np.count_nonzero(weights))
        if min_area <= area <= max_area and peak - background >= min_contrast:
            total = float(weights.sum())
            cx = x0 + float(weights.sum(axis=0) @ np.arange(x1 - x0) / total)
            cy = y0 + float(weights.sum(axis=1) @ np.arange(y1 - y0) / total)
            if prev_xy is None or max_jump_px is None or math.hypot(
                cx - prev_xy[0], cy - prev_xy[1]
            ) <= max_jump_px:
                noise = 1.4826 * (float(np.median(np.abs(patch - background))) + 1.0)
                return True, cx, cy, peak, area, (peak - background) / noise
        candidates[y0:y1, x0:x1] = False

    return False, np.nan, np.nan, peak, 0, 0.0


# ==============================================================================
# PART 2a: SIX SENSORS, ONE TIMELINE
# ==============================================================================
def run_part2a_30s(duration_s=30.0, tick_div=168, exposure_lines=10):
    """Run all 6 I2C sensors at max rate while streaming 648x488 LVDS camera >= 350 fps for 30 s."""
    from cmv300 import EP_BTPIPE, T_CLEAR

    scl_khz = OK_CLK_HZ / (4.0 * tick_div) / 1e3
    print(f"\nStarting Part 2a {duration_s:.0f} s simultaneous run (SCL = {scl_khz:.1f} kHz, 40 MHz LVDS camera)...")
    with Part2System() as sys2:
        sys2.cam.warn_if_usb2()
        sys2.init_all_sensors(verbose=True)

        # Start 40 MHz LVDS camera streaming
        sys2.cam.acq_start(rows=H, skip=0, exposure=exposure_lines, free_run=True, clk40=True)
        sys2.cam.stream_on()
        fb = sys2.cam.frame_blocks(H) * 1024
        chunk = 16  # 16 frames (~35 ms) per USB read -> leaves plenty of headroom for PipeOut 0xA2 drains
        buf = bytearray(chunk * fb)

        # Warm-up camera stream, then start sequencer + frame markers on a clean common timeline
        sys2.cam.dev.ReadFromBlockPipeOut(EP_BTPIPE, 1024, buf)
        sys2.cam.cam_trigger(T_CLEAR)
        sys2.seq_start(own0=True, own1=True, frame_markers=True, motor_markers=False, tick_div=tick_div)

        all_recs = []
        cam_frames = 0
        t0 = time.perf_counter()
        t_last_print = t0
        while True:
            now = time.perf_counter()
            if now - t0 >= duration_s:
                break
            rc = sys2.cam.dev.ReadFromBlockPipeOut(EP_BTPIPE, 1024, buf)
            if rc != len(buf):
                raise RuntimeError(f"BTPipeOut returned {rc} bytes, expected {len(buf)}")
            cam_frames += chunk
            # Drain telemetry FIFO every ~35 ms (holds 1024 records; only ~45 arrive per chunk!)
            all_recs.extend(sys2.drain_records(1024))
            if now - t_last_print >= 5.0:
                t_last_print = now
                elapsed = now - t0
                st = sys2.seq_status()
                print(f"  t={elapsed:5.1f}s | cam={cam_frames/elapsed:5.1f} fps | telemetry={len(all_recs):6d} recs | seq_dropped={st['dropped']}")

        dt = time.perf_counter() - t0
        # Final drain before stopping
        all_recs.extend(sys2.drain_records(1024))
        seq_st = sys2.seq_status()
        ring_st = sys2.cam.ring_status()
        sys2.seq_stop()
        sys2.cam.stream_off()
        sys2.cam.acq_stop()

    cam_fps = cam_frames / dt
    arr_sid = np.array([r[0] for r in all_recs], dtype=np.uint8)
    arr_seq = np.array([r[1] for r in all_recs], dtype=np.uint8)
    arr_len = np.array([r[2] for r in all_recs], dtype=np.uint8)
    arr_flg = np.array([r[3] for r in all_recs], dtype=np.uint8)
    arr_ts  = np.array([r[4] for r in all_recs], dtype=np.uint32)
    arr_w2  = np.array([r[5] for r in all_recs], dtype=np.uint32)
    arr_w3  = np.array([r[6] for r in all_recs], dtype=np.uint32)

    out_npz = os.path.join(HERE, "part2a_run30s.npz")
    np.savez(
        out_npz,
        sid=arr_sid, seq=arr_seq, length=arr_len, flags=arr_flg,
        ts=arr_ts, w2=arr_w2, w3=arr_w3,
        duration_s=dt, cam_frames=cam_frames, cam_fps=cam_fps,
        cam_dropped=ring_st["frames_dropped"], seq_dropped=seq_st["dropped"],
        scl_khz=scl_khz,
    )
    print(f"Saved {out_npz} (camera {cam_fps:.1f} fps, cam_dropped={ring_st['frames_dropped']}, seq_dropped={seq_st['dropped']})")
    analyze_2a(run_path=out_npz, temp100_path=os.path.join(HERE, "part2a_temp100hz.npz"))


def run_part2a_temp100hz(duration_s=5.0, tick_div=168):
    """Set ADT7420 temperature sensor to poll at 100 Hz (override = 100 -> 10.0 ms) and log repeated values."""
    print(f"\nPolling ADT7420 temperature sensor at 100 Hz for {duration_s:.1f} s...")
    with Part2System() as sys2:
        sys2.init_all_sensors(verbose=False)
        sys2.seq_start(own0=True, own1=False, frame_markers=False, motor_markers=False,
                       overrides={0: 100}, tick_div=tick_div)
        t0 = time.perf_counter()
        recs = []
        while time.perf_counter() - t0 < duration_s:
            recs.extend(sys2.drain_records(512))
            time.sleep(0.01)
        recs.extend(sys2.drain_records(512))
        sys2.seq_stop()

        ts_list, raw_list = [], []
        for sid, seq, ln, flags, ts, w2, w3 in recs:
            if sid == 0 and flags == 0:
                dec = sys2.decode_payload(0, w2, w3)
                ts_list.append(ts)
                raw_list.append(dec["raw"])

    out_npz = os.path.join(HERE, "part2a_temp100hz.npz")
    np.savez(out_npz, ts=np.array(ts_list, dtype=np.uint32), raw=np.array(raw_list, dtype=np.int16))
    print(f"Saved {out_npz} ({len(raw_list)} ADT7420 samples)")
    analyze_2a(run_path=os.path.join(HERE, "part2a_run30s.npz"), temp100_path=out_npz)


def run_part2a_live(duration_s=0.0, tick_div=168, exposure_ms=None, auto_contrast=True):
    """Live GUI streaming camera video + all 6 I2C sensor values & measured rates simultaneously.

    Architecture:
      - A dedicated USB reader thread continuously drains BTPipeOut 0xA1 (40 MHz LVDS camera)
        and PipeOut 0xA2 (6-sensor sequencer + frame markers) so GUI rendering never stalls
        the 3-slot DDR3 ring (~435 fps delivered at short exposure, 0 dropped telemetry records).
      - The main thread unpacks only the latest raw frame (~25 Hz) and updates a live window
        showing the camera image on the left and all 6 sensor readings + rates on the right.
    duration_s == 0.0 runs continuously until the window is closed (or Ctrl+C).
    """
    from cmv300 import EP_BTPIPE, T_CLEAR

    exp_desc = f"{exposure_ms:.2f} ms" if exposure_ms is not None else "0.08 ms (full ~438 fps)"
    print(f"\nLive camera + 6-sensor dashboard (exposure={exp_desc}; close window or Ctrl+C to stop)...")

    with Part2System() as sys2:
        sys2.init_all_sensors(verbose=True)
        if exposure_ms is not None:
            sys2.cam.acq_start(rows=H, skip=0, exposure_ms=exposure_ms, free_run=True, clk40=True)
        else:
            sys2.cam.acq_start(rows=H, skip=0, exposure=10, free_run=True, clk40=True)
        sys2.cam.stream_on()
        fb = sys2.cam.frame_blocks(H) * 1024
        if exposure_ms is None or exposure_ms <= 2.0:
            chunk = 16
        elif exposure_ms <= 8.0:
            chunk = 4
        else:
            chunk = 1
        buf = bytearray(chunk * fb)
        sys2.cam.dev.ReadFromBlockPipeOut(EP_BTPIPE, 1024, buf)
        sys2.cam.cam_trigger(T_CLEAR)
        sys2.seq_start(own0=True, own1=True, frame_markers=True, motor_markers=False, tick_div=tick_div)

        lock = threading.Lock()
        stop_ev = threading.Event()
        shared = {
            "latest_raw": None,
            "latest_vals": {},
            "rates": {i: 0.0 for i in range(7)},
            "err_cnt": {i: 0 for i in range(7)},
            "cam_frames": 0,
            "seq_dropped": 0,
            "exc": None,
        }

        def _usb_reader():
            ts_hist = {i: deque(maxlen=1200) for i in range(7)}
            local_vals = {}
            local_err = {i: 0 for i in range(7)}
            n_frames = 0
            try:
                while not stop_ev.is_set():
                    rc = sys2.cam.dev.ReadFromBlockPipeOut(EP_BTPIPE, 1024, buf)
                    if rc != len(buf):
                        raise RuntimeError(f"BTPipeOut returned {rc} bytes, expected {len(buf)}")
                    n_frames += chunk
                    raw_last = bytes(buf[(chunk - 1) * fb:chunk * fb])
                    recs = sys2.drain_records(1024)
                    for sid, seq, ln, flags, ts, w2, w3 in recs:
                        if sid < 7:
                            ts_hist[sid].append(ts * TS_TICK_S)
                            if flags != 0:
                                local_err[sid] += 1
                            else:
                                local_vals[sid] = sys2.decode_payload(sid, w2, w3)
                    st = sys2.seq_status()
                    rates = {}
                    for sid in range(7):
                        th = ts_hist[sid]
                        rates[sid] = (len(th) - 1) / (th[-1] - th[0]) if len(th) >= 2 and th[-1] > th[0] else 0.0
                    with lock:
                        shared["latest_raw"] = raw_last
                        shared["latest_vals"] = dict(local_vals)
                        shared["rates"] = rates
                        shared["err_cnt"] = dict(local_err)
                        shared["cam_frames"] = n_frames
                        shared["seq_dropped"] = st["dropped"]
            except Exception as e:
                with lock:
                    shared["exc"] = e
                stop_ev.set()

        reader = threading.Thread(target=_usb_reader, daemon=True)
        reader.start()

        plt.ion()
        fig = plt.figure(figsize=(12.2, 5.6))
        gs = fig.add_gridspec(1, 2, width_ratios=[1.55, 1.0])
        ax_img = fig.add_subplot(gs[0, 0])
        ax_txt = fig.add_subplot(gs[0, 1])
        im = ax_img.imshow(np.zeros((H, W), dtype=np.uint16), cmap="gray", vmin=0, vmax=4095)
        ax_img.set_xlabel("Column (px)")
        ax_img.set_ylabel("Row (px)")
        ax_txt.axis("off")
        txt_box = ax_txt.text(
            0.02, 0.96, "Starting stream...", va="top", ha="left",
            family="monospace", fontsize=9.5,
            bbox=dict(boxstyle="round,pad=0.6", facecolor="#f8fafc", edgecolor="#cbd5e1"),
        )
        if fig.canvas.manager is not None and hasattr(fig.canvas.manager, "set_window_title"):
            fig.canvas.manager.set_window_title("Part 2 Live Camera + 6-Sensor Timeline (close window to stop)")
        fig.tight_layout()

        t_start = time.perf_counter()
        try:
            while not stop_ev.is_set() and plt.fignum_exists(fig.number):
                elapsed = time.perf_counter() - t_start
                if duration_s > 0.0 and elapsed >= duration_s:
                    break
                with lock:
                    raw_frame = shared["latest_raw"]
                    vals = dict(shared["latest_vals"])
                    rates = dict(shared["rates"])
                    errs = dict(shared["err_cnt"])
                    cam_n = shared["cam_frames"]
                    seq_drop = shared["seq_dropped"]
                if raw_frame is not None:
                    raw8 = np.frombuffer(raw_frame, dtype=np.uint8)
                    img = sys2.cam.unpack_frame(raw8, H)
                    im.set_data(img)
                    if auto_contrast:
                        lo = float(np.percentile(img[::4, ::4], 1))
                        hi = float(np.percentile(img[::4, ::4], 99))
                        im.set_clim(lo, max(hi, lo + 64.0))
                    cam_fps = cam_n / max(elapsed, 1e-6)
                    ax_img.set_title(
                        f"CMV300 40 MHz LVDS Live ({W}x{H}) | {cam_fps:.1f} fps delivered | mean {float(img.mean()):.1f} DN"
                    )

                    lines = [
                        f"COMMON HARDWARE TIMELINE (t = {elapsed:5.1f} s)",
                        f"Camera delivered : {cam_fps:6.1f} fps  ({cam_n} frames)",
                        f"Telemetry FIFO   : dropped = {seq_drop}, ACK err = {sum(errs.values())}",
                        "-" * 49,
                        f"{'Sensor':14s} {'Meas Hz':>7s} {'Tgt Hz':>7s}  Value",
                        "-" * 49,
                    ]
                    for sid in range(7):
                        v = vals.get(sid, {})
                        r_hz = rates.get(sid, 0.0)
                        tgt = SENSORS[sid]["target_hz"] if sid < 6 else cam_fps
                        if sid == 0:   vstr = f"{v.get('temp_c', float('nan')):6.2f} C"
                        elif sid == 1: vstr = f"{v.get('rh_pct', float('nan')):5.1f} %RH"
                        elif sid == 2: vstr = f"{v.get('press_hpa', float('nan')):7.2f} hPa"
                        elif sid == 3: vstr = f"{v.get('ch1_pf', float('nan')):4.2f}/{v.get('ch2_pf', float('nan')):4.2f} pF"
                        elif sid == 4: vstr = f"{v.get('mag_g', float('nan')):5.3f} G"
                        elif sid == 5: vstr = f"({v.get('ax_g',0):+.2f},{v.get('ay_g',0):+.2f},{v.get('az_g',0):+.2f})g"
                        else:          vstr = f"#{v.get('frame_count', 0)}"
                        lines.append(f"{SENSORS[sid]['name']:14s} {r_hz:7.2f} {tgt:7.2f}  {vstr}")
                    if 5 in vals:
                        lines.append("-" * 49)
                        lines.append(
                            f"Accel tilt XZ={vals[5].get('tilt_xz_deg', 0):+6.1f} deg | "
                            f"YZ={vals[5].get('tilt_yz_deg', 0):+6.1f} deg"
                        )
                    txt_box.set_text("\n".join(lines))
                plt.pause(0.03)
            with lock:
                reader_error = shared["exc"]
            if reader_error is not None:
                raise reader_error
        except KeyboardInterrupt:
            pass
        finally:
            elapsed_final = max(time.perf_counter() - t_start, 1e-6)
            stop_ev.set()
            reader.join(timeout=2.0)
            with lock:
                fin_frames = shared["cam_frames"]
                fin_drop = shared["seq_dropped"]
                fin_errs = sum(shared["err_cnt"].values())
            sys2.seq_stop()
            sys2.cam.stream_off()
            sys2.cam.acq_stop()
            plt.ioff()
            plt.close(fig)
            print(
                f"Live stream stopped after {elapsed_final:.1f} s | "
                f"camera={fin_frames / elapsed_final:.1f} fps ({fin_frames} frames) | "
                f"seq_dropped={fin_drop} | ACK_err={fin_errs}"
            )


# ==============================================================================
# PART 2b: ACTUATOR CHARACTERIZATION, CLOSED-LOOP TRACKING, LOOP LATENCY
# ==============================================================================
def _grab_settled_frame(sys2, n_avg=2, settle_s=0.35):
    time.sleep(settle_s)
    # Flush ring slots so we read strictly post-settle frames
    for _ in range(4):
        sys2.cam.grab_frame(timeout=2.0)
    frames = [sys2.cam.grab_frame(timeout=2.0)[0].astype(np.float64) for _ in range(n_avg)]
    return np.mean(frames, axis=0)


def run_actuator_characterization(axis="x", pwm_hz=20000.0):
    """Apply repeatable PWM bursts in both directions (same-direction & reversals), measure fixed-reference
    image displacement and settled accelerometer angle, and save part2b_actuator.npz."""
    print("\nPart 2b Actuator Characterization:")
    print("  Ensure bench supply is set to specified voltage/current limit, arm starts near mid-travel,")
    print("  and a textured static scene is visible in the camera frame.")
    axis = (input(f"  Controlled image axis ('x' horizontal or 'y' vertical) [default {axis}]: ").strip().lower() or axis)
    s_reps = input("  Repeats per condition [default 3]: ").strip() or "3"
    n_reps = max(1, int(s_reps))

    # Conditions: (duty 0..255, duration_ms) from gentle (near stiction threshold) up to clear steps
    conditions = [
        (70,  15.0),
        (100, 15.0),
        (130, 15.0),
        (130, 30.0),
        (180, 25.0),
        (220, 30.0),
    ]

    rec_dir, rec_duty, rec_dur, rec_disp, rec_rev, rec_acc_deg, rec_pos_idx = [], [], [], [], [], [], []
    with Part2System() as sys2:
        sys2.init_all_sensors(verbose=False)
        sys2.cam.acq_start(rows=H, skip=0, exposure_ms=8.0, free_run=False, clk40=True)
        actual_hz, _ = sys2.motor_config(pwm_freq_hz=pwm_hz)
        print(f"  Actual PWM frequency: {actual_hz:.1f} Hz | Testing {len(conditions)} commands x {n_reps} pairs (CW/CCW + reversals)")

        last_dir = None
        for du, dm in conditions:
            # Pattern per repeat: CW, CW (same-dir), CCW (reversal), CCW (same-dir) -> stays near mid-travel!
            seq_dirs = [0, 0, 1, 1]
            for rep in range(n_reps):
                for dr in seq_dirs:
                    is_rev = (last_dir is not None) and (dr != last_dir)
                    img0 = _grab_settled_frame(sys2, n_avg=2, settle_s=0.25)
                    acc0 = sys2.read_accel_settled(15)
                    sys2.motor_burst(dr, du, dm, pwm_freq_hz=pwm_hz, wait=True)
                    img1 = _grab_settled_frame(sys2, n_avg=2, settle_s=0.35)
                    acc1 = sys2.read_accel_settled(15)
                    dx, dy, pr = phase_shift_px(img0, img1)
                    disp = dx if axis == "x" else dy
                    d_ang = np.nan
                    if acc0 and acc1:
                        d_ang = acc1["tilt_xz_deg"] - acc0["tilt_xz_deg"]
                        if abs(acc1["tilt_yz_deg"] - acc0["tilt_yz_deg"]) > abs(d_ang):
                            d_ang = acc1["tilt_yz_deg"] - acc0["tilt_yz_deg"]
                    rec_dir.append(dr)
                    rec_duty.append(du)
                    rec_dur.append(dm)
                    rec_disp.append(disp)
                    rec_rev.append(is_rev)
                    rec_acc_deg.append(d_ang)
                    rec_pos_idx.append(rep)
                    last_dir = dr
                    print(f"    rep {rep+1} {'CW ' if dr==0 else 'CCW'} ({'REV ' if is_rev else 'SAME'}) "
                          f"duty={du:3d} dur={dm:4.1f}ms -> disp={disp:+7.2f} px (dx={dx:+.2f}, dy={dy:+.2f}, acc_d={d_ang:+.2f} deg)")
        sys2.motor_stop()

    out_npz = os.path.join(HERE, "part2b_actuator.npz")
    np.savez(
        out_npz,
        axis=axis, pwm_hz=actual_hz,
        direction=np.array(rec_dir, dtype=np.int32),
        duty=np.array(rec_duty, dtype=np.int32),
        dur_ms=np.array(rec_dur, dtype=np.float64),
        disp_px=np.array(rec_disp, dtype=np.float64),
        is_reversal=np.array(rec_rev, dtype=bool),
        accel_delta_deg=np.array(rec_acc_deg, dtype=np.float64),
        rep_idx=np.array(rec_pos_idx, dtype=np.int32),
    )
    print(f"Saved {out_npz}")
    analyze_2b()


def run_single_repeat_command():
    """Execute one repeatable PWM burst and report settled image displacement (live check)."""
    dr = int(input("  Direction (0=CW, 1=CCW) [default 0]: ").strip() or "0")
    du = int(input("  Duty (0..255) [default 150]: ").strip() or "150")
    dm = float(input("  Burst duration in ms [default 25]: ").strip() or "25")
    with Part2System() as sys2:
        sys2.init_all_sensors(verbose=False)
        sys2.cam.acq_start(rows=H, skip=0, exposure_ms=8.0, free_run=False, clk40=True)
        img0 = _grab_settled_frame(sys2, n_avg=2, settle_s=0.2)
        acc0 = sys2.read_accel_settled(15)
        hz = sys2.motor_burst(dr, du, dm, pwm_freq_hz=20000.0, wait=True)
        img1 = _grab_settled_frame(sys2, n_avg=2, settle_s=0.35)
        acc1 = sys2.read_accel_settled(15)
        dx, dy, _ = phase_shift_px(img0, img1)
        d_ang = (acc1["tilt_xz_deg"] - acc0["tilt_xz_deg"]) if (acc0 and acc1) else float("nan")
        print(f"  Command: dir={'CW' if dr==0 else 'CCW'}, duty={du}/255 ({du/255*100:.0f}%), dur={dm:.1f} ms, PWM={hz:.0f} Hz")
        print(f"  Result : dx = {dx:+.2f} px, dy = {dy:+.2f} px, |d_tilt| = {d_ang:+.2f} deg")


def run_closed_loop_tracking(trial_name="stationary", axis="x", dir_sign=1,
                             kp=0.9, min_duty=95, max_duty=210, deadband_px=8.0,
                             duration_s=15.0, exposure_ms=4.0, show_live=True):
    """Closed-loop bright-target tracker with live display and full common-clock logging."""
    print(f"\nClosed-loop tracking trial '{trial_name}' (axis={axis}, dir_sign={dir_sign:+d}, "
          f"kp={kp}, deadband={deadband_px} px, duration={duration_s:.1f} s)")
    print(f"  Target threshold: {TARGET_MIN_PEAK_DN} DN peak, {TARGET_MIN_CONTRAST_DN} DN local contrast")
    trav_s = float("nan")
    if trial_name != "stationary":
        s_tr = input("  Planned/measured traversal time between marked endpoints in seconds (Enter to leave blank): ").strip()
        if s_tr:
            trav_s = float(s_tr)

    center = (W / 2.0) if axis == "x" else (H / 2.0)

    log_ts, log_seq, log_valid, log_cx, log_cy, log_err = [], [], [], [], [], []
    log_dir, log_duty, log_peak = [], [], []
    saved_frames, saved_meta = [], []

    with Part2System() as sys2:
        sys2.init_all_sensors(verbose=False)
        sys2.cam.acq_start(rows=H, skip=0, exposure_ms=exposure_ms, free_run=True, clk40=True)
        sys2.seq_start(own0=False, own1=True, frame_markers=True, motor_markers=True, tick_div=168)
        sys2.motor_config(pwm_freq_hz=20000.0, watchdog_ms=150)

        fig = ax = im = h_dot = None
        if show_live:
            plt.ion()
            fig, ax = plt.subplots(figsize=(7.5, 5.5))
            im = ax.imshow(np.zeros((H, W)), cmap="gray", vmin=0, vmax=4095)
            if axis == "x":
                ax.axvline(center, color="cyan", ls="--", lw=1.2, label="center")
            else:
                ax.axhline(center, color="cyan", ls="--", lw=1.2, label="center")
            h_dot, = ax.plot([], [], "r+", ms=16, mew=2.2, label="target")
            ax.legend(loc="upper right")
            fig.canvas.manager.set_window_title(f"Part 2b Live Tracking - {trial_name} (close window to stop)")

        prev_xy = None
        t0 = time.perf_counter()
        t_disp = t0
        n_eval = 0
        try:
            while time.perf_counter() - t0 < duration_s:
                if show_live and not plt.fignum_exists(fig.number):
                    break
                px, info = sys2.cam.grab_frame(timeout=1.0)
                t_now = time.perf_counter()
                n_eval += 1
                valid, cx, cy, peak, area, snr = detect_bright_target(px, prev_xy=prev_xy)

                if valid:
                    prev_xy = (cx, cy)
                    coord = cx if axis == "x" else cy
                    err = coord - center
                    if abs(err) <= deadband_px:
                        duty = 0
                        direction = 0
                    else:
                        signed_u = dir_sign * err
                        direction = 0 if signed_u > 0 else 1
                        duty = int(min(max_duty, max(min_duty, min_duty + kp * (abs(err) - deadband_px))))
                else:
                    err = float("nan")
                    duty = 0
                    direction = 0

                sys2.motor_track_cmd(direction, duty, watchdog_ms=150)
                # Keep telemetry FIFO drained so hardware timestamps stay clean
                recs = sys2.drain_records(512)
                last_ts = recs[-1][4] * TS_TICK_S if recs else (t_now - t0)

                log_ts.append(last_ts)
                log_seq.append(info["seq"])
                log_valid.append(valid)
                log_cx.append(cx)
                log_cy.append(cy)
                log_err.append(err)
                log_dir.append(direction)
                log_duty.append(duty)
                log_peak.append(peak)

                # Save up to 6 representative frames evenly spaced for post-verification
                if len(saved_frames) < 6 and (n_eval == 1 or n_eval % max(1, int(duration_s * 15)) == 0):
                    saved_frames.append(px.copy())
                    saved_meta.append((info["seq"], valid, cx, cy, err, direction, duty))

                if show_live and (t_now - t_disp >= 0.05):
                    t_disp = t_now
                    im.set_data(px)
                    if valid:
                        h_dot.set_data([cx], [cy])
                    else:
                        h_dot.set_data([], [])
                    ax.set_title(
                        f"{trial_name} | err={err:+.1f} px | dir={'CW' if direction==0 else 'CCW'} duty={duty:3d} | "
                        f"ctrl={n_eval/(t_now-t0):.1f} Hz | {'LOCKED' if valid else 'LOST'}"
                    )
                    plt.pause(0.001)
        except KeyboardInterrupt:
            pass
        finally:
            sys2.motor_stop()
            dt = time.perf_counter() - t0
            rs = sys2.cam.ring_status()
            cam_fps = 1e6 / rs["frame_period_us"] if rs["frame_period_us"] else n_eval / max(dt, 1e-6)
            sys2.seq_stop()
            if show_live:
                plt.ioff()
                plt.close(fig)

    out_npz = os.path.join(HERE, f"part2b_trial_{trial_name}.npz")
    np.savez(
        out_npz,
        trial=trial_name, axis=axis, dir_sign=dir_sign,
        ts_s=np.array(log_ts, dtype=np.float64),
        seq=np.array(log_seq, dtype=np.int32),
        valid=np.array(log_valid, dtype=bool),
        cx=np.array(log_cx, dtype=np.float64),
        cy=np.array(log_cy, dtype=np.float64),
        err_px=np.array(log_err, dtype=np.float64),
        motor_dir=np.array(log_dir, dtype=np.int32),
        motor_duty=np.array(log_duty, dtype=np.int32),
        peak=np.array(log_peak, dtype=np.float64),
        duration_s=dt, traversal_s=trav_s,
        cam_fps=cam_fps, ctrl_hz=n_eval / max(dt, 1e-6),
        rep_frames=np.array(saved_frames, dtype=np.uint16),
        rep_meta=np.array(saved_meta, dtype=np.float64),
    )
    print(f"Saved {out_npz} ({n_eval} evaluated frames in {dt:.2f} s = {n_eval/dt:.1f} Hz ctrl, cam {cam_fps:.1f} fps)")
    analyze_2b()


def run_loop_latency(n_trials=8, axis="x", duty=180, dur_ms=40.0):
    """Time the drive marker and the first accelerometer response on the camera arm."""
    print(f"\nMotor response timing ({n_trials} trials, duty={duty}/255, burst={dur_ms:g} ms)")
    print("  The accelerometer must move with the camera arm. It can also detect vibration.")
    print(f"  Image axis {axis} is used for tracking. Motion detection uses all three accelerometer axes.")
    mode = input("  Trigger: [s] software burst or [m] flashlight step [default s]: ").strip().lower() or "s"
    if mode not in ("s", "m"):
        raise ValueError("Choose s or m for the trigger mode.")

    def acceleration(record):
        values = sys2.decode_payload(5, record[5], record[6])
        return [values["ax_g"], values["ay_g"], values["az_g"]]

    results = []
    traces = []
    with Part2System() as sys2:
        sys2.init_all_sensors(verbose=False)
        sys2.cam.acq_start(rows=H, skip=0, exposure_ms=3.0, free_run=True, clk40=True)
        sys2.motor_config(pwm_freq_hz=20000.0, watchdog_ms=150)

        for trial in range(1, n_trials + 1):
            direction = (trial - 1) % 2
            print(f"\n  Trial {trial}/{n_trials} | {'CCW' if direction else 'CW'}")
            if mode == "m":
                input("    Turn the flashlight OFF and press Enter...")
            sys2.seq_start(own0=False, own1=True, frame_markers=True, motor_markers=True, tick_div=168)
            try:
                baseline = []
                deadline = time.perf_counter() + 0.25
                while time.perf_counter() < deadline:
                    baseline.extend(acceleration(r) for r in sys2.drain_records(512) if r[0] == 5 and not r[3])
                    time.sleep(0.005)
                if len(baseline) < 10:
                    print(f"    Incomplete: received only {len(baseline)} valid accelerometer baseline samples.")
                    continue
                center = np.median(baseline, axis=0)
                noise = np.linalg.norm(np.asarray(baseline) - center, axis=1)
                threshold = max(0.008, float(noise.max()) + 0.003)
                print(f"    Rest baseline: {len(baseline)} samples, peak deviation {1000 * noise.max():.1f} mg")
                print(f"    Motion threshold: {1000 * threshold:.1f} mg for two consecutive readings")

                frame_tick = None
                if mode == "m":
                    print("    Turn the flashlight ON now.")
                deadline = time.perf_counter() + 5.0
                while time.perf_counter() < deadline:
                    image, _ = sys2.cam.grab_frame(timeout=1.0)
                    records = sys2.drain_records(512)
                    if mode == "m":
                        valid, _, _, peak, _, _ = detect_bright_target(image)
                        if not valid:
                            continue
                        print(f"    Flashlight detected: peak {peak:.0f} DN")
                    frame_tick = next((r[4] for r in reversed(records) if r[0] == 6), None)
                    break
                if frame_tick is None:
                    print("    Incomplete: no trigger frame marker. Motor stayed off.")
                    continue

                sys2.motor_burst(direction, duty, dur_ms, wait=False)
                print(f"    Burst sent. Latest camera marker: {frame_tick * TS_TICK_S * 1e3:.2f} ms")
                records = []
                deadline = time.perf_counter() + 0.5
                while time.perf_counter() < deadline:
                    records.extend(sys2.drain_records(512))
                    time.sleep(0.005)
                status = sys2.seq_status()
                command_tick = next((r[4] for r in records if r[0] == 7), None)
                if command_tick is None:
                    print("    Incomplete: FPGA drive marker missing.")
                    continue
                print(f"    FPGA drive marker: {command_tick * TS_TICK_S * 1e3:.2f} ms")
                samples = []
                for record in records:
                    if record[0] == 5 and not record[3]:
                        elapsed_ms = (record[4] - command_tick) * TS_TICK_S * 1e3
                        offset = np.asarray(acceleration(record)) - center
                        deviation = float(np.linalg.norm(offset))
                        traces.append((trial, elapsed_ms, *offset, deviation, threshold))
                        if elapsed_ms >= 0:
                            samples.append((elapsed_ms, deviation))
                peak = max((deviation for _, deviation in samples), default=0.0)
                print(f"    Post-drive accelerometer: {len(samples)} samples, peak deviation {1000 * peak:.1f} mg")
                motion_ms = next((prev_ms for (prev_ms, prev), (ms, value) in zip(samples, samples[1:])
                                  if prev >= threshold and value >= threshold and ms - prev_ms <= 5.0), None)
                if status["dropped"]:
                    print(f"    Incomplete: telemetry FIFO dropped {status['dropped']} records.")
                elif motion_ms is None:
                    print("    Incomplete: no sustained accelerometer response within 500 ms.")
                else:
                    frame_ms = (command_tick - frame_tick) * TS_TICK_S * 1e3
                    print(f"    Frame-marker to drive estimate: {frame_ms:.2f} ms")
                    print(f"    Drive to first accelerometer response: {motion_ms:.2f} ms")
                    results.append((trial, frame_ms, motion_ms))
            finally:
                sys2.motor_stop()
                sys2.seq_stop()
            time.sleep(0.3)

    out_path = os.path.join(HERE, "part2b_motor_response.npz")
    trace = np.asarray(traces, dtype=float).reshape(-1, 7)
    np.savez(
        out_path,
        results=np.asarray(results, dtype=float).reshape(-1, 3),
        trace=trace,
        result_columns=["trial", "frame_marker_to_drive_ms", "drive_to_accel_ms"],
        trace_columns=["trial", "relative_ms", "dx_g", "dy_g", "dz_g", "deviation_g", "threshold_g"],
        trigger_mode=mode, duty=duty, burst_ms=dur_ms, attempted_trials=n_trials,
    )
    print(f"\n  Accelerometer responses: {len(results)}/{n_trials}. Saved {out_path}")
    if len(trace):
        fig, ax = plt.subplots(figsize=(9, 4))
        for trial in np.unique(trace[:, 0]):
            rows = trace[trace[:, 0] == trial]
            ax.plot(rows[:, 1], rows[:, 5] * 1000, label=f"Trial {int(trial)}")
        ax.axvline(0, color="black", linestyle="--", label="FPGA drive marker")
        ax.set(xlabel="Time relative to drive (ms)", ylabel="Acceleration change (mg)")
        ax.legend()
        fig.tight_layout()
        plot_path = os.path.join(HERE, "part2b_motor_response.png")
        fig.savefig(plot_path, dpi=150)
        plt.close(fig)
        print(f"  Saved acceleration traces to {plot_path}")


# ==============================================================================
# INTERACTIVE MENU
# ==============================================================================
def menu():
    while True:
        print("\n" + "=" * 76)
        print("  ECE 437 Final Project - Part 2: The System (Interactive Menu)")
        print("=" * 76)
        print("  [1] Part 2a - 30-Second Simultaneous Run (6 Sensors + >=350 fps Camera)")
        print("  [2] Part 2a - 100 Hz ADT7420 Temperature Oversampling Experiment")
        print("  [3] Part 2a - Live Camera Video + 6-Sensor Dashboard (live2a)")
        print("  [4] Part 2a - I2C Bus Speed vs. Specification Analysis")
        print("  [5] Part 2b - Actuator Characterization (Both Directions + Backlash)")
        print("  [r] Part 2b - Run One Single Repeatable PWM Burst Command")
        print("  [6] Part 2b - Closed-Loop Bright-Target Tracking + Live Display")
        print("  [7] Part 2b - Motor Response Timing (Accelerometer)")
        print("  [8] Analyze & Plot All Saved Part 2a + 2b Datasets (Error Budget)")
        print("  [q] Quit")
        print("-" * 76)
        ch = input("Select an option [1-8, r, q]: ").strip().lower()
        try:
            if ch == "1":
                run_part2a_30s(30.0)
            elif ch == "2":
                run_part2a_temp100hz(5.0)
            elif ch == "3":
                s_exp = input("  Exposure in ms (Enter for 0.08 ms full ~438 fps, or e.g. 5 for brighter indoor video): ").strip()
                exp_ms = float(s_exp) if s_exp else None
                run_part2a_live(duration_s=0.0, exposure_ms=exp_ms)
            elif ch == "4":
                print_bus_spec_analysis(150.0)
            elif ch == "5":
                run_actuator_characterization()
            elif ch == "r":
                run_single_repeat_command()
            elif ch == "6":
                tname = input("  Trial name ('stationary', 'moving_slow', 'moving_fast') [default stationary]: ").strip() or "stationary"
                axis = input("  Controlled axis ('x' or 'y') [default x]: ").strip().lower() or "x"
                sign = int(input("  Motor direction sign (+1 or -1) [default 1]: ").strip() or "1")
                dur = float(input("  Trial duration in seconds [default 15]: ").strip() or "15")
                run_closed_loop_tracking(trial_name=tname, axis=axis, dir_sign=sign, duration_s=dur)
            elif ch == "7":
                nt = int(input("  Number of step trials [default 8]: ").strip() or "8")
                axis = input("  Controlled axis ('x' or 'y') [default x]: ").strip().lower() or "x"
                run_loop_latency(n_trials=nt, axis=axis)
            elif ch == "8":
                analyze_saved_data()
            elif ch in ("q", "quit", "exit"):
                break
            else:
                print(f"Unknown option: {ch!r}")
        except KeyboardInterrupt:
            print("\nInterrupted; returning to menu...")
        except Exception as exc:
            print(f"\nERROR: {exc}")


def analyze_saved_data():
    analyze_2a()
    analyze_2b()


def main():
    parser = argparse.ArgumentParser(description="Camera, sensor telemetry, and target tracking")
    commands = parser.add_subparsers(dest="command")

    actions = {
        "menu": (menu, "Open the interactive menu"),
        "run30s": (run_part2a_30s, "Record simultaneous camera and sensor data"),
        "temp100": (run_part2a_temp100hz, "Record temperature readings at 100 Hz"),
        "live2a": (run_part2a_live, "Open the live camera and sensor dashboard"),
        "bus": (print_bus_spec_analysis, "Summarize the I2C bus measurements"),
        "actuator": (run_actuator_characterization, "Measure settled motion after repeated bursts"),
        "repeat": (run_single_repeat_command, "Apply one PWM burst and measure motion"),
        "track": (run_closed_loop_tracking, "Track a bright target and save the trial"),
        "latency": (run_loop_latency, "Measure frame-to-command and command-to-motion latency"),
        "analyze": (analyze_saved_data, "Analyze the saved data and regenerate plots"),
    }
    parser.set_defaults(action=menu)
    for name, (action, help_text) in actions.items():
        command = commands.add_parser(name, help=help_text)
        command.set_defaults(action=action)
        if name == "run30s":
            command.add_argument("duration_s", nargs="?", type=float, default=30.0)
        elif name == "live2a":
            command.add_argument("duration_s", nargs="?", type=float, default=0.0)
            command.add_argument("exposure_ms", nargs="?", type=float)
        elif name == "track":
            command.add_argument("trial_name", nargs="?", default="stationary")

    arguments = vars(parser.parse_args())
    action = arguments.pop("action")
    arguments.pop("command")
    action(**arguments)


if __name__ == "__main__":
    main()
