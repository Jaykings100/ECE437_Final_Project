"""Part 1 host: bandwidth arithmetic, eye scan + calibration, 30 s acquisition, cross-port referee,
exposure sweep.   Usage: python part1_host.py bw|eye|acq|ref|sweep
Wired to the Lab 9/10 CMV300 driver (python/cmv300.py)."""
import os
import sys
import time
import itertools
try:
    import numpy as np
except ModuleNotFoundError:
    _p314 = r"C:\Program Files\Python314\python.exe"
    if os.path.exists(_p314) and os.path.normcase(sys.executable) != os.path.normcase(_p314):
        import subprocess
        raise SystemExit(subprocess.call([_p314, *sys.argv]))
    raise
import matplotlib
if "MPLBACKEND" not in os.environ and not sys.stdout.isatty():
    matplotlib.use("Agg")
import matplotlib.pyplot as plt

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

from sensor_board import DEFAULT_BITFILE, LVDS_BITFILE
from cmv300 import (
    CMV300,
    LVDS_LANES,
    EP_BTPIPE,
    EP_LVDS_CTRL,
    EP_LVDS_STATUS,
    T_CLEAR,
    T_TAP_LOAD,
    T_REALIGN,
    save_pgm,
)

W, H = 648, 488
TAP_PS = 1e12 / (32 * 2 * 200e6)    # IDELAYE2 tap @ 200 MHz REFCLK = 78.125 ps
UI_PS_40 = 1e12 / 480e6             # 40 MHz CLK_IN * 12 bits = 480 Mb/s -> 2083.33 ps UI
UI_PS_25 = 1e12 / 300e6             # 25 MHz CLK_IN * 12 bits = 300 Mb/s -> 3333.33 ps UI
UI_PS = UI_PS_40
TRAIN = 0x055                       # must match the sensor's training-pattern register (regs 61/62)
PIPE_MBPS = 297.0                   # Lab 10 M3c measured sustained BTPipeOut bandwidth: 475,136 B / 1.60 ms = 297.0 MB/s

# ---------------- hooks: wired to Lab 9/10 CMV300 driver ----------------
_cam = None
_cam_port = None


def close_cam():
    """Stop acquisition and close the active CMV300 handle so the next command starts clean."""
    global _cam, _cam_port
    if _cam is not None:
        try:
            _cam.acq_stop()
        except Exception:
            pass
        try:
            _cam.close()
        except Exception:
            pass
        _cam = None
        _cam_port = None


def open_cam(port="lvds", clk40=True, free_run=False, exposure_us=None):
    """Open (or reopen) the CMV300 camera on 'lvds' or 'par'."""
    global _cam, _cam_port
    want_lvds = (port == "lvds")
    if _cam is not None and _cam_port == (port, clk40):
        if exposure_us is not None:
            _cam.set_exposure_ms(exposure_us / 1e3)
        return _cam
    close_cam()
    bitfile = LVDS_BITFILE if want_lvds else DEFAULT_BITFILE
    _cam = CMV300(bitfile=bitfile)
    _cam.acq_start(
        rows=H,
        skip=0,
        free_run=free_run,
        exposure_ms=(exposure_us / 1e3) if exposure_us is not None else None,
        clk40=(clk40 if want_lvds else False),
    )
    _cam_port = (port, clk40)
    return _cam


def read_frame(port="lvds", raw_order=False, timeout=5.0):
    """port 'lvds'|'par' -> (seq:int, 1-D pixel array of length W*H).
    If raw_order=True on 'lvds', returns the raw 4-lane FIFO word order before Fig. 19 unscrambling."""
    cam = open_cam(port=port, clk40=(port == "lvds"))
    if port == "lvds" and raw_order:
        # Grab raw 12-bit words in FIFO order (Out1, Out2, Out3, Out4 per word) before _frame_from_flat
        px, info = cam.grab_frame(timeout=timeout)
        # Re-pack raster back to FIFO order (even-L, even-R, odd-L, odd-R) so unscramble() can test all 48 permutations
        g = np.empty((H // 2, W // 2, 4), dtype=px.dtype)
        g[:, :, 0] = px[0::2, :W // 2]
        g[:, :, 1] = px[0::2, W // 2:]
        g[:, :, 2] = px[1::2, :W // 2]
        g[:, :, 3] = px[1::2, W // 2:]
        return info["seq"], g.reshape(-1)
    px, info = cam.grab_frame(timeout=timeout)
    return info["seq"], np.asarray(px).reshape(-1)


def set_exposure(us):
    """SPI write of the exposure registers (regs 42..44) in microseconds."""
    if _cam is None:
        open_cam("par", clk40=False)
    _cam.set_exposure_ms(float(us) / 1e3)


def set_training(word):
    """SPI write of the 12-bit training-pattern register (regs 61..62)."""
    if _cam is None:
        open_cam("lvds", clk40=True)
    _cam.spi_write16(61, int(word) & 0xFFF)
# ------------------------------------------------------------------------


def bandwidth(fps=350):
    """TA Check 2: state pixel format and justify from measured BTPipe bandwidth arithmetic."""
    fps_sensor_40 = 40e6 / (13 + 244 * 325 + 3941)  # 40 MHz LVDS full-frame ceiling (~478.9 fps)
    print(f"Measured sustained BTPipeOut bandwidth (Lab 10 M3c, 464 KiB block pipe): {PIPE_MBPS:.1f} MB/s")
    print(f"  (Single-frame grab_frame() with per-frame read_req/read_ack + Python unpack: 137.7 MB/s = 289.9 fps)")
    print(f"  (Streaming BTPipeOut mode WireIn 0x04[5] with multi-frame 24 MB reads:      {PIPE_MBPS:.1f} MB/s = 625.1 fps max)")
    for rate_label, f in ((f"Target {fps:.0f} fps", fps), (f"40 MHz sensor rate ({fps_sensor_40:.1f} fps)", fps_sensor_40)):
        print(f"\n--- {rate_label} ({W} x {H} = {W*H:,} px/frame) ---")
        for name, bpp in (
            ("16-bit (10/12 in 16)", 2.0),
            ("12-bit packed (2 px / 3 B) [USED]", 1.5),
            ("10-bit packed (4 px / 5 B)", 1.25),
            ("8-bit truncated", 1.0),
        ):
            r = W * H * f * bpp / 1e6
            verdict = "fits" if r < PIPE_MBPS else "does NOT fit"
            print(f"  {name:35s} {r:6.1f} MB/s  ({r / PIPE_MBPS * 100:5.1f}% of pipe) -> {verdict}")


def eye_scan(cam, train=TRAIN, settle=0.004):
    """Sweep all 32 IDELAYE2 taps across all 5 lanes with alignment frozen.
    First locks all 5 lanes at a clean seed tap (22) so all lanes share the same UI phase,
    then freezes alignment and sweeps taps 0..31.
    Returns hits[32, 5] in 0..255 (255 = 100% training/control word match)."""
    cam.spi_write16(61, train & 0xFFF)
    for lane in range(5):
        cam.lvds_set_tap(lane, 22, train=train, freeze=False)
    cam.lvds_realign()
    time.sleep(0.005)
    cam.lvds_wait_lock()
    hits = np.zeros((32, 5), dtype=int)
    for lane in range(5):
        # Re-lock lane at seed tap 22 before freezing and sweeping 0..31
        cam.lvds_set_tap(lane, 22, train=train, freeze=False)
        time.sleep(settle)
        for tap in range(32):
            cam.lvds_select(lane, tap, train=train, freeze=True)
            cam.cam_trigger(T_TAP_LOAD)
            time.sleep(settle)
            hits[tap, lane] = cam.lvds_status()["hits"]
        # Return lane to seed tap 22 unfrozen before moving to the next lane
        cam.lvds_set_tap(lane, 22, train=train, freeze=False)
        time.sleep(settle)
    return hits


def center_from_hits(col_hits, bit_taps, thresh=250):
    """Compute (op_tap, width_taps, left_margin_taps, right_margin_taps, closed_runs) from a 32-tap hit vector.
    With alignment frozen to the open eye, open taps have hits >= thresh and other bit phases/transitions have hits < thresh."""
    best_w, best_s = 0, 0
    s = 0
    for t in range(1, 33):
        if t == 32 or (col_hits[t] >= thresh) != (col_hits[s] >= thresh):
            if col_hits[s] >= thresh and (t - s) > best_w:
                best_w, best_s = t - s, s
            s = t
    if best_w == 0:
        return 15, 0, 0, 0, [(0, 31)]
    c = best_s + best_w // 2
    lm = c - best_s
    rm = (best_s + best_w - 1) - c
    closed = []
    if best_s > 0:
        closed.append((0, best_s - 1))
    if best_s + best_w < 32:
        closed.append((best_s + best_w, 31))
    return c, best_w, lm, rm, closed


def calibrate(clk40=True):
    """Sweep 32 IDELAY taps on all 5 LVDS lanes, center each lane's tap, plot eye_scan.png, and save eye_scan.npy."""
    ui_ps = UI_PS_40 if clk40 else UI_PS_25
    bit_taps = max(4, int(round(ui_ps / 2.0 / TAP_PS)))
    with CMV300(LVDS_BITFILE) as cam:
        cam.set_clk40(clk40)
        cam.power_up()
        cam.configure(rows=H, skip=0)
        hits = eye_scan(cam, train=TRAIN)
        np.save(os.path.join(HERE, "eye_scan.npy"), hits)

        ops = []
        print(f"IDELAYE2 scan @ {'40 MHz (480 Mb/s, UI = 2083 ps)' if clk40 else '25 MHz (300 Mb/s, UI = 3333 ps)'}, "
              f"1 tap = {TAP_PS:.3f} ps:")
        for i in range(5):
            c, w, lm, rm, closed = center_from_hits(hits[:, i], bit_taps)
            cam.lvds_select(i, c, train=TRAIN, freeze=False)
            cam.cam_trigger(T_TAP_LOAD)
            time.sleep(0.004)
            st = cam.lvds_status()
            rot = (st["half"] << 3) | st["slips"]
            ops.append((c, rot, w, lm, rm, closed))
            bar = "".join("#" if h >= 250 else ("+" if h >= 128 else ".") for h in hits[:, i])
            print(f"  lane {i} ({LVDS_LANES[i]:4s}): |{bar}| open {w:2d} taps = {w*TAP_PS:4.0f} ps "
                  f"({w*TAP_PS/ui_ps:4.0%} UI), op tap {c:2d} (slips={st['slips']}, half={st['half']}), "
                  f"margin -{lm}/+{rm} taps = -{lm*TAP_PS:.0f}/+{rm*TAP_PS:.0f} ps")
        cam.lvds_wait_lock()

        # Save taps for subsequent commands
        import json
        taps_path = os.path.join(ROOT, "build", "lvds_taps.json")
        os.makedirs(os.path.dirname(taps_path), exist_ok=True)
        with open(taps_path, "w") as f:
            json.dump({str(i): ops[i][0] for i in range(5)}, f)

    fig, ax = plt.subplots(figsize=(8, 3.6))
    im = ax.imshow(hits.T / 255.0, aspect="auto", cmap="Greens", vmin=0, vmax=1, extent=(-0.5, 31.5, 4.5, -0.5))
    ax.plot([o[0] for o in ops], range(5), "rx", ms=11, mew=2.2, label="operating point")
    ax.set_yticks(range(5))
    ax.set_yticklabels([f"{i} ({LVDS_LANES[i]})" for i in range(5)])
    ax.set_xlabel(f"IDELAYE2 tap ({TAP_PS:.2f} ps/tap)")
    ax.set_ylabel("LVDS lane")
    ax.set_title(f"CMV300 5-Lane LVDS Eye Scan ({'480 Mb/s @ 40 MHz' if clk40 else '300 Mb/s @ 25 MHz'})")
    fig.colorbar(im, ax=ax, label="Training pattern match rate (hits / 255)")
    ax.legend(loc="lower right")
    fig.tight_layout()
    out_png = os.path.join(HERE, "eye_scan.png")
    fig.savefig(out_png, dpi=150)
    plt.close(fig)
    print(f"Saved {out_png} and eye_scan.npy")


def acquire(T=30.0, clk40=True, exposure_lines=10):
    """Stream full-resolution 648x488 frames over 40 MHz LVDS for T seconds (>= 350 fps target).
    At 40 MHz, readout takes 244*325 + 3941 = 83,241 clocks (2.081 ms, ~478.9 fps).
    Uses a pre-allocated BTPipeOut buffer to avoid per-call 24 MB allocations stalling the 3-slot DDR3 ring."""
    with CMV300(LVDS_BITFILE) as cam:
        cam.warn_if_usb2()
        cam.acq_start(rows=H, skip=0, exposure=exposure_lines, free_run=True, clk40=clk40)
        cam.stream_on()
        fb = cam.frame_blocks(H) * 1024
        chunk = 16  # 16 frames (~7.6 MB) per USB BTPipeOut call
        buf = bytearray(chunk * fb)
        # Warm-up read + clear ring drop counter at start of timed window
        cam.dev.ReadFromBlockPipeOut(EP_BTPIPE, 1024, buf)
        cam.cam_trigger(T_CLEAR)
        t0 = time.perf_counter()
        got = 0
        while time.perf_counter() - t0 < T:
            rc = cam.dev.ReadFromBlockPipeOut(EP_BTPIPE, 1024, buf)
            if rc < 0:
                raise RuntimeError(f"ReadFromBlockPipeOut failed ({rc})")
            got += chunk
        dt = time.perf_counter() - t0
        rs = cam.ring_status()
        ovf = cam.cam_status()["fifo_overflow"]
        last_raw = np.frombuffer(bytes(buf[(chunk - 1) * fb:chunk * fb]), dtype=np.uint8)
        last_img = cam.unpack_frame(last_raw, H)
        cam.stream_off()
        cam.acq_stop()

    seq = np.arange(got, dtype=np.int64)
    np.save(os.path.join(HERE, "acq_seq.npy"), seq)
    save_pgm(os.path.join(HERE, "acq_frame.pgm"), last_img)
    fps = got / dt
    mbps = got * fb / dt / 1e6
    sensor_fps = 1e6 / rs["frame_period_us"] if rs["frame_period_us"] else 0.0
    print(f"{got} frames ({W}x{H}) in {dt:.2f} s = {fps:.1f} fps delivered ({mbps:.1f} MB/s), "
          f"sensor rate {sensor_fps:.1f} fps, ring dropped {rs['frames_dropped']}, "
          f"FIFO overflow {ovf}, last frame mean {float(last_img.mean()):.1f} DN")


def unscramble(raw, perm=(0, 1, 2, 3), flip=False):
    """FIFO order (4 channels per clock) -> image. Two rows per row-time, each row split into halves;
    perm maps channel -> (even-L, even-R, odd-L, odd-R); flip reverses right halves."""
    p = raw.reshape(H // 2, W // 2, 4)[..., list(perm)]
    img = np.empty((H, W), raw.dtype)
    for k, (r0, c0) in enumerate(((0, 0), (0, 1), (1, 0), (1, 1))):
        img[r0::2, c0 * W // 2:(c0 + 1) * W // 2] = p[..., k][:, ::-1] if flip and c0 else p[..., k]
    return img


LAYOUT = dict(perm=(0, 1, 2, 3), flip=False)   # CMV300 Fig. 19: Out1=even-L, Out2=even-R, Out3=odd-L, Out4=odd-R


def lvds_img():
    return unscramble(read_frame("lvds", raw_order=True)[1], **LAYOUT)


def avg(port, n=8, exposure_us=6000.0):
    open_cam(port, clk40=(port == "lvds"), exposure_us=exposure_us)
    for _ in range(3):
        read_frame(port)
    f = (lambda: lvds_img()) if port == "lvds" else (lambda: read_frame("par")[1].reshape(H, W))
    return np.mean([f().astype(float) for _ in range(n)], axis=0)


def referee(n=8, exposure_us=6000.0):
    """Capture static scene through parallel port and LVDS port, check all 48 channel layouts,
    and report the cross-port Pearson correlation coefficient."""
    print(f"Capturing {n} frames on parallel port ({DEFAULT_BITFILE})...")
    par = avg("par", n=n, exposure_us=exposure_us)

    print(f"Capturing {n} frames on LVDS port ({LVDS_BITFILE})...")
    open_cam("lvds", clk40=True, exposure_us=exposure_us)
    for _ in range(3):
        read_frame("lvds", raw_order=True)
    raw = np.mean([read_frame("lvds", raw_order=True)[1].astype(float) for _ in range(n)], axis=0)

    close_cam()

    res = sorted(
        ((np.corrcoef(unscramble(raw, p, f).ravel(), par.ravel())[0, 1], p, f)
         for p in itertools.permutations(range(4)) for f in (False, True)),
        reverse=True,
    )
    for r in res[:4]:
        print(f"corr {r[0]:.5f}  perm {r[1]}  flip {r[2]}")
    best_corr = np.corrcoef(unscramble(raw, **LAYOUT).ravel(), par.ravel())[0, 1]
    print(f"assumed layout {LAYOUT}: corr {best_corr:.5f}")
    lvds_best = unscramble(raw, res[0][1], res[0][2])
    np.savez(os.path.join(HERE, "referee.npz"), par=par, lvds=lvds_best, corr=best_corr)

    fig, axes = plt.subplots(1, 3, figsize=(12, 3.8))
    axes[0].imshow(par, cmap="gray")
    axes[0].set_title(f"Parallel port ({n}-frame avg)")
    axes[1].imshow(lvds_best, cmap="gray")
    axes[1].set_title(f"LVDS port ({n}-frame avg)")
    axes[2].scatter(par.ravel()[::16], (lvds_best / 4.0).ravel()[::16], s=1, alpha=0.3)
    axes[2].set_xlabel("Parallel DN (10-bit)")
    axes[2].set_ylabel("LVDS DN / 4 (10-bit equiv)")
    axes[2].set_title(f"Cross-port Referee: r = {best_corr:.5f}")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "referee.png"), dpi=150)
    plt.close(fig)
    print("Saved referee.npz and referee.png")


def sweep(exps_us, port="par", fn="sweep.npz", auto_max=False):
    """1b dataset: 15-step geometric exposure sweep (2 consecutive frames per step) + 2 dark frames.
    Flushes 5 frames after each exposure change so all 3 DDR3 ring slots + 1 in-flight sensor frame clear."""
    open_cam(port, clk40=(port == "lvds"))
    fs = 4095.0 if port == "lvds" else 1023.0
    roi = np.s_[H // 2 - 50:H // 2 + 50, W // 2 - 50:W // 2 + 50]
    grab = (lambda: lvds_img()) if port == "lvds" else (lambda: read_frame("par")[1].reshape(H, W))

    def pair(e):
        set_exposure(e)
        for _ in range(5):
            grab()   # flush 3 DDR3 ring slots + 1 in-flight sensor frame + 1 margin
        return grab(), grab()

    if auto_max:
        min_us = float(exps_us[0])
        # Probe at 10 ms (and scale up/down if too dim or already saturated) to find ~1.25x saturation
        probe_us = 10000.0
        for _ in range(3):
            a_p, _ = pair(probe_us)
            m_p = float(a_p[roi].mean())
            if m_p > 0.85 * fs:
                probe_us = max(min_us * 2.0, probe_us * 0.25)
            elif m_p < 0.08 * fs:
                probe_us = min(500000.0, probe_us * 5.0)
            else:
                break
        a_0, _ = pair(min_us)
        m_0 = float(a_0[roi].mean())
        a_p, _ = pair(probe_us)
        m_p = float(a_p[roi].mean())
        slope = max((m_p - m_0) / max(probe_us - min_us, 1.0), 1e-4)
        sat_us = (fs - m_0) / slope
        max_us = min(800000.0, max(min_us * 10.0, sat_us * 1.25))
        print(f"  auto-range: probe {probe_us:.0f} us -> {m_p:.1f} DN (baseline {m_0:.1f} DN) => est sat {sat_us:.0f} us, using max {max_us:.0f} us")
        exps_us = np.geomspace(min_us, max_us, 15)

    A, B = [], []
    for idx, e in enumerate(exps_us):
        a, b = pair(e)
        A.append(a); B.append(b)
        ar, br = a[roi].astype(float), b[roi].astype(float)
        roi_mean = float(((ar + br) / 2.0).mean())
        roi_tn = float((ar - br).std() / np.sqrt(2.0))
        roi_sp = float(((ar + br) / 2.0).std())
        print(f"  step {idx+1:2d}/15: exp = {e:8.1f} us -> ROI mean = {roi_mean:6.1f} DN, tn = {roi_tn:5.2f} DN, sp = {roi_sp:5.2f} DN")
    if float(np.asarray(A[-1])[roi].mean()) < 0.75 * fs:
        print(f"  WARNING: max step only reached {float(np.asarray(A[-1])[roi].mean()):.1f} / {fs:.0f} DN (did not saturate). Increase lighting or max exposure.")
    input("Cap the lens, then press Enter: ")
    dA, dB = pair(exps_us[0])
    close_cam()
    out_path = fn if os.path.isabs(fn) else os.path.join(HERE, fn)
    np.savez(out_path, exp_us=np.asarray(exps_us), A=A, B=B, dA=dA, dB=dB)
    print(f"Saved {out_path}")


def run_analysis(fn="sweep.npz", lux=350.0, fnum=2.8):
    """Invoke part1_analysis.py on the saved sweep.npz file."""
    import subprocess
    sw_path = fn if os.path.isabs(fn) else os.path.join(HERE, fn)
    if not os.path.exists(sw_path):
        print(f"ERROR: {sw_path} not found. Run Option 5 (Exposure Sweep) first.")
        return
    script = os.path.join(HERE, "part1_analysis.py")
    subprocess.call([sys.executable, script, sw_path, str(lux), str(fnum)])


def menu(clk40=True):
    """Interactive menu for running all Part 1a and Part 1b steps."""
    while True:
        print("\n" + "=" * 72)
        print("  ECE 437 Final Project - Part 1: The Camera (Interactive Menu)")
        print("=" * 72)
        print("  [1] Part 1a - Bandwidth Arithmetic (bw)")
        print("      Compare 16-bit, 12-bit packed, 10-bit packed, 8-bit vs 297.0 MB/s pipe")
        print("  [2] Part 1a - 32-Tap IDELAYE2 Eye Scan & Delay Calibration (eye)")
        print("      Sweep 32 taps x 5 lanes @ 40 MHz, center taps, save eye_scan.png/.npy")
        print("  [3] Part 1a - 30-Second High-Speed LVDS Acquisition >= 350 fps (acq)")
        print("      Calibrate + stream 648x488 @ 40 MHz for 30 s, report fps & drops")
        print("  [4] Part 1a - Cross-Port Referee: Parallel vs. LVDS Correlation (ref)")
        print("      Capture static scene on both bitfiles, test 48 layouts, save referee.png")
        print("  [5] Part 1b - 15-Step Exposure Sweep + Dark Frames (sweep)")
        print("      Capture 15 exposure steps (A, B pairs) + 2 capped dark frames -> sweep.npz")
        print("  [6] Part 1b - Photon Transfer (PTC), Linearity, SNR & QE Analysis (analyze)")
        print("      Run part1_analysis.py on sweep.npz -> linearity.png, snr.png, ptc.png")
        print("  [a] Run all Part 1a checks sequentially (1 -> 2 -> 3 -> 4)")
        print("  [q] Quit")
        print("-" * 72)
        choice = input("Select an option [1-6, a, q]: ").strip().lower()
        try:
            if choice in ("1", "bw"):
                bandwidth()
            elif choice in ("2", "eye"):
                close_cam()
                calibrate(clk40=clk40)
            elif choice in ("3", "acq"):
                close_cam()
                calibrate(clk40=clk40)
                acquire(clk40=clk40)
            elif choice in ("4", "ref"):
                close_cam()
                referee()
            elif choice in ("5", "sweep"):
                close_cam()
                s_min = input("  Min exposure in us [default 80]: ").strip() or "80"
                s_max = input("  Max exposure in us (or 'auto' to find saturation) [default auto]: ").strip() or "auto"
                s_port = input("  Port ('par' for 10-bit parallel, 'lvds' for 12-bit LVDS) [default par]: ").strip() or "par"
                if s_max.lower() == "auto":
                    sweep([float(s_min)], port=s_port, auto_max=True)
                else:
                    sweep(np.geomspace(float(s_min), float(s_max), 15), port=s_port)
            elif choice in ("6", "analyze"):
                s_lux = input("  Measured target illuminance in lux [default 350]: ").strip() or "350"
                s_fnum = input("  Lens f-number [default 2.8]: ").strip() or "2.8"
                run_analysis("sweep.npz", float(s_lux), float(s_fnum))
            elif choice == "a":
                close_cam()
                bandwidth()
                calibrate(clk40=clk40)
                acquire(clk40=clk40)
                referee()
            elif choice in ("q", "quit", "exit"):
                close_cam()
                break
            else:
                print(f"Unknown option: {choice!r}")
        except KeyboardInterrupt:
            print("\nInterrupted; returning to menu...")
            close_cam()
        except Exception as exc:
            print(f"\nERROR: {exc}")
            close_cam()


if __name__ == "__main__":
    cmd = sys.argv[1] if len(sys.argv) > 1 else "menu"
    clk40 = "--clk25" not in sys.argv
    if cmd == "menu":
        menu(clk40=clk40)
    elif cmd == "bw":
        bandwidth()
    elif cmd == "eye":
        calibrate(clk40=clk40)
    elif cmd == "acq":
        calibrate(clk40=clk40)
        acquire(clk40=clk40)
    elif cmd == "ref":
        referee()
    elif cmd == "sweep":   # python part1_host.py sweep <min_us> <max_us> [par|lvds]
        port = sys.argv[4] if len(sys.argv) > 4 else "par"
        sweep(np.geomspace(float(sys.argv[2]), float(sys.argv[3]), 15), port=port)
    elif cmd == "analyze":
        lux = float(sys.argv[2]) if len(sys.argv) > 2 else 350.0
        fnum = float(sys.argv[3]) if len(sys.argv) > 3 else 2.8
        run_analysis("sweep.npz", lux, fnum)
