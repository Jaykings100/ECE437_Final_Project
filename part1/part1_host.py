"""Part 1 host: bandwidth arithmetic, eye scan + calibration, 30 s acquisition, cross-port referee,
exposure sweep.   Usage: python part1_host.py bw|eye|acq|ref|sweep
Wired to the Lab 9/10 CMV300 driver (python/cmv300.py)."""
import os
import sys
import time
import itertools
import json
import subprocess
from pathlib import Path
try:
    import numpy as np
except ModuleNotFoundError:
    _p314 = r"C:\Program Files\Python314\python.exe"
    if os.path.exists(_p314) and os.path.normcase(sys.executable) != os.path.normcase(_p314):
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
from cmv300 import CMV300, LVDS_LANES, EP_BTPIPE, LINE_CLKS, T_TAP_LOAD

W, H = 648, 488
TAP_PS = 1e12 / (32 * 2 * 200e6)    # IDELAYE2 tap @ 200 MHz REFCLK = 78.125 ps
UI_PS_40 = 1e12 / 480e6             # 40 MHz CLK_IN * 12 bits = 480 Mb/s -> 2083.33 ps UI
UI_PS_25 = 1e12 / 300e6             # 25 MHz CLK_IN * 12 bits = 300 Mb/s -> 3333.33 ps UI
TRAIN = 0x055                       # must match the sensor's training-pattern register (regs 61/62)
PIPE_MBPS = 297.0                   # Lab 10 M3c measured sustained BTPipeOut bandwidth: 475,136 B / 1.60 ms = 297.0 MB/s

def frames(cam, n, discard=0):
    for _ in range(discard):
        cam.grab_frame(timeout=5)
    return [cam.grab_frame(timeout=5) for _ in range(n)]

def bandwidth(fps=350):
    """TA Check 2: state pixel format and justify from measured BTPipe bandwidth arithmetic."""
    fps_sensor_40 = 480  # CMV300 datasheet full-frame LVDS rate at 40 MHz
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


def center_from_hits(hits):
    edges = np.flatnonzero(np.diff(np.r_[False, hits >= 250, False]))
    if not edges.size:
        raise ValueError("No passing taps for this lane")
    starts, ends = edges[::2], edges[1::2]
    i = np.argmax(ends - starts)
    left, right = starts[i], ends[i] - 1
    center = (left + right + 1) // 2
    return int(center), right - left + 1, center - left, right - center

def calibrate(clk40=True):
    """Sweep 32 IDELAY taps on all 5 LVDS lanes, center each lane's tap, plot eye_scan.png, and save eye_scan.npy."""
    ui_ps = UI_PS_40 if clk40 else UI_PS_25
    with CMV300(LVDS_BITFILE) as cam:
        cam.set_clk40(clk40)
        cam.power_up()
        cam.configure(rows=H, skip=0)
        hits = eye_scan(cam, train=TRAIN)

        ops = []
        print(f"IDELAYE2 scan @ {'40 MHz (480 Mb/s, UI = 2083 ps)' if clk40 else '25 MHz (300 Mb/s, UI = 3333 ps)'}, "
              f"1 tap = {TAP_PS:.3f} ps:")
        for i in range(5):
            c, w, lm, rm = center_from_hits(hits[:, i])
            cam.lvds_select(i, c, train=TRAIN, freeze=False)
            cam.cam_trigger(T_TAP_LOAD)
            time.sleep(0.004)
            st = cam.lvds_status()
            ops.append(c)
            bar = "".join("#" if h >= 250 else ("+" if h >= 128 else ".") for h in hits[:, i])
            print(f"  lane {i} ({LVDS_LANES[i]:4s}): |{bar}| open {w:2d} taps = {w*TAP_PS:4.0f} ps "
                  f"({w*TAP_PS/ui_ps:4.0%} UI), op tap {c:2d} (slips={st['slips']}, half={st['half']}), "
                  f"margin -{lm}/+{rm} taps = -{lm*TAP_PS:.0f}/+{rm*TAP_PS:.0f} ps")
        cam.lvds_wait_lock()

        # Save taps for subsequent commands
        taps_path = os.path.join(ROOT, "build", "lvds_taps.json")
        os.makedirs(os.path.dirname(taps_path), exist_ok=True)
        with open(taps_path, "w") as f:
            json.dump(dict(enumerate(ops)), f)
        np.save(os.path.join(HERE, "eye_scan.npy"), hits)

    fig, ax = plt.subplots(figsize=(8, 3.6))
    im = ax.imshow(hits.T / 255.0, aspect="auto", cmap="Greens", vmin=0, vmax=1, extent=(-0.5, 31.5, 4.5, -0.5))
    ax.plot(ops, range(5), "rx", ms=11, mew=2.2, label="operating point")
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
    print(f"Saved {out_png} and eye_scan.npy. Passing runs touching a scan limit are lower bounds.")


def acquire(T=30.0, clk40=True, exposure_lines=10):
    if T <= 0:
        raise ValueError("Acquisition duration must be positive")
    with CMV300(LVDS_BITFILE) as cam:
        cam.warn_if_usb2()
        cam.acq_start(rows=H, exposure=exposure_lines, free_run=True, clk40=clk40)
        chunk, fb = 16, cam.frame_blocks(H) * 1024
        buf = bytearray(chunk * fb)
        sequences = []

        def read_chunk():
            rc = cam.dev.ReadFromBlockPipeOut(EP_BTPIPE, 1024, buf)
            if rc != len(buf):
                raise RuntimeError(f"Pipe read returned {rc}, expected {len(buf)} bytes")
            trailers = np.frombuffer(buf, dtype=np.uint8).reshape(chunk, fb)[:, -4:]
            if not np.all(trailers[:, 1:] == (0x56, 0x4d, 0x43)):
                raise RuntimeError("Missing frame sequence tags. Build the updated LVDS bitfile with build.py --lvds.")
            return trailers[:, 0].copy()

        cam.stream_on()
        try:
            read_chunk()
            start_drops = cam.ring_status()["frames_dropped"]
            t0 = time.perf_counter()
            while not sequences or time.perf_counter() - t0 < T:
                sequences.append(read_chunk())
            dt = time.perf_counter() - t0
            status = cam.ring_status()
            overflow = cam.cam_status()["fifo_overflow"]
            last_img = cam.unpack_frame(np.frombuffer(buf, dtype=np.uint8)[-fb:], H)
        finally:
            try:
                cam.stream_off()
            finally:
                cam.acq_stop()

    seq = np.concatenate(sequences)
    gaps = int(((np.diff(seq.astype(int)) - 1) % 256).sum())
    drops = (status["frames_dropped"] - start_drops) % 65536
    fps = len(seq) / dt
    np.save(os.path.join(HERE, "acq_seq.npy"), seq)
    Path(HERE, "acq_frame.pgm").write_bytes(f"P5\n{W} {H}\n4095\n".encode() + last_img.astype(">u2").tobytes())
    np.savez(os.path.join(HERE, "acq_stats.npz"), frames=len(seq), seconds=dt, fps=fps,
             clk_mhz=40 if clk40 else 25, frame_shape=(H, W), drops=drops, gaps=gaps, fifo_overflow=overflow)
    print(f"{len(seq)} frames ({W}x{H}) in {dt:.2f} s = {fps:.1f} fps ({fps * fb / 1e6:.1f} MB/s), "
          f"ring drops {drops}, sequence gaps {gaps}, FIFO overflow {overflow}")
    print("PASS" if clk40 and dt >= 30 and fps >= 350 and not overflow else "Below acceptance target")

def unscramble(raw, perm=(0, 1, 2, 3), flip=False):
    """FIFO order (4 channels per clock) -> image. Two rows per row-time, each row split into halves;
    perm maps channel -> (even-L, even-R, odd-L, odd-R); flip reverses right halves."""
    p = raw.reshape(H // 2, W // 2, 4)[..., list(perm)]
    img = np.empty((H, W), raw.dtype)
    for k, (r0, c0) in enumerate(((0, 0), (0, 1), (1, 0), (1, 1))):
        img[r0::2, c0 * W // 2:(c0 + 1) * W // 2] = p[..., k][:, ::-1] if flip and c0 else p[..., k]
    return img


def referee(n=8, exposure_us=6000.0):
    averages = []
    for bitfile in (DEFAULT_BITFILE, LVDS_BITFILE):
        print(f"Capturing {n} frames on {bitfile}")
        with CMV300(bitfile) as cam:
            cam.acq_start(rows=H, clk40=cam.lvds, exposure_ms=exposure_us / 1000)
            averages.append(np.mean([img for img, _ in frames(cam, n, discard=3)], axis=0))
    par, lvds = averages
    raw = np.stack((lvds[0::2, :W//2], lvds[0::2, W//2:], lvds[1::2, :W//2], lvds[1::2, W//2:]), axis=-1)
    corr = np.corrcoef(par.ravel(), lvds.ravel())[0, 1]
    if not np.isfinite(corr):
        raise ValueError("Referee needs a static scene with visible contrast on both ports")
    candidates = [(np.corrcoef(unscramble(raw, p, f).ravel(), par.ravel())[0, 1], p, f)
                  for p in itertools.permutations(range(4)) for f in (False, True)]
    for r, perm, flip in sorted(candidates, reverse=True)[:4]:
        print(f"corr {r:.5f}  perm {perm}  flip {flip}")
    print(f"Driver layout correlation: {corr:.5f}")
    np.savez(os.path.join(HERE, "referee.npz"), par=par, lvds=lvds, corr=corr)


    fig, axes = plt.subplots(1, 3, figsize=(12, 3.8))
    axes[0].imshow(par, cmap="gray")
    axes[0].set_title(f"Parallel port ({n}-frame avg)")
    axes[1].imshow(lvds, cmap="gray")
    axes[1].set_title(f"LVDS port ({n}-frame avg)")
    axes[2].scatter(par.ravel()[::16], (lvds / 4.0).ravel()[::16], s=1, alpha=0.3)
    axes[2].set_xlabel("Parallel DN (10-bit)")
    axes[2].set_ylabel("LVDS DN / 4 (10-bit equiv)")
    axes[2].set_title(f"Cross-port Referee: r = {corr:.5f}")
    fig.tight_layout()
    fig.savefig(os.path.join(HERE, "referee.png"), dpi=150)
    plt.close(fig)
    print("Saved referee.npz and referee.png")


def sweep(min_us=None, max_us=None, port="par", fn="sweep.npz"):
    if port not in ("par", "lvds"):
        raise ValueError("Choose par or lvds")
    max_safe_us = 230000  # Ring timeout is 250 ms, including parallel readout.
    if any(x is not None and not 0 < x <= max_safe_us for x in (min_us, max_us)):
        raise ValueError(f"Exposure must be positive and at most {max_safe_us} us")
    roi = np.s_[H // 2 - 50:H // 2 + 50, W // 2 - 50:W // 2 + 50]
    with CMV300(LVDS_BITFILE if port == "lvds" else DEFAULT_BITFILE) as cam:
        cam.acq_start(rows=H, clk40=cam.lvds)
        fs = 4095 if cam.lvds else 1023
        line_us = LINE_CLKS * 1e6 / cam.clk_in_hz
        overlap_us = (163 + 48 * cam.spi_read(58)[0]) * line_us / LINE_CLKS
        min_us = overlap_us if min_us is None else max(min_us, overlap_us)

        def pair(us):
            lines = cam.set_exposure_ms((us - overlap_us + line_us) / 1000)
            (a, ia), (b, ib) = frames(cam, 2, discard=5)
            if (ib["seq"] - ia["seq"]) % 256 != 1:
                raise RuntimeError("Exposure pair is not consecutive")
            return overlap_us + (lines - 1) * line_us, a, b

        if max_us is None:
            baseline = pair(min_us)[1][roi].mean()
            probe = max(2 * min_us, 1000)
            while probe <= max_safe_us:
                actual, a, _ = pair(probe)
                level = a[roi].mean()
                if level > 0.2 * fs:
                    scale = 1.4 if level >= 0.9 * fs else 1.3 * (fs - baseline) / (level - baseline)
                    max_us = min(max_safe_us, actual * scale)
                    break
                probe *= 2
            if max_us is None:
                raise ValueError("Target is too dim for auto-range. Increase illumination.")
        if not 0 < min_us < max_us:
            raise ValueError("Exposure bounds must be positive and increasing")
        times, A, B = [], [], []
        knee = max_us / 1.3
        steps = np.r_[np.geomspace(min_us, knee, 13), max_us / 1.15, max_us] if knee > min_us else np.geomspace(min_us, max_us, 15)
        for requested in steps:
            actual, a, b = pair(requested)
            if times and actual == times[-1]:
                continue
            times.append(actual)
            A.append(a)
            B.append(b)
            print(f"{actual:10.1f} us   ROI mean {(a[roi].mean() + b[roi].mean()) / 2:7.2f} / {fs} DN")
        input("Cap the lens, then press Enter: ")
        _, dA, dB = pair(times[0])
    out = Path(HERE, fn)
    np.savez(out, exp_us=times, A=A, B=B, dA=dA, dB=dB, full_scale=fs)
    print(f"Saved {out}")

def run_analysis(fn="sweep.npz", lux=0, fnum=0, meter=""):
    subprocess.run([sys.executable, str(Path(HERE, "part1_analysis.py")), str(Path(HERE, fn)),
                    str(lux), str(fnum), meter], check=True)


def menu(clk40=True):
    def acq():
        calibrate(clk40)
        acquire(clk40=clk40)

    def capture_sweep():
        low = input("Min exposure in us [sensor minimum]: ").strip()
        high = input("Max exposure in us [auto]: ").strip().lower()
        port = input("Port [par or lvds]: ").strip() or "par"
        sweep(float(low) if low else None, float(high) if high and high != "auto" else None, port)

    def analyze():
        lux = float(input("Measured target lux [0 skips QE]: ") or 0)
        fnum = float(input("Lens f-number: ")) if lux else 0
        meter = input("Lux meter or app name: ").strip() if lux else ""
        run_analysis(lux=lux, fnum=fnum, meter=meter)

    def all_link_checks():
        bandwidth()
        acq()
        referee()

    actions = {
        "1": ("Bandwidth arithmetic", bandwidth),
        "2": ("Five-lane eye scan", lambda: calibrate(clk40)),
        "3": ("30-second acquisition", acq),
        "4": ("Cross-port referee", referee),
        "5": ("Exposure sweep and dark frames", capture_sweep),
        "6": ("Linearity, SNR, PTC, DR and QE", analyze),
        "a": ("All link checks", all_link_checks),
    }
    while True:
        for key, (label, _) in actions.items():
            print(f"[{key}] {label}")
        choice = input("[q] Quit\nSelect: ").strip().lower()
        if choice == "q":
            return
        try:
            actions[choice][1]()
        except (Exception, KeyboardInterrupt) as exc:
            print(f"Check stopped: {exc}")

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
        sweep(float(sys.argv[2]), None if sys.argv[3] == "auto" else float(sys.argv[3]), port)
    elif cmd == "analyze":
        lux = float(sys.argv[2]) if len(sys.argv) > 2 else 0
        fnum = float(sys.argv[3]) if len(sys.argv) > 3 else 0
        run_analysis("sweep.npz", lux, fnum, sys.argv[4] if len(sys.argv) > 4 else "")
