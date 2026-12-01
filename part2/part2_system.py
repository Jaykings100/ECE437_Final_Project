"""part2_system.py - Unified hardware interface for ECE 437 Final Project Part 2.

Wraps python/cmv300.py (Part 1 40 MHz LVDS camera) and adds:
  - Single-transaction I2C bus master (u_i2c, WireIn 0x01..0x03, WireOut 0x20..0x23)
  - Six-sensor initialization & factory calibration (ADT7420, HTS221, LPS35HW, AD7156, LSM303 mag/accel)
  - Hardware Sensor_Sequencer control & PipeOut 0xA2 16-byte record decoder (IDs 0..7)
  - Hardware Motor_Pwm controller for Digilent Pmod DHB1 (WireIn 0x0C..0x0D, WireOut 0x31)
"""
import math
import os
import struct
import sys
import time

try:
    import numpy as np
except ModuleNotFoundError:
    _p314 = r"C:\Program Files\Python314\python.exe"
    if os.path.exists(_p314) and os.path.normcase(sys.executable) != os.path.normcase(_p314):
        import subprocess
        raise SystemExit(subprocess.call([_p314, *sys.argv]))
    raise

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
sys.path.insert(0, os.path.join(ROOT, "python"))

from sensor_board import (
    DEFAULT_BITFILE,
    LVDS_BITFILE,
    EP_CTRL,
    EP_PARAM1,
    EP_PARAM2,
    EP_PARAM3,
    EP_RESULT0,
    EP_RESULT1,
    EP_RESULT2,
    EP_STATUS,
    EP_TRIG_IN,
)
from cmv300 import CMV300, EP_BTPIPE, T_CLEAR

# Part 2 FrontPanel endpoints (must match hdl/SensorBoard_Top.v and vivado/build.tcl)
EP_SEQ_CTRL   = 0x08
EP_SEQ_P01    = 0x09
EP_SEQ_P23    = 0x0A
EP_SEQ_P45    = 0x0B
EP_MOTOR_CTRL = 0x0C
EP_MOTOR_CFG  = 0x0D

EP_SEQ_STATUS   = 0x30
EP_MOTOR_STATUS = 0x31
EP_SEQ_PIPE     = 0xA2

OK_CLK_HZ = 100.8e6
TS_CLK_HZ = OK_CLK_HZ / 16.0          # 6.3 MHz hardware timestamp clock (158.730 ns / tick)
TS_TICK_S = 1.0 / TS_CLK_HZ

# Sensor metadata table (IDs 0..5 = I2C sensors, 6 = camera frame marker, 7 = motor marker)
SENSORS = {
    0: {"name": "ADT7420 temp",   "bus": 0, "addr": 0x48, "target_hz": 1000.0 / 240.0, "unit": "degC"},
    1: {"name": "HTS221 humid",   "bus": 0, "addr": 0x5F, "target_hz": 12.5,           "unit": "%RH"},
    2: {"name": "LPS35HW press",  "bus": 0, "addr": 0x5C, "target_hz": 75.0,           "unit": "hPa"},
    3: {"name": "AD7156 cap",     "bus": 1, "addr": 0x48, "target_hz": 50.0,           "unit": "pF"},
    4: {"name": "LSM303 mag",     "bus": 1, "addr": 0x1E, "target_hz": 220.0,          "unit": "G"},
    5: {"name": "LSM303 accel",   "bus": 1, "addr": 0x19, "target_hz": 400.0,          "unit": "g"},
    6: {"name": "CMV300 frame",   "bus": -1, "addr": 0,   "target_hz": 0.0,            "unit": "frame"},
    7: {"name": "Motor cmd",      "bus": -1, "addr": 0,   "target_hz": 0.0,            "unit": "cmd"},
}


def _s16(v):
    v &= 0xFFFF
    return v - 0x10000 if (v & 0x8000) else v


def _s24(v):
    v &= 0xFFFFFF
    return v - 0x1000000 if (v & 0x800000) else v


class Part2System:
    """Unified Part 2 hardware controller (camera + 6-sensor sequencer + Pmod DHB1 PWM motor)."""

    def __init__(self, bitfile=LVDS_BITFILE):
        self.cam = CMV300(bitfile=bitfile)
        self.hts_cal = None
        self.seq_running = False
        self.motor_stop()

    def close(self):
        try:
            self.motor_stop()
        except Exception:
            pass
        try:
            self.seq_stop()
        except Exception:
            pass
        try:
            self.cam.stream_off()
        except Exception:
            pass
        try:
            self.cam.acq_stop()
        except Exception:
            pass
        self.cam.close()

    def __enter__(self):
        return self

    def __exit__(self, *exc):
        self.close()

    # ------------------------------------------------------------------
    # Single-transaction I2C master (u_i2c, active when sequencer owns=0)
    # ------------------------------------------------------------------
    def i2c_xfer(self, bus, addr7, reg, write=False, data=0, nbytes=1, timeout=0.2, retries=2):
        sad_w = (addr7 & 0x7F) << 1
        p1 = sad_w | ((bus & 1) << 8)
        p2 = (reg & 0xFF) | ((data & 0xFF) << 8) | ((1 if write else 0) << 16)
        p3 = max(1, min(4, int(nbytes)))
        last_err = None
        for attempt in range(retries + 1):
            self.cam.wire_in(EP_PARAM1, p1)
            self.cam.wire_in(EP_PARAM2, p2)
            self.cam.wire_in(EP_PARAM3, p3)
            self.cam.trigger(0)
            t0 = time.perf_counter()
            while True:
                st = self.cam.wire_out(EP_STATUS)
                if (st & 2) and not (st & 1):
                    break
                if time.perf_counter() - t0 > timeout:
                    raise TimeoutError(f"I2C timeout bus={bus} addr=0x{addr7:02X} reg=0x{reg:02X} status=0x{st:08X}")
                time.sleep(0.0002)
            r0, r1, r2 = self.cam.wire_outs(EP_RESULT0, EP_RESULT1, EP_RESULT2)
            acks = r0 & 0xF
            if not acks and not (st & 4):
                # First received byte is in r1[31:24]
                out = [(r1 >> (24 - 8 * i)) & 0xFF for i in range(p3)]
                return out, r2
            last_err = RuntimeError(
                f"I2C NACK/err bus={bus} addr=0x{addr7:02X} reg=0x{reg:02X} acks=0x{acks:X} st=0x{st:08X}"
            )
            time.sleep(0.002)
        raise last_err

    def i2c_write(self, bus, addr7, reg, val):
        self.i2c_xfer(bus, addr7, reg, write=True, data=val, nbytes=1)

    def i2c_read(self, bus, addr7, reg, nbytes=1):
        out, _ = self.i2c_xfer(bus, addr7, reg, write=False, nbytes=nbytes)
        return out

    # ------------------------------------------------------------------
    # Initialize all 6 I2C sensors & load HTS221 factory calibration
    # ------------------------------------------------------------------
    def init_all_sensors(self, verbose=True):
        """Release bus ownership from sequencer, verify IDs, read HTS221 cal, and configure max ODRs."""
        self.seq_stop()
        time.sleep(0.005)

        ids = {}
        # 1. ADT7420 (Bus 0, 0x48): ID 0x0B == 0xCB; set 16-bit continuous (reg 0x03 = 0x80)
        adt_id = self.i2c_read(0, 0x48, 0x0B, 1)[0]
        self.i2c_write(0, 0x48, 0x03, 0x80)
        ids["ADT7420"] = f"0x{adt_id:02X} (expect 0xCB)"

        # 2. HTS221 (Bus 0, 0x5F): WHO_AM_I 0x0F == 0xBC; CTRL_REG1 0x20 = 0x87 (PD=1, BDU=1, 12.5 Hz)
        hts_id = self.i2c_read(0, 0x5F, 0x0F, 1)[0]
        self.i2c_write(0, 0x5F, 0x20, 0x87)
        self.hts_cal = self._read_hts221_cal()
        ids["HTS221"] = f"0x{hts_id:02X} (expect 0xBC)"

        # 3. LPS35HW (Bus 0, 0x5C): WHO_AM_I 0x0F == 0xB1; CTRL_REG1 0x10 = 0x52 (75 Hz, BDU=1), CTRL_REG2 0x11 = 0x10
        lps_id = self.i2c_read(0, 0x5C, 0x0F, 1)[0]
        self.i2c_write(0, 0x5C, 0x11, 0x10)
        self.i2c_write(0, 0x5C, 0x10, 0x52)
        ids["LPS35HW"] = f"0x{lps_id:02X} (expect 0xB1)"

        # 4. AD7156 (Bus 1, 0x48): config 0x0F default 0x19 (both channels enabled, continuous ~50 Hz)
        ad71_cfg = self.i2c_read(1, 0x48, 0x0F, 1)[0]
        self.i2c_write(1, 0x48, 0x0F, 0x19)
        ids["AD7156"] = f"cfg=0x{ad71_cfg:02X} (expect 0x19)"

        # 5. LSM303DLHC Magnetometer (Bus 1, 0x1E): IRA/B/C 0x0A..0x0C == 48 34 33; CRA=0x1C (220 Hz), CRB=0x20, MR=0x00
        mag_id = self.i2c_read(1, 0x1E, 0x0A, 3)
        self.i2c_write(1, 0x1E, 0x00, 0x1C)
        self.i2c_write(1, 0x1E, 0x01, 0x20)
        self.i2c_write(1, 0x1E, 0x02, 0x00)
        ids["LSM303_MAG"] = " ".join(f"0x{b:02X}" for b in mag_id) + " (expect 0x48 0x34 0x33)"

        # 6. LSM303DLHC Accelerometer (Bus 1, 0x19): CTRL_REG1_A 0x20 = 0x77 (400 Hz XYZ), CTRL_REG4_A 0x23 = 0x88 (BDU, +-2g, HR)
        self.i2c_write(1, 0x19, 0x20, 0x77)
        self.i2c_write(1, 0x19, 0x23, 0x88)
        acc_c1 = self.i2c_read(1, 0x19, 0x20, 1)[0]
        ids["LSM303_ACC"] = f"CTRL1=0x{acc_c1:02X} (400 Hz XYZ)"

        if verbose:
            print("Initialized all 6 I2C sensors:")
            for k, v in ids.items():
                print(f"  {k:12s}: {v}")
        return ids

    def _read_hts221_cal(self):
        # HTS221 factory calibration regs 0x30..0x3F (bit 7 = auto-increment)
        c0 = self.i2c_read(0, 0x5F, 0xB0, 4)   # 0x30..0x33
        c1 = self.i2c_read(0, 0x5F, 0xB4, 4)   # 0x34..0x37
        c2 = self.i2c_read(0, 0x5F, 0xB8, 4)   # 0x38..0x3B
        c3 = self.i2c_read(0, 0x5F, 0xBC, 4)   # 0x3C..0x3F
        h0_rh = c0[0] / 2.0
        h1_rh = c0[1] / 2.0
        t_msb = c1[1]  # reg 0x35
        t0_c = (c0[2] | ((t_msb & 0x03) << 8)) / 8.0
        t1_c = (c0[3] | (((t_msb >> 2) & 0x03) << 8)) / 8.0
        h0_t0 = _s16(c1[2] | (c1[3] << 8))
        h1_t0 = _s16(c2[2] | (c2[3] << 8))
        t0_out = _s16(c3[0] | (c3[1] << 8))
        t1_out = _s16(c3[2] | (c3[3] << 8))
        return {
            "h0_rh": h0_rh, "h1_rh": h1_rh, "h0_t0": h0_t0, "h1_t0": h1_t0,
            "t0_c": t0_c, "t1_c": t1_c, "t0_out": t0_out, "t1_out": t1_out,
        }

    # ------------------------------------------------------------------
    # Hardware Sensor_Sequencer (WireIn 0x08..0x0B, WireOut 0x30, PipeOut 0xA2)
    # ------------------------------------------------------------------
    def seq_status(self):
        v = self.cam.wire_out(EP_SEQ_STATUS)
        return {
            "present": bool(v & 0x80000000),
            "dropped": (v >> 16) & 0xFF,
            "overflow": bool(v & 0x8000),
            "fifo_words": v & 0x1FFF,
            "fifo_records": (v & 0x1FFF) // 4,
            "raw": v,
        }

    def seq_start(self, own0=True, own1=True, frame_markers=True, motor_markers=True,
                  overrides=None, tick_div=168):
        """Start the hardware 6-sensor sequencer.
        overrides: optional dict {sensor_id (0..5): period_in_0p1ms}, e.g. {0: 100} -> ADT7420 @ 100 Hz.
        tick_div:  SCL = 100.8 MHz / (4 * tick_div). 168 -> 150.0 kHz (default), 252 -> 100 kHz, 126 -> 200 kHz.
        """
        ov = [0] * 6
        if overrides:
            for k, val in overrides.items():
                ov[int(k)] = int(val) & 0xFFFF
        # First disable cleanly so rising edge of bit 0 resets FIFO & timestamp
        self.cam.wire_in(EP_SEQ_CTRL, 0)
        self.cam.wire_in(EP_SEQ_P01, (ov[1] << 16) | ov[0])
        self.cam.wire_in(EP_SEQ_P23, (ov[3] << 16) | ov[2])
        self.cam.wire_in(EP_SEQ_P45, (ov[5] << 16) | ov[4])
        ctrl = (
            1
            | (2 if own0 else 0)
            | (4 if own1 else 0)
            | (8 if frame_markers else 0)
            | (16 if motor_markers else 0)
            | ((int(tick_div) & 0xFF) << 8)
        )
        self.cam.wire_in(EP_SEQ_CTRL, ctrl)
        self.seq_running = True

    def seq_stop(self):
        # Clear enable first while keeping bus ownership briefly so any in-flight I2C
        # transaction finishes cleanly with its STOP condition before releasing the buses.
        if self.seq_running:
            self.cam.wire_in(EP_SEQ_CTRL, 0x06)
            time.sleep(0.003)
        self.cam.wire_in(EP_SEQ_CTRL, 0)
        self.seq_running = False

    def drain_records(self, max_records=512):
        """Read all complete 16-byte records currently waiting in PipeOut 0xA2.
        Returns a numpy structured array or list of raw tuples (id, seq, len, flags, ts, w2, w3)."""
        st = self.seq_status()
        nrec = min(max_records, st["fifo_records"])
        if nrec <= 0:
            return []
        buf = self.cam.read_pipe(nrec * 16, addr=EP_SEQ_PIPE)
        raw = bytes(buf)
        recs = []
        for off in range(0, nrec * 16, 16):
            w0, ts, w2, w3 = struct.unpack_from("<IIII", raw, off)
            sid = w0 & 0xFF
            seq = (w0 >> 8) & 0xFF
            ln = (w0 >> 16) & 0xFF
            flags = (w0 >> 24) & 0xFF
            recs.append((sid, seq, ln, flags, ts, w2, w3))
        return recs

    def decode_payload(self, sid, w2, w3):
        """Decode (w2, w3) payload words of sensor ID `sid` into physical units."""
        # Byte 0 is in w2[31:24], byte 1 in w2[23:16], ..., byte 7 in w3[7:0]
        b = [
            (w2 >> 24) & 0xFF, (w2 >> 16) & 0xFF, (w2 >> 8) & 0xFF, w2 & 0xFF,
            (w3 >> 24) & 0xFF, (w3 >> 16) & 0xFF, (w3 >> 8) & 0xFF, w3 & 0xFF,
        ]
        if sid == 0:  # ADT7420 16-bit temperature
            raw16 = _s16((b[0] << 8) | b[1])
            return {"temp_c": raw16 / 128.0, "raw": raw16}
        if sid == 1:  # HTS221 humidity + temp (little-endian L, H)
            h_raw = _s16(b[0] | (b[1] << 8))
            t_raw = _s16(b[2] | (b[3] << 8))
            if self.hts_cal and (self.hts_cal["h1_t0"] != self.hts_cal["h0_t0"]):
                c = self.hts_cal
                rh = c["h0_rh"] + (h_raw - c["h0_t0"]) * (c["h1_rh"] - c["h0_rh"]) / (c["h1_t0"] - c["h0_t0"])
                tc = c["t0_c"] + (t_raw - c["t0_out"]) * (c["t1_c"] - c["t0_c"]) / max(1, (c["t1_out"] - c["t0_out"]))
            else:
                rh, tc = float(h_raw), float(t_raw)
            return {"rh_pct": rh, "temp_c": tc, "raw_h": h_raw, "raw_t": t_raw}
        if sid == 2:  # LPS35HW pressure (3B LE) + temp (2B LE)
            p_raw = _s24(b[0] | (b[1] << 8) | (b[2] << 16))
            t_raw = _s16(b[3] | (b[4] << 8))
            return {"press_hpa": p_raw / 4096.0, "temp_c": t_raw / 100.0, "raw_p": p_raw}
        if sid == 3:  # AD7156 capacitance CH1, CH2 (12 MSBs of big-endian 16-bit)
            ch1 = ((b[0] << 8) | b[1]) >> 4
            ch2 = ((b[2] << 8) | b[3]) >> 4
            # Full-scale 4 pF range (0x000..0xFFF -> 0..4 pF nominal)
            return {"ch1_pf": ch1 * 4.0 / 4095.0, "ch2_pf": ch2 * 4.0 / 4095.0, "ch1_raw": ch1, "ch2_raw": ch2}
        if sid == 4:  # LSM303DLHC Magnetometer (big-endian, X, Z, Y order!)
            mx = _s16((b[0] << 8) | b[1]) / 1100.0
            mz = _s16((b[2] << 8) | b[3]) / 980.0
            my = _s16((b[4] << 8) | b[5]) / 1100.0
            return {"mx_g": mx, "my_g": my, "mz_g": mz, "mag_g": math.sqrt(mx * mx + my * my + mz * mz)}
        if sid == 5:  # LSM303DLHC Accelerometer (little-endian, left-justified 12-bit, 1 mg/LSB @ +-2g)
            ax = (_s16(b[0] | (b[1] << 8)) >> 4) * 1e-3
            ay = (_s16(b[2] | (b[3] << 8)) >> 4) * 1e-3
            az = (_s16(b[4] | (b[5] << 8)) >> 4) * 1e-3
            tilt_xz = math.degrees(math.atan2(ax, az))
            tilt_yz = math.degrees(math.atan2(ay, az))
            return {"ax_g": ax, "ay_g": ay, "az_g": az, "tilt_xz_deg": tilt_xz, "tilt_yz_deg": tilt_yz}
        if sid == 6:  # Camera frame marker
            return {"frame_count": w2 & 0xFFFF, "frame_period_clks": w3 & 0xFFFFFF}
        if sid == 7:  # Motor command marker
            cont = bool(w2 & 0x80000000)
            direction = int(bool(w2 & 0x40000000))
            duty = (w2 >> 16) & 0xFF
            dur_0p1ms = w2 & 0xFFFF
            pwm_div = (w3 >> 16) & 0xFFFF
            wd_ms = w3 & 0xFFFF
            return {
                "cont": cont, "dir": direction, "duty": duty,
                "dur_ms": dur_0p1ms * 0.1, "pwm_div": pwm_div, "wd_ms": wd_ms,
            }
        return {"w2": w2, "w3": w3}

    # ------------------------------------------------------------------
    # Hardware Motor_Pwm (Digilent Pmod DHB1 on PMOD_A & PMOD_B)
    # ------------------------------------------------------------------
    def motor_config(self, pwm_freq_hz=20000.0, watchdog_ms=150):
        pwm_div = max(1, min(65535, int(round(OK_CLK_HZ / (256.0 * float(pwm_freq_hz))))))
        actual_hz = OK_CLK_HZ / (256.0 * pwm_div)
        self.cam.wire_in(EP_MOTOR_CFG, ((int(watchdog_ms) & 0xFFFF) << 16) | pwm_div)
        return actual_hz, pwm_div

    def motor_status(self):
        v = self.cam.wire_out(EP_MOTOR_STATUS)
        return {
            "active": bool(v & 1),
            "dir": (v >> 1) & 1,
            "en": bool(v & 4),
            "watchdog_tripped": bool(v & 8),
            "cmd_seq": (v >> 8) & 0xFF,
            "rem_ms": ((v >> 16) & 0xFFFF) * 0.1,
        }

    def motor_stop(self):
        self.cam.wire_in(EP_MOTOR_CTRL, 0)
        self.cam.trigger(3)

    def motor_burst(self, direction, duty, duration_ms, pwm_freq_hz=20000.0, wait=True):
        """Apply a repeatable timed PWM burst (EN=0 -> deadtime -> DIR -> PWM EN -> EN=0).
        direction: 0 (CW/+) or 1 (CCW/-); duty: 0..255; duration_ms: float (0.1 ms resolution)."""
        actual_hz, _ = self.motor_config(pwm_freq_hz=pwm_freq_hz)
        dur_0p1 = max(1, min(65535, int(round(float(duration_ms) * 10.0))))
        d_byte = max(0, min(255, int(round(duty))))
        base = 1 | ((int(direction) & 1) << 1) | (d_byte << 8) | (dur_0p1 << 16)
        self.cam.wire_in(EP_MOTOR_CTRL, base)
        self.cam.wire_in(EP_MOTOR_CTRL, base | 4)   # rising edge of burst_go
        self.cam.wire_in(EP_MOTOR_CTRL, base)
        if wait:
            time.sleep(dur_0p1 * 0.0001 + 0.005)
            t0 = time.perf_counter()
            while self.motor_status()["active"] and (time.perf_counter() - t0 < 2.0):
                time.sleep(0.002)
        return actual_hz

    def motor_track_cmd(self, direction, duty, watchdog_ms=150, pwm_freq_hz=20000.0):
        """Issue or refresh a continuous watchdog-guarded PWM drive command for closed-loop tracking.
        Passing duty == 0 brings EN low immediately."""
        d_byte = max(0, min(255, int(round(duty))))
        if d_byte == 0:
            self.cam.wire_in(EP_MOTOR_CTRL, 0)
            return
        self.motor_config(pwm_freq_hz=pwm_freq_hz, watchdog_ms=watchdog_ms)
        val = 1 | ((int(direction) & 1) << 1) | 8 | (d_byte << 8)
        self.cam.wire_in(EP_MOTOR_CTRL, val)
        self.cam.trigger(2)  # kick watchdog & stamp marker on change

    def read_accel_settled(self, n_samples=20):
        """Read settled LSM303 accelerometer (g vector + tilt angles). Works whether sequencer is on or off."""
        was_running = self.seq_running
        if not was_running:
            self.seq_start(own0=False, own1=True, frame_markers=False, motor_markers=False)
            time.sleep(0.02)
        self.drain_records(512)
        vals = []
        t0 = time.perf_counter()
        while len(vals) < n_samples and (time.perf_counter() - t0 < 1.0):
            for sid, seq, ln, flags, ts, w2, w3 in self.drain_records(256):
                if sid == 5 and flags == 0:
                    vals.append(self.decode_payload(5, w2, w3))
            time.sleep(0.005)
        if not was_running:
            self.seq_stop()
        if not vals:
            return None
        ax = float(np.mean([v["ax_g"] for v in vals]))
        ay = float(np.mean([v["ay_g"] for v in vals]))
        az = float(np.mean([v["az_g"] for v in vals]))
        return {
            "ax_g": ax, "ay_g": ay, "az_g": az,
            "tilt_xz_deg": math.degrees(math.atan2(ax, az)),
            "tilt_yz_deg": math.degrees(math.atan2(ay, az)),
            "n": len(vals),
        }
