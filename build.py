#!/usr/bin/env python3
"""ECE 437 Final Project - build & simulation entry point (Windows / macOS / Linux).

    python build.py --sim             run sim/tb_lab10.v (parallel build) in xsim
    python build.py --sim --lvds      run sim/tb_lab10.v (LVDS=1, 25 & 40 MHz) in xsim
    python build.py                   synthesise parallel bitstream (bitfile/SensorBoard_Top.bit)
    python build.py --lvds            synthesise LVDS bitstream (bitfile/SensorBoard_Top_lvds.bit)
"""
import argparse
import glob
import os
import shutil
import subprocess
import sys
import tempfile
from pathlib import Path

ROOT = Path(os.path.abspath(os.path.dirname(__file__)))


def find_vivado_bin():
    """Locate the Vivado bin directory on PATH or standard Xilinx install locations."""
    w = shutil.which("vivado")
    if w:
        return Path(w).resolve().parent
    candidates = []
    if sys.platform == "win32":
        candidates.extend(sorted(glob.glob(r"C:\Xilinx\Vivado\*\bin"), reverse=True))
    else:
        for base in ("/tools/Xilinx/Vivado", "/opt/Xilinx/Vivado", os.path.expanduser("~/Xilinx/Vivado")):
            candidates.extend(sorted(glob.glob(os.path.join(base, "*", "bin")), reverse=True))
    for c in candidates:
        if os.path.isdir(c):
            return Path(c)
    return None


def tool_path(vbin, name):
    if vbin is None:
        p = shutil.which(name)
        if p:
            return str(p)
        print(f"ERROR: '{name}' not found. Put Vivado on PATH or install under C:\\Xilinx\\Vivado.")
        sys.exit(1)
    if sys.platform == "win32":
        bat = vbin / f"{name}.bat"
        if bat.is_file():
            return str(bat)
    exe = vbin / name
    return str(exe)


def run_cmd(cmd, cwd):
    print("+ " + " ".join(str(c) for c in cmd), flush=True)
    r = subprocess.run([str(c) for c in cmd], cwd=str(cwd))
    if r.returncode != 0:
        print(f"ERROR: '{Path(str(cmd[0])).name}' exited with code {r.returncode}")
        sys.exit(r.returncode)


def run_sim(lvds=False):
    vbin = find_vivado_bin()
    xvlog = tool_path(vbin, "xvlog")
    xelab = tool_path(vbin, "xelab")
    xsim = tool_path(vbin, "xsim")
    vivado_root = vbin.parent

    tag = "lvds" if lvds else "par"
    work_dir = Path(tempfile.gettempdir()) / f"ece437_fp_sim_{tag}"
    shutil.rmtree(work_dir, ignore_errors=True)
    work_dir.mkdir(parents=True, exist_ok=True)

    for f in sorted((ROOT / "hdl").glob("*.v")):
        shutil.copy2(f, work_dir / f.name)
    for f in sorted((ROOT / "sim").glob("*.v")):
        shutil.copy2(f, work_dir / f.name)

    xpm_files = [
        vivado_root / "data/ip/xpm/xpm_cdc/hdl/xpm_cdc.sv",
        vivado_root / "data/ip/xpm/xpm_memory/hdl/xpm_memory.sv",
        vivado_root / "data/ip/xpm/xpm_fifo/hdl/xpm_fifo.sv",
    ]
    glbl = vivado_root / "data/verilog/src/glbl.v"
    v_files = [f.name for f in sorted(work_dir.glob("*.v"))]

    xvlog_cmd = [xvlog, "-work", "work"]
    if lvds:
        xvlog_cmd.extend(["-d", "CMV_LVDS"])
    run_cmd([xvlog, "-sv", "-work", "work"] + xpm_files, work_dir)
    run_cmd(xvlog_cmd + [glbl] + v_files, work_dir)
    xelab_cmd = [
        xelab, "-debug", "typical",
        "-L", "unisims_ver", "-L", "secureip",
        "-top", "tb_lab10", "-top", "glbl", "-snapshot", "tb_lab10",
    ]
    run_cmd(xelab_cmd, work_dir)

    log_name = "sim_lvds.log" if lvds else "sim.log"
    log_path = ROOT / "sim" / log_name
    print(f"+ {xsim} tb_lab10 -R  (logging to {log_path})", flush=True)
    with open(log_path, "w", encoding="utf-8") as lf:
        p = subprocess.Popen(
            [xsim, "tb_lab10", "-R"],
            cwd=str(work_dir),
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            text=True,
        )
        for line in p.stdout:
            sys.stdout.write(line)
            lf.write(line)
        p.wait()
        if p.returncode != 0:
            sys.exit(p.returncode)


def run_build(lvds=False):
    vbin = find_vivado_bin()
    vivado = tool_path(vbin, "vivado")

    tag = "lvds" if lvds else "par"
    stage_dir = Path(tempfile.gettempdir()) / f"fp_build_{tag}"
    shutil.rmtree(stage_dir, ignore_errors=True)
    for sub in ("hdl", "constraints", "vivado", "sim", "opalkelly"):
        src = ROOT / sub
        if src.exists():
            shutil.copytree(src, stage_dir / sub)
    (stage_dir / "build").mkdir(exist_ok=True)
    (stage_dir / "bitfile").mkdir(exist_ok=True)

    cmd = [
        vivado, "-mode", "batch",
        "-source", str(stage_dir / "vivado" / "build.tcl"),
        "-log", str(stage_dir / "build" / f"vivado_{tag}.log"),
        "-journal", str(stage_dir / "build" / f"vivado_{tag}.jou"),
    ]
    if lvds:
        cmd.extend(["-tclargs", "lvds"])
    run_cmd(cmd, stage_dir)

    (ROOT / "bitfile").mkdir(exist_ok=True)
    (ROOT / "build").mkdir(exist_ok=True)
    for bf in (stage_dir / "bitfile").glob("*.bit"):
        shutil.copy2(bf, ROOT / "bitfile" / bf.name)
    for rf in (stage_dir / "build").glob("*.*"):
        if rf.is_file():
            shutil.copy2(rf, ROOT / "build" / rf.name)
    bit_name = "SensorBoard_Top_lvds.bit" if lvds else "SensorBoard_Top.bit"
    print(f"BUILD COMPLETE: {ROOT / 'bitfile' / bit_name}")


def main():
    ap = argparse.ArgumentParser(description="ECE 437 Final Project build and simulation")
    ap.add_argument("--sim", action="store_true", help="run sim/tb_lab10.v in xsim")
    ap.add_argument("--lvds", action="store_true", help="build or simulate the LVDS receiver variant")
    args = ap.parse_args()
    if args.sim:
        run_sim(lvds=args.lvds)
    else:
        run_build(lvds=args.lvds)


if __name__ == "__main__":
    main()
