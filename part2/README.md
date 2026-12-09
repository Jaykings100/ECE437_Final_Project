# Camera, sensor telemetry, and target tracking

Part 2 combines a CMV300 camera, six I²C sensors, and a PWM-driven camera arm. The FPGA timestamps sensor readings, frame events, and motor commands on a shared clock. The host reads the telemetry, displays live video, and commands the motor from the bright target's offset from the image center.

## Run the software

Install NumPy and Matplotlib in the Python environment you use to run the project. Hardware commands also need the Opal Kelly FrontPanel SDK built for that Python version. Set `OK_API_PATH` if the SDK is outside the default locations searched by `python/fp_api.py`.

From the repository root:

```sh
python -m pip install numpy matplotlib
python part2/part2_host.py --help
python part2/part2_host.py
python part2/part2_host.py live2a
python part2/part2_host.py analyze
```

The live dashboard uses a USB reader thread and displays the most recent frame alongside sensor values and rates. Close the window or press Ctrl+C to stop. Optional positional arguments specify duration in seconds and exposure in milliseconds, for example `live2a 10 5`. Use a graphical Python session for the dashboard.

Offline analysis works without a board or FrontPanel installation. It reads the saved NPZ files beside the scripts and regenerates the plots there. Hardware recording commands write new data to the corresponding archive filenames.

## Motor response timing

Menu option `[7]` records the FPGA drive marker and the response of the accelerometer mounted on the moving assembly. It prints each trial's stationary baseline, detection threshold, and peak response. The output files `part2b_motor_response.npz` and `part2b_motor_response.png` capture the response trace relative to motor drive. The accelerometer can pick up vibration as well as arm movement. The camera-marker-to-drive interval is an estimate because the latest marker is used without matching it to the trigger image. The earlier image-based latency archive is kept separately.

## Code map

| File | Role |
| --- | --- |
| `part2_host.py` | Command-line entry point, live dashboard, acquisition, tracking, and bench measurements |
| `part2_system.py` | Sensor setup, telemetry decoding, and motor commands |
| `part2_analysis.py` | Offline statistics and plots for recorded runs |
| `tb_part2.v` | FPGA testbench for the I²C engine, sequencer, and motor PWM |
| `../hdl/` | FPGA sources used by the Vivado build. The matching Part 2 RTL files in this directory are reference copies. |

## Saved measurement checklist

This checklist reflects the files in this directory. The hardware demonstration has already taken place.

- [x] **Simultaneous camera and sensors.** The 30.03 s archive shows 13,264 full-resolution frames at 441.72 fps with one camera-ring drop. All six sensors reached their configured rates (4.17, 12.50, 75.00, 50.00, 220.00, and 400.00 Hz) with zero recorded sensor error flags and zero telemetry FIFO drops.
- [x] **Shared timeline.** The archive includes hardware timestamps for all six sensor streams and 13,264 frame events. The timeline and accelerometer interval histogram are included.
- [x] **Temperature oversampling.** The 100 Hz archive contains 500 samples. Of 499 consecutive pairs, 481 had identical values.
- [ ] **I²C rise time.** Acquisition ran at 150 kHz with zero logged bus errors. Earlier measurements put the estimated 30–70% rise time at about 1.32–1.33 µs, above the 300 ns Fast-mode limit used in the analysis.
- [ ] **Repeatable arm motion.** The actuator archive contains 72 bursts at six duty and duration settings in both directions. The largest settled image shift was 0.13 px, below the 1.5 px analysis threshold. A repeat run with a textured, fixed reference and measurable arm motion would establish the minimum reliable burst and quantify matched reversal effects.
- [ ] **Physical centering and moving trials.** The saved stationary trial had 130.50 px RMS error, 271.66 px P95 absolute error, and zero losses over 173 evaluated frames. The trial did not establish centering. The slow and fast trials along the same path have no saved data here.
- [ ] **Two-stage latency.** The timing routine needs to pair each analyzed image with its own hardware frame marker. An observed target change and motion of a fixed reference provide the endpoints for frame-to-command and command-to-motion timing. No latency archive is included.
- [ ] **Measured error budget.** Collect fixed-camera centroid jitter, motor repeatability, reversal and low-command effects, and fixed-camera target speed for both traversals. Multiply target speed by measured loop delay to estimate lag in pixels. Compare the observed tracking error with those measurements and the camera, controller, and motor timing.
