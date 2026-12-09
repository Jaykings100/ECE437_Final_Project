# Part 2 ? Sensor acquisition and closed-loop tracking

The FPGA acquires six I?C streams alongside CMV300 video. The host detects a compact bright target and commands the motor to rotate the camera so the target moves toward the image center. See the [project handout](../Final%20Project.pdf) and [installation instructions](../README.md#installation-and-startup).

## Run Part 2

Run `python part2/part2_host.py` from the repository root. Use `--help` to list the command-line equivalents.

| Menu | Operation |
| --- | --- |
| `[1]` | Record simultaneous full-resolution video and six sensor streams |
| `[2]` | Poll the ADT7420 at 100 Hz to observe repeated values |
| `[3]` | Open the live camera and six-sensor dashboard |
| `[4]` | Summarize I?C bus rise-time measurements |
| `[5]`, `[r]` | Characterize repeatable PWM bursts or issue one burst |
| `[6]` | Track a bright target, show the live image, and save error and loss data |
| `[7]` | Time the motor drive and accelerometer response, using a software burst or flashlight step |
| `[8]` | Analyze saved data and regenerate plots, including the earlier image-based latency plot |

`python part2/part2_host.py live2a` opens the dashboard without the menu. Optional positional arguments set duration in seconds and exposure in milliseconds, for example `live2a 10 5`. Close the window or press Ctrl+C to stop. Offline analysis uses `python part2/part2_host.py analyze` and needs no FrontPanel SDK. Recording commands write new data to their corresponding archive paths.

## Simultaneous acquisition

- [x] **Full-resolution video and six sensor streams.** The [30.00 s run](part2a_run30s.npz) delivered **13,136 frames at 437.83 fps** at 648 ? 488 with zero camera-ring drops, zero telemetry FIFO drops, and zero sensor error flags.
- [x] **Individual sensor rates.** Measured temperatures, humidity, pressure, capacitance, magnetometer, and accelerometer rates were **4.167, 12.500, 74.998, 50.001, 219.997, and 399.987 Hz**, respectively.
- [x] **Common timestamps.** The FPGA records sensor reads and camera frame events on a **6.3 MHz** timebase. The [timeline](part2a_timeline.png) and [accelerometer interval histogram](part2a_interval_hist.png) show cadence and jitter.
- [x] **100 Hz oversampling experiment.** The [temperature archive](part2a_temp100hz.npz) contains 500 samples, with 481 of 499 consecutive pairs repeating. See the [staircase plot](part2a_temp100hz.png).
- [ ] **I?C rise time.** The 150 kHz run recorded zero bus errors. The estimated 30?70% rise times of **1.32?1.33 ?s** exceed the 300 ns Fast-mode limit used in the analysis.

## Closed-loop tracking

Use one channel of the Pmod DHB1 with direction on DIR and PWM on EN. The FPGA takes EN low before reversing direction and disables drive when the controller stops or updates go stale. The configured detector requires a compact spot with a raw peak of at least 3,000 DN and local contrast of at least 500 DN. For optional angle measurements, orient the rig so rotation changes the accelerometer's gravity components, sample after settling, and measure the near-center degrees-per-pixel scale and its uncertainty.

| Saved trial | RMS error | P95 absolute error | Target loss | Controller rate |
| --- | ---: | ---: | ---: | ---: |
| [Stationary](part2b_trial_stationary.npz) | 267.96 px | 319.27 px | 45.8% | 14.1 Hz |
| [Moving slow](part2b_trial_moving_slow.npz) | 148.42 px | 246.58 px | 39.2% | 15.8 Hz |
| [Moving fast](part2b_trial_moving_fast.npz) | 106.11 px | 182.36 px | 19.7% | 15.8 Hz |

Error metrics use valid detections along the controlled axis. Loss uses all evaluated frames. The archives report a camera frame cadence of **243.7 fps** from the hardware frame period. See the [tracking plot](part2b_tracking.png).

- [ ] **Actuator repeatability.** Apply several duty and duration settings in both directions. Measure the settled shift of a fixed reference, report repeat spread and the smallest reliably detectable command, and compare matched same-direction and reversal trials. The [saved burst measurements](part2b_actuator.npz) show intermittent displacement, with a maximum absolute shift of **52.98 px**. A reliable minimum command is still open.
- [ ] **Centering at two distinct speeds.** Demonstrate motor-driven camera centering with a stationary target and two different speeds over the same path. Both saved moving trials record a **2.00 s** traversal. The saved errors and losses above do not establish reliable centering.
- [ ] **Two-stage loop latency.** Measure first target-change frame to applied motor drive, then drive to first detectable camera motion against a fixed reference. The [image-based archive](part2b_latency.npz) contains one observation of **6.36 ms** to drive and **434.32 ms** to detectable image motion. The current camera-marker selection still needs exact trigger-frame pairing.
- [ ] **Measured error budget.** Measure fixed-camera centroid jitter, actuator variability, reversal and low-command effects, and each target's image speed with the camera held fixed. Estimate lag in pixels as image speed times measured loop latency. Compare delivered camera rate, controller update rate, and motor response time to identify the limiting stage. The saved data do not establish a dominant contributor.

## Accelerometer response timing

Option `[7]` monitors the accelerometer mounted on the moving assembly. It prints the baseline, threshold, drive marker, peak response, and detected onset. The [response plot](part2b_motor_response.png) aligns the acceleration traces to drive onset. The [archive](part2b_motor_response.npz) contains three software-triggered bursts at **180/255 duty for 40 ms**. Their drive-to-accelerometer delays were **80.39, 4.24, and 6.35 ms**. Acceleration can include vibration. Use the fixed-reference image measurement for the camera-motion endpoint.

## Source files

- [part2_host.py](part2_host.py) implements the menu, live views, and recording workflows.
- [part2_system.py](part2_system.py) configures the devices and decodes FPGA records.
- [part2_analysis.py](part2_analysis.py) computes statistics and generates plots.
- [tb_part2.v](tb_part2.v) exercises the I?C engine, sequencer, and PWM controller. The Vivado build uses the RTL in [hdl/](../hdl/).
