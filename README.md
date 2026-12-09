# Real-time camera tracking and sensor characterization

An FPGA streams full-resolution video from a CMV300 camera while collecting six I?C sensor streams. A Python controller detects a bright target and drives a geared motor to rotate the camera toward it. The project measures the camera link, sensor response, and tracking loop on the same rig.

- [Part 1 ? Camera link and sensor characterization](part1/README.md)
- [Part 2 ? Sensor acquisition, live dashboard, and tracking](part2/README.md)

## Devices and data flow

| Device | Role |
| --- | --- |
| Opal Kelly XEM7310-A75 with Xilinx Artix-7 and DDR3 | Receives and buffers camera frames, schedules sensor reads, drives the motor PWM, and sends data over USB 3.0 using FrontPanel |
| CMV300 image sensor | 648 ? 488 imaging with a 40 MHz input clock in LVDS mode. The parallel port provides a reference image path. |
| Sensor expansion board | ADT7420 temperature, HTS221 humidity, LPS35HW pressure, AD7156 capacitance, and LSM303DLHC magnetometer and accelerometer across two I?C buses |
| Digilent Pmod DHB1 and Shayang Ye IG220053X00085R | One H-bridge channel drives the 6 V geared DC motor on the rotating camera arm. FPGA signals provide direction and PWM enable. |
| Python host | Configures the FPGA, unpacks 12-bit frames, displays live video and telemetry, commands the tracker, and analyzes captured data |

The LVDS receiver uses the camera training pattern to align its lanes and calibrate input delay. Packed frames pass through the DDR3 ring and a FrontPanel Block Pipe. The sensor sequencer sends sensor readings, camera frame markers, and motor-drive events over a second pipe using one FPGA timebase. See the [board reference](docs/SENSOR_BOARD.md), [interface map](INTERFACE.md), and [pin constraints](constraints/sensor_board.xdc).

## Installation and startup

Use Python 3 with NumPy and Matplotlib. For board access, install the Opal Kelly FrontPanel SDK for your OS and Python version. Set `OK_API_PATH` to the SDK's Python API directory if discovery fails. On Windows, `OK_DLL_PATH` can point to the directory containing the FrontPanel DLL. The loader and its search paths are in [python/fp_api.py](python/fp_api.py).

From the repository root, using the same Python interpreter for installation and execution:

```sh
python -m pip install numpy matplotlib
python part1/part1_host.py
python part2/part2_host.py
```

Connect the XEM7310 over USB 3.0 for high-rate capture. Launch live displays from a graphical Python session. The offline analysis commands in the part READMEs work with the saved datasets and need no connected FPGA.

## FPGA builds

The host uses the bitstreams in [bitfile/](bitfile/). To regenerate them, install AMD Vivado with Artix-7 support and put its executable on `PATH`.

```sh
python build.py --lvds
python build.py
python build.py --sim --lvds
```

The first command builds the LVDS bitstream, the second builds the parallel reference, and the third runs the LVDS camera simulation. The build takes the active RTL from [hdl/](hdl/) and the board pin assignments from [constraints/](constraints/). The build flow and DDR3 configuration are in [vivado/](vivado/).

## Project targets

The camera must deliver at least 350 full-resolution frames per second for 30 seconds with drops reported. The integrated system acquires all six sensor streams at their individual maximum rates alongside video, with each sensor read and frame hardware-timestamped on a common clock. The tracking loop physically rotates the camera to center a bright target. Tracking measurements report pixel error and target loss, time the two stages of loop latency, and use bench measurements to explain the dominant error sources. See the [project handout](Final%20Project.pdf) and the [camera handout](Part%201%20%E2%80%93%20The%20Camera.pdf).
