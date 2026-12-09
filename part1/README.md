# Part 1 ? Camera link and sensor characterization

The 40 MHz LVDS receiver aligns against the CMV300 training pattern, scans per-lane input delay, and feeds the same downstream FIFO format as the parallel capture path. The host receives full-resolution frames and analyzes paired exposures to characterize the sensor. See the [camera handout](../Part%201%20%E2%80%93%20The%20Camera.pdf).

## Run Part 1

Follow the [project setup](../README.md#installation-and-startup), then run `python part1/part1_host.py` from the repository root.

| Menu | Operation |
| --- | --- |
| `[1]` | Compare candidate pixel formats with measured USB pipe bandwidth |
| `[2]` | Scan all five LVDS lanes and select the center of each passing window |
| `[3]` | Record a 30-second full-resolution acquisition and count frame drops |
| `[4]` | Compare parallel and LVDS images of a fixed scene |
| `[5]` | Capture paired exposures and capped dark frames |
| `[6]` | Generate linearity, SNR, and photon-transfer plots and compute sensor metrics |

## Camera link results

| Measurement | Target or saved result |
| --- | --- |
| Full-resolution delivery | Target ?350 fps at 648 ? 488 for ?30 s. Saved run delivered **438.39 fps** over **30.0007 s**, with 13,152 frames, six drops, six sequence gaps, and no FIFO overflow. [Acquisition data](acq_stats.npz) |
| Eye scan | Capture each lane's passing window, choose its center, and report width and both margins in taps and picoseconds. The scan uses **78.125 ps per tap**. The saved passing windows reach the upper scan limit, so their measured widths are lower bounds. Temperature, board differences, and cable length can consume timing margin. [Eye scan](eye_scan.png) |
| Cross-port comparison | Saved fixed-scene correlation **0.98759**. [Comparison plot](referee.png) |
| Host pixel format | Two pixels per three bytes. At 350 fps the packed payload is **166.0 MB/s**, versus **221.4 MB/s** for 16-bit words. At 480 fps the respective payload rates are **227.7 MB/s** and **303.6 MB/s**, compared with the measured **297.0 MB/s** sustained block-pipe rate. These payload calculations exclude block padding. |

## Sensor characterization

Keep the camera and lighting fixed and record target illuminance, meter or app, and lens f-number. Capture two frames per exposure at about 15 settings from minimum exposure through saturation, plus a capped pair at minimum exposure. Use the central 100 ? 100 pixels. The mean and spatial spread come from the pair average. Temporal noise comes from the standard deviation of the difference divided by ?2, which cancels the static pixel pattern.

- **Linearity.** Plot mean signal against exposure with temporal-noise error bars and spatial spread. Fit the region below saturation and report R? and the largest deviation as a percentage of full scale, with its exposure.
- **SNR.** Plot mean signal divided by temporal noise on log axes. Mark the read-to-shot-noise crossover, explain the shot-noise slope, and report peak SNR in ratio and dB with its exposure.
- **Photon transfer.** Fit temporal variance against mean signal in the shot-noise region. Use the inverse slope for conversion gain and the intercept for read noise, then compare with the capped-pair estimate. Locate saturation and report full well in DN and electrons.
- **Dynamic range and quantum efficiency.** Compare full well divided by read noise with the datasheet in ratio and dB. Estimate QE inside the linear region from dark-subtracted electrons divided by incident photons. Record illuminance, paper reflectance, f-number, lens transmission, source efficacy, effective wavelength, pixel pitch, and the uncertainty of the inputs.

The [historical analysis transcript](analysis_results.txt) reports **60.6 dB** dynamic range using dark-frame read noise. The current [exposure sweep](sweep.npz) ends at approximately **3,418 DN** in the central region. The current script rejects it because it cannot confirm both a saturation plateau and variance roll-off. A sweep extending through saturation is needed to reproduce a full-well and dynamic-range result from the current data. The archived [linearity](linearity.png), [SNR](snr.png), and [photon-transfer](ptc.png) plots remain available for reference.

To analyze a completed sweep from the repository root, supply its own measured illuminance, f-number, and meter name:

```sh
python part1/part1_analysis.py path/to/sweep.npz <lux> <f-number> "<meter>"
```
