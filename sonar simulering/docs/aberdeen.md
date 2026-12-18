# Compare a measured Ping360 scan with a simulation

Start with case 01. This is the baseline without a suspended test target.
The [data descriptor](https://github.com/junayed/Sonar-Scan-Dataset-with-Ping-360/blob/main/Ping360%20-%20Data-Descriptor.pdf)
shows the setup on pages 2–3 and the first scan on page 4. The
[dataset by Hasan and colleagues](https://github.com/junayed/Sonar-Scan-Dataset-with-Ping-360)
contains 20 cases. The following PowerShell commands download one file to
the ignored output folder and open the comparison from the simulator directory.

```powershell
New-Item -ItemType Directory -Force output/ping-study | Out-Null
$url = 'https://raw.githubusercontent.com/junayed/Sonar-Scan-Dataset-with-Ping-360/b716c624a49cb9360a402c00b83e2a58faa0146c/Dataset%20CSV/01_S1_G1.csv'
Invoke-WebRequest $url -OutFile output/ping-study/01.csv
.\build-vscode\sonar_viewer.exe --config examples/aberdeen-01.cfg --ping-csv output/ping-study/01.csv
```

**Settings → Pool → Pools...** loads a preset immediately. Choose a file
number, then **Baseline** or **RX fit to case 01**. If the recording is
missing, drop it on the viewer. Dropping a scene `.cfg` loads a custom pool.

**Left** shows the simulated receiver at the current settings. **Right**
shows the original intensity bytes. Select **Replay** below or drag
another case onto the viewer. **Back** returns to the normal panel. Choose
**Raw → Compare** to reopen the pair. Loading a recording changes no
geometry. Cases 02–20 require their own target layouts for a matched test.

## What matches

- The [preset](../examples/aberdeen-01.cfg) has a 6 m by 3 m rectangular pool.
  The sonar sits at mid-width, 15 cm below the surface and faces down the
  length. The experiment reports fresh water at 10 °C, medium gain G1, head
  down, forward 180° coverage and 7 m maximum range.
- Each semicolon-separated row has an angle in gradians and 1,200 bytes,
  nearest first. All 20 files had each bearing from 100 to 300 once. Mapping
  to the viewer uses `(600 - angle) % 400`. This places 200 straight ahead and
  100 to the left. Check handedness with a surveyed asymmetric target before
  using the data for navigation. Sample centres use `(i + 0.5) * 7 / 1200` m.
  The 5.83 mm sample spacing does not establish spatial accuracy.
- Files have no ping timestamps. Replay uses file order at 40 rows per
  simulated second. Missing angles remain unmeasured. Display inspection
  can distinguish an unmeasured angle from a measured zero.
- Assumptions include 2 m water depth, 10 cm sensor offset from the end wall,
  a nominal sound speed of 1,447 m/s, pulse duration, material responses,
  beam sampling and all receiver coefficients. The mount, wires and other
  pool fittings in the photos are omitted. The G1 response and the complete
  sensor processing chain are unknown.

## Baseline comparison

These results use the 201 forward bearings in case 01 and the preset as
shipped. The comparison uses original polar bins at nominal ranges of
0.75–7 m, before pixel sampling. Both panels show the median and fraction at
code 255. The simulator's log conversion is illustrative. Equal codes do
not imply equal acoustic power.

| Statistic over 215,271 samples per source | Simulator | CSV 01 |
| --- | ---: | ---: |
| Fraction at 0 | 47.20% | 15.60% |
| Median code | 4 | 88 |
| 95th percentile code | 108 | 255 |
| Fraction at 255 | 0.02% | 11.81% |

The near region is a separate discrepancy. Below 0.75 m, 53.86% of the
recorded samples are at 255. The simulator excludes near returns and
receiver noise there. These bytes may include transmit leakage or recovery
effects. The CSV alone cannot identify the cause. Even case 02 at the same
nominal gain has a median of 45 above the cutoff. A single noise adjustment
based on case 01 would be a poor calibration.

## What changed in the receiver

[RX fit to case 01](../examples/aberdeen-rx.cfg) is an exploratory adjustment
of the code distribution on a subset of the same scan. It uses a floor of
2.51e-16, a 53 dB span, mean additive noise of 1e-15 and live sampling.
The absolute energy units are arbitrary. No recorded intensities are inserted
into simulated pings. Use **Overlay** with matching ranges to see where the
simulated (cyan) and measured (red) signals coincide (white). The orientation
and position come from the preset. There is no automatic registration.

| Case 01, 0.75–7 m | Baseline | RX fit | Recording |
| --- | ---: | ---: | ---: |
| Median code | 4 | 90 | 88 |
| Zero | 47.20% | 8.96% | 15.60% |
| Clipped | 0.02% | 12.10% | 11.81% |
| Mean absolute change between adjacent range bins | 0.82 | 10.32 | 19.38 |

Even after adjusting brightness the simulation is too smooth. Adjacent-bin
differences include real edges and cannot identify electronic noise alone.
Across 20 files the median of this statistic is 16.25. At water backscatter
coefficients of 0, 1e-9, 1e-8, 1e-7 and 1e-6 per metre, fitted simulator
medians are 44, 58, 90, 127 and 128. Raising water return alone in the
baseline leaves clipping near 0.02%. The water coefficient, receiver gain
and background cannot be uniquely recovered from one intensity histogram.
Point scatterers stay separate as a stress test.

## Detection directly on all 20 files

**Walls** and **Objects** toggle file annotations. Pause replay for a new
fit using only the latest received byte row per bearing. The file pipeline
uses normalized codes, with no simulated wall dimensions, labels or pose.
Each file covers only half a turn. Contours can be extracted from partial
wall support. The rectangular echo and shadow methods requiring a complete
pool fix are unavailable. There is no vehicle position fix from this test.

| Method | End wall | Side walls | Candidates | Candidates in empty case 01 | Nominal X matches |
| --- | ---: | ---: | ---: | ---: | ---: |
| Standard | 0/20 | 14/40 | 38 | 1 | 2/57 |
| Broad edges | 20/20 | 20/40 | 127 | 3 | 22/57 |

Standard uses the existing peak extractor. Broad edges votes for the first
sample at or above 92% followed by samples above 80% over a 9 cm run.
Contours still use the original samples. Wall scoring allows 10 degrees
of normal error and 20 cm offset error relative to 5.90 m ahead and 1.50 m
on either side. Broad edges never got both sides right in the same scan.
This method was developed on these files and needs independent testing.

The descriptor gives wire positions along the pool. Each candidate inside
the lateral limits can match one target within 30 cm along X. An X match
can occur by chance, especially with 127 candidates. Lateral ground truth
is missing, so this is insufficient to measure object detection accuracy.

## Confined-MSIS

The [second dataset](https://github.com/NGC4MR-YJ/Confined-MSIS) includes a
[tank diagram](https://github.com/NGC4MR-YJ/Confined-MSIS/blob/main/Experimental%20scene%20set%20up.pdf).
Select **A–G** under **Pools...**. The [5 m square preset](../examples/confined-msis.cfg)
uses B as its default. X starts at the left, Y at the bottom. F and G are
estimated from the sketch. Depth, height, yaw and acoustic model are assumed.
The sensor model is unconfirmed. Do not use these samples to set Ping360 gain.

The A–G files contain 4,153 rows, 237 bins per row over 10 m, 3.6 degree
steps and 96 unique bearings each. Missing angles stay blank. The benchmark
uses the last row per bearing, allows wider bearing gaps and finds 3–4 wall
lines per file. Their positions are unverified. The separate Tank A format
is unsupported.

## Reproduce the comparison

See [all rows, wall normals, offsets and object centres](recording-results.csv)
and the [benchmark](../tests/recording_benchmark.cpp). Place Aberdeen files
01.csv through 20.csv (or original NN_S1_G1.csv names) in output/ping-study.
Optional A–G files go in msis-A.txt through msis-G.txt there, or retain
the original MSIS Sonar Data/A/result.txt directory layout. Source recordings
are local inputs. Run from the simulator directory.

```powershell
cmake -S . -B build-pool-benchmark -DSONAR_BUILD_BENCHMARK=ON
cmake --build build-pool-benchmark --target sonar_recordings
./build-pool-benchmark/sonar_recordings.exe output/ping-study examples/aberdeen-01.cfg
./build-pool-benchmark/sonar_recordings.exe output/ping-study examples/aberdeen-rx.cfg
```

The combined CSV keeps measured rows once. The second run's sim- rows
are labelled rx-. The off to stress suffixes follow the water levels above.
The fit names direct and plateau mean Standard and Broad edges. They do
not identify direct acoustic paths.

## Where clean images come from

1. [Propagation and receiver](../src/simulator.cpp) use geometric paths,
   intensity integration, optional speckle and additive noise, pulse shaping
   and optional logarithmic quantization. A repeated ping at the same pose,
   scene time and seed repeats the noise realization in Fixed noise mode.
   Live noise changes water speckle and electronics per acquisition and
   keeps the additive background outside pulse shaping.
2. [Raw](../visualization/raw_scan.cpp) preserves one row per acquired
   bearing. With a simulated 8-bit receiver it recovers its codes from the
   quantized levels. Ideal-energy mode uses a fixed 100 dB display scale.
   The file reader preserves the original unsigned bytes. Neither display
   uses the strongest bin of the scan as a reference.
3. **Filtered** caps each byte at the median of three or five samples along
   its own bearing. It leaves unmeasured angles, zeros and edge bins alone.
   [Model](../visualization/view.cpp) is the former processed display.
   It can normalize a whole snapshot again, select the strongest sample
   around a pixel, isolate simulated path classes or suppress clutter.
   Route updates replace snapshots or sectors. Only the corrected motion
   view and supported estimate projection move samples into a new frame.
4. [Simulation inference](../visualization/model.cpp) still uses the simulator's
   analytical scans. It knows the pool dimensions and can use simulated
   relative poses. The recorded file never supplies a vehicle fix. These
   comparisons do not validate simulated position errors on real hardware.

The [Blue Robotics message definition](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/)
describes intensity samples. Raw here means those samples, not a waveform
from the transducer. The Nantes ROS driver
[updates image sectors](https://github.com/CentraleNantesRobotics/ping360_sonar/blob/299d19625289c2410e60496a442c9be8c82141e1/ping360_sonar/src/ping360_node.cpp#L243-L259)
from received bytes. Its [fallback emulator](https://github.com/CentraleNantesRobotics/ping360_sonar/blob/299d19625289c2410e60496a442c9be8c82141e1/ping360_sonar/src/sonar_interface.cpp#L183-L195)
draws random values with bearing- and range-dependent probability. It is
useful for driver and image update tests. It has no pool geometry or acoustic
return paths.
