# Pool position estimation benchmark

See [36 m missions](mission.md) for incremental 360° localization at 200 and
400 pings, stationary corrections and single-scan object detection.

See [CPU time per scan](timing.md) for headless ray tracing, self-localization,
object detection and tracking across sector sizes and CPU worker counts.

## Receiver sensitivity, 2026-12-13

The [60 scans](receiver.csv) use Balanced with all three object cues, 400
headings and known 50 × 25 m dimensions. Starting from examples/pool.cfg,
enable edge diffraction and irregular mix with seed 45. Repeat each pose
with zero and 20 objects. Each scan is independent. The display filter
does not enter the calculation.

| Receiver | Fixes | Median XY error | Worst XY error |
| --- | ---: | ---: | ---: |
| Baseline | 12/12 | 1.15 cm | 1.66 cm |
| Floor, clipping and 8-bit codes only | 12/12 | 1.51 cm | 22.89 cm |
| Full 8-bit trial | 12/12 | 0.39 cm | 1.46 cm |
| Trial with reported ranges scaled by 1.01 | 9/12 | 20.06 cm | 51.08 cm |
| Trial with 10 times the noise mean | 11/12 | 2.36 cm | 3.09 cm |

Errors cover successful fixes only. Blank errors are missed fixes. Both
8-bit modes use floor 2e-14 and span 70 dB. The trial also enables beam
taper, pulse shaping, speckle 0.65 and mean noise 1e-14. The improved
median cannot be attributed to digitization. These six poses and one
object seed measure sensitivity in simulation. Hardware accuracy remains open.

| Case | X, Y, Z in metres | Yaw in degrees |
| --- | --- | ---: |
| center | 25, 12.5, 1.5 | 0 |
| off | 10, 7.5, 1.5 | 17 |
| corner | 2, 2, 1.5 | 37 |
| wall | 28, 1.5, 1.4 | 82 |
| upper | 34, 16, 2.2 | 125 |
| lower | 13, 17, 0.8 | 24 |

## Mixed objects, 2026-12-12

The [156 individual scans](mixed.csv) use Balanced, the known 50 × 25 m pool
dimensions, 3 m depth, 50 m range, 400 headings and Echo + Shadow + Contour.
Each row starts fresh, without tracking history, sector rescans or motion
compensation. These are single-scan candidates. Live Test also scores tracks
retained across scans, so its percentages are not directly comparable.

| Layout | Scans | Unique hits / objects | Within 50 cm of centre | Duplicate / unrelated candidates | Mean centre error on hits | XY fixes | Median / worst XY error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| Fixed 6 | 12 | 60/72 (83.3%) | 8/72 | 106 / 112 | 112.3 cm | 10/12 | 1.57 / 33.21 cm |
| Classic 6 | 36 | 185/216 (85.6%) | 183/216 | 8 / 249 | 18.6 cm | 36/36 | 1.44 / 2.08 cm |
| Mixed materials 6 | 36 | 161/216 (74.5%) | 158/216 | 32 / 295 | 20.3 cm | 36/36 | 1.45 / 2.34 cm |
| Mixed materials 15 | 36 | 398/540 (73.7%) | 391/540 | 79 / 311 | 19.6 cm | 36/36 | 1.21 / 13.07 cm |
| Mixed materials 30 | 36 | 683/1080 (63.2%) | 646/1080 | 121 / 358 | 22.5 cm | 36/36 | 1.50 / 22.93 cm |

Each layout uses the 12 Balanced normal cases below, with shallow X moved
from 32 to 34 m in every layout to clear fixed box 2. Seeds 45, 7 and 42
vary the mixed shapes and materials at fixed locations. Static fixed boxes
ignore the seed and run once. Several cases reuse the same pose with different
water or wall settings. These counts do not represent independent pool trials.

For scoring only, rotate candidates into pool XY using the true pose. Assign
each to the nearest footprint less than 0.50 m away. Keep the smallest centre
error per object and count other matches as duplicates. Unrelated candidates
fall outside every gate. The denominator includes occluded objects. Mean error
weights each unique hit equally. Blank errors mean no match or no two-axis fix.
The sonar XY error measures the inferred pool centre in the local frame.

- With the same seed 45 and six objects, fixed, classic and mixed materials
  placed 8, 66 and 56 of 72 centres within 50 cm respectively. Large boxes
  often produced a hit far from the centre. Size, orientation and reflection
  properties change together, so the comparison cannot isolate material effects.
- With 30 objects, the three centre scans found 68/90 objects versus 43/90
  near the corner. The corner also produced the largest mixed XY error
  (22.93 cm, seed 7). Across all mixed-material scans 106/108 fixes fell
  within 10 cm. This assumes a known rectangular pool and a level sensor.
- At the off-centre pose with 30 objects, adding 128 weak point scatterers
  raised unrelated candidates from 27 to 70 across three seeds. Hits fell
  from 57 to 52. Median XY error changed from 1.57 to 1.61 cm. A good wall
  fit alone gives little assurance that an individual candidate is real.

The 2026-12-02 run covered 23 scenarios and 69 filter evaluations. Each scenario
uses one simulated 400-heading scan. Relaxed, Balanced and Strict process the
same combined profiles. The batch starts from [pool.cfg](../../examples/pool.cfg)
and varies the parameters listed in [the results CSV](pool-estimation.csv).
Most scenarios use a level sonar in a 50 × 25 × 3 m pool. The batch varies
position, heading, depth, pool size, horizontal current and snapshot time,
continuous water scattering, point scatterer strength and seed, RMS wall
roughness, reflection budget, pulse duration and range sampling.

Position error is the Euclidean distance between the estimated and simulated
pool centres in sonar-local XY. This equals the error in the sonar position
relative to the centre. Blank error fields indicate that the filter could not
construct a two-axis estimate. Medians cover returned estimates only, and the
counts use all 23 scenarios.

| Filter | Two-axis estimates | Within 10 cm | Missing | Errors over 1 m | Median when returned | Worst returned error |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| Relaxed | 21 | 16 | 2 | 5 | 1.37 cm | 16.98 m |
| Balanced | 20 | 19 | 3 | 1 | 1.03 cm | 15.29 m |
| Strict | 18 | 16 | 5 | 2 | 1.23 cm | 23.56 m |

- Gentle water advection from 0 to 180 s yielded about 1 cm error with Balanced.
  Reverse flow and 100× continuous water backscatter also gave about 1 cm in
  their respective scenarios.
- Point-scatterer stress depended strongly on the seed. Balanced gave 1.55 cm
  with seed 42 and no two-axis result with seed 7. Relaxed returned errors of
  12.34 m and 8.72 m in those cases.
- Balanced gave 1.04 cm near the corner, where Strict returned a 23.56 m error.
  With the far wall outside the receive range, Balanced and Strict returned
  only one axis and Relaxed returned an 8.60 m error.
- Perfectly smooth walls gave no two-axis estimate with any preset. The
  point-scatterer, flow, roughness and acquisition changes in the combined
  stress case produced false positions with every preset.

Balanced gave the most estimates within 10 cm in this suite. The large errors
show why availability and outliers matter as much as median error. This is a
deterministic set of simulated scenarios, with uncalibrated acoustic weights
and a single frozen water snapshot per scan. Point-scatterer stress and
perfectly smooth walls are deliberately extreme. These results describe the
tested scenarios and do not establish field accuracy or failure rates.

## Balanced in expected pool conditions

A separate run evaluated Balanced in [12 scenarios](balanced-normal-pool.csv)
for a level sonar in the 50 × 25 × 3 m pool. All used a 50 m receive range and
1200 range bins, with the perpendicular distance to every wall inside the
receive window. The run varied position, yaw and depth, including positions
near a wall and near a corner. It also included gentle flow, weak particle
clutter and illustrative RMS wall roughness from 0.075 to 0.35 mm. One case
combined those factors with an 80 µs pulse. These settings represent expected
operating conditions as modeled and still require calibration in the pool.

| Balanced metric | Expected conditions | Broad suite |
| --- | ---: | ---: |
| Two-axis estimates | 12/12 | 20/23 |
| Within 10 cm | 12/12 | 19/23 |
| Median error when returned | 1.38 cm | 1.03 cm |
| Worst returned error | 2.01 cm | 15.29 m |
| Missing two-axis estimate | 0 | 3 |

All 12 cases found four wall candidates. For the same off-centre pose, the
estimate was unchanged at the reported precision after 60 and 180 s of
gentle flow. The largest error, 2.01 cm, came from the case combining gentle
flow, weak particles, higher background and the longer pulse.

The two suites overlap in some baseline scenarios and serve different purposes.
The broad suite deliberately includes perfectly smooth walls, strong point
scatterers, a deliberately out-of-range wall and several simultaneous stressors.
The expected-conditions suite excludes those cases and adds more poses inside
the coverage envelope. Its slightly higher median reflects a different mix of
scenes. The main difference is that this run returned a tight cluster of
estimates with no missing positions or large outliers. This supports testing
Balanced first in the pool, where recorded Ping360 scans and measured positions
are needed to quantify real accuracy.

## Three-box comparison

The initial [three-box run](balanced-three-obstacles.csv) compared Balanced at
the same three poses with and without obstacles. All six scans returned both
axes. With the boxes, position errors were 0.13 m at the centre, 17.49 m with
a box in front of the end wall, and 19.42 m near a corner. The three control
scans were within 1.04 cm. The six-box preset has no recorded result here.

## Known-size comparison

Append `--known-size` to a benchmark command to match the viewer's
dimension-constrained wall-pair search. The benchmark fits each scan
independently, so these results do not use the route playback position guard.

| Balanced suite | Two-axis estimates | Largest returned error |
| --- | ---: | ---: |
| Normal pool | 12/12 | 2.02 cm |
| Three boxes (obstacle scenes only) | 3/3 | 33.21 cm |
| Six boxes (obstacle scenes only) | 1/3 | 33.21 cm |

The three-box centre, behind-box and corner errors were 13.10 cm, 0.22 cm and
33.21 cm respectively. The two incomplete six-box cases returned one axis.
These runs used local Windows GCC 16.2 builds. They test simulated stationary
scenes and do not score the object candidates.

## Receiver-effects trial

Balanced used known pool dimensions and the same stationary test poses.
The trial used the viewer preset (0.65 speckle, 1e-14 mean noise per bin).
Worst errors are conditional on the filter returning both axes.

| Receiver effects | Normal positions | Normal worst | Three-box positions | Three-box worst |
| --- | ---: | ---: | ---: | ---: |
| Off | 12/12 | 2.02 cm | 3/3 | 33.21 cm |
| Seed 42 | 12/12 | 2.45 cm | 2/3 | 1.70 cm |
| Seed 43 | 12/12 | 9.28 cm | 1/3 | 1.69 cm |

Fewer completed positions in the noisy three-box scenes matter more than the
smaller error among the survivors. These two seeds describe a synthetic trial.
They do not establish Ping360 noise levels or object-detection accuracy.

## Persistent-object trial

A local replay visited every third figure-eight waypoint, skipping invalid poses.
Balanced used known pool dimensions, the receiver-effects preset with seed 42,
and the existing motion check in both arms. It compared disabling object masks
with the normal 75% threshold. Position availability and worst error were
unchanged in this replay. Three boxes gave 37 positions in 39 scans (worst
19.33 cm), and six boxes gave 34 in 37 (worst 26.74 cm). The six-box run
confirmed a track on one scan. The masked retry recovered no positions.
These results establish a baseline, not a positioning improvement. Next,
compare consecutive waypoint scans and score the persistent candidates against
known obstacle geometry.

## Figure-eight with current and nine boxes

The live-test log confirmed a 50 × 25 m pool, nine boxes with one moving,
Balanced, a 90% object threshold, and box and receiver seeds of 42. Receiver
speckle was 0.65 and mean noise per bin was 1 × 10⁻¹⁴. The log did not record
the water current or water time. The repeat used `examples/pool.cfg`, a level
sonar at 1.5 m depth and the viewer's gentle-flow preset (0.03 m/s X,
0.01 m/s Y, fixed water time of 0 s).

The repeat started with a fresh object tracker at the pool centre and used
the viewer model without rendering. It recorded the initial scan, then
advanced one figure-eight loop in 120 steps of 0.2 s, waiting for each scan
job before advancing. Nine waypoints were skipped by scene validation. The
original recording started mid-route at a different moving-box phase, so the
two runs are comparable scenarios with different starting conditions.

| Metric | Original live run | One-loop repeat |
| --- | ---: | ---: |
| Two-axis fixes | 108/145 (74.5%) | 86/112 (76.8%) |
| Position within 10 cm | 90/145 (62.1%) | 76/112 (67.9%) |
| Rejected position jumps | 6 | 4 |
| Mean position error | 5.6 cm | 5.1 cm |
| Worst position error | 30.8 cm | 24.2 cm |
| Position P90 | 13.4 cm | 11.7 cm |
| Boxes matched | 439/1305 (33.6%) | 285/1008 (28.3%) |
| Boxes within 1 m of centre | 58/1305 (4.4%) | 8/1008 (0.8%) |
| Mean matched box error | 1.39 m | 1.53 m |
| Matched box P90 | 1.90 m | 1.90 m |

Position error statistics use accepted fixes. Box rates use all nine boxes
per recorded scan; visible remembered tracks can contribute to matches.
Both runs produced a position in roughly three quarters of scans, and
accurate box localisation was uncommon. The difference in box rates cannot
isolate the effect of current because starting phase and track history also
differed. Both runs used synthetic sonar data.

## Short-pulse object sector trial

A headless replay used 60 requested figure-eight waypoints with eight static
boxes in the example pool. It started at XY (9.137, 9.208) m, used Balanced,
Echo + shadow, a 75% track threshold, shaped receiver profiles, and the default
speckle and noise preset at seed 42. All variants recorded 55 scans and 40
two-axis sonar fixes. The sector control kept the 120 µs pulse and used the
same sector selection and object matching as the 60 µs rescan.

| Object acquisition | Box observations within 1 m | Mean matched error | Unmatched tracks per scan |
| --- | ---: | ---: | ---: |
| Broad scan, 120 µs | 132/440 (30.0%) | 1.01 m | 3.62 |
| Focused sectors, 120 µs | 117/440 (26.6%) | 0.82 m | 3.60 |
| Focused sectors, 60 µs | 69/440 (15.7%) | 1.10 m | 2.44 |

The short-pulse arm removed more unmatched tracks but also lost boxes. The
same-pulse sector control reduced the mean error among matched boxes with a
smaller loss in coverage. This compares one synthetic replay, without motion
between the two sweeps at a pose.

## Timed moving-sweep coverage

The by-angle model captured contiguous angular windows at a 50 m receive
range, with nominal 33 s/revolution timing. It simulated 0.20 m/s translation
and 0.5°/s yaw and aligned each ping to the sweep-end frame using exact pose
offsets. The comparison used three poses and four sweep-end angles per scene,
with Balanced, receiver shaping and the speckle/noise preset. Each row has 12
independent fits. Eight-box scenes used static boxes. CPU timings include
tracing and fitting on four workers, independent of the simulated scan time.

| Scene | Coverage | Two axes / one axis / none | Worst two-axis error | Median CPU time |
| --- | ---: | ---: | ---: | ---: |
| Empty pool | 25% | 0 / 1 / 11 | — | 31 ms |
| Empty pool | 50% | 1 / 11 / 0 | 17.61 m | 75 ms |
| Empty pool | 75% | 12 / 0 / 0 | 1.54 cm | 137 ms |
| Empty pool | 100% | 12 / 0 / 0 | 1.18 cm | 175 ms |
| Eight boxes | 25% | 0 / 1 / 11 | — | 31 ms |
| Eight boxes | 50% | 0 / 7 / 5 | — | 71 ms |
| Eight boxes | 75% | 5 / 7 / 0 | 12.11 cm | 114 ms |
| Eight boxes | 100% | 9 / 3 / 0 | 7.22 m | 141 ms |

Without motion compensation, the same 100% eight-box sweeps produced only
two fixes, with a worst error of 15.51 m. The tests fitted windows independently
and did not use the route's position-continuity guard. Partial sweeps can support
an axis correction. The two large outliers show why route recovery needs a
position prior even with correct pose offsets.

## Calibration with wider heading steps

The stationary calibration fit used Balanced at three poses and four starting
headings in the example pool, with shaped receiver returns and the speckle/noise
preset at seed 42. All variants covered the full azimuth. Only the spacing
between recorded pings differed. These are results before the full-resolution
retry used by the viewer.

| Pings per turn | Heading step | Empty pool fixes | Eight static boxes fixes | Worst returned error with boxes |
| --- | ---: | ---: | ---: | ---: |
| 400 | 0.9° | 12/12 | 8/12 | 3.2 cm |
| 200 | 1.8° | 12/12 | 8/12 | 8.9 cm |
| 100 | 3.6° | 11/12 | 2/12 | 7.0 cm |

The 200-ping sweep retained the same fix availability in these cases. The
100-ping sweep lost six two-axis fixes with obstacles. The worst error column
uses only returned two-axis estimates.

## Reproduce

Run from `sonar simulering` with CMake and a C++17 compiler. The benchmark runs
without raylib and writes CSV to standard output.

```sh
cmake -S . -B build-pool-benchmark -DCMAKE_BUILD_TYPE=Release -DSONAR_BUILD_BENCHMARK=ON
cmake --build build-pool-benchmark --config Release --target sonar_pool_benchmark
./build-pool-benchmark/sonar_pool_benchmark examples/pool.cfg
./build-pool-benchmark/sonar_pool_benchmark examples/pool.cfg --balanced-normal
./build-pool-benchmark/sonar_pool_benchmark examples/pool.cfg --balanced-obstacles
./build-pool-benchmark/sonar_pool_benchmark examples/pool.cfg --balanced-six-obstacles
./build-pool-benchmark/sonar_pool_benchmark examples/pool.cfg --mixed > docs/benchmarks/mixed.csv
```

The recorded run used GCC 13.1 on Windows with Ninja. With that build the
executable has the suffix `.exe`. A multi-config generator places it under
`build-pool-benchmark/Release`.
