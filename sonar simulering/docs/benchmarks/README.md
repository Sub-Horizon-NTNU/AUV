# Pool position estimation benchmark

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
```

The recorded run used GCC 13.1 on Windows with Ninja. With that build the
executable has the suffix `.exe`. A multi-config generator places it under
`build-pool-benchmark/Release`.
