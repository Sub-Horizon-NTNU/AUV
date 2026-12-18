# CPU time per stationary scan

Measured 2026-12-13 on Windows 11 Pro, Core i9-13900K (24 cores, 32 logical processors), GCC 13.1 Release (-O3). [375 measurements](timing.csv) from the [headless runner](../../tests/timing.cpp) use the [same scene](timing.cfg). An independent viewer process was open. Rendering is outside the benchmark and can compete for host resources.

## What costs time

Each row summarizes 25 measured runs after one warm-up. Trials run in shuffled order. Times are elapsed milliseconds. Columns are medians except P95, the 24th sorted measurement. Totals are timed per run, so their medians can differ from the sum of the column medians.

| Sector | Pings | Step | Ray + RX | Shared peaks | Self | Objects | Analysis | Analysis P95 | Total | Total P95 | XY | Candidates |
| ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | --- | ---: |
| 90° | 25 | 3.6° | 3.14 | 0.60 | 7.87 | 0.60 | 9.05 | 16.68 | 12.30 | 21.36 | No | 1 |
| 90° | 50 | 1.8° | 5.44 | 1.19 | 19.20 | 1.30 | 21.68 | 37.65 | 27.18 | 46.01 | No | 3 |
| 90° | 100 | 0.9° | 10.46 | 2.42 | 22.09 | 2.81 | 27.33 | 46.32 | 37.57 | 61.54 | No | 20 |
| 180° | 50 | 3.6° | 5.69 | 1.19 | 17.34 | 0.80 | 19.35 | 33.87 | 25.18 | 42.02 | No | 1 |
| 180° | 100 | 1.8° | 10.52 | 2.43 | 43.13 | 1.74 | 47.37 | 65.32 | 57.95 | 82.14 | No | 5 |
| 180° | 200 | 0.9° | 19.41 | 4.83 | 52.00 | 4.06 | 61.10 | 99.41 | 80.34 | 126.18 | No | 20 |
| 270° | 75 | 3.6° | 8.20 | 1.83 | 31.09 | 1.91 | 34.80 | 58.14 | 43.29 | 72.16 | Yes | 2 |
| 270° | 150 | 1.8° | 15.43 | 3.66 | 70.45 | 3.97 | 78.08 | 131.24 | 93.13 | 150.72 | Yes | 28 |
| 270° | 300 | 0.9° | 29.70 | 7.28 | 87.10 | 8.71 | 103.04 | 168.71 | 132.04 | 207.96 | Yes | 54 |
| 360° | 100 | 3.6° | 10.40 | 2.42 | 49.46 | 2.51 | 54.47 | 90.50 | 64.90 | 105.61 | Yes | 2 |
| 360° | 200 | 1.8° | 19.69 | 4.89 | 84.87 | 5.21 | 94.89 | 153.54 | 114.44 | 181.62 | Yes | 29 |
| 360° | 400 | 0.9° | 38.57 | 9.93 | 98.58 | 11.41 | 119.76 | 194.09 | 157.87 | 247.31 | Yes | 50 |

- Ray + RX includes worker startup, geometry, tracing and simulated receiver processing with eight CPU workers. Real sonar data would replace this stage.
- Shared peaks includes input checks, bin masks and peak extraction. Self covers wall search, refinement, retention mask, coordinate calculation and remaining inference overhead. Add Shared peaks to Self for the cost through self-localization.
- Objects includes candidate extraction and track association. The CSV separates those two. Without both axes, this benchmark skips registration and can still produce local contour candidates. The 20 simulated objects yield 50 proposals in the dense full scan. Candidate count is not detection accuracy.
- Analysis runs from available profiles through tracking. Total runs from scan generation through tracking. Both exclude rendering, CSV writes, hardware I/O, motion compensation, retry fits, targeted rescans, truth scoring and route control.

## CPU scaling at 400 pings over 360 degrees

| Tracing workers | Ray + RX | Analysis | Total | Total P95 |
| ---: | ---: | ---: | ---: | ---: |
| 1 | 223.78 | 119.90 | 343.12 | 574.91 |
| 2 | 114.92 | 119.76 | 234.48 | 394.25 |
| 4 | 59.74 | 120.17 | 179.45 | 295.53 |
| 8 | 38.57 | 119.76 | 157.87 | 247.31 |

The ray stage scales 5.8 times from one to eight workers, while the analysis stage stays serial. For a 200 ms simulation update budget the eight-worker median fits and P95 exceeds budget. For deployment, measure analysis on the target CPU with actual ping profiles. A [Ping360](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/) full sweep at 50 m is specified at about 33 seconds. The 400-ping analysis median here is about 0.36% of that interval. This comparison concerns batch processing. It does not imply that recomputing the full fit after every new ping meets the per-ping deadline.

## Moving scan windows and incremental wall fitting

The [150 paired updates](updates.csv) compare both methods on identical
measurements. After filling a rolling window, the benchmark replaces 20
bearings at a time. The head rotates continuously. A 270° window here
therefore has a rotating blind sector, unlike a fixed forward sector.

| Window | Pings | Full ms | Incremental ms | Local search used | Accepted XY | Worst accepted cm |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| 270° | 75 | 34.9 | 7.1 | 13/25 | 19/25 | 1.86 |
| 270° | 150 | 77.0 | 14.6 | 13/25 | 18/25 | 2.72 |
| 270° | 300 | 100.7 | 25.2 | 16/25 | 19/25 | 1.86 |
| 360° | 100 | 53.7 | 9.8 | 25/25 | 25/25 | 1.15 |
| 360° | 200 | 95.1 | 18.0 | 25/25 | 25/25 | 1.85 |
| 360° | 400 | 118.6 | 31.3 | 25/25 | 25/25 | 1.69 |

Timings are median inference and coordinate calculation, including object
candidate extraction and any full-search retries. They exclude tracking,
ping generation, buffer management, display and motion estimation. The
benchmark alternates run order. Consecutive windows overlap. The vehicle
moves along X by 0.48 sin(0.013 i) metres relative to its initial position,
where i counts pings. Heading stays fixed. Simulated odometry overstates
displacement by 3%. This is a controlled perturbation, not a DVL error model.

Both methods gave the same reported raw position errors and misses. At
270° with 300 pings, updates 2 and 3 were wrong by 17.63 and 17.61 m.
Both used full search. The same motion consistency check as the viewer
rejected both, leaving 19 accepted results, two rejections and four misses.
After a miss, only the predicted centre propagates. Local orientation
search resumes after a fresh accepted fix. These results cover one short
trajectory and one seed. They do not establish object detection quality
at sparse angular resolution or a safe correction rate on hardware.

Run `sonar_timing docs/benchmarks/timing.cfg --updates` to reproduce the CSV.

## Reproduce

Run from the simulator directory using a Release toolchain.

```powershell
cmake -S . -B build-timing -G Ninja -DCMAKE_BUILD_TYPE=Release -DSONAR_BUILD_BENCHMARK=ON -DSONAR_BUILD_VIEWER=OFF
cmake --build build-timing --target sonar_timing
.\build-timing\sonar_timing.exe docs/benchmarks/timing.cfg | Set-Content -Encoding ascii timings.csv
```

The fixed, level, centred pose uses a 50 × 25 × 3 m pool, 50 m range, 1200 samples, 3 × 11 rays, 20 irregular objects, tapered hull, experimental receiver, diffraction and local refraction. Balanced uses Echo, Shadow and Contour together. The sector ends at heading zero and is sampled backwards on the 400-slot grid. Each series retains its own tracks across identical acquisitions. Repeats measure timing variability for this input. They do not establish how often an arbitrary scene gives an accurate fix.
