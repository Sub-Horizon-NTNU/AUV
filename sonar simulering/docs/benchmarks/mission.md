# Incremental 360° localization over 36 m

[Results by scan](mission.csv) · [Configuration](timing.cfg) · [Build instructions](timing.md#reproduce)

Run from the simulator directory after building sonar_timing.

```powershell
.\build-timing\sonar_timing.exe docs/benchmarks/timing.cfg --mission | Set-Content -Encoding ascii mission.csv
```

## Position

Eight straight routes each include 12 moving scans and four stationary scans
at 0, 12, 24 and 36 m. Both budgets accepted all 128 fixes. The incremental
search used the previous wall orientation on 120 scans and started fresh on
eight. A full orientation search on the same profiles yielded identical
reported position errors. Each update consumes a complete sweep.

| Pings | Median XY | P95 | Worst | Moving median | Stationary median |
|---|---:|---:|---:|---:|---:|
| 200 | 0.68 cm | 1.50 cm | 2.11 cm | 0.70 cm | 0.65 cm |
| 400 | 0.98 cm | 1.95 cm | 2.69 cm | 1.07 cm | 0.47 cm |

The same scan endpoints cover different motion histories. At an assumed
82.5 ms per ping and 3 m travel every 33 s, 200 pings cover about 1.5 m
in 16.5 s and 400 cover about 3 m in 33 s. These are scenario assumptions.
The result cannot isolate angular resolution from motion.

For stop-only corrections use incremental=0 and stop_nav_cm. Each accepted
stationary fix replaces the position. Between stops only odometry propagates.
At the 24 stops after launch, median error just before and after correction
was 8.20 → 0.65 cm for 200 pings and 8.21 → 0.47 cm for 400.
Compare sequences 4/5, 9/10 and 14/15. nav_cm uses every accepted fix.
The incremental=1 stop column reuses fits informed by moving scans.

## Objects

Balanced uses Echo, Shadow and Contour. Each scan scores all objects,
including occluded ones. Greedy one-to-one pairing ranks candidates by
distance to footprint then centre. A match allows 1 m from the footprint.
The tighter count uses 30 cm and tight_mask marks the corresponding IDs.
Centre error uses the true sensor pose for scoring and averages over matches.

| Pings | Matches / opportunities | Unmatched candidates | Mean centre error | Tight matches | Unique tight IDs | IDs in ≥2 scans |
|---|---:|---:|---:|---:|---:|---:|
| 200 | 621 / 1664 | 3108 | 42 cm | 492 | 93 / 104 | 79 / 104 |
| 400 | 1122 / 1664 | 5323 | 34 cm | 918 | 94 / 104 | 93 / 104 |

Repeated sightings use simulator IDs for evaluation. A deployed tracker
must associate detections itself. Chance matches and duplicate candidates
are possible. These counts measure single-scan proposals before tracking.

## Scope

Seeds 42, 45, 73 and 98 each run with 6 and 20 irregular objects.
The sensor follows a clear horizontal lane between x=7 and 43 m with fixed
attitude, known launch position and known 50 × 25 m pool dimensions.
Each scan varies the receiver seed. The motion correction and prediction
use a synthetic +0.5% distance bias and 0.25° travel direction bias,
equivalent to about 24 cm drift over 36 m without fixes. The consistency
gate is max(35 cm, six times range uncertainty). This is a sensitivity
test without measured DVL drift, turns, bottom-lock loss or hardware calibration.
