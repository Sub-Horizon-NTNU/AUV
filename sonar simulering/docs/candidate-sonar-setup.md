# Candidate Ping360 setup for pool missions

**Proposal for a 30–40 m mission in a surveyed rectangular pool.** Use a
Doppler velocity log (DVL) and inertial measurement unit (IMU) for continuous
navigation. Use the sonar to find objects beyond camera visibility and to
check horizontal position when a better fix could change the next manoeuvre.
The simulator evaluates sonar fits and synthetic odometry. Vehicle control
and a fused navigation filter remain future work.

## Choose a scan by task

| Task | Starting point | Decision |
| --- | --- | --- |
| Transit | Propagate DVL and IMU. Process incoming sonar if already scanning. | Skip a dedicated stop while navigation uncertainty stays within the next task's tolerance. |
| Full localization | Hold position for a fresh 360° sweep with 200 pings, 1.8° spacing. Search all wall orientations. | Accept a consistent two-axis fix. If ambiguous, keep the prediction and retry from a different viewpoint. |
| Search while moving | Start with 200 pings over 360°. Update a rolling window every 20 new pings once filled. | Use incremental wall fitting for timely updates. Flag candidates for another look. |
| Inspect an object | Slow down and use 400 pings over 360°, 0.9° spacing, if time permits. | Look for repeatable positions from another viewpoint before committing to an approach. |

Start with Balanced filtering and Echo, Shadow and Contour enabled. The
[test scene](benchmarks/timing.cfg) uses a level top-mounted sonar at
1.5 m depth, a 50 × 25 × 3 m pool, 50 m range and 1200 bins. Measure the
mount offset and heading relative to the vehicle. Check for hull shadows.
Use surveyed pool dimensions and check wall coverage along the route.
The simulated receiver settings are experimental.

### A 36 m example

Start at a known launch point. Reuse planned pauses around 12 and 24 m
to check position, then verify the endpoint at 36 m. For a first trial,
log all three checks. Later, skip checks when measured drift is small
relative to the available clearance and task tolerance.

At the benchmark assumption of 82.5 ms per ping, one 200-ping sweep takes
16.5 s and three cost 49.5 s before settling and retries. A 400-ping sweep
takes 33 s. For a 30 s pause, start with 200 and measure the actual elapsed
time on the vehicle. Halving the number of bearings may not halve motor
and communication time. A fresh scan after stopping avoids mixing the
approach with the stationary measurement.

## What the simulations support

The [mission benchmark](benchmarks/mission.md) compares eight straight
routes with 6 or 20 irregular objects, fixed heading and a known start.
Each budget produced 128 accepted fixes. Incremental fitting used a local
search 120 times and matched the full search's reported position errors.

| Metric | 200 pings | 400 pings |
| --- | ---: | ---: |
| Median horizontal error | 0.68 cm | 0.98 cm |
| 95th percentile | 1.50 cm | 1.95 cm |
| Median while stationary | 0.65 cm | 0.47 cm |
| Objects seen at least once | 93/104 | 94/104 |
| Objects seen in at least two scans | 79/104 | 93/104 |
| Mean centre error among matches | 42 cm | 34 cm |

At about 0.09 m/s the vehicle travels roughly 1.5 m during the shorter
sweep and 3 m during the longer one. This helps explain why the overall
ranking differs from the stationary ranking. The experiment cannot
separate scan duration from angular resolution.

**Object sightings require confirmation.** The sighting counts use a
30 cm tolerance from the object footprint and simulator identities.
Even with a looser 1 m tolerance, only 621 of 3729 proposals at 200 pings
and 1122 of 6445 at 400 matched one-to-one. Duplicates and false returns
remain common. A footprint hit can be far from the centre of a long object.
Use repeated observations in pool coordinates and an independent camera
check when available. Overlapping windows can repeat the same echo.

**The correction interval depends on measured drift.** The test imposed
0.5% distance bias and 0.25° direction bias, giving roughly 24 cm drift
over 36 m. At the 24 stops after launch, median error fell from 8.20 cm
to 0.65 cm with 200 pings. The benchmark replaced the position at each
accepted stop. A real system should weight the fix by its uncertainty.
If DVL drift is smaller than sonar bias, a reset can make navigation worse.

## Processing and failure handling

1. Timestamp each ping and transform it into a common frame using estimated
   motion and the calibrated mount. Keep the original profile for replay.
2. Use the last accepted orientation to narrow the wall search. Retry the
   full search when local support fails. Require both horizontal axes for
   an XY correction and compare the result with predicted motion.
3. On disagreement, log the residual and keep the predicted position with
   growing uncertainty. The simulator uses a minimum 35 cm consistency gate.
   Calibrate this against real errors before enabling automatic corrections.
4. Keep object tracks separate from navigation updates. Mark stale sectors
   and avoid counting overlapping fits as independent measurements.

In a separate [rolling-window benchmark](benchmarks/timing.md) on a Core
i9-13900K, median inference for 200 pings fell from 95.1 to 18.0 ms per
update. At 400 it fell from 118.6 to 31.3 ms. Replacing 20 bearings takes
about 1.65 s at the assumed cadence. These timings exclude tracking, motion
estimation and hardware input. Ray tracing runs only in simulation.
The 200-ping 360° window accepted 25/25 updates. A rotating 270° window
with 300 pings accepted 19/25 and rejected two errors over 17 m.
Keep 360° as the initial choice for wall fixes.

## First pool trial

Record synchronized raw profiles, DVL bottom-lock status and velocity,
IMU attitude, timestamps, CPU latency and independent reference positions.
Run the same route with turns and partial occlusion. Replay it with odometry
alone, corrections at stops and rolling corrections. Compare endpoint and
95th-percentile error, rejected and incorrect fixes, time spent stopped,
confirmed object recall and false tracks. Enable automatic corrections
only where they improve navigation against that independent reference.
