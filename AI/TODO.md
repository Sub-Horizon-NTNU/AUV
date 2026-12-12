# Sonar to-do list

Record work here when it is deferred to another PC or session. Add the next concrete action and any dependency. This list tracks pending work and does not start it.

## Priority: obstacles and swimmers

- [x] Add 0–15 boxes, a seeded moving subset, selectable sonar routes and live local CSV recording.
- [x] Fit wall pairs using known pool dimensions. Reject inconsistent position jumps during route playback using simulated displacement.
- [x] Show interior object candidates from combined profiles when a full rectangle is accepted. Give wavefront diagnostics the same box collisions as the echo tracer.
- [x] Track repeated object candidates in pool-centred coordinates and add a viewer threshold. On a failed wall fit, try a mask from corroborated interior tracks and keep the result only if it agrees with simulated motion.
- [x] Keep tracks through likely occlusions and show planar object error against simulated box centres in Coords and live tests.
- [ ] Quantify object detection and in-pool multipath ghosts. Match candidates against known box surfaces and measure missed and spurious detections across seeds, poses and routes.
- [x] Prototype acoustic-shadow candidates from mixed profiles and compare them with echo candidates using an empty-pool control and stationary box scenes.
- [ ] Benchmark Echo, Shadow and Echo + shadow across the same moving routes and receiver settings. Score box coverage, false tracks and errors against box truth. Check whether the shadow contrast is measurable in recorded Ping360 returns.
- [x] Prototype short-pulse object sectors alongside broad wall-localisation sweeps, scaling signal energy with pulse length at equal transmit power.
- [ ] Compare short-pulse sectors against same-pulse sector rescans to isolate the pulse effect from angular selection. Repeat with recorded Ping360 profiles and account for sonar movement between pings.
- [ ] Calibrate the optional receiver effects with repeated Ping360 observations of the same box and empty water. Score object clustering and track persistence separately from wall position. See the [receiver-effects trial](../sonar%20simulering/docs/benchmarks/README.md#receiver-effects-trial).
- [ ] Compare stationary snapshots with scans acquired over time, using a timestamp and target/sonar pose per heading. The current simulator moves boxes between snapshots.
- [ ] Add simple swimmer geometry and a controlled trajectory. Test a localized bubble cloud separately, then validate using measured Ping360 data.
- [ ] Validate the route motion check on measured or noisy odometry, and extend it to changes in attitude. Report false positions, rejected updates and availability separately.

The dimension-constrained Balanced comparison preserved all 12 normal-scene
positions within 2.02 cm and reduced the old three-box outliers of 17.49 m and
19.42 m to about 2 mm and 33 cm. Two of three six-box poses returned only one
axis. These are stationary synthetic results. Use live tests to compare routes
and moving-box seeds without committing their output.
[Benchmark details](../sonar%20simulering/docs/benchmarks/README.md#known-size-comparison)

## Deferred work

- [ ] Use mirrored-receiver reference paths to measure higher-order capture error and study fan overlap for direct returns. See [method and validation notes](SONAR-FOLLOWUPS.md).
- [x] Parallelize the viewer's 400-heading scan and compare snapshot times at different worker counts.
- [x] Generate the polar image on the GPU and compare CPU render submission during route playback. See [performance notes](SONAR-FOLLOWUPS.md#performance).
- [ ] Plan the first non-box validation scene with one submerged obstacle and a known acoustic shadow. See [advanced validation notes](SONAR-FOLLOWUPS.md#validation-beyond-the-pool).

<!-- Entry format: - [ ] Task. Next: concrete action. Needs: dependency, if any. -->

## Candidates from existing project notes

These are known gaps or later steps from the [project instructions](../sonar%20simulering/AGENTS.md) and [simulator README](../sonar%20simulering/README.md). Move an item to **Deferred work** when the user chooses it.

- [ ] Check the VS Code workflow end to end on a Windows development PC. Exercise the build shortcut, visualizer task and F5 with an actual breakpoint.
- [ ] Measure the pool dimensions and the sonar pose. Save the values and acquisition settings with the measurements before comparing profiles.

## Deferred until hardware testing

- [ ] Replay measured Ping360 returns through the simulator's estimator. Start with level stationary pings at measured wall distances.
- [ ] Add synthetic IMU and DVL streams and compare route drift with and without sonar updates. Use hardware measurements to inform sensor settings.
