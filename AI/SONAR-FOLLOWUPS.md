# Sonar method, performance and validation

The present simulator is an inspectable geometric model for a stationary Ping360-style sonar in a box. Use [the system guide](../sonar%20simulering/docs/simulator-system.md) for the current algorithm and the [to-do list](TODO.md) for work to resume.

## What the comparison found

- At `63a9921` the normal wall return in `examples/pool.cfg` changed from one specular echo at 3×11 rays to zero at 3×12. The diffuse energy stayed near 4.10 × 10⁻⁸. The odd grid contains an axial ray and the even grid misses the small capture sphere. The single-wall specular path now uses the exact wall normal and a solid-angle energy approximation independent of the grid.
- The old 5 cm capture sphere shortened a normal 10 m round trip to 9.95 m. Direct specular returns now use centre-to-centre timing. Sampled higher-order returns use closest approach inside the aperture. They still depend on the grid and keep only the first eligible higher-order capture per ray.
- The single-wall energy estimate uses the aperture cone's solid angle divided by the transmit fan's solid angle, capped at one. It tests the cone axis against the fan. At a beam edge the actual angular overlap changes continuously, so the current response can jump. Treat the energy as a relative model estimate. Future work can integrate aperture overlap with the transmit and receive patterns.
- The rectangular box makes mirrored-receiver paths a useful independent reference. Enumerate image points for a few reflection orders, reconstruct plane contacts, check both beam angles and compare path lengths and detections across odd and even ray grids. Use energies for calibration only after the geometry check. [Allen and Berkley, image method](https://doi.org/10.1121/1.382599)

## Performance

1. Measure runtime first. Use a release-style build and the same pool, pose, ray counts, particle count and range bins. Time one ping, the 400-heading computation, CSV writing, inference and texture updates separately. Track elapsed time and allocations alongside the resulting profiles.
2. Reuse pose-local data within a scan. The fixed particle cloud, local particle directions and ranges, and the rotation basis can be computed once per pose/configuration. The current per-ping API can stay usable on its own, with a separate prepared context only if profiling warrants it.
3. The viewer now parallelizes the 400 headings across up to eight CPU workers and reduces the profiles in heading order. A fixed-seed regression test compares profiles and wall masks between one and four workers. On the 12-logical-core Windows development PC, `RelWithDebInfo` and the default 10 × 5 × 3 m pool gave 49.4 / 40.5 / 35.7 / 33.7 ms per snapshot at 1 / 2 / 4 / 8 workers with no boxes. With 15 boxes (five configured to move), the result was 91.5 / 87.3 / 71.6 / 69.2 ms. Each value is the median of four runs after one warm-up, with receiver noise and speckle enabled. The timing includes inference and excludes drawing and uploads.
4. `update_sonar_texture` uploads one byte per heading and range bin when the scan or display inputs change. The fragment shader in `visualization/view.cpp` projects the polar samples, takes the neighbouring-bin maximum and applies the colour map. The estimator remains on the CPU. On Windows with an RTX 3080 at 2560 × 1600, the median of three `--benchmark-frames 240 --route --estimated` runs went from 1.61 to 1.49 ms/frame in total CPU render submission. The timer excludes frame wait. Compare the same scene and window size when measuring further changes. [OpenGL specification](https://registry.khronos.org/OpenGL/specs/gl/glspec43.core.pdf)
5. For heavier scenes, benchmark first-hit intersections and volume scattering before porting them. GPU first-hit/range-bin work is naturally parallel, while specular paths with different bounce counts tend to diverge. If triangle meshes dominate, benchmark a bounding-volume hierarchy. Cerqueira et al. use GPU rasterization for first hits and selectively trace later reflections. HoloOcean groups nearby visible surfaces before estimating multipath. [Cerqueira et al.](https://arxiv.org/html/2001.03539) · [Potokar et al.](https://robots.et.byu.edu/jmangelson/pubs/2022/Potokar22iros.pdf)

Diffuse and particle returns now check beam eligibility before searching boxes
for occlusion. Uniform water with no current accumulates full-bin weights from
each ray's range endpoint, with separate contributions for partial bins. For a
single-worker, 400-heading scan in the 50 × 25 × 3 m example with 512 point
scatterers and receiver effects, before/after median times were 248/180 ms with
15 boxes (five moving) and 180/176 ms without boxes. Each median used five runs
after one warm-up. On heading 17 with boxes, exported echo and path CSVs matched
byte for byte. Volume-bin values differed by up to 2.9 × 10⁻¹⁴ relative due to
the changed summation order. A pose-local cache of point scatterers and fan
geometry is a candidate for a follow-up profile.

## Validation beyond the pool

1. **Anchor the box model.** Collect repeated stationary pings from a flat wall at a known range and several incidence angles. Record sensor pose, sound speed or water temperature, transmit duration, sample interval and gain. Compare first-arrival range, pulse width and relative levels before adding clutter. Keep some runs separate for checking the chosen parameters.
2. **Test a known obstruction.** Add a simple submerged target in front of a wall. Verify first-hit ordering and transmit and return visibility separately. Compare the expected shadow and changes in the wall echo, then move the target so one return leg is blocked while the outgoing leg is clear.
3. **Add complexity one at a time.** Use a tilted plane for angle and coordinate checks, then a box or corner reflector to isolate multi-bounce arrivals. For mesh scenes, test hit tolerances, normals, occlusion and path reconstruction against small scenes with analytic answers before importing a large environment.
4. **Test the sensor and estimator separately.** For advanced imagery, assess beam shape, material response, gain, noise and speckle using repeated Ping360 data. For moving scans, give each ping a timestamp and pose, then compare wall estimates against surveyed geometry using held-out trajectories. Report missed walls and spurious walls as well as position error. A rectangular prior can fit a ghost or fail in a non-rectangular scene. [Ping360 protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/) · [HoloOcean noise and multipath](https://robots.et.byu.edu/jmangelson/pubs/2022/Potokar22iros.pdf)
