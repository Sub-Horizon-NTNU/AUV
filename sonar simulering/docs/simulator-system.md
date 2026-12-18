# Simulator architecture and data flow

The simulator is a standalone C++17 application with two entry points. `sonar_sim` exports numerical results to CSV. The optional `sonar_viewer` uses the same simulation core and adds a raylib interface, playback and a pool estimator. See the [README](../README.md#build-and-run) for commands and [sonar theory](sonar-theory.md) for how to interpret the results.

```mermaid
flowchart LR
    Config[Pool configuration] --> IO[sonar_io parses and validates]
    IO --> CLI[sonar_sim]
    IO --> Model[Viewer Model]
    CLI -->|One or 400 headings| Core[sonar_core simulate_ping]
    Model -->|Selected heading or full scan| Core
    Core -->|Ping| Exports[sonar_io CSV export]
    Core -->|Selected ping and cached profiles| Model
    Model -->|Combined profiles, dimensions and pose offsets| Fit[Pool inference]
    Fit -->|Wall mask and candidates| Model
    Model --> Tracks[Object tracking]
    Tracks --> Scores[Evaluation against scene truth]
    Model --> Scores
    Model --> Render[raylib view]
    Front[Geometric wavefront] --> Render
```

See the [control guide](controls.md) for the UI and [paired screenshots](sonar-theory.md#read-a-scan) for one acquisition. The optional [headless benchmark](../tests/pool_benchmark.cpp) runs inference independently of raylib.

## What depends on the pool?

| Layer | What can be reused | What must change for open water |
| --- | --- | --- |
| Propagation | Intersection, material and return-path calculations | Replace the enclosing box, model the relevant boundaries and consider sound-speed gradients |
| Receiver | Pulse integration, sampling and noise experiments | Validate timing, gain and transfer curve against recorded pings |
| Perception | Peak selection and contrast contours | Interior echo and shadow logic uses the fitted rectangle. Replace this constraint before relying on it offshore |
| Navigation | Separate predictions from measured fixes | Replace opposing wall pairs with stable mapped features or external references |
| Evaluation | Controlled scenes and one-to-one scoring | Field errors require independent reference measurements |

For a pool mission the wall estimator can be evaluated as an occasional correction. To assess transfer to open water, test detection with walls outside the listening window and report false alarms even when the wall fit fails. Such a test still uses the pool propagation model. The viewer has no open-ocean scene or IMU/DVL fusion.

## What one ping computes

1. `simulate_ping(Config, angle_grad)` validates the pool, pose, sonar settings and integer heading (0–399). It creates a grid of range bins that span zero to `max_range_m`. The receiver gate starts at 0.75 m.
2. The core samples the local beam at weighted angular midpoints and rotates each launch direction into pool coordinates. Pool coordinates have Z up and the floor at Z=0. Heading zero points along sonar-local +X and positive angles rotate toward local +Y. Roll, pitch and yaw rotate the sonar frame as a whole.
3. Each ray advances to the nearest boundary or obstacle. In `receiver_paths`, the mode used by [pool.cfg](../examples/pool.cfg), single-wall specular returns use the wall normal analytically. Specular paths with multiple wall hits use the sampled rays and effective aperture. A diffuse return can connect to the receiver centre directly or via one extra reflection when enabled. This mode counts contacts over the whole path. In the API's default `reciprocal` mode, each outward contact can generate an echo by reversing the route. Seeded scatterers optionally contribute straight particle returns.
4. Accepted routes carry vertices, path length, travel time, apparent range and relative energy. The core integrates the in-window arrivals into separate direct, multipath and volume channels. A one-contact surface echo is direct, and a surface echo with more contacts is multipath. The data model keeps particle echoes in their own channel.

The numerical API lives in [simulator.hpp](../include/sonar/simulator.hpp), with the ray, reflection and profile calculations in [simulator.cpp](../src/simulator.cpp). It is deterministic for the same inputs and has no graphics or file dependencies.

## Numerical implementation

The following steps refer to [simulator.cpp](../src/simulator.cpp). Distances are in metres, times are in seconds, and energy values are relative. The model traces straight segments within each constant-speed region and integrates the energy of accepted echoes into bins.

### Sample the transmit fan

`fan_offset` places a ray at the midpoint of each cell in a uniform angular grid. For index $i$ in a fan with $N$ cells and width $\Theta$, the offset is

$$
\delta_i = \left(\frac{i+1/2}{N}-\frac12\right)\Theta.
$$

Apply this separately to azimuth and elevation. The azimuth $a$ is the heading plus the horizontal offset. Elevation $e$ is the vertical offset. Convert both to radians for the trigonometry. The local unit direction and normalized weight of a ray are

$$
\mathbf d_{\mathrm{local}} =
\bigl(\cos e\cos a,\ \cos e\sin a,\ \sin e\bigr),
\qquad
w_{ij} =
\frac{\cos e_j}{N_{\mathrm{az}}\sum_k \cos e_k}.
$$

This formula applies to the uniform fan. With beam taper enabled the sampled extent doubles in both axes. The code multiplies each cell by a separable cosine-squared power gain before normalization. Along either axis the one-way gain halves at the nominal half-width and reaches zero at ±2° horizontally or ±25° vertically. The switch changes both the directions and the weights.

The cosine accounts for the solid angle of an azimuth–elevation cell. All ray weights sum to one. The core transforms directions with the local-to-pool rotation $R_z(\mathrm{yaw})R_y(\mathrm{pitch})R_x(\mathrm{roll})$. With one ray in each axis, both offsets are zero and the ray has unit weight. More rays give denser angular sampling. A finite receiver sphere can still gain or lose discrete ray hits as the grid changes.

### Find the next wall and reflect

For position $\mathbf p$ and unit direction $\mathbf d$, the ray is $\mathbf p+s\mathbf d$. For each axis $i$, the pool boundary calculation chooses the wall coordinate $b_i$ in the direction of travel. It ignores nearly parallel components and takes the smallest candidate distance:

$$
s_i = \frac{b_i-p_i}{d_i},
\qquad
s_{\mathrm{hit}} = \min_i s_i,
\qquad
\mathbf p_{\mathrm{hit}} = \mathbf p+s_{\mathrm{hit}}\mathbf d.
$$

Edge and corner hits can tie numerically. The core marks all faces within the tie tolerance and snaps the relevant coordinates to their planes. Specular continuation reverses every tied normal component. The lowest-numbered tied face supplies the terminal scattering calculation. The contact counter counts the location once.

The shared `next_contact` query compares that hit with intersections against rotated boxes, plates, spheres, upright cylinders, convex prisms and fixtures. Curved surfaces supply local normals. A prism clips the ray against its side planes and caps. The facet identity helps the wavefront avoid joining incompatible samples.

### Decide whether an echo reaches the receiver

In `receiver_paths`, the monostatic specular path from a single flat wall travels along its normal. `receive_single_wall_specular` tests that direction against the beam and evaluates the centre-to-wall-to-centre route analytically. It assigns synthetic ray IDs after the angular grid, offset by face index.

For two or more wall contacts, `trace_receiver_ray` uses the angular grid. Let $\mathbf m=\mathbf p-\mathbf p_{\mathrm{rx}}$ be the ray origin relative to the receiver centre, and $a_{\mathrm{rx}}$ the effective receiver radius. The closest point on the extended ray is at

$$
s_* = -\mathbf m\cdot\mathbf d,
\qquad
d_{\mathrm{miss}} = \|\mathbf m+s_*\mathbf d\|.
$$

The point must lie forward on the available segment before the next wall or the round-trip length limit, with $d_{\mathrm{miss}}\leq a_{\mathrm{rx}}$. For the uniform beam the arrival direction, viewed from the receiver in its local frame, must lie within ±1° in azimuth of the head and ±12.5° in elevation. The stored route ends at that closest point and its distance sets the arrival time. The first eligible higher-order capture ends that sampled ray's trace.

At each outward wall contact, `diffuse_connections` also tries a direct route to the receiver centre. When enabled, it tries one additional reflection by mirroring the receiver across a candidate wall, intersecting the segment to that image with the wall plane, then using the actual wall point on the return. The extra hit must lie within the face, the diffuse leg must leave into the pool, and the arrival must pass the same angular gate. The limit `max_outward_hits` applies to the **sum of outbound and return contacts** in this mode. In `reciprocal` mode it limits the outward contacts only, and the return route is constructed by copying the outbound vertices in reverse.

With `edge_diffraction=1`, a blocked direct diffuse connection can use one extra contact. `edge_return` finds the first blocker from the receiver and tries edges of a box, plate or prism. It keeps the shortest eligible detour with both legs clear and a valid arrival direction. The exported kind is `edge_diffraction`. The detour affects delay, spreading and absorption.

The loss model uses excess distance and wavelength in an adaptation of the [ITU-R P.526 knife-edge fit](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.526-16-202511-I%21%21PDF-E.pdf#page=22) from radio propagation. This heuristic lacks acoustic calibration. It omits outgoing diffraction, curved edges and phase interference. Bulk sound speed is constant. The optional local layer below applies to a separate class of returns.

### Local refraction

The optional layer replaces the direct diffuse connection to a sampled object patch. The original straight ray selects the patch. Hold both endpoints fixed and approximate the water interface by a plane parallel to the local tangent, 10 cm out or half the normal separation if closer. Bisection finds the crossing where the sine of incidence divided by speed agrees on both sides. The return retraces the bent path. Check both segments for occlusion and reevaluate the beam weighting. The interface adds vertices but no reflecting contacts.

For outer and inner one-way lengths $a,b$ in metres and speeds $c,c+\Delta c$ in m/s the delay is $2(a/c+b/(c+\Delta c))$. The receiver still uses $ct/2$ for apparent range. Exported geometric length remains $2(a+b)$. This model omits interface losses, focusing, new targets revealed by bending, refraction of specular and multipath returns, and a global speed field. The Wavefront overlay uses the bulk speed.

### Weight accepted paths

In the roughness model, the coherent energy fraction $S$ uses root mean square roughness $\sigma$, wavelength $\lambda$ and the absolute incidence cosine $\mu$. In `receiver_paths` each coherent reflection multiplies the surviving weight by $R S$, where $R$ is the surface's energy reflection coefficient.

$$
\mu = |\mathbf d\cdot\mathbf n|,
\qquad
S = \exp\!\left[-\left(\frac{4\pi\sigma\mu}{\lambda}\right)^2\right].
$$

For a coherent return of length $L$, the energy uses the captured transmit fraction $F$, accumulated survival $P$, a spreading factor with reference distance $r_0=1\,\mathrm m$, and absorption:

$$
I_{\mathrm{spec}}
= F\,P
  \left(\frac{r_0}{\max(r_0,L/2)}\right)^4
  \exp(-\alpha L).
$$

This is the uniform-beam case. Taper adds receive gain and, for analytic paths, transmit gain. For sampled multipath, $F$ is the angular cell weight $w_{ij}$. For an analytic single-wall return, the image of the receiver aperture subtends a cone at the transmitter. Its solid angle is $2\pi(1-\sqrt{1-(a_{\mathrm{rx}}/L)^2})$. The code divides this by the fan solid angle and caps the result at one. It gates the cone axis, so partial overlap near the fan edge remains an approximation.

A diffuse return uses $R(1-S)B$ in roughness mode, where $B$ is the configured backscatter fraction. It also includes the incoming and outgoing incidence cosines, inverse-square outbound spreading with the same distance clamp, and an aperture factor $a_{\mathrm{rx}}^2/(4L_{\mathrm{ret}}^2)$. For the optional extra return reflection it multiplies by the corresponding $R S$. The legacy receiver-path model instead uses $S=1-B$ for coherent continuation and $RB$ for the diffuse surface term. Particle returns use their own per-particle strength, straight round trips and fan/range checks, independent of the ray count. All these strength terms are modelling choices requiring calibration for quantitative comparisons.

### Integrate arrivals into range bins

`accumulate_profile` places echo energy $I$ from apparent range $r=ct/2$ into bins of width $\Delta r$. The arrival must be in the receiver window $[0.75\,\mathrm m,R_{\max})$. For zero-based bin $k$ and rectangular pulse width $w=c\tau/2$, the contribution is

$$
\ell_k = \max\!\left(
    0,\ \min(r+w,(k+1)\Delta r)
      - \max(r,k\Delta r,0.75\,\mathrm m)
    \right),
\qquad
\Delta E_k = I\frac{\ell_k}{w}.
$$

The loop only visits bins inside the grid. For a wholly in-range pulse, summing its bin contributions recovers $I$ apart from rounding. A pulse tail past $R_{\max}$ is lost. A surface arrival below the receive gate can appear in the echo table without contributing any energy, even if its pulse tail would cross the gate.

### Build the receiver signal

1. Integrate paths and discrete scatterers. Distributed water adds energy directly to illuminated bins without creating individual path rows. Current advects the scattering pattern and discrete points at the chosen water time.
2. For shorter sector probes, scale the signal by the pulse-duration ratio at equal transmit power. Receiver noise comes later.
3. Apply correlated speckle to surface returns and add receiver noise. Optional pulse shaping runs a causal envelope response on each component, spreading energy into later bins.
4. With positive `receiver_span_db`, sum the components. Below-floor values become zero. Codes 1 through 255 cover the logarithmic interval from floor to saturation. Decode to energy and scale every component by the same ratio to preserve its diagnostic share. The decoded total feeds profile export and inference.
5. Light and Strong subtract a per-ping background estimate only during combined texture creation, before display gain and motion reprojection. Profile and inference keep the received samples.

A path can survive in Details without a visible pixel. Conversely, a bright bin can contain overlapping paths or noise. See the [receiver experiment](benchmarks/README.md#receiver-sensitivity-2026-12-13).

## A hand-checkable fixture

Save the following as a fresh `wall-check.cfg` and pass `--config wall-check.cfg --angle-grad 0 --output output/wall-check` to `sonar_sim`.

```ini
horizontal_rays=1
vertical_rays=1
return_model=receiver_paths
surface_model=roughness
surface_roughness_m=0
max_outward_hits=1
```

This fixture uses API defaults for omitted keys. The shipped pool.cfg overrides them for a 50 × 25 m pool. The sonar is centred at $(5,2.5,1.5)\,\mathrm m$ in the $10\times5\times3\,\mathrm m$ pool, with a 0.05 m aperture and zero particles.

1. The ray goes along +X for 5 m and hits the wall at X=10 m. Normal reflection sends it back along −X.
2. The return reaches the receiver centre at X=5 m, after 5 m of return travel. It should produce exactly one direct specular echo.
3. The echo should arrive at approximately 6.757 ms and appear at 5 m.

$$
L = 5\,\mathrm m+5\,\mathrm m=10\,\mathrm m,
\qquad
t=\frac{10\,\mathrm m}{1480\,\mathrm{m/s}},
\qquad
r=\frac{10\,\mathrm m}{2}.
$$

With 600 bins over 20 m and a 20 µs pulse, the interval from 5 m to 5.0148 m lies within bin 150. That bin should contain all the echo's relative energy in the direct channel. Changing the angular sampling grid leaves this specular return's timing and energy unchanged.

The [numerical tests](../tests/test_simulator.cpp) include this capture geometry in `receiver_specular_geometry` and check normal-incidence reciprocal lengths and energy in `normal_wall_and_multipath`. For an exported scan, an independent check is to sum the Euclidean distances between consecutive CSV path vertices and compare with `total_path_m`, then compare `travel_time_s` to $L/c$ and `apparent_range_m` to $L/2$. Check that direct, multipath, volume and receiver noise sum to `total_intensity` per bin. These checks can establish that the geometry, timing and profile calculations agree with the specified model. Assessing how well the model represents the pool requires measured traces.

## CLI and CSV contracts

[src/main.cpp](../src/main.cpp) selects a single heading or a 400-heading scan at a fixed pose. [src/io.cpp](../src/io.cpp) loads the `key=value` configuration and writes three related tables.

| CSV | One row per | Key within one run |
| --- | --- | --- |
| `echoes.csv` | Accepted model return | `(ping_id, echo_id)` |
| `paths.csv` | Vertex on that return, ordered by `vertex_id` | `(ping_id, echo_id, vertex_id)` |
| `profiles.csv` | Range bin with component and combined energy | `(ping_id, bin_index)` |

Join a path to its return using both `ping_id` and `echo_id`. A profile represents the sum of contributions that overlap a bin. To check an echo's range or travel time, use its stored path length and the run's sound speed. Keep the configuration with the exports when comparing runs. The export checks for existing CSV files and rejects reuse of that destination. An interrupted or failed write can leave partial files.

## Viewer state and cache

[Model](../visualization/model.cpp) holds the last valid configuration, the editable draft, the selected `Ping`, the 400 heading slots and the scan peak. The raylib event loop and resource lifetime are in [visualization/main.cpp](../visualization/main.cpp). The camera, panels, controls and textures are drawn in [view.cpp](../visualization/view.cpp).

| User action | Work performed |
| --- | --- |
| Open, apply a valid draft, reload or confirm a sonar move | Build the selected ping and profiles for the chosen capture mode, then refit the pool estimate. An invalid draft leaves the previous valid simulation available. |
| Choose a heading, including while the scan plays | Recompute geometry for the selected ping and heading. Reuse the cached full scan. |
| Change gain, span, camera or channel | Update the view or selection from existing data. The profiles retain their physical values. |
| Change Estimated pool filter strength | Refit the estimate from cached profiles and update the bin mask. |
| Play route | Request snapshots or timed sweeps on a worker. New waypoints can supersede outdated requests. |

### Acquisition time and motion

Simultaneous capture uses one pose. By angle fills a contiguous 25%, 50%, 75% or 100% of a turn with different relative sonar poses. Objects remain frozen inside the window. At 50 m a nominal full turn takes 33 s. The viewer assumes 0.20 m/s and 0.5°/s within the window, giving about 6.6 m of travel and 16.5° of rotation over one turn. These assumptions are separate from CPU runtime and playback speed.

Compare motion plots the same samples twice. For a measured range, the corrected point is the ping origin in the last frame plus the range times the rotated bearing vector. Exact simulated offsets make this an optimistic correction. Several points can land in one pixel, where the brightest survives. Other pixels can remain empty. Curved gaps can therefore be sampling artefacts.

Timed routes start with a stationary calibration. A coarse 100- or 200-ping attempt can retry with 400. Scripted movement supplies poses. Estimated steering uses fixes and commanded motion between them. Motion bias perturbs simulated movement. A predicted position and a fresh sonar fix have different evidential value.

### Sector history

When switching from a full scan to partial coverage, the corrected panel can retain the preceding scan. Each missing bearing stores at most one profile and its pose. The viewer transforms old origins and bearings using simulated planar displacement and yaw. Newer observations take precedence in overlapping projected cells, including measured zeros. Display brightness decays by acquisition count and expires after eight updates. A stationary replay does not age the data. Setup changes reset history. Raw headings, inference, tracking and scores never read the history buffer. Pose errors on hardware and moving objects can leave stale outlines.

### Estimate walls and sonar position

**Playback settings → Incremental fit** starts subsequent route and manual
move updates from the last complete, accepted wall orientation, rotated by
the yaw change. The local search scores nine angles over ±1° in 0.25°
steps. Current peaks determine all wall distances. A solution at the search
boundary, a missing pair or a centre inconsistent with predicted displacement
triggers the original full orientation search. Both searches reuse the peaks
from the current input. The viewer also gates the final result against motion
before it can update the position anchor. Live CSV rows separate
`incremental_enabled` from `incremental_used`.

This optimization reuses orientation across acquisitions. The viewer still
processes each new scan window as a batch. Only the headless rolling benchmark
feeds a window every 20 pings. Consecutive windows overlap and their errors
are correlated. The motion input is simulated, with no measured DVL or IMU.

[Pool inference](../visualization/inference.cpp) sums the channels and projects up to 24 strong peaks per heading into the sonar-local XY plane. It searches orientations for support across several headings for four orthogonal or opposing wall normals, then refines the most supported orientation and keeps wall sections with enough evidence. The viewer also supplies the configured pool length and width. These dimensions
constrain the sum of opposing wall distances during candidate selection and
again after refinement. A single supported pair yields one observed axis. The
standalone inference API still supports fitting without known dimensions.

For a candidate wall with unit normal $\mathbf n$ and offset $h$ from the sonar origin, a heading with unit direction $\mathbf u$ intersects the wall at the predicted range

$$
r_{\mathrm{wall}} = \frac{h}{\mathbf n\cdot\mathbf u}.
$$

Use the wall equation above for a stationary origin and a positive denominator. For a moving ping, subtract the projection of its origin on the wall normal from the numerator. The mask retains existing bins near supported sections. It cannot recover clipped data. A partial fit can leave an axis unknown.

[Pool coordinates](../visualization/pool_coordinates.hpp) uses half the difference of opposite offsets for each observed axis. See the [worked 30 m versus 20 m example](sonar-theory.md#locate-the-sonar). The fit uses combined measurements, known dimensions and acquisition geometry. It never reads the direct/multipath label to select walls. A later consistency check can reject a jump using simulated displacement. A held previous fit is flagged separately. Live tests exclude held walls from fresh fixes.

### Detect objects before tracking

| Method | Input and decision |
| --- | --- |
| Echo | Group nearby peaks across headings inside a dimension-checked rectangle. Exclude the wall margin. |
| Shadow | Look for a sustained drop behind a front and require consistent neighbouring bearings. A dark ring alone is insufficient. |
| Contour | Trace local contrast edges and corners, join compatible line fragments and retain shadow spans. Can produce candidates when the rectangle fit fails. |
| Combined evidence | Merge nearby compatible proposals, preserving support flags. A candidate with several cues is still one observation. |

Stack 3 still scans takes the per-bin median at times t, t+1 and t+2 seconds using different receiver seeds. The stack supplies the combined image and contour input. The original channels and wall fit remain available. Inverting contrast only affects rendering.

Short-pulse rescan revisits up to eight candidate sectors at half duration. Only nearby refined candidates feed tracking. Locate nearest precisely is a separate stationary operation using three repeats of 21 headings at up to 40 microseconds and 1200 bins. Consistency within 25 cm supports a reflecting point. Neither procedure establishes the centre of an unknown shape.

### Associate observations across scans

The viewer transforms each accepted observation into a pool-centred XY frame.
Nearest one-to-one matches update a track's location and increase its
persistence score as `q ← q + 0.30(1 − q)`. A miss with clear view multiplies the
score by 0.92. Occlusion, an out-of-range target or unreliable positioning uses
0.998. The occlusion heuristic looks for a candidate at least 0.8 m closer and
within 0.75 m laterally of the line toward the remembered object. The first
confirmation requires the threshold and
at least three consecutive detections. An established track stays visible down
to 25 percentage points below the confirmation threshold (minimum 20%) and
expires after twelve clear-view misses or 160 total misses since its last hit.
Shadow-only tracks also require at least 0.35 m of motion and an 8° bearing change. The matching radius grows from 1.1 m to at most 1.6 m over ten misses. A
reacquired observation gets 65% weight in the location update, compared with
35% for uninterrupted observations. The viewer reprojects the track using the
last reliable pool centre and simulated
odometry. The score is uncalibrated. A remembered marker is shown separately
from a current confirmation. Wall masking requires a fresh match at the full
threshold and a second viewpoint at least 0.35 m away.
Only tracks at least 0.90 m from the known boundaries can mask wall-fit peaks
within 0.55 m of their predicted positions. The worker keeps the unmasked fit
unless it is missing or inconsistent and the masked retry passes the
position-continuity check. Object extraction still sees the original peaks.

### Score without feeding truth back

**Coords → Scan** converts current local candidates to pool coordinates using the simulated pose for evaluation. This isolates local detection error. **Tracks** uses established positions in the pool frame, including visible remembered tracks. These can also carry registration error. Live tests use the track scores.

Both lists use the same one-to-one rule. Form all pairs within 1 m of an object's XY footprint, sort by footprint gap and then centre distance, and take each available pair once. The reported error is distance to the centre. The running mean covers matched observations only. A small mean can coexist with many misses. Ground-truth identities from this scoring step never update the tracks.

### Draw an emission or a received path

[Wavefront](../visualization/wavefront.cpp) folds one-way propagation analytically in an empty pool. With solids it follows shared collision queries. Mesh links check branch compatibility and line of sight. Each emission retains its launch direction, scene geometry and age while the head turns. Green diffuse samples illustrate possible scattering directions. Their count is independent of the number of received echoes.

Ray paths instead follows the stored vertices of accepted routes, timed by cumulative length. The outbound and return legs may have different lengths. The purple marker uses apparent range along the transmitting bearing. Playback stretches physical time for inspection. The [paired views](sonar-theory.md#read-a-scan) illustrate why a front, an echo and a displayed pixel can look different.
