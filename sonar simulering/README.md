# Ping360 numerical sonar simulation

**[Compare a real Ping360 scan with the simulator](docs/aberdeen.md)** covers the
Aberdeen and Confined-MSIS presets, [detection results](docs/recording-results.csv)
and measured differences. Open **Settings → Pool → Pools...** to load a scene
and its local recording. **Raw** and **Filtered** use the same acquired samples.
**Model** shows simulated channels and can rescale a full snapshot.

**[Sonar autonomy](docs/autonomy.md)** explains how the AUV estimates its
position, plans a route, searches each station and measures its errors.

See the [candidate Ping360 setup for pool missions](docs/candidate-sonar-setup.md)
for scan choices, drift correction, object search and the evidence behind them.

Start with [Sonar theory](docs/sonar-theory.md) to read a scan and interpret
position errors. See [Simulator architecture](docs/simulator-system.md)
for the numerical model, tracking and assumptions specific to pools.

**[Control guide](docs/controls.md)** covers each panel, how to interpret the
image and which controls change measurements, estimates or only the display.
Press **H** with a panel open for its section. CMake embeds the same guide
in the viewer for offline use.

Step 1 is a standalone C++17 acoustic ray tracer for a stationary sonar in a rectangular pool. It produces inspectable echo paths, return times and relative range profiles. Step 2 adds an optional raylib viewer for exploring those calculations. The calculation library retains no graphics or third-party dependencies.

![The sonar viewer during route playback, with three submerged boxes, estimated walls and XY localisation errors](docs/figures/sonar-app.png)

The example uses **geometrically received paths**: sampled specular returns and bounded diffuse receiver connections. The original reciprocal model remains the API default for compatibility. Neither mode enumerates every return. Pool dimensions, effective receiver aperture and acoustic coefficients are illustrative and uncalibrated. AUV dynamics, IMU (inertial measurement unit), DVL (Doppler velocity log) and sensor fusion are outside the implemented scope.

## Build and run

See the [pool estimation benchmark](docs/benchmarks/README.md) for results from
expected pool conditions and deliberate stress scenarios, plus reproduction commands.

In **Settings → Pool**, use **Objects** for 0–30 objects and **Moving** to select how
many follow seeded paths. Apply the draft to recompute the scan. Config files
support `obstacle_count`, `moving_obstacle_count`, `obstacle_seed` and
`obstacle_time_s`. The original three- and six-box layouts are preserved with
motion off. Use **Advance time 10 s** under **Current** to compare snapshots at
the same sonar pose. Route playback advances moving objects automatically
except during **Object orbit**, which freezes the scene. Cycle the route
pattern to **Object orbit**, select the target with the object button and
choose **Route → Play route** to see target errors.

Use **Layout** (`varied_obstacles`) to switch between fixed boxes (0),
classic mix (1), mixed materials (2) and irregular mix (3). The mixed layouts include spheres,
cylinders, plates and boxes. Mixed materials adds wider size variation,
rotated plates and boxes, and per-object reflection and roughness.
Irregular mix replaces some of those objects with asymmetric convex prisms.
Their seeded footprints have four to eight sides and are shared by the ray
intersections, the viewer and the footprint scoring.
See [mixed benchmark results](docs/benchmarks/README.md#mixed-objects-2026-12-12).

**Wavefront** uses the same collision geometry as the sonar. Each pulse keeps
the obstacle positions from its launch. **Diffuse** cycles between automatic
density, hidden and full sampling of the green overlay. Use **Display → Autonomy**
on a RoboSub course to see the planner grid, and **Hide sonar** to expand
the map. To change the simulated returns use the scattering
settings. In the roughness model, `backscatter_fraction` controls the
diffuse contribution while the specular share is set by roughness and angle.

### VS Code on Windows

Open [Sonar.code-workspace](../Sonar.code-workspace) from the repository root. The prepared machine already has VS Code, the recommended Microsoft C/C++ and CMake Tools extensions, and the required compiler/debugger tools. If prompted about Workspace Trust, trust the workspace only if the project is trusted.

For a fresh checkout, run Setup once from the **repository root** in Windows PowerShell, then open or reopen the workspace:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File '.\sonar simulering\scripts\dev.ps1' -Action Setup
```

Setup discovers GCC, CMake, Ninja, CTest and GDB on `PATH` or in an installed CLion bundle. It generates local `.vscode/settings.json` and `launch.json` with the discovered paths. It does not download tools; install missing prerequisites and rerun Setup if discovery fails. The current machine reuses CLion's installed tools without requiring CLion IDE setup.

Use **Ctrl+Shift+B** to build. For other actions, open the Command Palette, choose **Tasks: Run Task**, then select:

| Task | Result |
| --- | --- |
| `Sonar: Visualize` | Build the optional raylib viewer and open the interactive window. |
| `Sonar: Setup` | Generate or refresh the managed local editor/debug configuration. |
| `Sonar: Configure` | Configure the separate Debug build in `build-vscode`. |
| `Sonar: Build` | Configure and build the simulator and tests; default build task. |
| `Sonar: Test` | Build and run CTest. |
| `Sonar: Run` | Build and calculate one ping with `examples/pool.cfg`. |
| `Sonar: Scan` | Build and calculate all 400 stationary angles. |
| `Sonar: Prepare debug` | F5 pre-launch task: build and preserve previous debug output. |

**F5** uses the generated `Sonar: Debug simulator` launch configuration and GDB. Its pre-launch task moves existing `output/debug-current` into a unique directory under `output/debug-history`, preserving the files before the next launch. New debug results go to `output/debug-current`. Run and Scan automatically choose fresh `output/ping-<timestamp>-<id>` or `output/scan-<timestamp>-<id>` directories, printed in the terminal.

The same helper can be used from the repository root without editor shortcuts:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File '.\sonar simulering\scripts\dev.ps1' -Action Build
powershell.exe -NoProfile -ExecutionPolicy Bypass -File '.\sonar simulering\scripts\dev.ps1' -Action Test
powershell.exe -NoProfile -ExecutionPolicy Bypass -File '.\sonar simulering\scripts\dev.ps1' -Action Run
```

Setup is repeatable for files it generated and keeps one named simulator debug configuration. An existing settings/launch file without the script's ownership header is preserved and causes Setup to stop. Back up that file and remove it from the generated destination before retrying; keep any needed custom settings in the backup for deliberate reapplication. Local settings, launch configuration, build and output are ignored by Git. Rerun Setup after moving the checkout or changing tools. The process-specific execution-policy option and tool `PATH` setup do not change global Windows policy or environment settings.

### CLion or manual CMake

Open this folder, `sonar simulering`, as a CMake project in CLion. Select the bundled MinGW toolchain and the `sonar_sim` target. Set its working directory to this folder and program arguments to:

```text
--config examples/pool.cfg --angle-grad 0 --output output/ping-001
```

For the tested Windows installation, start PowerShell in this folder and expose CLion's bundled tools and GCC runtime DLLs:

```powershell
$clionRoot = 'C:\Program Files\JetBrains\CLion 2024.3.2'
$env:PATH = "$clionRoot\bin\mingw\bin;$clionRoot\bin\cmake\win\x64\bin;$clionRoot\bin\ninja\win\x64;$env:PATH"
cmake -S . -B build -G Ninja -DCMAKE_BUILD_TYPE=Debug
cmake --build build
ctest --test-dir build --output-on-failure
.\build\sonar_sim.exe --config examples/pool.cfg --angle-grad 0 --output output/ping-001
.\build\sonar_sim.exe --config examples/pool.cfg --scan --output output/scan-001
```

The same CMake commands work with CMake 3.20+, a C++17 compiler and Ninja on `PATH`; on Unix-like systems invoke `./build/sonar_sim`. Only the Windows toolchain listed below has been verified. `--scan` calculates all 400 motor angles at one fixed pose; it does not simulate scanning time or motion.

Run `sonar_sim --help` for options. Without `--config`, API defaults use reciprocal returns, legacy surfaces and no particles. The supplied example enables receiver paths with an effective 0.05 m radius and one allowed diffuse-return wall reflection, roughness (0.15 mm RMS at 750 kHz) and weak uniform water backscatter. The example pool is 50 × 25 × 3 m with the sonar centred and a 50 m range. Enable the point-scatterer stress test separately. Select a fresh output subdirectory for each run: existing `echoes.csv`, `paths.csv` or `profiles.csv` files cause an error rather than an overwrite. CSV writing is not atomic as a set; an I/O failure can leave partial files. Inspect those files and rerun with a fresh directory.

For [RoboSub 2026](docs/robosub-2026.md), choose **Settings → Pool → Layout**
and cycle to **RoboSub: practice** (4) or **RoboSub: finals** (5), then
**Apply draft**. These layouts use fixed Woollett dimensions and course geometry.

If Windows cannot load GCC runtime DLLs, use CLion's toolchain environment or the `PATH` setup above. Configuration and CLI errors exit with code 1; check the reported file, line or option before rerunning.

## Interactive raylib viewer (step 2)

In VS Code, choose **Tasks: Run Task → Sonar: Visualize**. Alternatively, from the repository root:

```powershell
powershell.exe -NoProfile -ExecutionPolicy Bypass -File '.\sonar simulering\scripts\dev.ps1' -Action View
```

The first viewer build requires Git and network access to fetch official raylib 6.2, pinned to commit `02566453880e06bec97f5b8160fa6fe1e98397ca`. Sources stay in the ignored build dependency cache (`build-vscode/_deps`); there is no global raylib installation. The viewer uses OpenGL 3.3 and also needs a C compiler. Windows rendering was checked; other platforms and font appearance remain unverified. Windows uses locally installed Segoe UI when available, otherwise raylib's default font. The native window layout has a 1000 × 700 minimum. Ray targets follow panel size. A fragment shader draws the sonar image at the display resolution from a compact texture with one row per heading and one column per range sample. Resizing reuses the same scan and texture.

Compare the selected ping's paths with a cached 400-angle simulated sonar image:

| Control | Action |
| --- | --- |
| `3D`, `Top`, `Side`; drag in 3D; mouse wheel; `Reset` | Change projection, orbit with either mouse button, zoom or reset the camera. |
| `Align sonar` / `Pool frame` | Follow sensor orientation in Top, Side, 3D or Autonomy, or restore pool axes |
| Left/Right arrows or angle slider | Change sonar head angle. |
| Up/Down arrows or echo `<` / `>` | Select another model echo. |
| Space or `Pause` / `Play`; `Replay`; progress slider | Pause, replay or scrub the selected sound path. |
| Click the received profile | Select the nearest eligible modeled arrival by apparent range. This is range selection, not measured-echo identification. |
| Click the sonar image; `All`, `Direct`, `Multipath`, `Volume` | Select angle/range and filter contributions. Local +x points up and +y left. Overlapping echoes are not uniquely identified. |
| `Ray paths` / `Wavefront` | Switch between received routes and the separate one-way geometric front. |
| `Display` → `All returns` (default on) | Show accepted routes from the same ping simultaneously, with arrival markers/count on one receive clock. |
| `Move sonar` | Enter pool-frame Top; drag TX/RX to preview a new XY position and release to recalculate the stationary scan. |
| `Scattering >` | Edit legacy/roughness model, RMS roughness, Water scatter and point-scatterer stress test; apply the draft together. |
| Draft `−` / `+`, then `Apply draft` | Change pool dimensions, sonar position, receive range or maximum outward contacts together. Invalid drafts retain the last valid simulation and show an error. |
| `Reload`; Escape | Reload the supplied file (or API defaults without one); Escape cancels movement/closes overlays before exiting the window. |

Choose **Settings → Saved → Save current setup** to keep the applied scene,
receiver, object filter, route and display settings. Apply draft edits before
saving. Each save creates a dated entry. Use **Newer**, **Older** and **Load selected**
to switch between them. The newest saved setup is loaded on startup via
**Sonar: Visualize** or when launching the viewer without arguments. An explicit
`--config` uses that scene unless `--restore-saved` is also supplied. Routes
remain paused after loading. On Windows, saved setups are local `.cfg` files
under `%LOCALAPPDATA%/Sonar/saved-setups`.

Orientation and other settings remain configurable through the config file.
The inspector shows total path, displayed range (`path / 2`), physical return
time in milliseconds and contact information.

`Align sonar` preserves the view. Top projects the receiver frame with +X up and +Y left. Side uses local forward and height. Autonomy follows yaw. In 3D the orbit follows yaw until you select Pool frame. Axis colours are X red, Y green and Z blue. Sparse wavefront arrows show actual propagation direction: cyan before reflection, amber afterward, with only the wall-normal component reversed. Arrow length is a display glyph, not energy, pressure, a front normal or wake.

Cyan and amber mark outward and return route segments; profile channels distinguish direct/multipath surface and green volume contributions. Purple is the **apparent straight-line location**, not a real object, and may lie outside the view. Playback loops by default. Auto view uses `2*max_range_m/c` for all returns, the selected route time for selected-only mode, or `max_range_m/c` for wavefronts; the outward/total-length split follows each actual route. Model and profile share the maximum **combined** bin over all 400 angles. Each new pose/configuration gets its own scan peak, so brightness across positions is not an absolute energy comparison. Gain/span change only display scaling, not physics. The Model image uses simulated profiles.

Moving TX/RX previews a position and performs one fresh 400-angle stationary scan on release. XY is clamped inside the effective-aperture margin; height, orientation, channel and head angle remain unchanged, and the draft position is synchronized. Escape or opening overlays cancels the preview. Change height in Settings. This is a sequence of stationary poses, not vehicle motion or a localization-accuracy test.

The static geometric front uses 32 × 192 rays by default and animated emissions use 8 × 64.
Specular geometry persists for the one-way `max_range_m/c` display window independently
of the receiver contact limit. The first convex reflection uses a near-normal
spreading approximation in two dimensions for spheres and one for cylinder sides.
It leaves flat surfaces and caps unchanged.

Green samples illustrate one diffuse leg from up to five rays at their first
three contacts. Each contact uses 64 fixed directions over the water-facing
hemisphere with normalized cosine weights. Each sample stops at the next solid
or pool surface. During single-pulse playback, **Centre hit** reports the
latest sampled centre-column contact and its local energy split. **Other**
includes absorption at the surface and energy outside the two modeled shares.
The readout excludes travel loss and receiver capture. Diffuse dots use a
90 dB display span for visibility. Their brightness cannot be compared directly
with the 60 dB specular mesh. These overlays do not feed the estimator.
The model omits phase interference, diffraction and recursive diffuse branches.

The default view keeps the two large comparison panels; open `Profile`, `Details` or `Settings` as needed. The header's `Display` drawer opens over the left scene, keeping the sonar image visible, and contains Gain/Span, Noise filter, All returns and Particle markers. The lower panel has tabs for Play, Route and Coords. `Help` (H) explains beam/range conventions and direct versus multipath examples. `Display` → `Particle markers` hides only background cloud markers in all geometry views; it leaves particle physics, sonar image and selected particle returns intact. `Play 360 scan` rotates the stationary head independently at an illustrative default 40 grad/s (10 seconds/revolution), adjustable with speed buttons. Manual angle/image selection pauses scanning. Pulse playback loops independently by default; pausing it freezes displayed fronts while heading rotation remains separately controlled. These are display clocks, not Ping360 hardware timing.

`SONAR_BUILD_VIEWER` defaults to `OFF`, keeping ordinary CLI builds free of raylib downloads and C-compiler requirements. The helper's `View` action turns it on; other build actions, including `Test`, turn it off and run the three CLI/core tests. To build and test the viewer manually, use the tool environment from the CLion/manual section and run these commands **inside this folder**:

```powershell
cmake -S . -B build-vscode -G Ninja -DCMAKE_BUILD_TYPE=Debug -DSONAR_BUILD_VIEWER=ON
cmake --build build-vscode
ctest --test-dir build-vscode --output-on-failure
.\build-vscode\sonar_viewer.exe --config examples/pool.cfg
```

With the viewer enabled, CTest runs seven entries, including viewer-state and geometric-front tests. For optional rendering QA, `sonar_viewer --smoke-test` renders eight frames then exits; `--wavefront` and `--scattering` select startup modes. Add `--screenshot` with an absolute PNG path to capture that run; normal use needs none of these switches.

`Pulse` offers Loop (default on), a 1–30 s display cycle, Auto or 1–100 ms physical view window, and optional relative-energy fading. View duration never changes receiver range. TX width is a 1–1000 µs draft value requiring Apply; unlike display speed, it changes the simulated pulse. Fading is an illustrative transport proxy, not a pressure solution. During a 360 scan, up to 32 immutable emission snapshots retain their launch heading/geometry and age independently at an illustrative rate (at most four emissions per display second), rather than bending old fronts with the rotating head.

`Model` / `Estimate` compare the combined signal with a first-pass rectangular, level-scan prior. The viewer supplies combined profiles, acquisition widths and known pool length and width. The fit checks opposing wall spacing against those dimensions. Timed sweeps also supply simulated relative poses. The fit has no echo labels or ray paths. Estimated display retains supported measured bins and draws white candidate wall sections with the same gain/span; it may return partial walls or fall back to raw data. Long pulses, missing returns, tilt and coherent rectangular ghosts can mislead it. The former three-section result belongs to revision 0404a97. Current Balanced filtering returned four centred offsets near 4.97/4.97/2.47/2.47 m versus 5/5/2.5/2.5 m truth; at XY=(2,1.5), offsets were near 7.97/1.97/3.46/1.47 m. Strict omitted the weak far wall in that example. These are fixture results, not general accuracy. This is not validated localization or a general multipath classifier.

Estimated-pool `Relaxed`, `Balanced` (default) and `Strict` change evidence thresholds and mask width on cached scans, leaving acquisition and gain unchanged. Candidate ranking tolerates small gaps/disjoint support runs; it still retains substantial multipath at the same range and is not equivalent to multipath classification. `Coords` compares TX displacement from the pool centre in inferred wall-aligned axes chosen closest to local XY. Opposing wall pairs are required; unavailable axes show `?`. Truth is projected separately for comparison. This is not an absolute room position or persistent map.

`Play route` requests stationary 400-angle snapshots at 120 fixed-depth waypoints. Select **Ellipse**, **Figure eight**, **Wall pass** or **Zigzag** with the route selector before or during playback. The route requests a waypoint every 0.2 s and skips poses that intersect a box or bring the aperture too close. A CPU worker computes one snapshot at a time. If it falls behind, the next request uses the latest waypoint. Pause and manual Move discard pending results. The route demonstrates successive poses; each snapshot describes one fixed pose. Merge `cf95e33` passed 7/7 CTest in the optimized Windows `build-vscode` build and rendered a 1000×700 route smoke test. The fixture offsets above apply only to their recorded revision and simulated scenes.

In **Route**, switch **Scripted route** to **Steer by estimate** to follow the
waypoints using two-axis sonar fixes. After the first fix, commanded movement
supplies dead reckoning during missing or rejected fixes. The mode uses a fixed
known heading. **Route → Motion bias** applies a 3% distance bias
and a 2° direction offset to simulated movement only. Dashed, cyan and amber
paths show the planned route, simulated movement and navigation estimate.
Route error is measured once the initial approach ends. Live-test CSV rows
record the waypoint, navigation position, fix status and route error.
Applying scene settings resumes an active estimated route. When the pose and
pool frame stay the same, it can reuse the previous navigation position until
another fix arrives. If a box blocks a command, the simulator tries shorter
or sideways moves and pauses if none are clear.

In **Route**, the scan button switches from a simultaneous
snapshot to **By angle** at 25, 50, 75 or 100% of a revolution. The timed model
uses contiguous headings ending at the current head angle. It assigns each
ping a pose from a nominal motion of 0.20 m/s and 0.5°/s yaw during the
window, with obstacle positions held fixed within that window. The filter
projects the returns into the final ping frame using these exact simulated
pose offsets. The head and ping timestamps share a range-dependent cadence
interpolated from Blue Robotics' Ethernet timings. At 50 m the nominal full
revolution is 33 s. Scan CPU time is a separate measurement.

Choose **Compare** after a **By angle** capture to show the same pings
side by side. The raw view uses each ping's measured bearing and range. The
corrected view projects all returns into the last ping's frame, using the
same range, gain and span. Neither comparison image uses the wall mask.

Starting a timed route first holds the sonar still for a full calibration
sweep. Movement begins after a valid two-axis fix. Subsequent timed windows
use the selected coverage. When estimated steering gets one supported axis,
it can correct that axis while propagating the other from commanded motion.
**Route → Calibration** selects 400, 200 or 100 pings over the
same full revolution. The heading steps are 0.9°, 1.8° and 3.6°. If a coarse
sweep lacks a reliable two-axis fix, calibration retries with 400 pings.
At a 50 m receive range, the model budgets about 33, 16.5 and 8.3 seconds,
respectively. Those times assume the same per-ping interval at each step size.
Real head travel and link overhead can change the scan time.
Use **Scan → Sim speed** to cycle through 1×, 2×, 4×, 8× and 16×. Calibration,
head rotation and route playback all use this multiplier. A 33-second
simulated calibration takes about two seconds at 16×, plus computation time.

### Vehicle, display and sector history

Under **Settings → AUV**, select a hull and apply. The level body follows
position and yaw. Roll and pitch tilt the transducer independently. Dimensions
are illustrative. The compact box measures 1.30 × 0.60 × 0.32 m. The twin
hull has two 1.60 m runners joined by a bridge. The tapered prism measures
1.90 × 0.52 × 0.36 m. Hull parts use 0.72 reflection and 0.2 mm RMS roughness.
The mount post is decorative. Clearance uses conservative bounding boxes
at sampled poses. Attached parts block and reflect sound and never enter
the list of scored objects.

| Configuration key | Meaning |
| --- | --- |
| `auv_body` | 0 off (default), 1 compact, 2 twin hull, 3 tapered |
| `mount_height_m` | Acoustic centre above the deck, 0.06 to 0.50 m, default 0.09 |
| `layer_speed_delta_m_s` | −60 to +60 m/s, default 0 off. Experimental [local refraction](docs/simulator-system.md#local-refraction) on direct diffuse object paths in receiver mode |

**Display** cycles Ping360 Classic (an approximate colour ramp), Monochrome
and Grayscale. The intensity legend gives display levels after gain, span
and filtering. The inspector follows the peak visible in the radial pixel
footprint and reports its source bearing, range bin centre and signal level
relative to the current scan peak. A display value of 255 can mean clipping.
It is separate from the experimental receiver byte.

**Compare → History** keeps up to eight previous updates of missing
bearings in the corrected panel. Old samples fade using their age in scans.
Reprojection uses simulated movement. Disable History for a comparison of
the current sector alone. See [sector history](docs/simulator-system.md#sector-history).

### Receiver effects

Under **Settings → Receiver**, choose **8-bit trial** and **Apply draft**.
The [Ping360 protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/)
reports byte intensities. The trial uses an experimental logarithmic transfer
curve with a floor of `receiver_floor=2e-14` and `receiver_span_db=70`.
After pulse shaping, weaker bins become zero, in-range bins use codes 1–255
and stronger bins saturate at 255. The viewer and estimator use the decoded
energy. Diagnostic channels share the same scale factor. The geometric echo
list remains available even for arrivals below threshold. Set the span to
zero to bypass quantization (default). The trial also enables beam taper.
The floor, span and transfer curve are assumptions pending hardware data.

**Display → Noise filter** changes only **Model → All** and both
motion **Compare** images. Switch between **Off** (default), **Light** and
**Strong** on a frozen scan. For each ping the renderer subtracts 1.5 or 3
times the lower quartile of positive combined intensities outside the blind
zone, before gain, inversion or reprojection. It skips sparse pings with
fewer than 16 positive samples or less than 5% coverage. Strong filtering
can hide weak objects. Profiles, estimates, scores and CSVs retain the
original measurements. Launch with `--denoise` to preview Strong.

Use **Shaped pulse** to add a causal 60 µs envelope response. It spreads
the same mixed signal over later range samples and correlates adjacent noise
samples when noise is enabled. Use **Model → All** and **Profile** to
inspect it. `receiver_pulse_shaping=1` enables it in a configuration file.
The response is illustrative and has no measured Ping360 calibration.
Speckle varies the strength of existing direct and multipath surface echoes,
with short correlation across neighboring headings and range bins. Additive
receiver noise raises the floor in **Model → All**, including bins without
a geometric echo. The profile draws that noise separately in purple. Both
effects are off by default. Change **Next seed** and apply to sample another
repeatable realization. Changing pose or scene time can also change the realization.

The preset uses `speckle_strength=0.65` (blend 0–1) and
`receiver_noise_mean=1e-14` (mean relative energy per bin, range 0–1).
`receiver_seed` is an unsigned seed (default 42). These are experimental
stress-test settings. They modulate energy after tracing. The model leaves the
water background and particle channel unchanged during speckle modulation and omits coherent phase and
measured Ping360 electronics. The estimator sees combined profiles and
estimates a noise floor from them. Live-test CSVs record these settings per row.
With digitization disabled and an unchanged pose and scene, if changing receiver effects reduces wall
support or causes a large position jump, **Estimated pool** can hold the last
accepted wall fit and apply it to the new samples. The viewer labels this
**Previous walls**. These rows are marked `held_walls` in live tests and do
not count as fresh position estimates.
[Cerqueira et al., additive and multiplicative effects](https://arxiv.org/html/2001.03539#S2.SS3)

### Object tracking

Use **Estimated pool**, then **Settings → Object filter** to toggle **Echo**,
**Shadow** and **Contour** independently. Contours use image contrast and
connected edges. When more than six tracks are visible, hover over a marker
to see its confidence score. This score does not measure position error.
Shadow modes look for a
sustained drop in the mixed profile inside a full wall fit. Purple diamonds
are shadow-only candidates and cyan diamonds mark paired echoes and shadows.
Shadow modes keep experimental tracks out of wall-fit feedback. Live-test
CSV values for `object_evidence` are 0 for Echo, 1 for Shadow, 2 for both,
3 for Contour, 4 for Echo + Contour, 5 for Shadow + Contour, 6 for all and 7 for none.
Adjacent shadow edges must form a continuous front at compatible ranges. The
candidate stays on that front. Shadow-only tracks require observations from
viewpoints at least 0.35 m apart with a bearing change of at least 8°.

**Locate nearest precisely** pauses the route and selects the nearest freshly
confirmed track or candidate supported by both echo and shadow. It uses a
stationary wall fit, a shorter receive range where possible, and three
21-heading sector measurements with 1200 range samples. The sector pulse is
at most 40 µs. The mode requires a consistent echo within 25 cm across the
repeats. The cross marks the apparent reflecting point and the status reports
repeat spread. Locating the object centre needs additional shape evidence or
another viewpoint.

**Short-pulse rescan** keeps the 360° sweep for wall localisation and rescans
sectors around up to eight object candidates at half the pulse length. The
rescan also halves the signal energy at equal transmit power. Noise uses the
same receiver settings. Only sector candidates close to a broad-sweep candidate
feed the tracker in this mode. Both sweeps use the same simulated scene pose.
In **Profile**, select a rescanned heading and the combined channel to compare
the broad (grey) and short (white) profiles. Live-test CSV rows record both
pulse lengths and the number of rescanned headings. At 50 m with 1200 bins,
each bin spans about 4.2 cm. Use the playback TX-width control to test a pulse
wide enough to span multiple bins, such as 120 µs in the reference pool.

The object threshold sets the score needed for an orange track marker. The default is 75%. At that setting an
object starts showing after four consecutive matched observations. Repeated
frames or changes of head angle within the same cached scan add no evidence.
Play a route or use **Move sonar** to acquire new viewpoints. Applying a new
scene or changing filter strength resets the tracks.

The percentage is a persistence score. With the default threshold, a track that
has reached 75% stays visible while its score is at least 50%. A faded marker
and a leading tilde indicate a remembered track. A closer return along the same
line of sight, a target outside sonar range or an unregistered scan reduces the
score slowly. A clear view with no hit reduces it faster. An established track
can stay in memory for up to 160 missed scans, or 12 misses with a clear view.
When a wall fit is rejected, the display projects remembered tracks from the
last reliable pool centre using simulated displacement and heading. These
markers carry position uncertainty. A new observation within 1.1–1.6 m can
update the same track, with more weight on the new position after a gap.
Close objects can still be confused with one another.

An unmasked wall fit is always tried first. After a failed or inconsistent fit,
confirmed interior tracks that have been seen from viewpoints at least 0.35 m
apart may mask nearby peaks for a second wall search. The replacement must
return a position consistent with the previous accepted estimate and simulated
odometry. The mask does not change raw profiles or object observations. Test
CSV rows record the threshold, fresh and remembered tracks separately, and
whether the masked fit recovered a position.

### Coordinates and accuracy

Open the **Coords** tab in the lower panel for estimated and simulated sonar coordinates, current position
error and the mean over the current scene. **Scan** scores current object
candidates even while paused. **Tracks** scores established tracks including
visible remembered tracks. Live-test summaries still use tracks. Green crosses
mark simulated centres and lines connect them to matches in the selected set.
Scoring matches each simulated object at most once per scan. A reflection from the face
of a box can be offset from its centre even when the echo itself is correct.

### Live tests

Open **Test → Start recording**, then move the sonar or play a route. The panel
shows position availability and the percentages of recorded scans with XY
error at most 10 cm and 1 m. Missing or held positions are included in the scan
denominator. Box coverage counts unique matches against the total number of
simulated boxes across the recorded scans. The box accuracy row counts matches
within 1 m of the actual centre against the same total. Visible remembered
tracks can contribute to these box scores. **Percentiles** shows P50, P90 and
P95 over measured fixes or matched boxes. **Stop recording** closes the CSV.
**Show last result** reloads the latest local session, including after a restart.
**Copy CSV path** gives the location of the recorded file.

On Windows, the results live under `%LOCALAPPDATA%/Sonar/live-tests/`. Each
session writes `scan-results.csv` with a row per evaluated scan, including
scenario, estimated and simulated pose information, candidate XY positions,
box match IDs and their localisation errors.
The route codes are −1 for no route, then 0–3 for ellipse, figure eight, wall
pass and zigzag. The filter codes are 0–2 for Relaxed, Balanced and Strict.
The CSV records estimates and test metrics. Logging the full set of raw range
bins for every evaluation would be a separate acquisition option.

## Configuration and coordinates

Edit [examples/pool.cfg](examples/pool.cfg). The format is `key=value`, with `#` comments. Omitted keys retain defaults; unknown or duplicate keys, trailing units and invalid/non-finite values are rejected. Change the sonar position when changing dimensions so it remains strictly inside the pool.

| Settings | Meaning and main bounds |
| --- | --- |
| `pool_length_m`, `pool_width_m`, `pool_depth_m` | Box extents in metres; each 0.01–10000. Default 10 × 5 × 3 m. |
| `sonar_x_m`, `sonar_y_m`, `sonar_z_m` | Position in the pool frame; default (5, 2.5, 1.5) m. |
| `sonar_roll_deg`, `sonar_pitch_deg`, `sonar_yaw_deg` | Local-to-pool rotation `Rz(yaw) Ry(pitch) Rx(roll)`; each −360–360 degrees. |
| `sound_speed_m_s`, `max_range_m` | Homogeneous sound speed and apparent range limit; default 1480 m/s and 20 m. Range limit 0.75–50 m. |
| `transmit_duration_us` | Rectangular pulse duration, 1–1000 microseconds; default 20. |
| `wall_reflection`, `floor_reflection`, `surface_reflection` | Reflected **energy** fractions in [0,1]; defaults 0.8, 0.7, 0.95. |
| `backscatter_fraction`, `absorption_per_m` | Backscatter share in [0,1] and energy attenuation coefficient in 1/m; defaults 0.1 and 0.01. |
| `horizontal_rays`, `vertical_rays` | Fan quadrature counts, each 1–101; product at most 1024. Defaults 3 × 11. |
| `max_outward_hits`, `range_samples` | Contact budget 1–16 (outward in reciprocal mode, total in receiver_paths); 200–1200 range bins. Defaults 4 and 600. |
| `return_model`, `receiver_radius_m`, `return_reflections` | `reciprocal` (API default) or `receiver_paths`; effective radius 0.0001–0.5 m, strictly within pool clearance in receiver-path mode; 0 or 1 diffuse-return wall reflection (default 1). |
| `edge_diffraction` | 0 (default) or 1. In receiver paths, try a single edge on blocked diffuse return legs. |
| `surface_model`, `frequency_hz`, `surface_roughness_m` | `legacy` or `roughness`; frequency 500000–1000000 Hz and RMS roughness 0–0.01 m. API defaults: legacy, 750000 Hz, 0.0002 m. |
| `water_backscatter_per_m` | Uniform relative volume backscatter coefficient in 1/m, from 0 to 1. API default 0, example 1e-8. |
| `water_current_x_m_s`, `water_current_y_m_s`, `water_time_s` | Horizontal flow along pool axes (each −1 to 1 m/s) and snapshot time (0–3600 s). Defaults are zero. |
| `volume_scatterers`, `volume_strength`, `volume_seed` | 0–4096 points, strength 0–1 and unsigned seed. API defaults: 0 points, 0.001 strength, seed 42. |

The pool frame is right-handed: x/y are horizontal, z points up, the floor is z=0 and water surface is z=`pool_depth_m`. Local +x is the unrotated beam axis; positive head angle rotates toward local +y. CLI angles are integer gradians 0–399, with 1 gradian = 0.9 degrees. Launch azimuth/elevation fields are in the local sonar frame; path positions are in the pool frame. Positive pitch follows the stated right-handed rotation, pointing local +x toward negative pool z at +90 degrees.

The default fan is uniform over 2° horizontally × 25° vertically, sampled at cell midpoints with normalized solid-angle weights. **Settings → Receiver → Beam: tapered** (`beam_taper=1`) uses a separable cosine-squared power pattern. The nominal widths are the full one-way half-power widths, and the model reaches zero gain at twice the half-power angle on either side. The numerical model weights both transmit and receive directions. The wavefront shows the one-way taper when energy fading is enabled. This approximation has no sidelobes and is uncalibrated.

**Settings → Pool → Fixture** adds steps at the x=0 end or a submerged bench at the y=0 wall. Apply the draft to update the ray paths and sonar image. Fixtures reflect and block sound using the same collision logic as obstacles. Estimated pool still receives mixed profiles and uses a rectangular pool prior. The config controls are `pool_fixture=0` (none), `1` (steps), `2` (bench), and `fixture_reflection` (relative energy coefficient from 0 to 1). The fixtures are separate from the scored test boxes.

## Calculation

Each launched ray intersects box planes and reflects using `d_next = d - 2(d·n)n`, for unit plane normal `n`. In `receiver_paths` mode, single-wall specular returns use the analytic normal path to the receiver centre. Their energy uses an approximate aperture-cone fraction of the transmit fan. Higher-order specular returns use sampled rays and time the capture at closest approach within the effective receiver aperture. Diffuse next-event estimation connects a surface directly to the receiver centre or via one extra image-source reflection. Total length is limited to `2*max_range_m` and `max_outward_hits` bounds all outbound and return wall contacts.

For a uniform-speed route of actual total length `L`, time is `L/c` and displayed range is `L/2`. One-contact surface routes are direct and more contacts are multipath. The first eligible higher-order capture per sampled ray is retained. Its detection and strength still depend on the angular grid. The direct return gates the aperture cone axis and approximates the cone's overlap with the fan. The receiver radius is an effective geometric parameter. The relative energy terms require calibration for comparison with hardware. [Aalto geometrical acoustics](https://research.cs.aalto.fi/acoustics/virtual-acoustics/research/room-acoustics-modeling/69-geometrical-acoustics.html) and [COMSOL receiver spheres](https://doc.comsol.com/6.3/doc/com.comsol.help.aco/aco_ug_geometrical_aco.11.13.html) explain the geometry; neither calibrates this underwater implementation.

Only in compatibility `reciprocal` mode is a return generated by reversing each outward route. For its kth contact at accumulated distance `s` metres:

```text
total_path_m = 2s
travel_time_s = 2s / sound_speed_m_s
apparent_range_m = s
interaction_count = 2k - 1
```

Those reciprocal paths contain the transmitter, outward contacts, reversed earlier contacts and receiver centre. All route labels are simulator truth, not a measured-data classifier.

For compatibility `return_model=reciprocal` with `surface_model=legacy`, relative surface echo energy is:

```text
I = w P² (R B) μ² [1 m / max(1 m, s)]⁴ exp(-α · 2s)
```

Here `w` is normalized ray weight, `R` the terminal surface energy reflection coefficient, `B` the backscatter fraction, `μ` the absolute incidence cosine and `α`=`absorption_per_m`. `P` is the product of prior specular energy fractions `R(1-B)`; squaring accounts for encountering those surfaces outward and on return. `RB` supplies terminal backscatter while `R(1-B)` continues specularly. The 1 m spreading clamp avoids a near-range singularity and is an arbitrary model reference, not a calibration.

For roughness, wavelength `λ=c/f` is about 1.97 mm at 1480 m/s and 750 kHz, and coherent share is `S=exp(-(4πσμ/λ)²)`. Receiver-path mode continues coherent energy by material fraction `R*S` and tests reception geometrically; diffuse connections use `R*(1-S)*B` with angular/aperture factors. Compatibility reciprocal mode instead uses the illustrative lobe `L=exp(-0.5[acos(2μ²−1)/1°]²)`, return share `q=SL+(1−S)Bμ²`, and continuation `S(1−L)`. Its squared prior-continuation weight remains a heuristic.

The coherent factor follows the energy square of the amplitude factor in [Delft §4.2.3](https://ocw.tudelft.nl/wp-content/uploads/Reader_chapter_4_01.pdf). That source's small-Rayleigh-parameter approximation is not valid across all allowed settings; extension to large roughness/angles and the receiver lobe are explicit heuristics. [Hansen's 2021 UiO introduction, pp. 3–4](https://www.uio.no/studier/emner/matnat/ifi/IN3015/h24/curriculum/sonar_introduction_2021_compressed.pdf) motivates the distinction between smooth specular surfaces, rough diffuse surfaces and volume scattering.

Uniform water backscatter contributes directly to each volume-profile bin. The model weights the illuminated shell volume (beam solid angle × range² × radial bin width) by the configured coefficient, two-way spreading and absorption. Only water inside the pool and receive window contributes. The coefficient is illustrative and can be calibrated against a measured background. Estimated pool extracts peaks above a local baseline from the combined profile. The Volume channel combines continuous backscatter and any enabled point-scatterer returns. CSV path and echo rows describe discrete paths, while profiles also include the continuous background.

Optional seeded uniform points represent sparse particles/bubbles, not reflection by homogeneous water. Each eligible point contributes one straight TX→point→RX path inside the finite fan, with relative per-particle strength, spreading and absorption. There are no reflected-particle paths, multiple scattering, bubble resonance, refraction or calibrated volume coefficients.

`Settings → Current` compares stationary scans at different water times. Apply the gentle flow preset at time zero, then use **Advance water 10 s**. Horizontal flow advects a weak periodic concentration pattern and any enabled point scatterers, whose positions wrap at the pool edges. All 400 angles share one snapshot time. This isolates changing clutter from sonar motion. Propagation speed and surface returns are held fixed, so this mode omits Doppler and vehicle drift.

At simultaneous edge/corner contacts, all tied planes are recorded and reflected. The lowest numbered face supplies terminal backscatter and incidence; continuation applies each tied plane's coefficient. `interaction_count` counts contact locations, not individual tied planes. Edge diffraction is absent.

The receiver window is `[0.75, max_range_m)` in apparent metres. Echoes arriving below 0.75 m remain in geometry metadata but contribute no profile energy, even if their pulse tail would cross the boundary. Arrivals exactly at maximum range are metadata only; longer paths are not traced. A causal rectangular pulse of apparent width `c × duration / 2` distributes energy by overlap with uniform range bins. Tails beyond the maximum range are clipped without renormalizing.

## Results and API

Each run writes these CSV files:

| File | Contents |
| --- | --- |
| `echoes.csv` | Per-ping echo/ray IDs, angle, contact counts, direct/multipath label, full length, return time, apparent range, relative intensity and receive-window flag. |
| `paths.csv` | Ordered vertices (`vertex_id`) for every echo, with pool-frame metre coordinates and surface names/bit masks. Join to echoes by `(ping_id, echo_id)`. |
| `profiles.csv` | Range-bin centres, direct/multipath/volume relative energies, additive `receiver_noise` and their sum `total_intensity`, joined by `ping_id`. |

IDs restart within each run; `echo_id` is local to a ping. The surface bits are x-min=1, x-max=2, y-min=4, y-max=8, floor=16, water surface=32; zero denotes the sonar. Values are floating-point relative energies, not calibrated pressure or Ping360 hardware byte strengths. Preserve the configuration and invocation alongside exported results when comparing runs.

CSV additions retain earlier columns: `echo_kind` (`surface`/`volume`) and volume-only `scatterer_id`, path `vertex_kind` (`sonar`/`surface`/`volume`), and `volume_intensity`. A volume echo has `ray_id=UINT_MAX` and `is_multipath=false`; it is **not** a direct surface echo. Zero surface mask can now also denote a particle, distinguished by its vertex kind. `total_intensity` sums all three channels.

Receiver-route exports append `return_kind`, `return_start_vertex`, `outbound_path_m`, `return_path_m`, `arrival_azimuth_deg` and `arrival_elevation_deg`. The arrival angles describe the receiver-to-last-leg direction in the local sonar frame. Split lengths sum to total length; use the stored full polyline rather than assuming a reversed return.

Use `sonar::simulate_ping(Config, angle_grad)` from [simulator.hpp](include/sonar/simulator.hpp) to obtain `Ping`, `Echo`, `PathVertex` and `RangeBin` values directly. It performs no file or graphics I/O and throws `std::invalid_argument` for invalid input. `sonar_core` is the numerical target; `sonar_io` owns configuration/CSV and `sonar_sim` owns CLI interaction.

## Verification and limits

On 2026-11-24, implementation commit `9c5c44c95c9501bacfbb26b6d166e85afc3627a7` built without warnings using Windows, CLion 2024.3.2 bundled GCC 13.1.0, CMake 3.30.5 and Ninja (Debug). All 3 CTest entries passed: seven numerical groups, CLI help and invalid-angle rejection. Independent inspection of a default 400-angle scan checked 50,852 closed echo paths and 240,000 bins for box bounds, path lengths, return times and finite nonnegative channel energies. Reusing an output directory was rejected without changing the existing echo file.

The VS Code environment at commit `9dc0c892128ecb0a7d8b2770f777038f70f34802` was verified on Windows PowerShell 5.1 on the same date, using VS Code 1.147.0, C/C++ 1.35.6, CMake Tools 1.25.10 and the existing GCC/CMake/Ninja tools plus GDB 15.2. Checks covered repeated Setup, preservation of unowned configuration, clean configure/build, 3/3 CTest, repeated fresh Run exports, a 400-angle Scan and preservation of previous debug output. GDB command-line debugging stopped at `main.cpp` and completed normally. The trusted workspace and C++/CMake views were observed in VS Code, but GUI task shortcuts and F5 were not tested end-to-end. The C++ simulator and CMake files were unchanged by this environment work, so the earlier numerical evidence retains its original scope.

Viewer implementation commit `4acdeeffcec3a9f4ffff08f72faad00c177fa874` passed 4/4 CTest with the viewer enabled and 3/3 in a fresh viewer-disabled build on the same Windows toolchain. Viewer model checks cover marker interpolation, transformed apparent position, caching, invalid drafts, angle wrapping and empty returns. Build warnings, formatter checks and PowerShell parsing passed; independent review confirmed the pinned raylib revision and absence of raylib fetching in the disabled build. An eight-frame OpenGL smoke run rendered successfully and its screenshot was visually inspected; the interactive window was also launched and observed. Automated mouse/keyboard interaction tests were not performed. The numerical core is unchanged by the viewer.

Formatting was checked on all six handwritten C++ files with CLion's bundled clang-format 20.0.0git (`fd2c1bf18bb22baa1ad38834dce4947d891f67d1`). From this folder:

```powershell
$formatTool = "$clionRoot\bin\clang\win\x64\bin\clang-format.exe"
Get-ChildItem include,src,tests -Recurse -File -Include *.hpp,*.cpp | ForEach-Object { & $formatTool --dry-run --Werror $_.FullName }
```

Scattering/image implementation `cac4c46eaeb3673eb2e3ae03cdbe82ae06a90545` passed 5/5 viewer-enabled and 3/3 viewer-disabled CTest, format and build checks on the same Windows toolchain. Tests cover roughness energy bounds/angles, particle zero/off/seed/beam/timing/pose, fixed scan reference/cache and empty-channel transitions, plus geometric timing/reflection/history links. Independent CSV inspection checked 51,799 echoes including 955 volume returns and 240,000 bins for finite three-channel sums, IDs, range and timing. Eight-frame scattering and wavefront screenshots were visually inspected; complete GUI control automation was not performed. Earlier commits above are historical evidence; the core and example configuration have now changed.

Native layout/camera/scan and analytic-front revision `a658584c17e1a642dc8e0b24b95cdac80ec34cc0` passed 5/5 CTest and independent review/format checks on the same Windows toolchain. Renders at 1000×700, 1280×800, 1600×900 and 1920×1080, including help/settings, were inspected. The latest front supersedes the earlier retained-contact truncation. Core scattering/config/CSV are unchanged from `cac4c46`; full GUI control automation was not performed.

Alignment/direction revision `238c3c27482d5283f0014f45f5387a9c57f80a01` passed 5/5 CTest and independent review/format checks. Tests cover full-pose alignment, unchanged scan caching and reflected directions at walls/corners; alignment and 3D direction screenshots were inspected. Core/config/CSV are unchanged. GUI click automation was not performed.

Receiver-route/movement revision `6b26359` built without warnings on Windows GCC 13.1/CMake 3.30.5 Debug and passed 5/5 CTest (including 12 numerical groups), ten-file formatting and independent review. Independent 400-angle export checks covered 30,487 echoes (29,512 diffuse, 20 specular, 955 volume), actual polyline lengths, time/range gates, wall budgets and receiver endpoints. Movement controls at 1000×700/1920×1080 and 3D/details screenshots were inspected; live mouse movement was not tested. This revision changes core return geometry; earlier evidence applies to its stated historical commits.

Frozen-emission/playback and Estimated-pool implementation `0404a97`, checked on 2026-11-25 passed 6/6 CTest in the optimized `build-vscode` build. Its historical screenshot showed three candidate sections; the later Balanced example described above supersedes that result. This is historical evidence; the current test count is seven. This check does not establish field accuracy or complete GUI input coverage.

**Settings → Scatter → Diffraction** tries the shortest visible detour via
one edge of the first blocking box, plate or prism on a diffuse return to
the receiver. The path uses the detour length for timing. Attenuation adapts
the [ITU-R P.526 single knife-edge approximation](https://www.itu.int/dms_pubrec/itu-r/rec/p/R-REC-P.526-16-202511-I%21%21PDF-E.pdf#page=22)
as an uncalibrated shadow model. Inspect these paths in Ray paths. The
outgoing wavefront, smooth curved blockers and multiple-edge paths are
outside this approximation. The model omits coherent interference and
measured electronics. Numerical checks cannot establish pool accuracy.

Step 2 provides the educational viewer and a small draft configuration panel. Synthetic IMU/DVL data, sensor fusion and further simulation work remain later steps; advancement is controlled by the user.

## Sources

- [Blue Robotics Ping360 specifications](https://bluerobotics.com/store/sonars/imaging-sonars/ping360-sonar-r1-rp/): nominal beam widths, minimum/maximum range and motor angular resolution.
- [Ping360 protocol](https://docs.bluerobotics.com/ping-protocol/pingmessage-ping360/): angle and sampled return-strength interface; this simulator exports its own data model.
- [Cerqueira et al., ray-tracing sonar simulation](https://arxiv.org/abs/2001.03539): research background, not a claim that this implementation reproduces that simulator.
- [AUV wiki](https://github.com/Sub-Horizon-NTNU/AUV/wiki/Sonar-simulering): project status and numerical verification.
