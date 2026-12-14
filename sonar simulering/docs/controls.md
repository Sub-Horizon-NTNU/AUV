# Ping360 control guide

## Start here

### Follow a single ping
Choose Top and Align sonar. Choose Model and All. Click a bright wall, then open Details and play a pulse in Ray paths. The head sends a narrow fan, about 2 degrees across and 25 degrees vertically. A full image combines many headings.

### Why ghosts appear
Each return goes on the transmitting bearing at half its total travel distance. An 8 m round trip appears at 4 m. A bounce extending that trip to 12 m appears at 6 m, even if the wall is still at 4 m. Reducing range cuts late arrivals but leaves shorter ghosts.

### Three different filters
Display changes pixels. Estimated pool changes wall selection. Object filter changes evidence and tracking. Settings for the scene and receiver change the actual samples after Apply draft. Keep the pose and seeds fixed when comparing one setting.

## Pool

### Load a pool
Open Settings → Pool → Pools... Choose an Aberdeen file number and either Baseline or RX fit to case 01. Both use the same 6 x 3 m empty pool. Select A to G for the 5 x 5 m Confined-MSIS tank. The viewer loads matching files from output/ping-study if available. Drop a .cfg onto the window to open another scene. These actions replace the draft and stop playback of routes or missions.

### Adjust values
Drag a slider or use minus and plus for small steps. Resizing the pool preserves the relative sonar position. Use Apply draft to recalculate. Water scattering, particle strength, receiver noise and floor use logarithmic scales. Noise and water can reach Off at the left end.

### Dimensions and pose
Length X, width Y and depth Z are metres. Sonar X and Y start at the pool corner. Z is height above the floor. Coords instead reports offsets from the centre. Move sonar switches to the pool top view. Drag the hull or TX / RX and release to recalculate. The preview keeps the rotated hull within the pool. A red marker means an obstacle blocks the drop.

### Objects and Moving
Choose up to 30 objects. Settings → Current → Moving selects how many can change position with scene time. Fixed boxes give simple faces. Classic mix adds curved targets and plates. Mixed materials varies size, rotation, reflection and roughness. Irregular mix adds asymmetric prisms. Next seed changes the generated scene.

### RoboSub 2026
Cycle Layout to RoboSub practice or finals, then Apply draft. Top shows the handbook layout with approximate station positions. Practice includes the semi-final courses A and D. Finals joins A, B1 and B2. Divider lines are map annotations. The counter and object scores use individual physical parts. Select Move sonar to inspect another area.

### Fixture and Reflection
Steps or a bench can break a wall outline. Reflection controls the energy fraction reflected by the fixture. Check whether an apparent extra wall follows the fixture when you change viewpoint.

### Receive range and contacts
Range sets the listening window. At 50 m and 1200 samples each bin covers about 4.17 cm. Longer range with the same sample count coarsens the bins. Max outward contacts limits all surface contacts in receiver paths and outbound contacts in reciprocal mode. Higher budgets allow longer paths and cost more work.

## AUV

### Top-mounted sonar
Choose Compact, Twin hull or Tapered, then Apply draft. AUV close-up follows the sonar in 3D. Pool camera restores the full view. The hull stays level and follows position and yaw. White edges mark the hull. The cyan point is the acoustic centre.

### Height above deck
Lowering the mount lets the deck intercept more downward rays. Try 9 cm and 40 cm at the same heading. Check Side and Wavefront, then compare Profile. A hull echo inside 0.75 m can be blanked while the hull still blocks a more distant return.

### Object refraction
Add objects and choose receiver paths under Scatter. The speed offset applies to an experimental water layer near object surfaces. Minus bends a direct diffuse path toward the normal inside the layer. Plus bends it away. Set Layer to zero and apply to turn it off.

### Where to look
Inspect Ray paths and Details for a refracted object echo. Only direct diffuse object returns use the layer. The diagnostic Wavefront remains straight between contacts. Use Scatter and Diffraction for a different effect around edges.

## Scatter

### Surface and RMS roughness
RMS is the root mean square surface height in mm. The roughness model splits energy between mirror-like and diffuse reflection using wavelength and incidence. Rougher surfaces can make oblique walls easier to see while weakening sharp reflections. Materials can override scene roughness. Legacy backscatter uses a fixed fraction.

### Water and particles
Water scatter adds a distributed background along the illuminated water. Point-scatterer stress test adds distinct strong returns. Particle samples changes their number and Particle strength changes their relative response. Inspect Volume to isolate both. Hiding markers leaves this energy intact.

### Routes
Legacy reciprocal reverses the outgoing route. Receiver paths checks which mirror paths reach the receiver and tests diffuse connections directly or via another surface. Many reflected rays miss the receiver.

### Diffraction
In receiver paths a blocked diffuse return can detour via one edge of a box, plate or prism. The extra path delays and weakens it. Check Details and Ray paths. This approximation omits multiple edges, curved blockers and phase interference.

## Current

### Flow and time
Flow X and Y are velocities in pool axes in m/s. Water time selects a snapshot. A flow of 0.02 m/s moves the scattering pattern by 0.20 m over 10 seconds. The model moves water scatter, leaving the sonar pose fixed.

### Compare snapshots
Apply Gentle flow preset at time zero. Inspect Model and Volume. Advance time 10 s and Apply draft again. Check Coords for a change in position error. With water and particles both off, the scattering pattern has no signal to move.

### Isolate drift
Changing time can also change receiver noise. Start with Receiver effects off and stationary objects. For vehicle drift use route motion bias instead.

## Receiver

### Fixed noise and Live noise
Live noise changes the electronic background and water speckle with the acquisition number on each scan. It leaves electronic noise outside the pulse shaping stage. Fixed noise repeats at the same pose, scene time and seed. Neither setting reproduces the measured electronics exactly.

### 8-bit trial and Effects off
The trial combines shaped pulse, tapered beam, speckle, additive noise and a logarithmic 8-bit stage. Effects off disables those five effects. Apply draft after changing them. To test digitization alone start with Effects off and enable only the 8-bit span.

### Speckle and Noise per bin
Speckle varies existing surface returns. Additive noise also fills empty bins. Next seed gives a repeatable alternative realization. A weak wall can survive a given seed and disappear on another.

### Pulse and beam
Shaped pulse spreads energy into later bins through a 60 microsecond response. Closely spaced echoes can merge. A tapered beam gives less weight to rays near the fan edges. Uniform gives them equal angular weight.

### Floor and span
Below Floor the output is zero. Span sets how far above Floor the receiver saturates. Intermediate levels share 255 nonzero codes. The estimator receives the decoded signal. Display gain cannot restore clipped detail. The transfer curve and levels are experimental.

## Object filter

### Echo, Shadow and Contour
Toggle each independently. Echo groups strong interior returns. Shadow looks for a sustained drop behind a front. Contour links contrast edges into lines and corners. A bright face followed by darkness can support multiple methods. Purple diamonds indicate shadow alone and cyan diamonds pair echo and shadow.

### Object threshold
This percentage controls track persistence. Raising it requires more evidence for display. It is neither a distance tolerance nor a probability of a correct detection. Use Coords and Scan for a single still image.

### Stack 3 still scans
Stop the route, use simultaneous capture and set Current → Moving to zero. The median per sample across three snapshots suppresses isolated spikes in the combined view and contour input. Stable ghosts can survive. Use single scan restores the original. Invert raw contrast only changes brightness polarity.

### Short-pulse rescan
Recheck up to eight candidate sectors with half the pulse duration and signal energy. This can separate close returns but lose weak ones. Compare the grey original and white rescan in Profile. The full sweep still supplies the walls.

### Locate nearest precisely
Pauses the route and repeats three narrow scans around an eligible nearby target. A consistent point within 25 cm across repeats identifies a reflecting patch. Its distance from the object centre can still be large.

## Saved

### Save current setup
Apply draft before saving. This stores the active scene, receiver, filter choices, route and selected view settings. Newer and Older browse snapshots. Load selected restores a setup and recalculates. Reload reads the launch configuration.

### Reproduce an experiment
Record both seeds, pose, water time, layout, pulse width, filter strength and motion mode. A setup does not store track history, the three-scan stack or the display noise filter. For measured results use Test and keep its CSV.

## Display

### Viewport
Hide sonar gives the world view the full width. Acquisition, localization and mission decisions continue. Show sonar restores the image. Compare needs both panels.

Autonomy opens Mission and switches the RoboSub top view to the planner map. Choose a course in Mission if needed. Click Autonomy again to return to the simulated scene.

### Colour and inspection
Click the palette to cycle Ping360 Classic, Monochrome and Grayscale. The legend maps displayed levels from 0 to 255. Hover over the image for the contributing ping, range and signal in dB relative to the scan peak. Gain, clipping and filtering can change the colour without changing that signal. Age marks historical samples.

### Gain and Span
Gain shifts brightness in decibels. A wider display span brings weaker returns into view. Both use the strongest combined bin as the reference. Keep them fixed for visual comparisons. Receiver span instead controls quantization before estimation.

### Noise filter
Off shows the original combined image. Light and Strong subtract 1.5 or 3 times the lower quartile of positive samples per ping. Sparse pings pass unchanged. Strong can erase weak objects. This affects Model / All and both motion comparison images only. Profile, estimates and test results use the original measurements.

### Near clutter and Mute hull (sim)
In Model / All or motion comparison, try Near clutter first. At each range it subtracts the lower median intensity across the current scan before motion compensation. It uses at least 16 populated headings, includes measured zeros and fades the subtraction from 5 to 6 m. A small target can stand out against the shared water return. Broad targets covering half a sweep or more can also fade, especially in narrow sectors. Check the original image for shadows.

Mute hull (sim) subtracts the received share of paths that contacted the vehicle, including indirect paths. It uses simulator labels unavailable to a real receiver. It leaves occlusion in place and cannot recover detail lost to clipping. With both options enabled, hull subtraction comes first. Both default to off and are saved in setups. Neither changes Profile, isolated channels, estimates or test results.

### All returns and Particle markers
All returns animates accepted paths from a ping together. Turn it off to follow the selected echo. Particle markers hides or shows the points in the world view. To change their signal use Scatter.

## Rays and waves

### Ray paths and Details
Cyan travels out and amber travels back. Purple shows where the receiver plots the echo. Select a return to inspect its route, time and length. Geometric routes can still appear when the receiver floor removes them from the image.

By angle uses the selected ping's pose for the hull and ray paths. During rotation, Live ping previews the current heading independently of the last completed sector. This preview leaves recorded scans and estimates unchanged. Top and Side keep the pool scale fixed, so apparent echoes beyond the pool can fall outside the view.

### Wavefront
A sampled front shows where emitted sound could travel. Cyan is incident and amber has reflected. Arrows indicate local direction. Green dots illustrate scattering. Diffuse cycles through Auto, Off and Full. Auto shows 8 of 64 directions per contact when more than three pulses overlap. Full shows all sampled directions that have not hit another surface. These choices only change the drawing.

### Camera
Drag in 3D to orbit and use the wheel to zoom. Align sonar keeps the projection. Top and Autonomy put forward up and left to port. Side puts forward to the right and local height up. The 3D camera looks forward relative to sonar yaw. Reset restores that angle. Pool frame returns to world axes.

## Sonar image

### Raw
Raw stores one intensity row per bearing. Snapshot is a precomputed initial image. Select Scan to start a fresh buffer. Pause and resume keep the previous rows. Moving without scanning leaves old bearings where they were. During Mission the head writes each transit and stationary ping. Changing the scene or receiver scale can reset the buffer.

Raw uses a fixed palette scale. With 8-bit RX off, simulated energy uses a fixed 100 dB display span above the receiver floor. Gain, span, noise filters, motion correction and peak enlargement apply to processed views. Use Inspect to check an individual sample. Small screens can skip narrow returns.

### Filtered
Raw and Filtered share the same measured bearings, range bins and scale. Light caps a sample at the median of three neighbouring range samples including itself. Strong uses five. This can erase a narrow echo. A zero stays zero. No new bearings, gain or movement are introduced. Display filters for Model are separate.

### Recording
Drop an Aberdeen CSV or Confined-MSIS A-G result.txt onto the viewer. Raw → Compare shows both sources unfiltered. Overlay requires equal ranges. Cyan is simulated, red is measured and white shows overlap. Replay uses 40 rows per simulated second. Pause to recompute walls and object candidates using received file bytes alone. Broad edges favours the leading edge of strong wide returns. Walls and Objects toggle the annotations independently. Profile and Estimate still use simulation data.

### Model and Profile
All combines direct, multipath, water and receiver noise. Direct, Multipath and Volume isolate simulated contributions for diagnosis. A real scan supplies combined intensity. Click the image and inspect Profile to see how energy varies with range at that heading.

### Estimate
The viewer takes up to 24 strong peaks per heading. It looks for perpendicular wall families with support across headings and checks opposing walls against the configured pool length and width. White segments show fitted support. A ghost can fit too. Missing support can yield partial walls or a raw fallback.

### Relaxed, Balanced and Strict
These presets require at least 14, 18 or 26 supporting headings respectively, along with other continuity and strength checks. Relaxed tolerates gaps. Strict can drop distant walls. Changing strength refits cached measurements and resets tracks.

### Last seen
In Estimated pool a grey Last seen marker is a remembered pool position projected into the current sonar frame. Scanning elsewhere does not count as a miss. A new observation can refresh the track, while clear passes without a match reduce confidence. Memory expires after two nominal rotations worth of route updates without coverage. Moving objects may have left their last position.

### Compare
Choose Route → By angle, then Model → Compare. The left image plots fresh bearings. The right projects samples into the final ping frame using simulated poses. History retains older bearings for up to eight updates and fades them. Turn it off to compare only fresh samples. Old objects can leave ghosts. History never feeds the estimator.

## Mission

### Autonomy layers
Sonar draws the last complete sweep with an accepted fix at its estimated pose. It stays there during transit. Edges shows inferred outlines. Truth shows the simulated course geometry in amber. These switches only change the map.

### Reading Autonomy
Circles show the planned search zones. Purple marks the current zone and hypotheses. Red dots are obstacle inputs. Shaded red cells are excluded by the last plan, including clearance and assumed task footprints. Dark teal shows cells explored by Dijkstra. Unknown space may still be traversable.

Green cells are allowed observation stops. The amber path leads to the chosen stop. The cyan marker and trail use estimated positions. Green outlines mark accepted candidates. The planner map omits simulated positions and physical obstacle geometry.

Switch to Wavefront to watch a subset of the transmitted pings in slow motion. Each front keeps its own launch position and bearing. Mission Pause freezes acquisition and front ages.

Select Mission and load Practice or Finals. **Mission + XY** combines live vehicle error, last accepted scan statistics, tracking and station scores. **Seed** cycles the reference layout and 16 variations while stopped. Start Test recording first for a local mission-results.csv.

**Outlines** overlays the last three registered sweeps. White lines follow measured edges, purple segments show shadow spans and cyan squares mark confirmed tracks. Older edges fade. The outline can include false echoes and only covers visible surfaces. A wide Autonomy panel also shows an 8 m detail view. Hide the sonar panel to make room.

Start mission holds the vehicle still for calibration, follows a planned path, then collects 400 pings at each stop. Blocked routes can trigger lateral scouting. Recon turns towards the tentative centre for a second view. Home searches for the same gate again. See [Sonar autonomy](autonomy.md) for the decision cycle.

### Speed and position
The m/s control sets the mission speed limit. Sim changes playback speed. Motion bias adds execution error between sonar fixes. The controller integrates commands with known heading and fixed depth. Amber shows the plan and cyan the estimated trail.

### Results
The bottom row gives station centre error or the reason for a missing estimate. Current vehicle error compares estimated and simulated XY from the lower left corner of the pool. Track errors compare against individual components. Within 1 m includes skipped tasks in the denominator. Mean target error excludes missing estimates. Green marks a candidate, which can be the wrong object.

## Play and timing

Scan controls the head, speed and pulse playback. Pulse sets the time window, display duration and pulse width. Route groups calibration, path and motion options.

### Play pulse, Replay and Loop
Play pulse follows one transmission. Replay restarts it. Loop repeats playback. Display cycle sets animation seconds and View window selects how many physical milliseconds to show. Relative energy fade illustrates attenuation. These controls leave received samples unchanged.

### TX width
Apply draft / TX width changes the transmitted duration in microseconds. At 1480 m/s a 100 microsecond pulse covers 7.4 cm of apparent range because the sound travels out and back. Longer pulses can merge nearby echoes.

### Play 360 scan and Sim speed
The head turns at an illustrative rate while earlier emissions retain their launch directions. Sim speed advances simulation time faster, including calibration and route playback. Use By angle to study movement during acquisition.

## Route and motion

### Play route
Ellipse, Figure eight, Wall pass and Zigzag sample different viewpoints. Object orbit circles a selected target. Watch Found, centre error and footprint gap. An echo on the near face can have zero footprint gap and substantial centre error.

### Scripted route and Steer by estimate
Scripted samples predefined poses. Estimated steering uses sonar fixes and falls back to commanded displacement between fixes. Dashed is planned, cyan simulated and amber navigation. Motion bias adds 3 percent distance and 2 degrees direction error to simulated movement.

### Simultaneous and By angle
Simultaneous uses one pose for the full scan. By angle uses 25 to 100 percent of a turn with changing poses. A partial sweep updates sooner but can miss an opposing wall.

### Incremental fit
Choose **Incremental fit** in Route to speed up the next route
or manual move. The first complete fix establishes the wall directions.
Later fits account for vehicle rotation, search near the predicted directions
and measure wall distances again. **Estimated pool → local fit** confirms
that the shortcut worked. If it fails, the estimator automatically runs a
full search on the same scan. Choose **Full fit** to search from scratch
every time. Both modes use the same ping count and scan duration.

### Calibration
Timed routes start at rest. Calibration selects 400, 200 or 100 headings over a full turn. Fewer headings reduce waiting time but can miss wall support. A failed coarse fix retries at 400. Movement needs a usable position.

## Coords and Test

### Sonar position
Opposite wall distances locate the sonar relative to pool centre. For a level aligned sonar with 30 m behind and 20 m ahead, the X offset is (30 - 20) / 2 = +5 m. Combining many returns can produce sub-bin errors in simulation. Check failed fixes as well as the mean.

### Scan and Tracks
Scan compares current candidates to truth using the simulated pose for evaluation. Tracks scores established objects including remembered ones. Replaying a frozen frame adds no observations. A still image can have several candidates and zero tracks.

### Matched and unmatched
Each prediction and object can match once within 1 m of the footprint. Error measures distance to the centre. Unmatched counts leftover predictions. Subtract matched from total objects for misses. Nearby objects can be confused.

### Test
Start recording, run the route and stop recording. Summary and Percentiles describe recorded scans. Object results use visible tracks. Show last result opens the latest summary. Copy CSV path locates the rows. Compare equal routes, seeds and receiver settings before attributing an improvement to one switch.
