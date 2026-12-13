# RoboSub 2026 at Woollett

In **Settings → Pool**, cycle **Layout** to **RoboSub: practice** or
**RoboSub: finals**, then select **Apply draft**. The adjacent button switches
between rounds. Selecting a round sets the pool, fixed geometry and starting
pose. Use **Top** for the map, **Move sonar** to drag the receiver, and **Side**
or **3D** to inspect the heights. **Play** keeps the generic route experiments.
Use **Mission** for the sonar search on A or on the combined finals course.

From `sonar simulering`, run either example with a viewer build.

```powershell
.\build-vscode\sonar_viewer.exe --config examples/robosub-2026.cfg
.\build-vscode\sonar_viewer.exe --config examples/robosub-2026-finals.cfg
.\build-vscode\sonar_viewer.exe --config examples/robosub-2026.cfg --mission
```

## Sonar search

See [Sonar autonomy](autonomy.md) for the state machine, planning equations,
target selection rules and a worked mission log.

This is the first simulation stage of the [autonomy proposal on main](https://github.com/Sub-Horizon-NTNU/AUV/blob/6084620/software/autonomi/kanditat%20l%C3%B8sning/README.md).
Choose **Mission → Start mission** from the start area with a level sonar.
Use **Test** to start local recording first if you want the CSV files.
The controller searches for Gate, Slalom, Recon, Deploy, Restore and then the
same gate again for Home. It stops at an observation distance for each task.
It can travel through a gate opening. It does not verify a competition gate
pass, execute the physical tasks or perform judging.

* Calibration and each search collect 400 stationary pings at the configured
  range-dependent rate. At 50 m that is about 33 simulated seconds per turn.
  The sonar wall fit supplies XY. The simulation holds heading and depth fixed.
  The controller integrates commanded motion between stops. Motion bias rotates
  the executed displacement by 2 degrees and scales it by 1.03. There is no
  measured velocity, vision, DVL, IMU, thruster model or closed-loop depth control.
* The planner starts from coarse station zones in pool XY coordinates.
  A multi-source Dijkstra field leads to a stand-off ring on a 25 cm grid.
  The estimated trail is cyan and remaining route is amber. Recent echo candidates
  are expanded by a body margin. Unknown space is traversable. The simulator
  vetoes invalid physical steps. The controller can replan three times from a
  blocked command but cannot read the simulator's obstacle coordinates.
  Transit pings are previews. Only stationary sweeps update the search and wall fit.
* Speed defaults to 0.35 m/s with a nominal 0.18 m/s² ramp on straight legs.
  These are adjustable simulation assumptions. Grid turns are kinematic and
  do not model inertia. The separate Sim control accelerates the clock.
* The object filter supplies hypotheses. Additional peaks in adjacent mixed
  profiles can support the post pairs at Gate and the staggered rows at Slalom.
  Recon uses compatible pairs. Deploy and Restore rank local candidates by
  support and proximity to the zone. Scores are heuristics. Similar scores for
  separated alternatives trigger a second viewpoint. A missing or ambiguous
  target after that attempt is recorded before advancing. Failure to localize at
  calibration, three consecutive lost fixes or repeated blocked commands stop motion.
* **Within 1 m** counts estimated station centres within one metre of the simulated
  reference over all processed tasks, including skipped ones. The mean uses only
  returned positions. Each column shows the station error or failure reason,
  AUV position error at the stop and number of search attempts. Green circles
  show the selected hypotheses. A spatial match cannot establish semantic identity.
  **mission-results.csv** is next to **scan-results.csv** in the local test folder.
  The regular object metrics still score individual parts.

## Reading the maps

The [practice plan on page 80](https://robonation.org/app/uploads/sites/4/2026/07/RoboSub-2026_Team-Handbook_20260711-compressed.pdf#page=80)
places the six courses in one pool. A and D host the semi-finals while the
other courses remain available for practice. In the
[finals plan on page 82](https://robonation.org/app/uploads/sites/4/2026/07/RoboSub-2026_Team-Handbook_20260711-compressed.pdf#page=82),
A, B1 and B2 combine. The gate rotates, the slalom and Recon move across
the expanded area, and the octagon moves to the former B2 area.

| Area | Practice and semi-finals | Finals |
| --- | --- | --- |
| A | Gate, slalom, Recon, Deploy, Restore | One combined course across A and B with all five tasks |
| B1, B2 | Gate, slalom and Recon in each half, approached from opposite ends | Both original B gates and task sets removed |
| C1 | Gate, slalom, Recon | Same stations |
| C2 | Deploy and Restore, no gate | Same stations |
| D | Gate, slalom, Recon, Deploy, Restore | Same stations |

Red and dashed yellow lines are map guides. Sound travels between areas and
can return from nearby courses. The finals map omits the dashed line, as on
page 82. Return Home reuses the entry gate. The viewer colours follow the
map legend. Small dots are enlarged for readability only.

The handbook labels the diagrams as schematic. The station centres and
rotations in [robosub.cpp](../src/robosub.cpp) are estimated from their
positions relative to the pool edges, with room for the full slalom rows.
The model uses a 50 m × 25 yd × 7 ft pool (50 × 22.86 × 2.1336 m).
The origin is at the lower-left corner on the floor, X points right and Y
points up the map. The receiver starts submerged at (4.45, 21.60, 1.00) m,
facing down the map toward A. This is a chosen test pose.
[Venue dimensions](https://www.usaswimming.org/docs/default-source/eventsdocuments/events-posting/2026-lc-junior-nationals-meet-info-5-14-26.pdf#page=7)
and [RoboSub pool depth, page 72](https://robonation.org/app/uploads/sites/4/2026/07/RoboSub-2026_Team-Handbook_20260711-compressed.pdf#page=72).

## What a ping can hit

The [task drawings on pages 42–55](https://robonation.org/app/uploads/sites/4/2026/07/RoboSub-2026_Team-Handbook_20260711-compressed.pdf#page=42)
give component sizes and counts. The simulation uses the following approximations.

| Task | Geometry |
| --- | --- |
| Gate | 3.048 × 1.524 m frame, side sleeves, two signs, a 0.6096 m hanging divider and two thin moorings. The crossbar sits 0.10 m below the surface. |
| Path | Two orange 1.2 × 0.15 m markers on short stands per gate course, leading toward slalom and Recon. |
| Avoid Debris | Each slalom symbol represents three staggered rows, each with white, red and white posts. The model uses 0.9 m tall cylinders, 1.524 m lateral and 2.0029 m longitudinal spacing, and assumed centre heights of 0.68, 1.36 and 0.94 m. |
| Recon | Four open crates with adjacent light housings on a raised, stepped pipe structure. Crate walls and support heights are estimated. |
| Deploy | A 0.6 m square panel on two upright supports with four rectangular approximations of the round openings in the drawing. |
| Restore | A 2.7 m open octagonal surface frame, four inward signs, a supported 0.6 m table, two open baskets and four small items. |
| Pingers | Passive floor cylinders near each Deploy panel and below each Restore frame. The simulator traces echoes from the housings. It does not synthesize beacon transmissions. |

Both layouts use the same solids for ray tracing, occlusion and wavefronts.
Material coefficients, thin support profiles, exact depths, lateral stagger and
opening dimensions are illustrative. Optical artwork, electronics, physical
interaction with the tasks and judging are outside the acoustic model.

The layout sets the number of individual solids automatically, including small
parts such as signs and feet. Object matching, orbit IDs and live-test counts
refer to those parts. A match rate therefore measures component coverage,
not the fraction of tasks completed or stations found.
