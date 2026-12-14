# Sonar autonomy

**Mission** searches for five stations and revisits the entry gate. It answers
two separate questions at every stop. Where is the AUV in the pool? Where is
the station relative to the AUV? A good answer to the first question can
still leave a large error in the second.

This is the sonar search stage of the [autonomy proposal on main](https://github.com/Sub-Horizon-NTNU/AUV/blob/6084620/software/autonomi/kanditat%20l%C3%B8sning/README.md).
The simulator implements mission sequencing, geometric hypotheses and a travel
cost field. The proposal also discusses probability maps, sensor fusion,
local alignment and vehicle control. Those remain future work.

## Run a mission

With a [viewer build](../README.md), run from the simulation directory.

```powershell
.\build-vscode\sonar_viewer.exe --config examples/robosub-2026.cfg
```

1. Open **Mission + XY** in the lower panel. For the combined finals course use
   `examples/robosub-2026-finals.cfg` instead.
2. Start recording in **Test** before selecting **Start mission** to save
   the full run. For immediate playback without setting up recording, append
   `--mission` to the command.
3. Follow the amber plan and cyan estimated trail in **Top**. Green circles
   mark selected candidates. **Pause** preserves progress. **Stop** ends the
   run. Starting again calibrates at the current position. Reload the example
   to repeat from the original start. **Seed** resets the start and cycles
   through the reference course (0) and 16 reproducible variations. Each
   assembly and its scoring centre shift together by at most 20 cm. The
   planner uses the same zones for all seeds.
4. Use **Sim** to accelerate the clock. The separate speed button selects
   0.20, 0.35, 0.50 or 0.75 m/s. The default is 0.35 m/s.

## Decision cycle

```mermaid
flowchart TD
    A[Calibrate at rest] --> B{Two-axis fix?}
    B -->|No| X[Stop]
    B -->|Yes| C[Plan to observation ring]
    C -->|No route| S{New lateral viewpoint available?}
    S -->|No or limit reached| X
    S -->|Yes| V[Move sideways and rescan]
    V --> C
    C -->|Route available| D[Follow field using commanded motion]
    D -->|Blocked| R{Replans left?}
    R -->|Yes| C
    R -->|No| X
    D -->|Arrived| E[Stop and collect 400 pings]
    E --> F{Consistent fix?}
    F -->|No| L{Third consecutive lost fix?}
    L -->|Yes| X
    L -->|No| N
    F -->|Yes| G{Clear target hypothesis?}
    G -->|Yes after required views| N[Record outcome and advance]
    G -->|First uncertain search or first Recon view| C
    G -->|Second uncertain search| N
    N -->|More tasks| C
    N -->|Home processed| Z[Finished]
```

Each stationary sweep collects 400 bearings spaced 0.9° apart. At 50 m
range the timing model gives about 33 simulated seconds per sweep. Eight
sweeps including calibration and two Recon views cost about 264 seconds before travel
or retries. Transit pings are previews. The planner updates its observations
at stops, so an obstacle that appears during motion can go unnoticed.

### From sonar coordinates to the pool

The wall estimator fits perpendicular wall families to mixed range profiles
using known pool dimensions. Opposing walls constrain the displacement to
the pool centre. A single wall cannot determine both coordinates.

The [pool map](robosub-2026.md) uses metres from the lower left corner,
with X right and Y up. Sonar X points forward and Y left. Let $R(\psi)$
rotate sonar XY into pool XY using the simulated yaw at each stop. Given the
estimated vector $c_s$ from the sonar to the pool centre and a measured
local object point $q_s$, the controller computes

$$
\hat p = \begin{bmatrix}L/2 \\ W/2\end{bmatrix} - R(\psi)c_s
$$

$$
\hat q = \hat p + R(\psi)q_s
$$

Here $L$ and $W$ are pool dimensions, $\hat p$ is the vehicle position and
$\hat q$ is the object position. Both share the same pose error.

Between fixes, each commanded displacement $u_k$ advances the estimate.
**Motion bias** changes the simulated motion independently.

$$
\hat p_{k+1}=\hat p_k+u_k
\qquad
p_{k+1}=p_k+1.03 R(2^\circ)u_k
$$

With bias off, the vehicle executes the command exactly unless the simulator
blocks it. A new wall fix more than 1.5 m from the prediction is rejected.
After calibration a lost fix retains the motion prediction. It skips the task
on a target sweep, while a scouting sweep retries navigation. The third
consecutive loss stops the mission. Depth stays fixed. Heading is known.
There is no DVL velocity, IMU estimate, camera or thruster feedback.

## How the AUV chooses where to stop

The operator priors are coarse map coordinates. Planning uses the observation
radius to pick a stopping point. Detection uses the search radius to decide
which observations could belong to the task. All distances are in metres.

| Task | Practice A XY | Finals XY | Observation radius | Search radius |
|---|---|---|---:|---:|
| Gate | 5, 19 | 5, 19 | 2.1 | 1.9 |
| Slalom | 3, 14 | 11, 14 | 3.8 | 3.3 |
| Recon | 10, 11 | 20, 11 | 2.7 | 1.9 |
| Deploy | 10, 6.5 | 10, 6.5 | 2.2 | 1.35 |
| Restore | 4, 3 | 20, 3 | 2.7 | 1.9 |
| Home | 5, 19 | 5, 19 | 2.1 | 1.9 |

The planner builds a 200 × 91 grid with 25 cm cells. It reserves coarse task
footprints and expands observed obstacles by the larger of hull radius and
receiver radius plus 32 cm. Unknown space remains traversable. After a gate
fit, the two measured uprights constrain the opening. On return, a lateral
viewing penalty favours seeing both uprights face on.

Normally every free cell within 20 cm of the observation radius is a possible goal.
A retry excludes cells less than 1.6 m from the previous stop. Multi-source
Dijkstra propagates cost from those goals. For cell $i$ and allowed neighbours
$j$, the cheapest continuation has cost

$$
D(i)=\min_{j\in N(i)}\bigl(w_{ij}+D(j)\bigr)
$$

An axial step costs 1 and a diagonal costs $\sqrt{2}$ in grid units.
Both adjacent axial cells must be free for a diagonal step. Following the
stored successors gives the route. Speed ramps at a nominal 0.18 m/s² and
falls near the goal. Grid turns do not model inertia.

The simulator checks each attempted physical step against the actual scene.
A veto adds an estimated obstacle ahead and triggers up to three replans per
task. This is simulator assistance. A physical vehicle would need its own
collision checks. A veto after at least 4 m of travel also triggers a fresh
wall fix before replanning. The controller checks hull clearance during turns.

If the goal is disconnected, the planner looks for a reachable stop up to
3.5 m away with at least 0.9 m of lateral displacement. A fresh sweep there
can clear a false obstruction or reveal another passage. It keeps physical
vetoes and avoids revisiting previous scouting origins. After six scouts
per task or when no viewpoint is reachable, the vehicle stops. A scouting
sweep never scores a station.

## How a return becomes a candidate

The search starts from the object filter's local observations. Gate,
Slalom and Recon also inspect peaks in adjacent mixed profiles because thin posts can
span only two bearings. Peaks within 16 cm of each other can support a post.
The search does not read the simulator's echo labels or station centres.

| Task | Geometric evidence |
|---|---|
| Gate and Home | Pair of uprights 2.97 ± 0.35 m apart. Reject orientations more than 0.45 rad from the expected gate axis. Use the midpoint. |
| Slalom | Match the staggered three-row template. Require at least three slots across two rows within 28 cm of predicted slots. |
| Recon | Pair of features 1.00 ± 0.35 m apart. Rank midpoints by spacing, object scores and nearby features. Compare two views. |
| Deploy and Restore | Rank individual candidates by angular support, echo and shadow evidence, and distance from the zone prior. |

The leading score must reach 0.45. A competing hypothesis at least 85% as
strong and more than 85 cm away triggers a conflict. The controller tries
one other viewpoint and evaluates fresh evidence. A remaining conflict is
**Ambiguous**. Insufficient evidence is **Missing**. These scores rank
hypotheses within a task and have no calibrated probability interpretation.

### Why inspect Recon twice?

Two crates on the same side can produce a plausible midpoint. A second
360° sweep in place sees much the same surfaces. Instead the planner
favours a viewpoint about 55° around the first estimate and 2.15 m from
it, subject to clearance. With no usable estimate it looks towards the
zone centre. The vehicle follows grid steps, turns towards the focus at up
to 25°/s, holds still during acquisition and turns back before departure.

The extra peak detector suppresses broad arcs when 14 or more of 25
adjacent bearings peak within 8 cm of the same range. This heuristic can
also suppress real features. Only first-view candidates with at least half
the leading score enter the comparison. For each new
centre it selects the best earlier match within 50 cm, penalizing separation.
The output is their midpoint. Disagreement can yield **Ambiguous**. If
only the second view offers usable evidence the log can show **Single view**.
Even close agreement can reflect the same wrong structure twice.

## Reading a result

The local test directory contains **scan-results.csv** for scan diagnostics
and **mission-results.csv** for task outcomes. Each task row records simulated
time, outcome, sweep and hypothesis counts, selected XY, station and vehicle
errors, speed limit, bias setting, seed and lateral scout count. A blank error indicates no estimate.

**Within 1 m** divides spatial matches by processed tasks, including skipped
tasks. The mean station error uses only returned estimates. Home scores the
entry gate a second time. A finished mission can contain missing targets.

### Worked example from the practice course

In a local simulation of [revision f6f3366](https://github.com/Sub-Horizon-NTNU/AUV/commit/f6f3366),
with a tapered hull, receiver effects, motion bias and a 0.35 m/s limit,
Recon took two sweeps. The final AUV fix error was 0.00333 m. The selected
station centre was approximately (10.0452, 10.8622) m. The simulated centre
was (10.5, 10.8) m. Its horizontal error was

$$
e=\sqrt{(10.0452-10.5)^2+(10.8622-10.8)^2}\approx0.459\ \mathrm{m}
$$

The vehicle was localized to millimetres while the station estimate missed
by nearly 46 cm. Inspect which features formed the pair before tuning the
wall estimator. This single run used fixed station geometry. Independent
validation should vary station placement while keeping the priors fixed,
include absent targets and compare against measured sonar logs.

## Implementation map

| Source | Responsibility |
|---|---|
| [mission.cpp](../visualization/mission.cpp) | Zones, cost field, speed commands, geometric hypotheses |
| [mission_control.cpp](../visualization/mission_control.cpp) | State transitions, displacement, rejection, scoring and local CSV |
| [model.cpp](../visualization/model.cpp) | Ping timing, stationary acquisition and wall fit integration |
| [inference.cpp](../visualization/inference.cpp) | Mixed-profile wall and object evidence |
| [robosub.cpp](../src/robosub.cpp) | Physical scene and reference centres for evaluation |
| [test_model.cpp](../visualization/test_model.cpp) | Gate pairing, blocked goals, speed, calibration and pause checks |
