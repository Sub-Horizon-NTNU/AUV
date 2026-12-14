# Cross-PC handoff

Use this folder for context that should travel with the `sonar` branch. Put open work in [TODO.md](TODO.md). Keep this file short and update it when the project state, a decision or a useful verification result changes.

## Resume on another PC

For recorded scans, start with [dataset presets and detector results](../sonar%20simulering/docs/aberdeen.md).
Recordings live locally in output/ping-study. Raw and Filtered use acquired
rows. Model and Estimate use simulation profiles. The Aberdeen RX fit and
broad-edge detector were tuned on the measured set. Validate with new
scans before interpreting position errors or object matches as hardware accuracy.

For Mission, start with [Sonar autonomy](../sonar%20simulering/docs/autonomy.md).
Keep station truth in scoring. The stationary sweep supplies the wall fix and
target candidates. Transit pings are previews. See the worked Recon result
before interpreting low position error as successful target localization.

The [candidate sonar setup](../sonar%20simulering/docs/candidate-sonar-setup.md)
links the 36 m mission and CPU benchmarks. The proposed correction schedule
still needs testing against logged DVL and Ping360 data.

1. Check out `sonar` and sync with `origin/sonar`. Check the working tree before modifying files.
2. Open [Sonar.code-workspace](../Sonar.code-workspace). For a fresh Windows checkout, follow the [VS Code setup instructions](../sonar%20simulering/README.md#vs-code-on-windows). The setup helper discovers locally installed GCC, GDB, CMake/CTest and Ninja and generates editor settings for that machine.
3. Use the [project instructions](../sonar%20simulering/AGENTS.md) for code conventions and how much verification to run. Read the specialist instructions only when the task calls for them.

Tool paths, generated VS Code settings, build caches and exported data are local to each machine. Keep those and credentials out of this folder. If another person or PC needs an artifact, record its purpose and how to reproduce or obtain it.

## Current project state

- [Control guide](../sonar%20simulering/docs/controls.md) is embedded in Help by CMake. Keep its level-two titles aligned with the context links in view.cpp. [Receiver sensitivity](../sonar%20simulering/docs/benchmarks/README.md#receiver-sensitivity-2026-12-13) separates digitization from the full preset. Use the known pool dimensions when interpreting position errors.

- The [pool estimation benchmark](../sonar%20simulering/docs/benchmarks/README.md) compares all three filter presets on 23 simulated scenes. Balanced gave the most estimates within 10 cm (19 of 23), but failed by over 15 m in combined stress. The report links the CSV and reproduction command.

- `sonar_core` traces a Ping360-style fan in a rectangular pool. The CLI exports paths, echoes and range profiles. The optional raylib viewer shows those results and fits candidate wall sections from the simulated scan.
- The numerical API defaults to reciprocal returns. The example pool selects receiver-path tracing, roughness and particle scattering. The example parameters and energies are illustrative. Compare against measured data before drawing conclusions about real pool performance.
- [Sonar theory](../sonar%20simulering/docs/sonar-theory.md) explains the physics and plots. The [system guide](../sonar%20simulering/docs/simulator-system.md) maps the numerical pipeline to code and includes a reproducible single-wall check.
- The single-wall check now uses a 10 m centre-to-centre path and 5 m apparent range. The old result at `0678ea1` (9.95 m, 4.975 m) used sphere-entry timing. The numerical tests cover the new time reference and the grid-independent direct reflection.
- Merge `cf95e33` combines the direct-return changes and handoff notes with the Display drawer and background route scans. The merged Windows viewer build passed 7/7 CTest and rendered a 1000×700 route smoke test with a new scan. Route calculations run on the CPU, and the render thread installs completed stationary snapshots.
- [Numerical method and performance follow-ups](SONAR-FOLLOWUPS.md) records the comparison with published simulators and a path beyond the box model.

- For obstacle work, use the [known-size benchmark](../sonar%20simulering/docs/benchmarks/README.md#known-size-comparison) and the [live test menu](../sonar%20simulering/README.md#live-tests). The viewer can record local CSV summaries while running a route. Keep those files outside Git.

## Record a handoff

When pausing work, leave enough information to resume: the branch or commit, the last useful result, the next concrete action and any blocker. Mention local-only files if another PC needs their contents. Keep incomplete tasks open in the to-do list and record a result or commit when closing them.
