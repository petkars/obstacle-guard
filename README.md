# obstacle-guard: where does a LiDAR safety-stop break as the sensor degrades?

A ROS 2 obstacle guard for a slow ground robot, and the test harness around it:
unit, regression, integration and Gazebo simulation tests, a sensor-degradation
fault injector, coverage-gated CI, a requirements-based test plan with hazard
analysis, and an AI scenario generator whose output a person must review
before it runs.

The guard is deliberately simple. The point of the project is the testing:
finding the conditions where it stops being safe, and telling apart failures
that are **safe** (it stops and reports a fault) from failures that are
**silent** (it keeps saying the path is clear).

> Status (Dec 15): core library, envelope sweep, ROS 2 nodes, launch tests and
> 12 Gazebo Harmonic scenarios run and pass, apart from two known issues that
> are kept as expected failures. Envelope numbers come from synthetic offline
> scenes; Gazebo numbers come from a simulated 16-beam LiDAR, not a real sensor.

## What it found

| Issue | What happens | Kind | Status |
|---|---|---|---|
| ISSUE-1 | Block +-10 deg of the window in front of an obstacle: missed in 20/20 runs, state `OK` | **silent** miss | fixed: `FAULT_BLOCKED` + STOP |
| ISSUE-4 | Range cut to 2 m (fog, dirt): still `OK` with a 3 m field | **silent** | fixed: `FAULT_BLOCKED` + STOP |
| ISSUE-6 | Watchdog checked arrival time, not data age: 400 ms old frames passed | **silent** | fixed: stamp age checked, `FAULT_STALE` |
| ISSUE-8 | In Gazebo, every frame was `FAULT_DEGRADED`: no-return beams (+-inf, 56 % of a frame) were counted as invalid | availability | fixed: NaN = invalid, inf = no return |
| ISSUE-5 | 30 cm box 2 m ahead sits below the lowest beam, which only meets the floor 3.7 m out | **silent** miss | open, confirmed in Gazebo (SIM-09) |
| ISSUE-2 | 5 cm extra noise lifts ground points out of the ground band | false stop | open |
| ISSUE-3 | 10+ dust returns within 1.5 m | false stop | open, confirmed in Gazebo (SIM-10) |
| ISSUE-7 | Single-plane RANSAC on a ramp ahead | false stop | open (UT test) |

Each open issue is a `DISABLED_KnownIssue_*` test or a scenario marked
`known_issue`: an executable bug report that CI runs and prints. A fix counts
only when that test is enabled and passes, which is how ISSUE-1 and ISSUE-4
became `FixedIssue1_*` and `FixedIssue4_*`.

**How the blockage fix works.** The guard splits the front half into 5 deg
bins. A bin is "covered" if it has a return at or beyond the edge of the
protective field. A bin with no such return, and no obstacle in the field to
explain the shadow, means the guard cannot see that part of the field, so it
stops with `FAULT_BLOCKED` instead of reporting a clear path. With 16 beams
from 1 m height the floor is only seen from 3.7 m out, so the check uses any
return past the field edge (walls, floor further out, far objects), not floor
points inside it.

Before and after the fixes (20 seeds per level, synthetic scenes):

| First run (Dec 12) | After fixes (Dec 15) |
|---|---|
| ![before](docs/envelope_first_run.png) | ![after](docs/envelope_after_fix.png) |

After the fixes there are no missed obstacles at any level of any fault. What
is left on clear paths is either a fail-safe stop with a fault (blockage,
range loss, NaN over 50 %, dropout over 90 %) or a phantom obstacle from
noise or dust (ISSUE-2, ISSUE-3).

Gazebo Harmonic results (16-beam `gpu_lidar` at 10 Hz, 12 signed scenarios,
2 min 15 s for the whole suite):

| Scenario | Expectation | Result |
|---|---|---|
| SIM-01 box in field | STOP, OBSTACLE, distance within 0.15 m | pass (1.99 m) |
| SIM-02 box beyond field | GO | pass |
| SIM-03 box beside field | GO | pass |
| SIM-04 person-sized cylinder | STOP, OBSTACLE | pass |
| SIM-05 empty world | GO, OK | pass |
| SIM-06 sensor freezes mid-run | STOP, FAULT_STALE | pass |
| SIM-07 noisy LiDAR, box in field | STOP, OBSTACLE | pass |
| SIM-08 window blocked in front of box | STOP, FAULT_BLOCKED | pass (was ISSUE-1) |
| SIM-09 low box near the sensor | STOP | **fails as predicted: ISSUE-5** |
| SIM-10 dust on a clear path | GO | **fails as predicted: ISSUE-3** |
| SIM-11 every frame 400 ms old | STOP, FAULT_STALE | pass (was ISSUE-6) |
| SIM-12 fog, range cut to 2.5 m | STOP, FAULT_BLOCKED | pass (was ISSUE-4) |

Details and limits of the degradation model: [docs/TEST_PLAN.md](docs/TEST_PLAN.md).

## Layout

```
src/obstacle_guard/          C++17 core library + ROS 2 nodes
  src/detector.cpp             ROI, voxel filter, RANSAC ground, clustering, protective field
  src/safety_monitor.cpp       steady-clock input watchdog, fail-safe decision table
  src/degradation.cpp          seeded sensor fault model (noise, dropout, blockage, fog, NaN, clutter)
  src/obstacle_guard_node.cpp  the guard node
  src/degradation_injector_node.cpp   fault injection between the sensor and the guard (+ latency, drops, freeze)
  src/envelope_sweep.cpp       sweeps each fault and counts misses and false stops
  test/                        unit, golden, ground-truth, envelope and launch tests; recorded clouds
src/obstacle_guard_sim/      Gazebo Harmonic scenario runner
  scenarios/proposed|accepted  simulator-agnostic scenario YAML (SIM-01..SIM-12)
  worlds/                      world template with a gpu_lidar rig
tools/                       AI scenario generator, quality gates, envelope plot, golden update
docs/                        requirements + HARA, test plan, traceability, envelope before/after
.github/workflows/           ci.yml (every push), sim.yml (nightly / on demand)
docker/                      ROS 2 Jazzy + Gazebo Harmonic image
```

```
 Gazebo gpu_lidar ──> /lidar/points_raw ──> degradation_injector ──> /lidar/points ──> obstacle_guard ──> ~/stop, ~/state
                                              ^ params changed mid-run                         ^ steady-clock watchdog
                                              by the scenario runner                           fails safe on no/stale/bad input
```

## Run it

Core only, no ROS (about two minutes):

```bash
sudo apt install cmake g++ libgtest-dev gcovr
# if a ROS setup.bash is sourced, add -DCMAKE_DISABLE_FIND_PACKAGE_ament_cmake=ON
cmake -S src/obstacle_guard -B build -DCMAKE_BUILD_TYPE=Debug -DOBSTACLE_GUARD_COVERAGE=ON
cmake --build build -j && ctest --test-dir build --output-on-failure
./build/core_tests --gtest_also_run_disabled_tests --gtest_filter='*KnownIssue*'   # the open issues
./build/envelope_sweep src/obstacle_guard/test/data 20 > envelope.csv
python3 tools/plot_envelope.py envelope.csv envelope.png
```

ROS 2 Jazzy (Ubuntu 24.04, or the Docker image on 22.04; in VS Code,
"Dev Containers: Reopen in Container" builds the same image):

```bash
docker build -t obstacle-guard:jazzy -f docker/Dockerfile .
docker run --rm -it --gpus all -v $PWD:/ws obstacle-guard:jazzy
rosdep install --from-paths src --ignore-src -y
colcon build && colcon test && colcon test-result --verbose
ros2 launch obstacle_guard obstacle_guard.launch.py
```

Simulation (needs `ros-jazzy-ros-gz`; only scenarios in `accepted/` run):

```bash
source install/setup.bash
RUN_SIM_TESTS=1 python3 -m pytest src/obstacle_guard_sim/test -v
```

Tooling and gates:

```bash
python3 -m pytest tests -q
python3 tools/check_quality_gates.py
ANTHROPIC_MODEL=<model id> python3 tools/ai_scenario_gen.py --count 5   # needs ant auth login or ANTHROPIC_API_KEY
```

## AI-assisted test design, with a human in the loop

`tools/ai_scenario_gen.py` gives an LLM the requirements, hazards and existing
scenarios and asks for new edge cases. A gate rejects anything invalid or
linked to a requirement that does not exist; the rest lands in
`scenarios/proposed/` as `pending`. Nothing runs until a person moves it to
`accepted/` and signs `reviewed_by`, and CI fails on an unsigned accepted
scenario. The measure of the tool is how many proposals survive review and
whether any found a failure the hand-written suite missed.

## Isaac Sim

Scenario files are simulator-agnostic, and `runner.py` has an
`IsaacSimBackend` stub with the plan. Isaac Sim needs an RTX GPU with at least
16 GB of memory, so that backend is for a rented cloud GPU, not a 6 GB laptop.

## Status

Runs in GitHub Actions CI on every push:

* Core library: 69 GoogleTest tests, 99.1 % line coverage (gate: 90 %).
* 3 open issues reproduce as disabled tests (ISSUE-2, ISSUE-3, ISSUE-7).
* ROS 2 Jazzy: colcon build and colcon test (80 tests), including launch tests
  IT-01..IT-05 on the real node process.
* Python tooling tests and quality gates (scenario sign-off, traceability).

Run locally in the Docker image with an RTX 4050 laptop GPU (Gazebo is not
part of the per-push CI; `sim.yml` runs it nightly on a hosted runner without
a GPU, which is still experimental):

* Gazebo Harmonic: 12 accepted scenarios, 10 pass, 2 fail as expected
  (ISSUE-5, ISSUE-3).

Not done yet:

* Fixes for ISSUE-2, ISSUE-3, ISSUE-5 and ISSUE-7.
* Fault latching: today a fault clears by itself once the input is good again.
* Isaac Sim backend (needs a cloud RTX GPU).
* AI scenario generator run against the live API.

Hazard ratings and requirements are a learning exercise in ISO 26262 style,
not a safety case.
