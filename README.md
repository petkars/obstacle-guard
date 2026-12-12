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

> Status (Dec 13): the core library, its tests, the envelope sweep, the Python
> tooling, the ROS 2 nodes and the launch tests build and pass in CI. The
> Gazebo scenarios are written but **not yet run**. Numbers below come from
> synthetic offline scenes, not from a real sensor.

## What it found so far

![envelope](docs/envelope_first_run.png)

* **Silent miss under partial blockage (ISSUE-1).** Block +-10 deg of the
  LiDAR window in front of an obstacle and the guard misses it in 20 of 20
  runs while reporting `OK`. It cannot tell "nothing there" from "cannot see".
* **Silent loss of range (ISSUE-4).** Cut the range to 2 m (fog, dirt) and the
  guard stays `OK` although its protective field is 3 m long.
* **False stops from noise and dust (ISSUE-2, ISSUE-3).** 5 cm of extra noise,
  or 25 dust returns within 1.5 m, stop the robot on every clear-path run.
* **Predicted blind zone (ISSUE-5)** and **data age not checked (ISSUE-6)**,
  to confirm in simulation.

Each failure is kept as a `DISABLED_KnownIssue_*` test: an executable bug
report that CI runs and prints, and that becomes a normal test when fixed.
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
  scenarios/proposed|accepted  simulator-agnostic scenario YAML (SIM-01..SIM-11)
  worlds/                      world template with a gpu_lidar rig
tools/                       AI scenario generator, quality gates, envelope plot, golden update
docs/                        requirements + HARA, test plan, traceability, first results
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

* Core library: 56 GoogleTest tests, 98.9% line coverage (gate: 90%).
* 4 known issues reproduce as disabled tests (ISSUE-1 to ISSUE-4).
* ROS 2 Jazzy: colcon build and colcon test (67 tests), including launch tests
  IT-01..IT-04 on the real node process.
* Python tooling tests and quality gates (scenario sign-off, traceability).

Not done yet:

* Gazebo scenarios SIM-01..SIM-11: drafted with AI help, pending review, not run.
* Fixes for ISSUE-1 and ISSUE-6, with a before/after envelope.
* UT-16 ramp test (ISSUE-7), fault latching decision.
* Isaac Sim backend (needs a cloud RTX GPU).
* AI scenario generator run against the live API.

Hazard ratings and requirements are a learning exercise in ISO 26262 style,
not a safety case.
