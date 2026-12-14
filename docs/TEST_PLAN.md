# obstacle_guard test plan

**Question this project answers:** where does a LiDAR safety-stop break as the
sensor degrades, and does it fail *safe* (stop, report a fault) or *silent*
(keep saying the path is clear)?

Status key: **pass** = run and passing, **known issue** = run and failing,
kept as a disabled test, **not run yet** = written, needs ROS 2 or Gazebo.

## 1. System under test

`obstacle_guard` (ROS 2, C++17) takes a 3D LiDAR cloud and publishes
`~/stop` (Bool), `~/state`, `~/nearest_distance` and `~/processing_ms`.
Pipeline: drop NaN/inf, crop region of interest, 10 cm voxel filter, RANSAC
ground plane (seeded, tilt-limited), grid clustering, protective field check
(0..3.0 m ahead, |y| <= 0.8 m), view coverage check (5 deg bins over the
front half; a bin without a return beyond the field edge means the guard
cannot see that part of the field). A safety monitor stops on no input, stale
input (300 ms, steady clock), data older than 300 ms by its header stamp,
more than 50 % NaN points, or a blocked view.

Hazard analysis, safety goals and requirements are in
[`requirements.yaml`](requirements.yaml). It uses ISO 26262 vocabulary as a
learning exercise. It is not a safety case, and a real mobile robot would be
assessed against ISO 3691-4, IEC 61496 and ISO 13849.

| Hazard | S / E / C | ASIL | Safety goal |
|---|---|---|---|
| H1 obstacle not detected | 3 / 3 / 2 | B | SG1, SG3 |
| H2 stale or frozen data used | 3 / 3 / 2 | B | SG2 |
| H3 stop on a clear path | 1 / 4 / 1 | QM | AG1 (availability) |
| H4 stop decision too late | 3 / 3 / 2 | B | SG1 |

## 2. Test levels

| Level | What | Where | Runs |
|---|---|---|---|
| UT | Detector, watchdog, decision table, I/O, fault injector | `src/obstacle_guard/test/*.cpp` | every push, no ROS needed |
| REG-A | Output matches stored golden files exactly (catches *any* change) | `test_golden_regression.cpp` | every push |
| REG-B | Output agrees with scene ground truth within 0.15 m (catches *wrong* changes) | `test_golden_regression.cpp` | every push |
| ENV | Degradation envelope: miss and false-stop rates over seeds | `test_envelope_regression.cpp`, `envelope_sweep` | every push |
| IT | Node in a real ROS graph via launch_testing (IT-01 in `test_node_startup.py`) | `test_node_integration.py` | every push (ROS job) |
| SIM | Gazebo Harmonic scenarios from YAML, fault injection mid-run | `src/obstacle_guard_sim` | nightly / on demand |

Why two regression kinds: a golden file only says "something changed". When
an intended change breaks REG-A, regenerate with `tools/update_golden.sh` and
explain it in the PR; REG-B still has to pass, so accuracy cannot drift
quietly while goldens are updated.

## 3. Entry and exit criteria

* Entry: code builds, unit tests pass locally.
* Exit for a merge: all CI jobs green, core line coverage >= 90 %, every
  requirement has at least one test in `traceability.csv`, every accepted
  scenario signed by a reviewer, no previously passing envelope check fails.
* A known issue is fixed only when its `DISABLED_KnownIssue_*` test is enabled
  and passes in CI.

## 4. Degradation model

`degrade()` applies, in this order: blind sector (window blockage), max range
(fog, dirt), dropout, Gaussian noise, NaN returns, clutter points within 1.5 m
(dust, rain). The ROS injector node adds latency, frame drops and freeze.

Limits of the model, to keep in mind when reading results:

* Synthetic scenes are far denser than a 16-beam LiDAR, so dropout looks
  harmless here. Expect the real dropout limit to be much lower.
* Noise is independent per point. Real noise is range- and angle-dependent and
  correlated along a beam.
* Clutter is uniform in a half-disc. Real dust is clumped and moves.

## 5. First results (Dec 12, offline, synthetic scenes, 20 seeds)

![envelope](envelope_first_run.png)

| Issue | Kind | Finding | Requirement | Status (Dec 15) |
|---|---|---|---|---|
| ISSUE-1 | safety, **silent** | A blind sector of +-10 deg covering the obstacle: missed in 20 of 20 runs, state stays OK | REQ-08 | fixed (coverage check, FAULT_BLOCKED) |
| ISSUE-2 | availability | Extra noise of 5 cm per axis: false stop in every clear-path run (noise lifts ground points above the 8 cm ground band) | REQ-07 | open |
| ISSUE-3 | availability | 10 clutter points within 1.5 m: false stops in 17 of 60 clear-path runs; 25 or more: every run | REQ-07 | open, confirmed in Gazebo (SIM-10) |
| ISSUE-4 | safety, **silent** | Range cut to 2 m: the guard still reports OK although it can no longer see the last metre of its 3 m field. Anything that enters there is invisible until it is within 2 m | REQ-08 | fixed (coverage check, FAULT_BLOCKED) |
| ISSUE-5 | safety (predicted) | Lowest beam at -15 deg from 1 m height reaches the ground about 3.7 m out, so a 30 cm object close in may fall between beams | REQ-09 | open, confirmed in Gazebo (SIM-09) |
| ISSUE-6 | safety (code review) | The watchdog checks when a frame *arrived*, not how old its data is, so 400 ms of latency passes | REQ-04 | fixed (header stamp age, FAULT_STALE) |

Working as intended: NaN above 50 % gives FAULT_DEGRADED and a stop. On clear
scenes that shows as a "false stop" in the chart, but it is the fail-safe
response the requirement asks for.

Dropout up to 98 % caused no misses or false stops, which says more about the
synthetic density than about the detector (see section 4).

## 5a. Found later

| Issue | Kind | Finding | Requirement | Status |
|---|---|---|---|---|
| ISSUE-7 | availability | A ramp rising ahead: single-plane RANSAC fits the flat part, the ramp becomes an obstacle (`DISABLED_KnownIssue_RampAheadFalseStop`). A uniform slope is fine (UT16) | REQ-06 | open |
| ISSUE-8 | availability | First Gazebo run: every scenario was FAULT_DEGRADED. Gazebo reports beams with no return as +-inf (56 % of a frame in an open world) and the guard counted them as invalid | REQ-06, REQ-07 | fixed: NaN = invalid, inf = no return |

## 5b. After the fixes (Dec 15, same sweep)

![envelope after fix](envelope_after_fix.png)

* No missed obstacle at any level of any fault (was 20/20 under a +-10 and
  +-20 deg blind sector).
* Blind sector of +-5 deg or more, or range of 3 m or less, on a clear path:
  20/20 stop with FAULT_BLOCKED. A +-2 deg sector is narrower than one 5 deg
  bin and is still seen past; the obstacle behind it is still detected.
* Dropout 95 % / 98 %: 4 / 19 of 20 clear-path runs stop with FAULT_BLOCKED,
  instead of carrying on with almost no data.
* Still open: noise of 5 cm and more and clutter of 10 points and more give
  phantom-obstacle stops (ISSUE-2, ISSUE-3).

What the coverage check costs: a direction counts as seen only if something
returns from beyond the field edge. With the sensor at 1 m the floor does that
from 3.7 m out, so on a normal floor every bin is covered. A floor that
returns nothing (very dark or wet surfaces, a drop-off, open space with no
floor hits) looks the same as a blocked window and stops the robot with
FAULT_BLOCKED. That is the safe side of the trade, but it costs availability
and has not been tested on real surfaces. Walls and boxes beside the field
count as coverage (side_box scene, SIM-03), and a bin shaded by an obstacle
inside the field is exempt (UT30), because the guard already stops for it.
Golden files were regenerated for this change: two new output lines
(`no_return_points`, `blocked_sectors`), both 0 in every recorded scene, and
REG-B (ground truth) still passes.

## 5c. Gazebo Harmonic (Dec 15, 16-beam gpu_lidar, 10 Hz, RTX 4050 laptop)

| Scenario | Requirements | Expectation | Result |
|---|---|---|---|
| SIM-01 box in field | REQ-01, 02, 03 | STOP, OBSTACLE, distance within 0.15 m | pass, 1.99 m for a box face at 2.0 m, max 1.6 ms per frame |
| SIM-02 box beyond field | REQ-06 | GO | pass |
| SIM-03 box beside field | REQ-06 | GO | pass |
| SIM-04 person-sized cylinder | REQ-01 | STOP | pass |
| SIM-05 empty world | REQ-06 | GO | pass |
| SIM-06 sensor freeze at 3 s | REQ-05 | STOP, FAULT_STALE | pass |
| SIM-07 noisy LiDAR, box | REQ-07 | STOP | pass |
| SIM-08 +-12 deg blockage over a box | REQ-08 | STOP, FAULT_BLOCKED | pass (silent miss before the ISSUE-1 fix) |
| SIM-09 30 cm box at 2 m | REQ-09 | STOP | **known issue**: GO in 120/120 messages (ISSUE-5) |
| SIM-10 15 dust points on a clear path | REQ-07 | GO | **known issue**: STOP in 114/120 messages (ISSUE-3) |
| SIM-11 400 ms latency | REQ-04, 05 | STOP, FAULT_STALE | pass (GO before the ISSUE-6 fix) |
| SIM-12 range cut to 2.5 m | REQ-08 | STOP, FAULT_BLOCKED | pass (silent before the ISSUE-4 fix) |

Whole suite: 10 passed, 2 expected failures, 2 min 15 s. The runner waits for
the first LiDAR frame and a 2 s warm-up before it records, and runs the guard
on simulation time (`/clock` bridged), so the stamp-age check compares like
with like.

## 6. AI-assisted test design

`tools/ai_scenario_gen.py` asks an LLM for new edge-case scenarios, given the
requirements and the existing list. Every proposal is validated, must link to
real requirement and hazard IDs, and is written to `scenarios/proposed/` as
pending. Only scenarios a person has reviewed, moved to `scenarios/accepted/`
and signed (`reviewed_by`) are run, and CI enforces that
(`tools/check_quality_gates.py`).

Track for each batch: proposals, rejected by the gate, rejected by the
reviewer and why, accepted, and failures found that the hand-written suite
missed. SIM-01..SIM-11 were drafted with AI help during scaffolding. All
eleven were reviewed and signed on Dec 14 (review notes in each file); SIM-08
and SIM-11 had their expectations updated for the fixes, and SIM-12 (fog) was
added during review. The live generator has not been run against the API yet,
so there are no batch numbers.

## 7. Traceability

[`traceability.csv`](traceability.csv) maps every requirement to its tests and
their status. CI fails if a requirement has no test or a listed test no longer
exists.

## 8. Open items

* ISSUE-5: a low obstacle close in is below every beam. This is a sensor
  placement limit, not something the software can fix: it needs a lower or
  tilted sensor, a second sensor, or a documented minimum obstacle height.
* ISSUE-2 and ISSUE-3: phantom stops from noise and dust. Candidates are a
  noise-aware ground band and requiring an obstacle on two consecutive frames
  (this costs 100 ms of reaction time and needs its own analysis against H4).
* ISSUE-7: ramps. Fit ground per sector or per range ring instead of one plane.
* Decide whether a fault latches until reset or clears by itself (today it
  clears as soon as input is good again, UT23).
* Isaac Sim backend for the same scenario files (needs a 16 GB RTX GPU).
* Run the AI generator against the live API and record a review batch.
