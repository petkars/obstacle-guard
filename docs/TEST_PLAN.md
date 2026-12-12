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
(0..3.0 m ahead, |y| <= 0.8 m). A safety monitor stops on no input, stale
input (300 ms, steady clock) or more than 50 % invalid points.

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
| IT | Node in a real ROS graph via launch_testing | `test_node_integration.py` | every push (ROS job) |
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

| Issue | Kind | Finding | Requirement |
|---|---|---|---|
| ISSUE-1 | safety, **silent** | A blind sector of +-10 deg covering the obstacle: missed in 20 of 20 runs, state stays OK | REQ-08 |
| ISSUE-2 | availability | Extra noise of 5 cm per axis: false stop in every clear-path run (noise lifts ground points above the 8 cm ground band) | REQ-07 |
| ISSUE-3 | availability | 10 clutter points within 1.5 m: false stops in 17 of 60 clear-path runs; 25 or more: every run | REQ-07 |
| ISSUE-4 | safety, **silent** | Range cut to 2 m: the guard still reports OK although it can no longer see the last metre of its 3 m field. Anything that enters there is invisible until it is within 2 m | REQ-08 |
| ISSUE-5 | safety (predicted) | Lowest beam at -15 deg from 1 m height reaches the ground about 3.7 m out, so a 30 cm object close in may fall between beams | REQ-09 |
| ISSUE-6 | safety (code review) | The watchdog checks when a frame *arrived*, not how old its data is, so 400 ms of latency passes | REQ-04 |

Working as intended: NaN above 50 % gives FAULT_DEGRADED and a stop. On clear
scenes that shows as a "false stop" in the chart, but it is the fail-safe
response the requirement asks for.

Dropout up to 98 % caused no misses or false stops, which says more about the
synthetic density than about the detector (see section 4).

## 6. AI-assisted test design

`tools/ai_scenario_gen.py` asks an LLM for new edge-case scenarios, given the
requirements and the existing list. Every proposal is validated, must link to
real requirement and hazard IDs, and is written to `scenarios/proposed/` as
pending. Only scenarios a person has reviewed, moved to `scenarios/accepted/`
and signed (`reviewed_by`) are run, and CI enforces that
(`tools/check_quality_gates.py`).

Track for each batch: proposals, rejected by the gate, rejected by the
reviewer and why, accepted, and failures found that the hand-written suite
missed. SIM-01..SIM-11 were drafted with AI help during scaffolding and are
all still pending review.

## 7. Traceability

[`traceability.csv`](traceability.csv) maps every requirement to its tests and
their status. CI fails if a requirement has no test or a listed test no longer
exists.

## 8. Open items

* Run SIM-01..SIM-11 for the first time and fill in results (IT-01..IT-04 pass
  in CI since Dec 13).
* UT-16: ramp / tilted ground (single-plane RANSAC is expected to fail).
* Decide whether a fault latches until reset or clears by itself.
* Fix at least ISSUE-1 and ISSUE-6, then rerun the envelope and compare.
* Isaac Sim backend for the same scenario files (needs a 16 GB RTX GPU).
