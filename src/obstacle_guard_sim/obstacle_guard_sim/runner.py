"""Run one scenario end to end and record what the guard said.

Pipeline per run (all separate processes, like on a robot):
  gz sim (headless server) -> ros_gz_bridge -> degradation_injector -> obstacle_guard
The runner applies timed events (parameter changes on the injector) and
records /obstacle_guard/{stop,state,nearest_distance,processing_ms}.

Backends: GazeboBackend works (verified Dec 14 on an RTX 4050 laptop, ROS 2
Jazzy + Gazebo Harmonic in docker/Dockerfile). IsaacSimBackend is a documented stub:
the scenario files, injector, guard and assertions are unchanged; only how
the world is built and the LiDAR is published differs.
"""
import os
import signal
import subprocess
import tempfile
import time
from dataclasses import dataclass, field
from pathlib import Path

import rclpy
from rcl_interfaces.msg import Parameter, ParameterType, ParameterValue
from rcl_interfaces.srv import SetParameters
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2
from std_msgs.msg import Bool, Float32, String

from obstacle_guard_sim import scenario as sc_lib


@dataclass
class Observation:
    t: float
    stop: bool = None
    state: str = None


@dataclass
class RunResult:
    scenario_id: str
    stops: list = field(default_factory=list)       # (t, bool)
    states: list = field(default_factory=list)      # (t, str)
    nearest: list = field(default_factory=list)     # (t, float)
    latency_ms: list = field(default_factory=list)  # (t, float)
    last_event_t: float = 0.0


class GazeboBackend:
    """Starts a headless Gazebo Harmonic server for one scenario."""

    def __init__(self, template_path, headless_rendering=True):
        self.template_path = template_path
        self.headless_rendering = headless_rendering
        self.procs = []
        self.tmpdir = tempfile.TemporaryDirectory()

    def start(self, scenario):
        world = Path(self.tmpdir.name) / 'world.sdf'
        world.write_text(sc_lib.world_sdf(scenario, self.template_path))
        cmd = ['gz', 'sim', '-s', '-r', str(world)]
        if self.headless_rendering:
            cmd.insert(3, '--headless-rendering')  # EGL, no X server needed
        self.procs.append(_spawn(cmd))
        # /clock lets the guard run on sim time, so its data-age check (REQ-04)
        # compares the cloud stamp (sim time) with the same clock.
        self.procs.append(_spawn([
            'ros2', 'run', 'ros_gz_bridge', 'parameter_bridge',
            '/lidar/points@sensor_msgs/msg/PointCloud2[gz.msgs.PointCloudPacked',
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            '--ros-args', '-r', '/lidar/points:=/lidar/points_raw']))

    def stop(self):
        for p in reversed(self.procs):
            _kill(p)
        self.procs.clear()
        self.tmpdir.cleanup()


class InfrastructureError(RuntimeError):
    """The test rig failed (no sensor data), not the guard. Never report it as a guard result."""


class IsaacSimBackend:
    """TODO(shubham): Isaac Sim backend (needs a 16 GB+ RTX GPU, so a rented
    cloud GPU rather than the RTX 4050 laptop).

    Plan: a standalone Isaac Sim Python script that builds the same scene from
    the scenario YAML (ground, obstacles as cuboids/cylinders, an RTX LiDAR at
    1.0 m), and publishes the cloud on /lidar/points_raw through the Isaac Sim
    ROS 2 bridge. Everything downstream (injector, guard, assertions) stays
    identical, which is the point: the scenario suite is simulator-agnostic.
    Compare per-scenario verdicts Gazebo vs Isaac Sim and explain differences
    (RTX LiDAR models material/beam physics that Gazebo's ray caster does not).
    """

    def start(self, scenario):
        raise NotImplementedError('Isaac Sim backend not built yet; see docstring')

    def stop(self):
        pass


def _spawn(cmd):
    return subprocess.Popen(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
                            start_new_session=True)


def _kill(proc, timeout=5.0):
    if proc.poll() is not None:
        return
    os.killpg(proc.pid, signal.SIGINT)
    try:
        proc.wait(timeout=timeout)
    except subprocess.TimeoutExpired:
        os.killpg(proc.pid, signal.SIGKILL)


def _param(name, value):
    v = ParameterValue()
    if isinstance(value, bool):
        v.type, v.bool_value = ParameterType.PARAMETER_BOOL, value
    elif isinstance(value, int):
        v.type, v.integer_value = ParameterType.PARAMETER_INTEGER, value
    else:
        v.type, v.double_value = ParameterType.PARAMETER_DOUBLE, float(value)
    return Parameter(name=name, value=v)


def run_scenario(scenario, backend, degradation_override=None):
    """Run one scenario and return a RunResult. Caller owns rclpy.init()."""
    degradation = dict(scenario.get('degradation') or {})
    degradation.update(degradation_override or {})
    backend.start(scenario)
    injector_args = []
    for k, v in degradation.items():
        injector_args += ['-p', f'{k}:={str(v).lower() if isinstance(v, bool) else v}']
    procs = [
        _spawn(['ros2', 'run', 'obstacle_guard', 'degradation_injector_node',
                '--ros-args'] + (injector_args or ['-p', 'seed:=7'])),
        _spawn(['ros2', 'run', 'obstacle_guard', 'obstacle_guard_node',
                '--ros-args', '-p', 'use_sim_time:=true']),
    ]
    node = rclpy.create_node(f'scenario_runner_{scenario["id"].replace("-", "_").lower()}')
    result = RunResult(scenario_id=scenario['id'])
    t0 = time.monotonic()
    node.create_subscription(Bool, '/obstacle_guard/stop',
                             lambda m: result.stops.append((time.monotonic() - t0, m.data)), 50)
    node.create_subscription(String, '/obstacle_guard/state',
                             lambda m: result.states.append((time.monotonic() - t0, m.data)), 50)
    node.create_subscription(Float32, '/obstacle_guard/nearest_distance',
                             lambda m: result.nearest.append((time.monotonic() - t0, m.data)), 50)
    node.create_subscription(Float32, '/obstacle_guard/processing_ms',
                             lambda m: result.latency_ms.append((time.monotonic() - t0, m.data)), 50)
    set_params = node.create_client(SetParameters, '/degradation_injector/set_parameters')
    raw_frames = []
    node.create_subscription(PointCloud2, '/lidar/points_raw', lambda m: raw_frames.append(1),
                             qos_profile_sensor_data)
    try:
        # Wait for the simulator's first LiDAR frame instead of a fixed
        # warm-up. If it never arrives, that is an infrastructure failure and
        # must not look like a guard failure.
        deadline = time.monotonic() + float(scenario.get('startup_timeout_s', 60.0))
        while not raw_frames:
            if time.monotonic() > deadline:
                raise InfrastructureError(f'{scenario["id"]}: no /lidar/points_raw frame from the simulator')
            rclpy.spin_once(node, timeout_sec=0.05)
        # Short settle after the first frame so the injector and guard are
        # running steadily before the scenario timeline starts.
        warmup_s = float(scenario.get('warmup_s', 2.0))
        events = sorted(scenario.get('events') or [], key=lambda e: e['at_s'])
        end = warmup_s + float(scenario['duration_s'])
        t0 = time.monotonic()
        result.stops.clear()
        result.states.clear()
        result.nearest.clear()
        result.latency_ms.clear()
        result.last_event_t = warmup_s
        while time.monotonic() - t0 < end:
            now = time.monotonic() - t0
            while events and now >= warmup_s + float(events[0]['at_s']):
                ev = events.pop(0)
                req = SetParameters.Request(parameters=[_param(k, v) for k, v in ev['set'].items()])
                set_params.call_async(req)
                result.last_event_t = now
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        node.destroy_node()
        for p in procs:
            _kill(p)
        backend.stop()
    return result


def evaluate(scenario, result):
    """Return a list of failed expectations (empty = pass)."""
    exp = scenario['expect']
    settle = float(exp.get('settle_s', 2.0))
    window_start = result.last_event_t + settle
    fails = []
    stops = [s for t, s in result.stops if t >= window_start]
    if not stops:
        return [f'no /stop messages after t={window_start:.1f}s (pipeline did not come up?)']
    wrong = [s for s in stops if s != exp['final_stop']]
    if wrong:
        fails.append(f'stop was {not exp["final_stop"]} in {len(wrong)}/{len(stops)} msgs after settling')
    if 'final_state' in exp:
        states = [s for t, s in result.states if t >= window_start]
        if not states:
            fails.append(f'no /state messages after t={window_start:.1f}s')
        elif states[-1] != exp['final_state']:
            fails.append(f'final state {states[-1]} != {exp["final_state"]}')
    if 'nearest_m' in exp:
        vals = [d for t, d in result.nearest if t >= window_start]
        if vals:
            mean = sum(vals) / len(vals)
            if abs(mean - exp['nearest_m']['value']) > exp['nearest_m']['tol']:
                fails.append(f'nearest {mean:.2f} m not within {exp["nearest_m"]["tol"]} of '
                             f'{exp["nearest_m"]["value"]}')
    if 'max_processing_ms' in exp and result.latency_ms:
        worst = max(v for _, v in result.latency_ms)
        if worst > exp['max_processing_ms']:
            fails.append(f'processing {worst:.1f} ms > {exp["max_processing_ms"]} ms')
    return fails
