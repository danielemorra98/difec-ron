#!/usr/bin/env python3
"""Record DIFEC, DIFEC-RON, or a switch between them in a fresh simulation."""

import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import shutil
import signal
import subprocess
import time

from ament_index_python.packages import get_package_share_directory
from mrs_msgs.msg import EstimationDiagnostics
from nav_msgs.msg import Odometry
import rclpy
from rclpy.node import Node
from rclpy.parameter import Parameter
from rclpy.qos import qos_profile_sensor_data
from rcl_interfaces.srv import SetParametersAtomically
from rosgraph_msgs.msg import Clock
from std_srvs.srv import SetBool, Trigger


MODES = {'difec': (('DIFEC', False),), 'difec-ron': (('DIFEC-RON', True),),
         'sequential': (('DIFEC', False), ('DIFEC-RON', True))}
UAVS = ('uav1', 'uav2', 'uav3')
ODOMETRY = {uav: f'/multirotor_simulator/{uav}/odom' for uav in UAVS}
TOPICS = ['/clock', '/parameter_events', '/rosout', *ODOMETRY.values()]
for uav in UAVS:
    TOPICS.extend([f'/{uav}/uvdar/filteredPoses', f'/{uav}/control_manager/velocity_reference'])


class Experiment(Node):
    def __init__(self):
        super().__init__('difec_experiment_runner')
        self.sim_ns = 0
        self.odometry = {}
        self.estimation_state = {}
        self.recorder = None
        self.create_subscription(Clock, '/clock', self.receive_clock, qos_profile_sensor_data)
        for uav, topic in ODOMETRY.items():
            self.create_subscription(
                Odometry, topic, lambda msg, name=uav: self.odometry.update({name: msg}),
                qos_profile_sensor_data,
            )
            self.create_subscription(
                EstimationDiagnostics, f'/{uav}/estimation_manager/diagnostics',
                lambda msg, name=uav: self.estimation_state.update({name: msg.sm_state}),
                qos_profile_sensor_data,
            )
        self.arm = self.service_clients(SetBool, 'hw_api/arming')
        self.offboard = self.service_clients(Trigger, 'hw_api/offboard')
        self.set_parameters = self.service_clients(SetParametersAtomically, 'formation_control/set_parameters_atomically')

    def receive_clock(self, msg):
        self.sim_ns = msg.clock.sec * 1_000_000_000 + msg.clock.nanosec

    def service_clients(self, service_type, suffix):
        return {uav: self.create_client(service_type, f'/{uav}/{suffix}') for uav in UAVS}

    def spin_until(self, condition, timeout, description):
        deadline = time.monotonic() + timeout
        while rclpy.ok() and time.monotonic() < deadline:
            if self.recorder is not None and self.recorder.poll() is not None:
                raise RuntimeError('Rosbag recording stopped. See recorder.log.')
            if condition():
                return
            rclpy.spin_once(self, timeout_sec=0.1)
        raise RuntimeError(f'Timed out waiting for {description}')

    def call_all(self, clients, request):
        calls = {uav: client.call_async(request) for uav, client in clients.items()}
        self.spin_until(lambda: all(call.done() for call in calls.values()), 8, 'service replies')
        return {uav: call.result() for uav, call in calls.items()}

    def set_control(self, values):
        params = [Parameter(name, value=value).to_parameter_msg() for name, value in values.items()]
        request = SetParametersAtomically.Request(parameters=params)
        for uav, response in self.call_all(self.set_parameters, request).items():
            if not response.result.successful:
                raise RuntimeError(f'{uav}: {response.result.reason}')

    def wait_for_hover(self):
        stable_since = None

        def hovering():
            nonlocal stable_since
            steady = len(self.odometry) == len(UAVS)
            for msg in self.odometry.values():
                stamp = msg.header.stamp
                age = self.sim_ns - (stamp.sec * 1_000_000_000 + stamp.nanosec)
                velocity = msg.twist.twist.linear
                steady &= (abs(age) < 500_000_000 and 1.0 < msg.pose.pose.position.z < 2.0
                           and math.hypot(velocity.x, velocity.y, velocity.z) < 0.15)
            if not steady:
                stable_since = None
                return False
            if stable_since is None:
                stable_since = self.sim_ns
            return self.sim_ns - stable_since >= 1_000_000_000

        self.spin_until(hovering, 60, 'all drones to hover at takeoff altitude')

    def fly(self, phases, seconds, modes, compare_commands=False, overshoot_probability=None):
        self.spin_until(
            lambda: self.sim_ns > 0 and len(self.odometry) == 3 and all(
                client.service_is_ready() for client in (
                    *self.arm.values(), *self.offboard.values(), *self.set_parameters.values())),
            45, 'simulator odometry and drone services',
        )
        self.spin_until(
            lambda: all(any(info.node_name == 'rosbag2_recorder'
                            for info in self.get_subscriptions_info_by_topic(topic))
                        for topic in ODOMETRY.values()),
            15, 'rosbag recorder to subscribe to all three odometry topics',
        )
        self.set_control({'control.use_noise': modes[0][1], 'control.enabled': False})
        if compare_commands:
            self.set_control({'control.compare_commands': True})
        if overshoot_probability is not None:
            self.set_control({'control.admissible_overshoot_probability': overshoot_probability})
        self.spin_until(
            lambda: all(self.estimation_state.get(uav) == 'READY_FOR_FLIGHT_STATE' for uav in UAVS),
            35, 'all state estimators to be ready for flight',
        )
        arm_at = self.sim_ns + 2_000_000_000
        self.spin_until(lambda: self.sim_ns >= arm_at, 12, 'preflight startup delay')
        for uav, result in self.call_all(self.arm, SetBool.Request(data=True)).items():
            if not result.success:
                raise RuntimeError(f'Could not arm {uav}: {result.message}')
        remaining = self.offboard.copy()
        give_up = time.monotonic() + 25
        while remaining:
            responses = self.call_all(remaining, Trigger.Request())
            remaining = {uav: client for uav, client in remaining.items() if not responses[uav].success}
            if remaining:
                if time.monotonic() >= give_up:
                    errors = ', '.join(f'{uav}: {responses[uav].message}' for uav in remaining)
                    raise RuntimeError(f'Offboard did not engage: {errors}')
                retry_at = time.monotonic() + 1
                self.spin_until(lambda: time.monotonic() >= retry_at, 3, 'offboard retry')
        print('Offboard engaged. Waiting for all three drones to hover.', flush=True)
        self.wait_for_hover()

        for mode, use_noise in modes:
            self.set_control({'control.use_noise': use_noise, 'control.enabled': True})
            phase = {'mode': mode, 'start_ns': self.sim_ns}
            phases.append(phase)
            end_ns = self.sim_ns + round(seconds * 1_000_000_000)
            print(f'Recording {mode} for {seconds:g} simulation seconds.', flush=True)
            self.spin_until(lambda: self.sim_ns >= end_ns, 3 * seconds + 10, f'end of {mode}')
            phase['end_ns'] = self.sim_ns
        self.set_control({'control.enabled': False})


def stop_recording(recorder):
    if recorder is None or recorder.poll() is not None:
        return
    recorder.send_signal(signal.SIGINT)
    try:
        recorder.wait(timeout=15)
    except subprocess.TimeoutExpired:
        recorder.terminate()
        recorder.wait(timeout=5)


def stop_session(session, workspace):
    subprocess.run(['tmux', 'send-keys', '-t', f'{session}:simulation', 'C-c'],
                   cwd=workspace, check=False, stderr=subprocess.DEVNULL)
    time.sleep(3)
    subprocess.run(['tmux', 'kill-session', '-t', session], cwd=workspace,
                   check=False, stderr=subprocess.DEVNULL)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--output', type=Path, help='New directory for the bag, configuration, and run metadata')
    parser.add_argument('--domain', type=int, default=83, help='Unused local ROS domain for the experiment')
    parser.add_argument('--seconds', type=float, default=10, help='Simulation seconds in each phase')
    parser.add_argument('--mode', choices=MODES, default='sequential')
    parser.add_argument('--noise-model', choices=('uvdar', 'paper_gaussian'), default='uvdar')
    parser.add_argument('--seed', type=int, default=42, help='UVDAR sensor seed')
    parser.add_argument('--compare-commands', action='store_true',
                        help='Log both controllers on each active detection before command limits')
    parser.add_argument('--overshoot-probability', type=float,
                        help='Override the DIFEC-RON overshoot probability for this run')
    args = parser.parse_args()
    if args.overshoot_probability is not None and not 1e-12 <= args.overshoot_probability <= 0.5:
        parser.error('--overshoot-probability must be between 1e-12 and 0.5')
    if not 0 <= args.seed < 2**63:
        parser.error('--seed must be a nonnegative ROS integer')
    if not math.isfinite(args.seconds) or args.seconds <= 0:
        parser.error('--seconds must be finite and positive')
    if not 0 <= args.domain <= 232:
        parser.error('--domain must be between 0 and 232')

    repo = Path(__file__).resolve().parents[1]
    workspace = Path(os.environ.get('DIFEC_WORKSPACE', repo.parent)).resolve()
    timestamp = datetime.now().astimezone().strftime('%Y%m%d_%H%M%S_%f')
    session = f'difec_experiment_{timestamp}'
    output = (args.output or workspace / 'bags' / session).resolve()
    os.environ.update(ROS_DOMAIN_ID=str(args.domain), RMW_IMPLEMENTATION='rmw_zenoh_cpp',
                      ROS_AUTOMATIC_DISCOVERY_RANGE='SUBNET', DIFEC_WORKSPACE=str(workspace),
                      DIFEC_SENSOR_SEED=str(args.seed), DIFEC_NOISE_MODEL=args.noise_model)
    rclpy.init()
    experiment = Experiment()
    phases = []
    started = False
    metadata = {'phases': phases, 'ros_domain_id': args.domain, 'phase_duration_s': args.seconds,
                'status': 'incomplete', 'design': args.mode, 'sensor_seed': args.seed,
                'noise_model': args.noise_model,
                'overshoot_probability_override': args.overshoot_probability}
    try:
        probe_end = time.monotonic() + 2
        experiment.spin_until(lambda: time.monotonic() >= probe_end, 4, 'ROS discovery')
        if any(experiment.count_publishers(topic) for topic in ODOMETRY.values()) or any(
                client.service_is_ready() for client in experiment.arm.values()):
            raise RuntimeError(f'ROS domain {args.domain} already contains a simulation. Choose an unused --domain.')

        output.mkdir(parents=True, exist_ok=False)
        share = Path(get_package_share_directory('difec_ron'))
        shutil.copy2(share / 'config' / 'formation.csv', output / 'formation.csv')
        shutil.copytree(share / 'config' / 'mrs_simulation', output / 'mrs_simulation')
        sensor_share = Path(get_package_share_directory('uvdar_relative_pose_simulator'))
        shutil.copy2(sensor_share / 'config' / 'paper_gaussian.yaml',
                     output / 'mrs_simulation' / 'paper_gaussian.yaml')
        shutil.copy2(share / 'launch' / 'mrs_simulation.launch.py', output / 'mrs_simulation.launch.py')
        revision = subprocess.run(['git', 'rev-parse', 'HEAD'], cwd=repo, capture_output=True, text=True)
        if revision.returncode == 0:
            metadata['difec_source_revision'] = revision.stdout.strip()

        with (output / 'recorder.log').open('w') as log:
            experiment.recorder = subprocess.Popen(
                ['ros2', 'bag', 'record', '-s', 'mcap', '-o', str(output / 'bag'), '--topics', *TOPICS],
                stdout=log, stderr=subprocess.STDOUT,
            )
            subprocess.run(
                [str(repo / 'tmux_scripts/three_drones.sh'), '--no-attach', '--name', session],
                cwd=workspace, check=True,
            )
            started = True
            print(f'Recording to {output}', flush=True)
            experiment.fly(phases, args.seconds, MODES[args.mode], args.compare_commands,
                           args.overshoot_probability)
        metadata['status'] = 'complete'
    except (RuntimeError, subprocess.SubprocessError, KeyboardInterrupt) as error:
        print(f'Experiment stopped: {error}', flush=True)
    finally:
        try:
            stop_recording(experiment.recorder)
        finally:
            if started:
                stop_session(session, workspace)
        if experiment.recorder is not None:
            (output / 'run.json').write_text(json.dumps(metadata, indent=2) + '\n')
        experiment.destroy_node()
        rclpy.try_shutdown()
    return int(metadata['status'] != 'complete')


if __name__ == '__main__':
    raise SystemExit(main())
