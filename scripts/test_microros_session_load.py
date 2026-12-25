#!/usr/bin/env python3
"""Check XRCE and DISABLE admission on an isolated, supported, output-off arm."""
import argparse
import json
import time

import rclpy
from microros_stm32h723_bridge.msg import HardwareStatus, JointCommand, MotorControlStatus
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import JointState
from std_msgs.msg import UInt32MultiArray

from session_load_metrics import Acknowledgements, CONTROL_PROTOCOL, Gap, LABELS, check_diagnostics


class SessionLoadTest(Node):
    def __init__(self, rate_hz):
        super().__init__('stm32_microros_session_load_test')
        qos = QoSProfile(depth=10, reliability=ReliabilityPolicy.BEST_EFFORT,
                         durability=DurabilityPolicy.VOLATILE)
        self.publisher = self.create_publisher(JointCommand, '/stm32/joint_commands', qos)
        self.create_subscription(JointState, '/stm32/joint_states', self.on_joint, qos)
        self.create_subscription(HardwareStatus, '/stm32/status', self.on_status, qos)
        self.create_subscription(MotorControlStatus, '/stm32/motor_control_status', self.on_control, qos)
        self.create_subscription(UInt32MultiArray, '/stm32/microros_diagnostics',
                                 self.on_diagnostics, qos)
        self.period = 1. / rate_hz
        self.diag = self.before = self.status = self.control = self.acks = None
        self.reset_gaps(time.monotonic())

    def reset_gaps(self, now):
        self.joints, self.statuses, self.controls, self.diagnostics = (Gap(now) for _ in range(4))

    def on_joint(self, _message):
        self.joints.record(time.monotonic())

    @staticmethod
    def check_output(message):
        if message.mode != JointCommand.MODE_DISABLE or message.fault_code:
            raise RuntimeError(f'expected DISABLE with no fault, got {message.mode}/{message.fault_code}')

    def on_status(self, message):
        now = time.monotonic()
        self.statuses.record(now)
        self.status = message
        if self.acks:
            self.check_output(message)
            self.acks.observe(message.last_command_sequence, now)

    def on_control(self, message):
        self.controls.record(time.monotonic())
        self.control = message
        if self.acks:
            self.check_control()
            if (message.boot_id, message.control_epoch) != self.identity:
                raise RuntimeError('boot or control epoch changed')

    def check_control(self):
        msg = self.control
        self.check_output(msg)
        if (not msg.boot_id or not msg.control_epoch or msg.protocol_version != CONTROL_PROTOCOL or
                msg.enabled_joint_mask or msg.owner_source_id or msg.lease_id or msg.switching):
            raise RuntimeError('incompatible status, active output or another control owner')

    def on_diagnostics(self, message):
        data = list(message.data)
        if self.acks:
            check_diagnostics(data, self.before, self.diag)
        self.diagnostics.record(time.monotonic())
        self.diag = data

    def check_graph(self):
        for topic, expected in (('joint_commands', 1), ('joint_commands_v2', 0),
                                ('joint_commands_masked', 0), ('joint_states', 1),
                                ('status', 1), ('motor_control_status', 1),
                                ('microros_diagnostics', 1)):
            if self.count_publishers('/stm32/' + topic) != expected:
                raise RuntimeError(f'unexpected publisher count on /stm32/{topic}')
        if self.publisher.get_subscription_count() == 0:
            raise RuntimeError('no command subscriber')

    def wait_ready(self, timeout):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            rclpy.spin_once(self, timeout_sec=.05)
            if (self.diagnostics.count >= 2 and self.joints.count and self.status and
                    self.control and self.publisher.get_subscription_count()):
                self.check_graph()
                self.check_output(self.status)
                self.check_control()
                check_diagnostics(self.diag)
                seq = self.status.last_command_sequence
                if seq != self.control.last_command_sequence or (seq and not self.control.disabled_verified):
                    raise RuntimeError('inconsistent previous sequence or unverified previous STOP')
                now = time.monotonic()
                for stream in (self.joints, self.statuses, self.controls):
                    if now - stream.last > .15:
                        raise RuntimeError('stale feedback before DISABLE load')
                self.identity = (self.control.boot_id, self.control.control_epoch)
                return
        raise RuntimeError('STM32 command subscriber/diagnostics unavailable')

    def publish_disable(self):
        command = JointCommand()
        command.mode = JointCommand.MODE_DISABLE
        # All five fixed-length float arrays are zero-initialized by ROSIDL.
        command.header.stamp = self.get_clock().now().to_msg()
        command.sequence = self.acks.issue(time.monotonic())
        self.publisher.publish(command)

    def check_gaps(self, now):
        self.joints.check(now, .1, 'joint_state')
        self.statuses.check(now, .1, 'status')
        self.controls.check(now, .25, 'motor_control_status')
        self.diagnostics.check(now, 2.2, 'diagnostics')

    def run_load(self, duration):
        self.before = self.diag
        start = time.monotonic()
        self.reset_gaps(start)
        self.acks = Acknowledgements(self.status.last_command_sequence, start)
        deadline, due, graph_due = start + duration, start, start + .5
        while (now := time.monotonic()) < deadline:
            self.check_gaps(now)
            self.acks.check(now, self.period)
            if now >= graph_due:
                self.check_graph()
                graph_due = now + .5
            if now >= due:
                self.publish_disable()
                due += self.period
                if due <= now:
                    due = now + self.period
            rclpy.spin_once(self, timeout_sec=max(0., min(.001, due - time.monotonic())))
        end = time.monotonic()
        self.acks.check(end, self.period)
        elapsed = end - start
        rates = dict(sent=self.acks.sent_count / elapsed, joints=self.joints.count / elapsed,
                     status=self.statuses.count / elapsed)
        # Freeze the sequence. A new DISABLE would restart the physical proof window.
        while time.monotonic() < end + 2.2:
            rclpy.spin_once(self, timeout_sec=.01)
            self.check_gaps(time.monotonic())
            if (self.diagnostics.last > end and self.controls.last > end and
                    self.control.last_command_sequence == self.acks.sent == self.acks.accepted and
                    self.control.disabled_verified):
                break
        else:
            raise RuntimeError('no fresh diagnostics and verified final frozen STOP')
        self.check_graph()
        self.acks.check(self.acks.progress.last, self.period, final=True)
        if self.diag[18] == self.before[18]:
            raise RuntimeError('clock synchronization did not advance')
        print(json.dumps(dict(before=dict(zip(LABELS, self.before)), after=dict(zip(LABELS, self.diag)),
                              rates_hz=rates, ack=self.acks.report(), joint_gap_ms=self.joints.peak * 1000,
                              status_gap_ms=self.statuses.peak * 1000, disabled_verified=True)))
        if abs(rates['sent'] * self.period - 1) > .05 or min(rates['joints'], rates['status']) < 200:
            raise RuntimeError('command rate outside ±5% or feedback below 200 Hz')
        print('PASS: DISABLE-only load, fresh diagnostics and verified final STOP')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--duration', type=float, default=60.)
    parser.add_argument('--rate', type=float, default=100.)
    args, ros_args = parser.parse_known_args()
    if not 10 <= args.duration <= 3600:
        parser.error('--duration must be within 10..3600 seconds')
    if not 1 <= args.rate <= 250:
        parser.error('--rate must be within 1..250 Hz')
    rclpy.init(args=ros_args)
    node = SessionLoadTest(args.rate)
    try:
        node.wait_ready(10.)
        node.run_load(args.duration)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
