#!/usr/bin/env python3
"""R3.4 实机适配。现场测量时钟只来自原始 MID-360 IMU。"""
import time

from rcl_interfaces.msg import SetParametersResult
from rclpy.qos import QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu

from localize_clock import MeasurementClock
from localizer import nanos
from localizer_r3 import R3Localizer, main


class FieldLocalizer(R3Localizer):
    simulation_clock = False
    diagnostic_hardware = 'MID-360'

    def set_params(self, params):
        return SetParametersResult(successful=False, reason='field session uses fixed map and entry')

    def subscribe_measurement_clock(self):
        self.measurement = MeasurementClock(round(self.cfg['stream_timeout_s'] * 1e9),
                                            round(self.cfg['max_future_s'] * 1e9))
        self.create_subscription(Imu, '/livox/imu', self.imu_time,
                                 QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT))

    def imu_time(self, msg):
        self.measurement.observe(nanos(msg.header.stamp), time.monotonic_ns())
        self.check_clock()

    def check_clock(self):
        mono = time.monotonic_ns()
        self.ros_now = self.measurement.now(mono)
        self.clock_latched = bool(self.measurement.fault)
        state = self.measurement.status(mono)
        if state != self.clock_status:
            self.clock_status = state
            if state != 'running':
                self.discard(state)
                if self.clock_latched:
                    self.core.invalidate_clock(state)
                elif self.core.trusted:
                    self.core.worker_stopped(state)
            self.event('clock', state, clock_input=self.measurement.diagnostic())
        return state


if __name__ == '__main__':
    main(FieldLocalizer)
