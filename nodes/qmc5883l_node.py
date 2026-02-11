#!/usr/bin/env python3
# Copyright 2025 The qmc5883l_compass Authors
#
# Use of this source code is governed by an MIT-style
# license that can be found in the LICENSE file or at
# https://opensource.org/licenses/MIT.
"""ROS2 node that reads QMC5883L over I2C and publishes sensor_msgs/MagneticField."""

import time

from qmc5883l_compass.qmc5883l_driver import FakeQMC5883LDriver
from qmc5883l_compass.qmc5883l_driver import QMC5883LDriver
from rcl_interfaces.msg import SetParametersResult
import rclpy
from rclpy.node import Node
from sensor_msgs.msg import MagneticField
from std_srvs.srv import Trigger


class QMC5883LCompassNode(Node):
    """ROS2 node for QMC5883L 3-axis magnetometer."""

    def __init__(self):
        super().__init__('qmc5883l_compass_node')

        # ── Declare parameters ────────────────────────────────────
        self.declare_parameter('fake_mode', True)
        self.declare_parameter('i2c_bus', 1)
        self.declare_parameter('device_address', 0x0D)
        self.declare_parameter('publish_rate', 10.0)
        self.declare_parameter('frame_id', 'mag_link')
        self.declare_parameter('output_data_rate', '100Hz')
        self.declare_parameter('full_scale_range', '2G')
        self.declare_parameter('over_sampling_ratio', '512')
        self.declare_parameter('magnetic_field_covariance', 0.0)

        # ── Read parameters ───────────────────────────────────────
        self.fake_mode = self.get_parameter('fake_mode').value
        self.bus_num = self.get_parameter('i2c_bus').value
        self.address = self.get_parameter('device_address').value
        rate = self.get_parameter('publish_rate').value
        self.frame_id = self.get_parameter('frame_id').value
        self.odr = self.get_parameter('output_data_rate').value
        self.fsr = self.get_parameter('full_scale_range').value
        self.osr = self.get_parameter('over_sampling_ratio').value
        self.mag_cov = self.get_parameter('magnetic_field_covariance').value

        # ── Mag bias (set by calibration) ─────────────────────────
        self.mag_bias = [0.0, 0.0, 0.0]

        # ── Initialise driver ─────────────────────────────────────
        self._init_driver()

        # ── Publisher + timer ─────────────────────────────────────
        self.pub = self.create_publisher(MagneticField, 'mag/data', 10)
        self.timer = self.create_timer(1.0 / rate, self._timer_cb)
        self.get_logger().info(
            f'Publishing sensor_msgs/MagneticField on "mag/data" @ {rate} Hz')

        # ── Services ──────────────────────────────────────────────
        self.create_service(Trigger, 'mag/calibrate', self._calibrate_cb)
        self.create_service(Trigger, 'mag/reset', self._reset_cb)
        self.get_logger().info('Services: "mag/calibrate", "mag/reset"')

        # ── Parameter change callback ─────────────────────────────
        self.add_on_set_parameters_callback(self._on_param_change)

    # ── Driver init helper ───────────────────────────────────────
    def _init_driver(self):
        if self.fake_mode:
            self.driver = FakeQMC5883LDriver()
            self.get_logger().info(
                'FAKE MODE enabled — generating random magnetic field data')
        else:
            try:
                self.driver = QMC5883LDriver(
                    bus=self.bus_num, address=self.address,
                    output_data_rate=self.odr,
                    full_scale_range=self.fsr,
                    over_sampling_ratio=self.osr)
                chip_id = self.driver.read_chip_id()
                self.get_logger().info(
                    f'QMC5883L initialised  bus={self.bus_num}  '
                    f'addr=0x{self.address:02X}  chip_id=0x{chip_id:02X}')
            except Exception as e:
                self.get_logger().fatal(f'Failed to open QMC5883L: {e}')
                raise

    # ── Timer callback ───────────────────────────────────────────
    def _timer_cb(self):
        try:
            mx, my, mz = self.driver.read_all()
        except OSError as e:
            self.get_logger().warn(
                f'I2C read error: {e}', throttle_duration_sec=2.0)
            return

        # Apply hard-iron bias correction
        mx -= self.mag_bias[0]
        my -= self.mag_bias[1]
        mz -= self.mag_bias[2]

        msg = MagneticField()
        msg.header.stamp = self.get_clock().now().to_msg()
        msg.header.frame_id = self.frame_id
        msg.magnetic_field.x = mx
        msg.magnetic_field.y = my
        msg.magnetic_field.z = mz
        mc = self.mag_cov
        msg.magnetic_field_covariance = [
            mc,  0.0, 0.0,
            0.0, mc,  0.0,
            0.0, 0.0, mc,
        ]
        self.pub.publish(msg)

    # ── Service: /mag/calibrate ──────────────────────────────────
    def _calibrate_cb(self, request, response):
        if self.fake_mode:
            response.success = True
            response.message = 'Calibration complete (fake)'
            self.get_logger().info('Calibration requested in fake mode — skipped')
            return response

        self.get_logger().info(
            'Calibrating mag — collecting data for 2 seconds...')
        samples = []
        end_time = time.monotonic() + 2.0
        while time.monotonic() < end_time:
            try:
                mx, my, mz = self.driver.read_all()
                samples.append((mx, my, mz))
            except OSError:
                pass
            time.sleep(0.02)

        if not samples:
            response.success = False
            response.message = 'Calibration failed — no samples collected'
            return response

        n = len(samples)
        self.mag_bias[0] = sum(s[0] for s in samples) / n
        self.mag_bias[1] = sum(s[1] for s in samples) / n
        self.mag_bias[2] = sum(s[2] for s in samples) / n

        response.success = True
        response.message = (
            f'Calibration complete — {n} samples, '
            f'bias=({self.mag_bias[0]:.9f}, '
            f'{self.mag_bias[1]:.9f}, {self.mag_bias[2]:.9f}) T')
        self.get_logger().info(response.message)
        return response

    # ── Service: /mag/reset ──────────────────────────────────────
    def _reset_cb(self, request, response):
        self.mag_bias = [0.0, 0.0, 0.0]
        self.driver.close()
        self._init_driver()

        response.success = True
        response.message = 'Sensor reset complete'
        self.get_logger().info(response.message)
        return response

    # ── Runtime parameter change ─────────────────────────────────
    def _on_param_change(self, params):
        for param in params:
            if param.name == 'publish_rate':
                new_rate = param.value
                if new_rate <= 0.0:
                    return SetParametersResult(
                        successful=False,
                        reason='publish_rate must be > 0')
                self.timer.cancel()
                self.timer = self.create_timer(1.0 / new_rate, self._timer_cb)
                self.get_logger().info(f'publish_rate changed to {new_rate} Hz')
        return SetParametersResult(successful=True)


def main(args=None):
    rclpy.init(args=args)
    node = QMC5883LCompassNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.driver.close()
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass


if __name__ == '__main__':
    main()
