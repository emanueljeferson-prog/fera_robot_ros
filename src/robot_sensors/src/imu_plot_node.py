#!/usr/bin/env python3

from collections import deque
import time

import matplotlib.pyplot as plt
import rclpy
from rclpy.node import Node
from robot_interfaces.msg import ImuData, SensorData


WINDOW_SECONDS = 10.0
MAX_SAMPLES = 2000
PLOT_PERIOD_SECONDS = 0.05


class ImuPlotNode(Node):
    def __init__(self):
        super().__init__('imu_plot_node')
        self.accel_samples = deque(maxlen=MAX_SAMPLES)
        self.gyro_samples = deque(maxlen=MAX_SAMPLES)
        self.create_subscription(SensorData, 'sensor_data', self.sensor_callback, 10)
        self.create_subscription(ImuData, 'imu_data', self.imu_callback, 10)

    def sensor_callback(self, msg: SensorData):
        timestamp = msg.timestamp.sec + msg.timestamp.nanosec * 1e-9
        self.accel_samples.append(
            (timestamp, (msg.accel.x, msg.accel.y, msg.accel.z))
        )

    def imu_callback(self, msg: ImuData):
        timestamp = msg.timestamp.sec + msg.timestamp.nanosec * 1e-9
        self.gyro_samples.append(
            (timestamp, (msg.gyro.x, msg.gyro.y, msg.gyro.z))
        )


def main(args=None):
    rclpy.init(args=args)
    node = ImuPlotNode()

    figure, (accel_axis, gyro_axis) = plt.subplots(
        2, 1, sharex=True, figsize=(10, 7)
    )
    figure.suptitle('IMU - aceleração e velocidade angular')
    accel_axis.set_ylabel('Aceleração (counts)')
    gyro_axis.set_ylabel('Velocidade angular (°/s)')
    gyro_axis.set_xlabel('Tempo (s)')

    labels = ('x', 'y', 'z')
    colors = ('tab:red', 'tab:green', 'tab:blue')
    accel_lines = [
        accel_axis.plot([], [], color=color, label=f'a{axis}')[0]
        for axis, color in zip(labels, colors)
    ]
    gyro_lines = [
        gyro_axis.plot([], [], color=color, label=f'w{axis}')[0]
        for axis, color in zip(labels, colors)
    ]
    for axis in (accel_axis, gyro_axis):
        axis.grid(True)
        axis.legend(loc='upper left', ncol=3)

    figure.tight_layout()
    plt.show(block=False)

    last_plot_update = 0.0
    try:
        while rclpy.ok() and plt.fignum_exists(figure.number):
            rclpy.spin_once(node, timeout_sec=PLOT_PERIOD_SECONDS)
            now = time.monotonic()
            if now - last_plot_update < PLOT_PERIOD_SECONDS:
                continue
            last_plot_update = now

            all_samples = list(node.accel_samples) + list(node.gyro_samples)
            if not all_samples:
                figure.canvas.draw_idle()
                plt.pause(0.001)
                continue

            first_timestamp = min(sample[0] for sample in all_samples)
            accel_times = [
                sample[0] - first_timestamp for sample in node.accel_samples
            ]
            gyro_times = [
                sample[0] - first_timestamp for sample in node.gyro_samples
            ]
            accel_values = list(zip(*(sample[1] for sample in node.accel_samples)))
            gyro_values = list(zip(*(sample[1] for sample in node.gyro_samples)))
            for line, values in zip(accel_lines, accel_values):
                line.set_data(accel_times, values)
            for line, values in zip(gyro_lines, gyro_values):
                line.set_data(gyro_times, values)

            right = max(
                (sample[0] - first_timestamp for sample in all_samples),
                default=0.0,
            )
            left = max(0.0, right - WINDOW_SECONDS)
            if right <= WINDOW_SECONDS:
                left = 0.0
            accel_axis.set_xlim(left, max(right, WINDOW_SECONDS))
            accel_axis.relim()
            accel_axis.autoscale_view(scalex=False, scaley=True)
            gyro_axis.relim()
            gyro_axis.autoscale_view(scalex=False, scaley=True)
            figure.canvas.draw_idle()
            plt.pause(0.001)
    except KeyboardInterrupt:
        pass
    finally:
        plt.close(figure)
        node.destroy_node()
        rclpy.shutdown()


if __name__ == '__main__':
    main()
