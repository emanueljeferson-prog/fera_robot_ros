from math import atan2, sqrt
import rclpy
from rclpy.node import Node
from robot_interfaces.msg import ImuData
from utils.linear_algebra import euclidean_geometry, quaternions

class StateEstimatorNode(Node):
    def __init__(self):
        super().__init__('state_estimator_node')
        self.create_subscription(robot_interfaces.msg.ImuData,'imu_data',self.imu_callback,10)

    def imu_callback(self, msg: ImuData):
        # Extract IMU data from the message
        accel_x = msg.accel_x
        accel_y = msg.accel_y
        accel_z = msg.accel_z
        gyro_x = msg.gyro_x
        gyro_y = msg.gyro_y
        gyro_z = msg.gyro_z
        mag_x = msg.mag_x
        mag_y = msg.mag_y
        mag_z = msg.mag_z

        # Compute roll, pitch, and yaw from accelerometer and magnetometer data
        roll = atan2(accel_y, accel_z)
        pitch = atan2(-accel_x, sqrt(accel_y * accel_y + accel_z * accel_z))
        yaw = atan2(mag_y, mag_x)
        if yaw < 0:
            yaw += 2 * 3.141592653589793  # Ensure yaw is in the range [0, 2π]

        print(f"Roll: {roll}, Pitch: {pitch}, Yaw: {yaw}")

def main(args=None):
    rclpy.init(args=args)
    node = StateEstimatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
