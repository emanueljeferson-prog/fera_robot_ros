import numpy as np
import rclpy
from geometry_msgs.msg import TransformStamped
from rclpy.node import Node
from robot_interfaces.msg import ImuData
from tf2_ros import TransformBroadcaster
from utils.linear_algebra import euclidean_geometry
from utils.linear_algebra.quaternions import Quaternion


class StateEstimatorNode(Node):
    def __init__(self):
        super().__init__('state_estimator_node')
        self.create_subscription(ImuData, 'imu_data', self.imu_callback, 10)
        self.tf_broadcaster = TransformBroadcaster(self)
        self.current_timestamp = None
        self.yaw = 0.0  # Initialize yaw to zero
        self.X = np.zeros((13, 1))  # Initialize state vector
        self.dt = 0.1  # Time step for the Kalman filter
        self.orientation_covariance = np.eye(3) * np.deg2rad(20.0) ** 2
        self.orientation_process_noise = np.eye(3) * np.deg2rad(1.0) ** 2
        self.started = False  # Flag to indicate if the filter has started

    def publish_orientation(self):
        transform = TransformStamped()
        transform.header.stamp = self.get_clock().now().to_msg()
        transform.header.frame_id = 'neu'
        transform.child_frame_id = 'estimated_orientation'
        transform.transform.rotation.w = float(self.X[6, 0])
        transform.transform.rotation.x = float(self.X[7, 0])
        transform.transform.rotation.y = float(self.X[8, 0])
        transform.transform.rotation.z = float(self.X[9, 0])
        self.tf_broadcaster.sendTransform(transform)

    def initialize_orientation(self, orientation: euclidean_geometry.Vector3D):
        roll, pitch, yaw = [float(angle) for angle in orientation]
        return Quaternion.from_euler(roll, pitch, yaw).normalize()

    def update_state(
        self,
        gyro: euclidean_geometry.Vector3D,
        gyro_covariance: np.ndarray,
    ):
        
    def imu_correction(
        self,
        orientation: euclidean_geometry.Vector3D,
        orientation_covariance: np.ndarray,
    ):
        

    def imu_callback(self, msg: ImuData):



def main(args=None):
    rclpy.init(args=args)
    node = StateEstimatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
