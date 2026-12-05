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
        self.yaw = 0.0  # Initialize yaw to zero
        self.X = np.zeros((13, 1))  # Initialize state vector
        self.dt = 0.01  # Time step for the Kalman filter
        self.mag_reference_neu = None
        self.mag_reference_norm = None
        self.orientation_covariance = np.eye(3) * np.deg2rad(20.0) ** 2
        self.orientation_process_noise = np.eye(3) * np.deg2rad(1.0) ** 2
        self.accel_direction_variance = 0.02**2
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

    def initialize_orientation(self, accel: euclidean_geometry.Vector3D, mag: euclidean_geometry.Vector3D):
        accel_body = np.array(accel, dtype=float)
        mag_body = np.array(mag, dtype=float)
        accel_norm = np.linalg.norm(accel_body)
        mag_norm = np.linalg.norm(mag_body)
        if accel_norm == 0 or mag_norm == 0:
            raise ValueError("Accelerometer and magnetometer vectors must be non-zero")

        specific_force = accel_body / accel_norm
        magnetic_field = mag_body / mag_norm
        up = -specific_force

        east = np.cross(up, magnetic_field)
        east_norm = np.linalg.norm(east)
        if east_norm == 0:
            raise ValueError("Accelerometer and magnetometer vectors are collinear")
        east /= east_norm
        north = np.cross(east, up)

        R = np.column_stack((north, east, up))
        self.mag_reference_neu = R @ magnetic_field
        self.mag_reference_norm = mag_norm
        return self.rotation_matrix_to_quaternion(R)

    @staticmethod
    def rotation_vector_to_quaternion(rotation_vector):
        angle = np.linalg.norm(rotation_vector)
        if angle == 0:
            return Quaternion(1.0, 0.0, 0.0, 0.0)

        scale = np.sin(angle / 2) / angle
        return Quaternion(
            np.cos(angle / 2),
            *(rotation_vector * scale),
        )

    @staticmethod
    def rotation_matrix_to_quaternion(R):
        trace = np.trace(R)
        if trace > 0:
            s = 2 * np.sqrt(trace + 1)
            w = 0.25 * s
            x = (R[2, 1] - R[1, 2]) / s
            y = (R[0, 2] - R[2, 0]) / s
            z = (R[1, 0] - R[0, 1]) / s
        elif R[0, 0] > R[1, 1] and R[0, 0] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[0, 0] - R[1, 1] - R[2, 2])
            w = (R[2, 1] - R[1, 2]) / s
            x = 0.25 * s
            y = (R[0, 1] + R[1, 0]) / s
            z = (R[0, 2] + R[2, 0]) / s
        elif R[1, 1] > R[2, 2]:
            s = 2 * np.sqrt(1 + R[1, 1] - R[0, 0] - R[2, 2])
            w = (R[0, 2] - R[2, 0]) / s
            x = (R[0, 1] + R[1, 0]) / s
            y = 0.25 * s
            z = (R[1, 2] + R[2, 1]) / s
        else:
            s = 2 * np.sqrt(1 + R[2, 2] - R[0, 0] - R[1, 1])
            w = (R[1, 0] - R[0, 1]) / s
            x = (R[0, 2] + R[2, 0]) / s
            y = (R[1, 2] + R[2, 1]) / s
            z = 0.25 * s
        return Quaternion(w, x, y, z).normalize()

    def update_state(self, accel: euclidean_geometry.Vector3D, gyro: euclidean_geometry.Vector3D):
        # Rq maps the body (sensor) frame to the NEU world frame.
        q = Quaternion(*[float(v) for v in self.X[6:10, 0]])
        q = q.normalize()
        Rq = np.array(q.get_rotation_matrix())

        B = self.X[10:13, 0]
        g = np.array([[0.0], [0.0], [9.81]])
        specific_force = np.array(accel, dtype=float).reshape(3, 1)
        linear_acceleration = Rq @ specific_force - g

        P = self.X[0:3] + self.X[3:6] * self.dt + 0.5 * linear_acceleration * self.dt**2
        V = self.X[3:6] + linear_acceleration * self.dt

        # The IMU driver publishes gyro rates in degrees per second.
        corrected_gyro = np.deg2rad(np.array(gyro, dtype=float).reshape(3) - B)
        delta_q = self.rotation_vector_to_quaternion(corrected_gyro * self.dt)
        Q = q.multiply(delta_q).normalize()

        self.X = np.vstack((P, V, [[Q.w], [Q.x], [Q.y], [Q.z]], self.X[10:13]))
        self.orientation_covariance += self.orientation_process_noise * self.dt

    def imu_correction(
        self,
        accel: euclidean_geometry.Vector3D,
        mag: euclidean_geometry.Vector3D,
        mag_covariance: np.ndarray,
    ):
        q = Quaternion(*[float(v) for v in self.X[6:10, 0]]).normalize()
        R = np.asarray(q.get_rotation_matrix())
        measurements = []
        predictions = []
        measurement_covariances = []

        accel_body = np.asarray(accel, dtype=float)
        accel_norm = np.linalg.norm(accel_body)
        if accel_norm > 0 and abs(accel_norm - 1.0) <= 0.2:
            measurements.append(accel_body / accel_norm)
            predictions.append(R.T @ np.array([0.0, 0.0, -1.0]))
            measurement_covariances.append(
                np.eye(3) * self.accel_direction_variance
            )

        mag_body = np.asarray(mag, dtype=float)
        mag_norm = np.linalg.norm(mag_body)
        if (
            mag_norm > 0
            and self.mag_reference_neu is not None
            and self.mag_reference_norm is not None
            and abs(mag_norm - self.mag_reference_norm) <= 0.25 * self.mag_reference_norm
        ):
            measured_mag = mag_body / mag_norm
            normalization_jacobian = (
                np.eye(3) - np.outer(measured_mag, measured_mag)
            ) / mag_norm
            normalized_mag_covariance = (
                normalization_jacobian
                @ np.asarray(mag_covariance, dtype=float).reshape(3, 3)
                @ normalization_jacobian.T
            )
            measurements.append(measured_mag)
            predictions.append(R.T @ self.mag_reference_neu)
            measurement_covariances.append(
                (normalized_mag_covariance + normalized_mag_covariance.T) / 2
            )

        if not measurements:
            return

        innovation = np.concatenate(
            [measured - predicted for measured, predicted in zip(measurements, predictions)]
        )
        observation_jacobian = np.vstack(
            [
                np.array(
                    [
                        [0.0, -predicted[2], predicted[1]],
                        [predicted[2], 0.0, -predicted[0]],
                        [-predicted[1], predicted[0], 0.0],
                    ]
                )
                for predicted in predictions
            ]
        )
        measurement_covariance = np.zeros((len(measurements) * 3,) * 2)
        for index, covariance in enumerate(measurement_covariances):
            start = index * 3
            measurement_covariance[start:start + 3, start:start + 3] = covariance
        innovation_covariance = (
            observation_jacobian
            @ self.orientation_covariance
            @ observation_jacobian.T
            + measurement_covariance
        )
        kalman_gain = np.linalg.solve(
            innovation_covariance,
            observation_jacobian @ self.orientation_covariance,
        ).T
        attitude_error = kalman_gain @ innovation

        correction_q = self.rotation_vector_to_quaternion(attitude_error)
        corrected_q = q.multiply(correction_q).normalize()
        self.X[6:10, 0] = [corrected_q.w, corrected_q.x, corrected_q.y, corrected_q.z]

        identity = np.eye(3)
        residual_projection = identity - kalman_gain @ observation_jacobian
        self.orientation_covariance = (
            residual_projection
            @ self.orientation_covariance
            @ residual_projection.T
            + kalman_gain @ measurement_covariance @ kalman_gain.T
        )
        self.orientation_covariance = (
            self.orientation_covariance + self.orientation_covariance.T
        ) / 2

    def imu_callback(self, msg: ImuData):
        # Extract IMU data from the message
        ax = msg.accel.x
        ay = msg.accel.y
        az = msg.accel.z
        gx = msg.gyro.x
        gy = msg.gyro.y
        gz = msg.gyro.z
        mx = msg.mag.x
        my = msg.mag.y
        mz = msg.mag.z

        if not self.started:
            accel = euclidean_geometry.Vector3D(ax, ay, az)
            mag = euclidean_geometry.Vector3D(mx, my, mz)
            q = self.initialize_orientation(accel, mag)
            self.X = np.vstack((np.zeros((6, 1)), [[q.w], [q.x], [q.y], [q.z]], np.zeros((3, 1))))
            self.started = True

        self.update_state(
            euclidean_geometry.Vector3D(ax, ay, az),
            euclidean_geometry.Vector3D(gx, gy, gz),
        )
        self.imu_correction(
            euclidean_geometry.Vector3D(ax, ay, az),
            euclidean_geometry.Vector3D(mx, my, mz),
            np.asarray(msg.mag_covariance, dtype=float),
        )
        self.publish_orientation()


def main(args=None):
    rclpy.init(args=args)
    node = StateEstimatorNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
