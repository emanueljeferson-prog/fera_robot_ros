# Calibrated IMU data message
# This message contains calibrated IMU data, including orientation, angular velocity, and linear acceleration.
# Data Timestamp
builtin_interfaces/Time timestamp
# Data
Vector3D accel
Vector3D gyro
Vector3D mag
# Covariance of the calibrated magnetometer vector, row-major.
float64[9] mag_covariance