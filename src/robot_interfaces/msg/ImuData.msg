# Calibrated IMU data message
# This message contains calibrated IMU orientation, angular velocity, and magnetic field.
# Data Timestamp
builtin_interfaces/Time timestamp
# Data
Vector3D gyro
Vector3D orientation
# Sample covariance matrices of calibrated sensor measurements, row-major.
float64[9] gyro_covariance
float64[9] orientation_covariance