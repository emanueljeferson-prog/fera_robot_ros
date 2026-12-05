#include "imu_data_node.hpp"

#include <chrono>
#include <functional>

ImuDataNode::ImuDataNode(): Node("imu_data_node"), configured(false) {
  imuConfigurationsClient_ = this->create_client<robot_interfaces::srv::GetImuConfigurations>("get_imu_configurations");
  configurationRequestTimer_ = this->create_wall_timer(std::chrono::seconds(1), std::bind(&ImuDataNode::requestImuConfigurations, this));
  subscription_ = this->create_subscription<robot_interfaces::msg::SensorData>("sensor_data", 10, std::bind(&ImuDataNode::sensorDataCallback, this, std::placeholders::_1));
  publisher_ = this->create_publisher<robot_interfaces::msg::ImuData>("imu_data", 10);
  RCLCPP_INFO(this->get_logger(), "IMU data node started; waiting for get_imu_configurations service");
}

void ImuDataNode::requestImuConfigurations() {
  if (!imuConfigurationsClient_->service_is_ready()) {
    RCLCPP_DEBUG(this->get_logger(), "Waiting for get_imu_configurations service...");
    return;
  }

  auto request = std::make_shared<robot_interfaces::srv::GetImuConfigurations::Request>();
  configurationRequestTimer_->cancel();
  imuConfigurationsClient_->async_send_request(
    request,
    [this](
      rclcpp::Client<robot_interfaces::srv::GetImuConfigurations>::SharedFuture future) {
      const auto response = future.get();
      if (!response->success) {
        RCLCPP_ERROR(
          this->get_logger(), "Failed to get IMU configurations: %s",
          response->message.c_str());
        return;
      }

      configurations_.accel_offset_x = response->accel_offset_x;
      configurations_.accel_offset_y = response->accel_offset_y;
      configurations_.accel_offset_z = response->accel_offset_z;
      configurations_.accel_scale = response->accel_scale;
      configurations_.gyro_offset_x = response->gyro_offset_x;
      configurations_.gyro_offset_y = response->gyro_offset_y;
      configurations_.gyro_offset_z = response->gyro_offset_z;
      configurations_.gyro_scale = response->gyro_scale;
      configurations_.mag_offset_x = response->mag_offset_x;
      configurations_.mag_offset_y = response->mag_offset_y;
      configurations_.mag_offset_z = response->mag_offset_z;
      configurations_.mag_scale = response->mag_scale;
      for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
          configurations_.mag_soft_iron_matrix[row][column] =
            response->mag_soft_iron_matrix[row * 3 + column];
          configurations_.mag_measurement_covariance[row][column] =
            response->mag_measurement_covariance[row * 3 + column];
        }
      }
      RCLCPP_INFO(this->get_logger(), "%s", response->message.c_str());
      RCLCPP_INFO(
        this->get_logger(),
        "IMU configurations: accel_offset=(%.6f, %.6f, %.6f), "
        "accel_scale=%.6f, gyro_offset=(%.6f, %.6f, %.6f), "
        "gyro_scale=%.6f, mag_offset=(%.6f, %.6f, %.6f), mag_scale=%.6f",
        configurations_.accel_offset_x,
        configurations_.accel_offset_y,
        configurations_.accel_offset_z,
        configurations_.accel_scale,
        configurations_.gyro_offset_x,
        configurations_.gyro_offset_y,
        configurations_.gyro_offset_z,
        configurations_.gyro_scale,
        configurations_.mag_offset_x,
        configurations_.mag_offset_y,
        configurations_.mag_offset_z,
        configurations_.mag_scale);
      RCLCPP_INFO(
        this->get_logger(),
        "Mag soft-iron matrix=[[%.6f, %.6f, %.6f], [%.6f, %.6f, %.6f], [%.6f, %.6f, %.6f]]",
        configurations_.mag_soft_iron_matrix[0][0],
        configurations_.mag_soft_iron_matrix[0][1],
        configurations_.mag_soft_iron_matrix[0][2],
        configurations_.mag_soft_iron_matrix[1][0],
        configurations_.mag_soft_iron_matrix[1][1],
        configurations_.mag_soft_iron_matrix[1][2],
        configurations_.mag_soft_iron_matrix[2][0],
        configurations_.mag_soft_iron_matrix[2][1],
        configurations_.mag_soft_iron_matrix[2][2]);
    });
    configured = true;
}

ImuDataNode::~ImuDataNode() {
  // Destructor implementation (if needed)
}

void ImuDataNode::sensorDataCallback(const robot_interfaces::msg::SensorData::SharedPtr msg) {
  if(!configured) {
    RCLCPP_WARN(this->get_logger(), "IMU data received before configurations were set; ignoring data");
    return;
  }

  double accel_x = ((double)msg->accel.x - configurations_.accel_offset_x) / configurations_.accel_scale;
  double accel_y = ((double)msg->accel.y - configurations_.accel_offset_y) / configurations_.accel_scale;
  double accel_z = ((double)msg->accel.z - configurations_.accel_offset_z) / configurations_.accel_scale;

  double gyro_x = ((double)msg->gyro.x - configurations_.gyro_offset_x) / configurations_.gyro_scale;
  double gyro_y = ((double)msg->gyro.y - configurations_.gyro_offset_y) / configurations_.gyro_scale;
  double gyro_z = ((double)msg->gyro.z - configurations_.gyro_offset_z) / configurations_.gyro_scale;

  double mdx = ((double)msg->mag.x - configurations_.mag_offset_x)  / configurations_.mag_scale;
  double mdy = ((double)msg->mag.y - configurations_.mag_offset_y)  / configurations_.mag_scale;
  double mdz = ((double)msg->mag.z - configurations_.mag_offset_z)  / configurations_.mag_scale;

  double mag_x = configurations_.mag_soft_iron_matrix[0][0] * mdx +
                 configurations_.mag_soft_iron_matrix[0][1] * mdy +
                 configurations_.mag_soft_iron_matrix[0][2] * mdz;
  double mag_y = configurations_.mag_soft_iron_matrix[1][0] * mdx +
                 configurations_.mag_soft_iron_matrix[1][1] * mdy +
                 configurations_.mag_soft_iron_matrix[1][2] * mdz;
  double mag_z = configurations_.mag_soft_iron_matrix[2][0] * mdx +
                 configurations_.mag_soft_iron_matrix[2][1] * mdy +
                 configurations_.mag_soft_iron_matrix[2][2] * mdz;

  double roll = atan2(accel_y, accel_z);
  double pitch = atan2(-accel_x, sqrt(accel_y * accel_y + accel_z * accel_z));
  double yaw = atan2(mag_y, mag_x);
  if(yaw < 0) {
    yaw += 2 * M_PI;
  }
  // rol pitch and yaw are in radians, you can convert them to degrees if needed
  RCLCPP_INFO(this->get_logger(), "IMU data: roll=%.6f, pitch=%.6f, yaw=%.6f", roll, pitch, yaw);
  auto imuDataMsg = robot_interfaces::msg::ImuData();
  imuDataMsg.timestamp = msg->timestamp;
  imuDataMsg.accel.x = accel_x;
  imuDataMsg.accel.y = accel_y;
  imuDataMsg.accel.z = accel_z;
  imuDataMsg.gyro.x = gyro_x;
  imuDataMsg.gyro.y = gyro_y;
  imuDataMsg.gyro.z = gyro_z;
  imuDataMsg.mag.x = mag_x;
  imuDataMsg.mag.y = mag_y;
  imuDataMsg.mag.z = mag_z;
  for (std::size_t row = 0; row < 3; ++row) {
    for (std::size_t column = 0; column < 3; ++column) {
      imuDataMsg.mag_covariance[row * 3 + column] =
        configurations_.mag_measurement_covariance[row][column];
    }
  }
  publisher_->publish(imuDataMsg);
}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ImuDataNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}