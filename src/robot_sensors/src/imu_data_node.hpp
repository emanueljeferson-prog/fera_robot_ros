#pragma once
#include "rclcpp/rclcpp.hpp"
#include "robot_models/configurations.hpp"
#include "robot_interfaces/msg/sensor_data.hpp"
#include "robot_interfaces/msg/imu_data.hpp"
#include "robot_interfaces/srv/get_imu_configurations.hpp"

class ImuDataNode: public rclcpp::Node {
public:
  ImuDataNode();
  ~ImuDataNode();
  void sensorDataCallback(const robot_interfaces::msg::SensorData::SharedPtr msg);
private:
  bool configured;
  void requestImuConfigurations();
  void publishImuData();
  rclcpp::Subscription<robot_interfaces::msg::SensorData>::SharedPtr subscription_;
  rclcpp::Publisher<robot_interfaces::msg::ImuData>::SharedPtr publisher_;
  rclcpp::Client<robot_interfaces::srv::GetImuConfigurations>::SharedPtr imuConfigurationsClient_;
  rclcpp::TimerBase::SharedPtr configurationRequestTimer_;
  rclcpp::TimerBase::SharedPtr imuPublicationTimer_;
  robot_interfaces::msg::SensorData::SharedPtr latestSensorData_;
  bool hasNewSensorData_{false};
  robot_models::configurations configurations_{};
};
