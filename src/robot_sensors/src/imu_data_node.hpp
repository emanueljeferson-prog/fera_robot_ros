#pragma once
#include "rclcpp/rclcpp.hpp"
#include "robot_models/configurations.hpp"
#include "robot_interfaces/msg/sensor_data.hpp"

class ImuDataNode: public rclcpp::Node {
public:
  ImuDataNode();
  ~ImuDataNode();
  void sensorDataCallback(const robot_interfaces::msg::SensorData::SharedPtr msg);
private:
  rclcpp::Subscription<robot_interfaces::msg::SensorData>::SharedPtr subscription_;
  robot_models::configurations configurations_;
};
