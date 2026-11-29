#include "imu_data_node.hpp"

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <cmath>
#include <stdexcept>
#include <string>
#include <yaml-cpp/yaml.h>

namespace {

double readFiniteDouble(const YAML::Node & value_node, const std::string & name) {
  const double value = value_node.as<double>();
  if (!std::isfinite(value)) {
    throw std::runtime_error("Configuration value must be finite: " + name);
  }
  return value;
}

robot_models::configurations loadConfigurations(const std::string & path) {
  const YAML::Node values = YAML::LoadFile(path);
  if (!values.IsMap()) {
    throw std::runtime_error("Configuration file must contain a YAML map");
  }

  robot_models::configurations config{};
  config.accel_offset_x = readFiniteDouble(values["accel_offset_x"], "accel_offset_x");
  config.accel_offset_y = readFiniteDouble(values["accel_offset_y"], "accel_offset_y");
  config.accel_offset_z = readFiniteDouble(values["accel_offset_z"], "accel_offset_z");
  config.gyro_offset_x = readFiniteDouble(values["gyro_offset_x"], "gyro_offset_x");
  config.gyro_offset_y = readFiniteDouble(values["gyro_offset_y"], "gyro_offset_y");
  config.gyro_offset_z = readFiniteDouble(values["gyro_offset_z"], "gyro_offset_z");
  config.mag_offset_x = readFiniteDouble(values["mag_offset_x"], "mag_offset_x");
  config.mag_offset_y = readFiniteDouble(values["mag_offset_y"], "mag_offset_y");
  config.mag_offset_z = readFiniteDouble(values["mag_offset_z"], "mag_offset_z");
  config.accel_scale = readFiniteDouble(values["accel_scale"], "accel_scale");
  config.gyro_scale = readFiniteDouble(values["gyro_scale"], "gyro_scale");
  config.mag_scale = readFiniteDouble(values["mag_scale"], "mag_scale");
  config.gnss_reference_lat =
    readFiniteDouble(values["gnss_reference_lat"], "gnss_reference_lat");
  config.gnss_reference_lon =
    readFiniteDouble(values["gnss_reference_lon"], "gnss_reference_lon");
  config.gnss_reference_alt =
    readFiniteDouble(values["gnss_reference_alt"], "gnss_reference_alt");
  config.semi_major_axis =
    readFiniteDouble(values["semi_major_axis"], "semi_major_axis");
  config.semi_minor_axis =
    readFiniteDouble(values["semi_minor_axis"], "semi_minor_axis");
  config.eccentricity = readFiniteDouble(values["eccentricity"], "eccentricity");
  config.flattening = readFiniteDouble(values["flattening"], "flattening");
  config.gravity = readFiniteDouble(values["gravity"], "gravity");
  config.magnetic_declination =
    readFiniteDouble(values["magnetic_declination"], "magnetic_declination");
  config.magnetic_inclination =
    readFiniteDouble(values["magnetic_inclination"], "magnetic_inclination");
  config.magnetic_field_strength =
    readFiniteDouble(values["magnetic_field_strength"], "magnetic_field_strength");
  config.scale_factor_encoder_right =
    readFiniteDouble(values["scale_factor_encoder_right"], "scale_factor_encoder_right");
  config.scale_factor_encoder_left =
    readFiniteDouble(values["scale_factor_encoder_left"], "scale_factor_encoder_left");

  if (config.accel_scale == 0.0 || config.gyro_scale == 0.0 || config.mag_scale == 0.0) {
    throw std::runtime_error("Configuration scales must not be zero");
  }

  const YAML::Node matrix = values["mag_soft_iron_matrix"];
  if (matrix) {
    if (!matrix.IsSequence() || matrix.size() != 3) {
      throw std::runtime_error("mag_soft_iron_matrix must be a 3x3 matrix");
    }
    for (std::size_t row = 0; row < 3; ++row) {
      if (!matrix[row].IsSequence() || matrix[row].size() != 3) {
        throw std::runtime_error("mag_soft_iron_matrix must be a 3x3 matrix");
      }
      for (std::size_t column = 0; column < 3; ++column) {
        config.mag_soft_iron_matrix[row][column] =
          readFiniteDouble(
            matrix[row][column],
            "mag_soft_iron_matrix[" + std::to_string(row) + "][" +
              std::to_string(column) + "]");
      }
    }
  } else {
    config.mag_soft_iron_matrix = {{
      {{1.0 / config.mag_scale, 0.0, 0.0}},
      {{0.0, 1.0 / config.mag_scale, 0.0}},
      {{0.0, 0.0, 1.0 / config.mag_scale}}
    }};
  }
  return config;
}

}  // namespace

ImuDataNode::ImuDataNode(): Node("imu_data_node") {
  const std::string default_config_path =
    ament_index_cpp::get_package_share_directory("robot_sensors") + "/configurations.yaml";
  const std::string config_path =
    this->declare_parameter<std::string>("configurations_file", default_config_path);
  try {
    configurations_ = loadConfigurations(config_path);
  } catch (const std::exception & error) {
    RCLCPP_FATAL(
      this->get_logger(), "Failed to load configurations from '%s': %s",
      config_path.c_str(), error.what());
    throw;
  }
  RCLCPP_INFO(this->get_logger(), "Configurations loaded from '%s'", config_path.c_str());

  subscription_ = this->create_subscription<robot_interfaces::msg::SensorData>(
    "sensor_data", 10, std::bind(&ImuDataNode::sensorDataCallback, this, std::placeholders::_1));
}

ImuDataNode::~ImuDataNode() {
  // Destructor implementation (if needed)
}

void ImuDataNode::sensorDataCallback(const robot_interfaces::msg::SensorData::SharedPtr msg) {
  // Process the received sensor data message
  RCLCPP_INFO(this->get_logger(), "Received sensor data: timestamp=%u.%u, accel=(%u, %u, %u), gyro=(%u, %u, %u), mag=(%u, %u, %u)",
              msg->timestamp.sec, msg->timestamp.nanosec,
              msg->accel.x, msg->accel.y, msg->accel.z,
              msg->gyro.x, msg->gyro.y, msg->gyro.z,
              msg->mag.x, msg->mag.y, msg->mag.z);

}

int main(int argc, char ** argv)
{
    rclcpp::init(argc, argv);
    auto node = std::make_shared<ImuDataNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}