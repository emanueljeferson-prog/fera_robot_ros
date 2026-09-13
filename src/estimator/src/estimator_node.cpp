#include "estimator_node.hpp"
#include <yaml-cpp/yaml.h>

EstimatorNode::EstimatorNode() : Node("estimator_node") {
    const auto configuration_file = this->declare_parameter<std::string>(
        "configurations_file", "configurations.yaml");
    configuration_received_ = loadConfigurations(configuration_file);

    subscription_sensor_data_ = this->create_subscription<robot_interfaces::msg::SensorData>(
        "sensor_data", 10,
        std::bind(&EstimatorNode::sensorDataCallback, this, std::placeholders::_1));
}

EstimatorNode::~EstimatorNode() {}

void EstimatorNode::sensorDataCallback(const robot_interfaces::msg::SensorData::SharedPtr msg) {
    sensorData.imu_data.timestamp_value = {static_cast<uint32_t>(msg->timestamp.sec), msg->timestamp.nanosec};
    sensorData.imu_data.accel_x = msg->accel.x;
    sensorData.imu_data.accel_y = msg->accel.y;
    sensorData.imu_data.accel_z = msg->accel.z;
    sensorData.imu_data.gyro_x = msg->gyro.x;
    sensorData.imu_data.gyro_y = msg->gyro.y;
    sensorData.imu_data.gyro_z = msg->gyro.z;
    sensorData.imu_data.mag_x = msg->mag.x;
    sensorData.imu_data.mag_y = msg->mag.y;
    sensorData.imu_data.mag_z = msg->mag.z;
    sensorData.odometry_data.timestamp_value = {static_cast<uint32_t>(msg->timestamp.sec), msg->timestamp.nanosec};
    sensorData.odometry_data.velocity_left = msg->motor_speed_left;
    sensorData.odometry_data.velocity_right = msg->motor_speed_right;
    processSensorData();
}

bool EstimatorNode::loadConfigurations(const std::string& configuration_file) {
    try {
        const auto yaml = YAML::LoadFile(configuration_file);
        auto read = [&yaml](const char* name) {
            const auto value = yaml[name];
            if (!value) {
                throw std::runtime_error(std::string("Campo ausente: ") + name);
            }
            return value.as<double>();
        };

        auto& config = sensorData.configuration_data;
        config.accel_offset_x = read("accel_offset_x");
        config.accel_offset_y = read("accel_offset_y");
        config.accel_offset_z = read("accel_offset_z");
        config.gyro_offset_x = read("gyro_offset_x");
        config.gyro_offset_y = read("gyro_offset_y");
        config.gyro_offset_z = read("gyro_offset_z");
        config.mag_offset_x = read("mag_offset_x");
        config.mag_offset_y = read("mag_offset_y");
        config.mag_offset_z = read("mag_offset_z");
        config.accel_scale = read("accel_scale");
        config.gyro_scale = read("gyro_scale");
        config.mag_scale = read("mag_scale");
        config.gnss_reference_lat = read("gnss_reference_lat");
        config.gnss_reference_lon = read("gnss_reference_lon");
        config.gnss_reference_alt = read("gnss_reference_alt");
        config.semi_major_axis = read("semi_major_axis");
        config.semi_minor_axis = read("semi_minor_axis");
        config.eccentricity = read("eccentricity");
        config.flattening = read("flattening");
        config.gravity = read("gravity");
        config.magnetic_declination = read("magnetic_declination");
        config.magnetic_inclination = read("magnetic_inclination");
        config.magnetic_field_strength = read("magnetic_field_strength");
        config.scale_factor_encoder_right = read("scale_factor_encoder_right");
        config.scale_factor_encoder_left = read("scale_factor_encoder_left");
        RCLCPP_INFO(this->get_logger(), "Configuracoes carregadas de %s", configuration_file.c_str());
        return true;
    } catch (const YAML::Exception& error) {
        RCLCPP_ERROR(this->get_logger(), "Falha ao carregar %s: %s", configuration_file.c_str(), error.what());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(this->get_logger(), "Configuracao invalida em %s: %s", configuration_file.c_str(), error.what());
    }
    return false;
}

void EstimatorNode::processSensorData() {
    if (!configuration_received_) {
        RCLCPP_WARN_THROTTLE(
            this->get_logger(), *this->get_clock(), 5000,
            "Configuracoes nao foram carregadas; processamento interrompido");
        return;
    }
    float accel_x = (static_cast<float>(sensorData.imu_data.accel_x) - sensorData.configuration_data.accel_offset_x) / sensorData.configuration_data.accel_scale;
    float accel_y = (static_cast<float>(sensorData.imu_data.accel_y) - sensorData.configuration_data.accel_offset_y) / sensorData.configuration_data.accel_scale;
    float accel_z = (static_cast<float>(sensorData.imu_data.accel_z) - sensorData.configuration_data.accel_offset_z) / sensorData.configuration_data.accel_scale;
    float gyro_x = (static_cast<float>(sensorData.imu_data.gyro_x) - sensorData.configuration_data.gyro_offset_x) / sensorData.configuration_data.gyro_scale;
    float gyro_y = (static_cast<float>(sensorData.imu_data.gyro_y) - sensorData.configuration_data.gyro_offset_y) / sensorData.configuration_data.gyro_scale;
    float gyro_z = (static_cast<float>(sensorData.imu_data.gyro_z) - sensorData.configuration_data.gyro_offset_z) / sensorData.configuration_data.gyro_scale;
    float mag_x = (static_cast<float>(sensorData.imu_data.mag_x) - sensorData.configuration_data.mag_offset_x) / sensorData.configuration_data.mag_scale;
    float mag_y = (static_cast<float>(sensorData.imu_data.mag_y) - sensorData.configuration_data.mag_offset_y) / sensorData.configuration_data.mag_scale;
    float mag_z = (static_cast<float>(sensorData.imu_data.mag_z) - sensorData.configuration_data.mag_offset_z) / sensorData.configuration_data.mag_scale;
    RCLCPP_INFO(
        rclcpp::get_logger("EstimatorNode"),
        "Processed Sensor Data: Accel=(%.2f, %.2f, %.2f), Gyro=(%.2f, %.2f, %.2f), Mag=(%.2f, %.2f, %.2f)",
        accel_x, accel_y, accel_z,
        gyro_x, gyro_y, gyro_z,
        mag_x, mag_y, mag_z
    );
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    auto node = std::make_shared<EstimatorNode>();
    rclcpp::spin(node);
    rclcpp::shutdown();
    return 0;
}