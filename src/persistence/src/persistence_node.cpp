#include "persistence_node.hpp"

PersistenceNode::PersistenceNode() : Node("persistence_node"), running_(true) {
    db = std::make_unique<Database>();
    if (!db->connectDatabase("robot_data.db")) {
        throw std::runtime_error("Failed to connect to robot_data.db");
    }
    imuConfigurationsService_ = this->create_service<robot_interfaces::srv::GetImuConfigurations>(
        "get_imu_configurations",
        std::bind(
            &PersistenceNode::getImuConfigurations, this,
            std::placeholders::_1, std::placeholders::_2));
    subscription_ = this->create_subscription<robot_interfaces::msg::SensorData>(
        "sensor_data", 10,
        std::bind(&PersistenceNode::sensorDataCallback, this, std::placeholders::_1));
    worker_ = std::thread(&PersistenceNode::databaseWorker, this);
}

void PersistenceNode::getImuConfigurations(
    const std::shared_ptr<robot_interfaces::srv::GetImuConfigurations::Request> request,
    std::shared_ptr<robot_interfaces::srv::GetImuConfigurations::Response> response) {
    (void)request;
    robot_models::configurations configurations{};
    {
        std::lock_guard<std::mutex> lock(databaseMutex_);
        if (!db->getImuConfigurations(configurations)) {
            response->success = false;
            response->message =
                "IMU configurations or covariance unavailable; initialize the database "
                "and record at least two complete IMU samples";
            return;
        }
    }

    response->success = true;
    response->message = "IMU configurations and covariances loaded from robot_data.db";
    response->accel_offset_x = configurations.accel_offset_x;
    response->accel_offset_y = configurations.accel_offset_y;
    response->accel_offset_z = configurations.accel_offset_z;
    response->accel_scale = configurations.accel_scale;
    response->gyro_offset_x = configurations.gyro_offset_x;
    response->gyro_offset_y = configurations.gyro_offset_y;
    response->gyro_offset_z = configurations.gyro_offset_z;
    response->gyro_scale = configurations.gyro_scale;
    response->mag_offset_x = configurations.mag_offset_x;
    response->mag_offset_y = configurations.mag_offset_y;
    response->mag_offset_z = configurations.mag_offset_z;
    response->mag_scale = configurations.mag_scale;
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            response->accel_measurement_covariance[row * 3 + column] =
                configurations.accel_measurement_covariance[row][column];
            response->gyro_measurement_covariance[row * 3 + column] =
                configurations.gyro_measurement_covariance[row][column];
            response->mag_soft_iron_matrix[row * 3 + column] =
                configurations.mag_soft_iron_matrix[row][column];
            response->orientation_measurement_covariance[row * 3 + column] =
                configurations.orientation_measurement_covariance[row][column];
        }
    }
}

PersistenceNode::~PersistenceNode() {
    running_ = false;
    condition_.notify_one();
    if (worker_.joinable()) {
        worker_.join();
    }
}

void PersistenceNode::sensorDataCallback(const robot_interfaces::msg::SensorData::SharedPtr msg) {
    robot_models::sensor_data sensorData;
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
    sensorData.battery_data.timestamp_value = {static_cast<uint32_t>(msg->timestamp.sec), msg->timestamp.nanosec};
    sensorData.battery_data.voltage = msg->battery_voltage;
    sensorData.battery_data.temperature = msg->temperature;
    {
        std::lock_guard<std::mutex> lock(mutex_);
        dataQueue.push(sensorData);
    }
    condition_.notify_one();
}

void PersistenceNode::databaseWorker() {
    while (running_) {
        std::unique_lock<std::mutex> lock(mutex_);
        condition_.wait(lock, [this] {
            return !dataQueue.empty() || !running_;
        });
        if (!running_ && dataQueue.empty()) {
            break;
        }
        auto data = dataQueue.front();
        dataQueue.pop();
        lock.unlock();
        {
            std::lock_guard<std::mutex> databaseLock(databaseMutex_);
            db->insertImuData(data.imu_data);
            db->insertOdometryData(data.odometry_data);
            db->insertBatteryData(data.battery_data);
        }
    }
}

int main(int argc, char* argv[]) {
    rclcpp::init(argc, argv);
    try {
        auto node = std::make_shared<PersistenceNode>();
        rclcpp::spin(node);
    } catch (const std::exception& error) {
        RCLCPP_FATAL(rclcpp::get_logger("persistence_node"), "%s", error.what());
        rclcpp::shutdown();
        return 1;
    }
    rclcpp::shutdown();
    return 0;
}