#include "data_base.hpp"
#include "rclcpp/rclcpp.hpp"

#include <array>
#include <cmath>
#include <cstddef>

namespace {

using Vector3 = std::array<double, 3>;
using Matrix3 = std::array<std::array<double, 3>, 3>;

class CovarianceAccumulator {
public:
    void add(const Vector3& sample) {
        // Welford's algorithm avoids subtracting two large nearly equal sums.
        ++count_;
        Vector3 delta{};
        Vector3 deltaAfterUpdate{};
        for (std::size_t axis = 0; axis < 3; ++axis) {
            delta[axis] = sample[axis] - mean_[axis];
            mean_[axis] += delta[axis] / static_cast<double>(count_);
            deltaAfterUpdate[axis] = sample[axis] - mean_[axis];
        }
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 3; ++column) {
                sumProducts_[row][column] += delta[row] * deltaAfterUpdate[column];
            }
        }
    }

    bool getCovariance(Matrix3& covariance) const {
        if (count_ < 2) {
            return false;
        }
        for (std::size_t row = 0; row < 3; ++row) {
            for (std::size_t column = 0; column < 3; ++column) {
                covariance[row][column] =
                    sumProducts_[row][column] / static_cast<double>(count_ - 1);
            }
        }
        return true;
    }

private:
    std::size_t count_{0};
    Vector3 mean_{};
    Matrix3 sumProducts_{};
};

Matrix3 scaleCovariance(const Matrix3& covariance, double scale) {
    Matrix3 scaled{};
    const double varianceScale = scale * scale;
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            scaled[row][column] = covariance[row][column] / varianceScale;
        }
    }
    return scaled;
}

Matrix3 transformCovariance(const Matrix3& covariance, const Matrix3& transform) {
    Matrix3 transformed{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            for (std::size_t left = 0; left < 3; ++left) {
                for (std::size_t right = 0; right < 3; ++right) {
                    transformed[row][column] +=
                        transform[row][left] * covariance[left][right] *
                        transform[column][right];
                }
            }
        }
    }
    return transformed;
}

}  // namespace

Database::Database() {}

Database::~Database() {
    /*if (db) {
        sqlite3_close(db);
    }*/
}

bool Database::connectDatabase(const std::string& dbPath) {
    int rc = sqlite3_open(dbPath.c_str(), &this->db);
    if (rc) {
        RCLCPP_ERROR(rclcpp::get_logger("Database"), "Can't open database: %s", sqlite3_errmsg(this->db));
        sqlite3_close(this->db);
        this->db = nullptr;
        return false;
    }
    return true;
}

bool Database::getImuConfigurations(robot_models::configurations& config) {
    const char* sql =
        "SELECT accel_offset_x, accel_offset_y, accel_offset_z, accel_scale, "
        "gyro_offset_x, gyro_offset_y, gyro_offset_z, gyro_scale, "
        "mag_offset_x, mag_offset_y, mag_offset_z, mag_scale, "
        "mag_soft_iron_00, mag_soft_iron_01, mag_soft_iron_02, "
        "mag_soft_iron_10, mag_soft_iron_11, mag_soft_iron_12, "
        "mag_soft_iron_20, mag_soft_iron_21, mag_soft_iron_22 "
        "FROM configurations WHERE id = 1;";
    sqlite3_stmt* statement = nullptr;
    if (sqlite3_prepare_v2(db, sql, -1, &statement, nullptr) != SQLITE_OK) {
        RCLCPP_ERROR(
            rclcpp::get_logger("Database"), "Failed to query IMU configurations: %s",
            sqlite3_errmsg(db));
        return false;
    }

    const int result = sqlite3_step(statement);
    if (result != SQLITE_ROW) {
        RCLCPP_ERROR(
            rclcpp::get_logger("Database"), "No IMU configuration found: %s",
            result == SQLITE_DONE ? "run create_db.py to initialize the database" :
            sqlite3_errmsg(db));
        sqlite3_finalize(statement);
        return false;
    }

    config.accel_offset_x = sqlite3_column_double(statement, 0);
    config.accel_offset_y = sqlite3_column_double(statement, 1);
    config.accel_offset_z = sqlite3_column_double(statement, 2);
    config.accel_scale = sqlite3_column_double(statement, 3);
    config.gyro_offset_x = sqlite3_column_double(statement, 4);
    config.gyro_offset_y = sqlite3_column_double(statement, 5);
    config.gyro_offset_z = sqlite3_column_double(statement, 6);
    config.gyro_scale = sqlite3_column_double(statement, 7);
    config.mag_offset_x = sqlite3_column_double(statement, 8);
    config.mag_offset_y = sqlite3_column_double(statement, 9);
    config.mag_offset_z = sqlite3_column_double(statement, 10);
    config.mag_scale = sqlite3_column_double(statement, 11);
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            config.mag_soft_iron_matrix[row][column] =
                sqlite3_column_double(statement, 12 + row * 3 + column);
        }
    }
    sqlite3_finalize(statement);

    if (!std::isfinite(config.accel_scale) || config.accel_scale == 0.0 ||
        !std::isfinite(config.gyro_scale) || config.gyro_scale == 0.0 ||
        !std::isfinite(config.mag_scale) || config.mag_scale == 0.0) {
        RCLCPP_ERROR(
            rclcpp::get_logger("Database"),
            "IMU scale values in configurations must be finite and non-zero");
        return false;
    }

    const char* covarianceSql =
        "SELECT accel_x, accel_y, accel_z, gyro_x, gyro_y, gyro_z, "
        "mag_x, mag_y, mag_z FROM imu "
        "WHERE accel_x IS NOT NULL AND accel_y IS NOT NULL AND accel_z IS NOT NULL "
        "AND gyro_x IS NOT NULL AND gyro_y IS NOT NULL AND gyro_z IS NOT NULL "
        "AND mag_x IS NOT NULL AND mag_y IS NOT NULL AND mag_z IS NOT NULL;";
    if (sqlite3_prepare_v2(db, covarianceSql, -1, &statement, nullptr) != SQLITE_OK) {
        RCLCPP_ERROR(
            rclcpp::get_logger("Database"), "Failed to query IMU samples: %s",
            sqlite3_errmsg(db));
        return false;
    }

    CovarianceAccumulator accelAccumulator;
    CovarianceAccumulator gyroAccumulator;
    CovarianceAccumulator magAccumulator;
    int stepResult = SQLITE_OK;
    while ((stepResult = sqlite3_step(statement)) == SQLITE_ROW) {
        accelAccumulator.add({
            sqlite3_column_double(statement, 0),
            sqlite3_column_double(statement, 1),
            sqlite3_column_double(statement, 2)});
        gyroAccumulator.add({
            sqlite3_column_double(statement, 3),
            sqlite3_column_double(statement, 4),
            sqlite3_column_double(statement, 5)});
        magAccumulator.add({
            sqlite3_column_double(statement, 6),
            sqlite3_column_double(statement, 7),
            sqlite3_column_double(statement, 8)});
    }
    sqlite3_finalize(statement);
    if (stepResult != SQLITE_DONE) {
        RCLCPP_ERROR(
            rclcpp::get_logger("Database"), "Failed while reading IMU samples: %s",
            sqlite3_errmsg(db));
        return false;
    }

    Matrix3 accelRawCovariance{};
    Matrix3 gyroRawCovariance{};
    Matrix3 magRawCovariance{};
    if (!accelAccumulator.getCovariance(accelRawCovariance) ||
        !gyroAccumulator.getCovariance(gyroRawCovariance) ||
        !magAccumulator.getCovariance(magRawCovariance)) {
        RCLCPP_WARN(
            rclcpp::get_logger("Database"),
            "At least two complete IMU samples are required to calculate covariance");
        return false;
    }

    config.accel_measurement_covariance =
        scaleCovariance(accelRawCovariance, config.accel_scale);
    config.gyro_measurement_covariance =
        scaleCovariance(gyroRawCovariance, config.gyro_scale);

    Matrix3 magTransform{};
    for (std::size_t row = 0; row < 3; ++row) {
        for (std::size_t column = 0; column < 3; ++column) {
            magTransform[row][column] =
                config.mag_soft_iron_matrix[row][column] / config.mag_scale;
        }
    }
    config.orientation_measurement_covariance =
        transformCovariance(magRawCovariance, magTransform);

    return true;
}

void Database::insertImuData(const robot_models::imu& imuData) {
    const char* sql = "INSERT INTO imu "
        "(timestamp_sec, timestamp_nanosec, accel_x, accel_y, accel_z, "
        "gyro_x, gyro_y, gyro_z, mag_x, mag_y, mag_z) "
        "VALUES (?, ?, ?, ?, ?, ?, ?, ?, ?, ?, ?);";
    sqlite3_stmt* statement = nullptr;
    if (sqlite3_prepare_v2(db, sql, -1, &statement, nullptr) != SQLITE_OK) {
        return;
    }
    sqlite3_bind_int64(statement, 1, imuData.timestamp_value.sec);
    sqlite3_bind_int64(statement, 2, imuData.timestamp_value.nanosec);
    sqlite3_bind_int(statement, 3, imuData.accel_x);
    sqlite3_bind_int(statement, 4, imuData.accel_y);
    sqlite3_bind_int(statement, 5, imuData.accel_z);
    sqlite3_bind_int(statement, 6, imuData.gyro_x);
    sqlite3_bind_int(statement, 7, imuData.gyro_y);
    sqlite3_bind_int(statement, 8, imuData.gyro_z);
    sqlite3_bind_int(statement, 9, imuData.mag_x);
    sqlite3_bind_int(statement, 10, imuData.mag_y);
    sqlite3_bind_int(statement, 11, imuData.mag_z);
    RCLCPP_INFO(
        rclcpp::get_logger("Database"),
        "Saving IMU: timestamp=%u.%09u accel=(%u, %u, %u) gyro=(%u, %u, %u) mag=(%u, %u, %u)",
        imuData.timestamp_value.sec,
        imuData.timestamp_value.nanosec,
        imuData.accel_x,
        imuData.accel_y,
        imuData.accel_z,
        imuData.gyro_x,
        imuData.gyro_y,
        imuData.gyro_z,
        imuData.mag_x,
        imuData.mag_y,
        imuData.mag_z);
    sqlite3_step(statement);
    sqlite3_finalize(statement);
}

void Database::insertOdometryData(const robot_models::odometry& odometryData) {
    const char* sql = "INSERT INTO odometry "
        "(timestamp_sec, timestamp_nanosec, velocity_left, velocity_right) "
        "VALUES (?, ?, ?, ?);";
    sqlite3_stmt* statement = nullptr;
    if (sqlite3_prepare_v2(db, sql, -1, &statement, nullptr) != SQLITE_OK) {
        return;
    }
    sqlite3_bind_int64(statement, 1, odometryData.timestamp_value.sec);
    sqlite3_bind_int64(statement, 2, odometryData.timestamp_value.nanosec);
    sqlite3_bind_int(statement, 3, odometryData.velocity_left);
    sqlite3_bind_int(statement, 4, odometryData.velocity_right);
    RCLCPP_INFO(
        rclcpp::get_logger("Database"),
        "Saving odometry: timestamp=%u.%09u velocity_left=%d velocity_right=%d",
        odometryData.timestamp_value.sec,
        odometryData.timestamp_value.nanosec,
        odometryData.velocity_left,
        odometryData.velocity_right);
    sqlite3_step(statement);
    sqlite3_finalize(statement);
}

void Database::insertBatteryData(const robot_models::battery& batteryData) {
    const char* sql = "INSERT INTO system "
        "(timestamp_sec, timestamp_nanosec, temperature, battery_voltage) "
        "VALUES (?, ?, ?, ?);";
    sqlite3_stmt* statement = nullptr;
    if (sqlite3_prepare_v2(db, sql, -1, &statement, nullptr) != SQLITE_OK) {
        return;
    }
    sqlite3_bind_int64(statement, 1, batteryData.timestamp_value.sec);
    sqlite3_bind_int64(statement, 2, batteryData.timestamp_value.nanosec);
    sqlite3_bind_int(statement, 3, batteryData.temperature);
    sqlite3_bind_int(statement, 4, batteryData.voltage);
    RCLCPP_INFO(
        rclcpp::get_logger("Database"),
        "Saving battery: timestamp=%u.%09u temperature=%u voltage=%u",
        batteryData.timestamp_value.sec,
        batteryData.timestamp_value.nanosec,
        batteryData.temperature,
        batteryData.voltage);
    sqlite3_step(statement);
    sqlite3_finalize(statement);
}
