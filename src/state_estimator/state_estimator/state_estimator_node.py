from dataclasses import dataclass
import math
from pathlib import Path
from typing import Any

import rclpy
from rclpy.node import Node
from robot_interfaces.msg import SensorData
import yaml


CONFIGURATION_FIELDS = (
    "accel_offset_x",
    "accel_offset_y",
    "accel_offset_z",
    "gyro_offset_x",
    "gyro_offset_y",
    "gyro_offset_z",
    "mag_offset_x",
    "mag_offset_y",
    "mag_offset_z",
    "accel_scale",
    "gyro_scale",
    "mag_soft_iron_matrix",
    "gnss_reference_lat",
    "gnss_reference_lon",
    "gnss_reference_alt",
    "semi_major_axis",
    "semi_minor_axis",
    "eccentricity",
    "flattening",
    "gravity",
    "magnetic_declination",
    "magnetic_inclination",
    "magnetic_field_strength",
    "scale_factor_encoder_right",
    "scale_factor_encoder_left",
)


@dataclass(frozen=True)
class SensorDataSample:
    timestamp_sec: int
    timestamp_nanosec: int
    accel: tuple[int, int, int]
    gyro: tuple[int, int, int]
    mag: tuple[int, int, int]
    motor_speed_left: int
    motor_speed_right: int
    temperature: int
    battery_voltage: int
    battery_percentage: int
    address: int


@dataclass(frozen=True)
class CalibratedSensorData:
    accel: tuple[float, float, float]
    gyro: tuple[float, float, float]
    mag: tuple[float, float, float]


@dataclass(frozen=True)
class LoadedConfigurations:
    values: dict[str, float]
    mag_soft_iron_matrix: tuple[tuple[float, float, float], ...]


def load_configurations(configuration_file: str) -> LoadedConfigurations:
    path = Path(configuration_file)
    with path.open(encoding="utf-8") as configuration_stream:
        configuration: Any = yaml.safe_load(configuration_stream)

    if not isinstance(configuration, dict):
        raise ValueError("O arquivo deve conter um mapa YAML de configuracoes")

    values: dict[str, float] = {}
    for name in CONFIGURATION_FIELDS:
        value = configuration.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"Campo ausente ou invalido: {name}")
        numeric_value = float(value)
        if not math.isfinite(numeric_value):
            raise ValueError(f"Valor nao finito para o campo: {name}")
        values[name] = numeric_value

    for scale_name in ("accel_scale", "gyro_scale", "mag_scale"):
        if values[scale_name] == 0.0:
            raise ValueError(f"O campo {scale_name} nao pode ser zero")

    raw_matrix = configuration.get("mag_soft_iron_matrix")
    if raw_matrix is None:
        matrix = (
            (1.0 / values["mag_scale"], 0.0, 0.0),
            (0.0, 1.0 / values["mag_scale"], 0.0),
            (0.0, 0.0, 1.0 / values["mag_scale"]),
        )
    else:
        if not isinstance(raw_matrix, list) or len(raw_matrix) != 3:
            raise ValueError("mag_soft_iron_matrix deve ser uma matriz 3x3")
        parsed_rows: list[tuple[float, float, float]] = []
        for row in raw_matrix:
            if not isinstance(row, list) or len(row) != 3:
                raise ValueError("mag_soft_iron_matrix deve ser uma matriz 3x3")
            if any(
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
                for value in row
            ):
                raise ValueError(
                    "mag_soft_iron_matrix deve conter somente numeros finitos"
                )
            parsed_rows.append(tuple(float(value) for value in row))
        matrix = tuple(parsed_rows)

    return LoadedConfigurations(values=values, mag_soft_iron_matrix=matrix)


class StateEstimatorNode(Node):
    def __init__(self) -> None:
        super().__init__("state_estimator")
        configuration_file = self.declare_parameter(
            "configurations_file", "configurations.yaml"
        ).value
        self.configurations: LoadedConfigurations | None = None
        self.sensor_data: SensorDataSample | None = None
        self.calibrated_sensor_data: CalibratedSensorData | None = None
        self._configuration_warning_sent = False

        try:
            self.configurations = load_configurations(configuration_file)
            self.get_logger().info(
                f"Configuracoes carregadas de {configuration_file}"
            )
        except (OSError, yaml.YAMLError, ValueError) as error:
            self.get_logger().error(
                f"Falha ao carregar configuracoes de {configuration_file}: {error}"
            )

        self._sensor_data_subscription = self.create_subscription(
            SensorData,
            "sensor_data",
            self._sensor_data_callback,
            10,
        )

    def _sensor_data_callback(self, msg: SensorData) -> None:
        self.sensor_data = SensorDataSample(
            timestamp_sec=msg.timestamp.sec,
            timestamp_nanosec=msg.timestamp.nanosec,
            accel=(msg.accel.x, msg.accel.y, msg.accel.z),
            gyro=(msg.gyro.x, msg.gyro.y, msg.gyro.z),
            mag=(msg.mag.x, msg.mag.y, msg.mag.z),
            motor_speed_left=msg.motor_speed_left,
            motor_speed_right=msg.motor_speed_right,
            temperature=msg.temperature,
            battery_voltage=msg.battery_voltage,
            battery_percentage=msg.battery_percentage,
            address=msg.address,
        )
        self.process_sensor_data()

    def process_sensor_data(self) -> None:
        if self.configurations is None:
            if not self._configuration_warning_sent:
                self.get_logger().warning(
                    "Configuracoes nao foram carregadas; processamento interrompido"
                )
                self._configuration_warning_sent = True
            return

        if self.sensor_data is None:
            return

        config = self.configurations.values
        sample = self.sensor_data
        mag_offset = tuple(config[f"mag_offset_{axis}"] for axis in "xyz")
        mag_centered = tuple(
            raw - offset for raw, offset in zip(sample.mag, mag_offset)
        )
        calibrated_mag = tuple(
            sum(row[index] * mag_centered[index] for index in range(3))
            for row in self.configurations.mag_soft_iron_matrix
        )
        self.calibrated_sensor_data = CalibratedSensorData(
            accel=tuple(
                (raw - config[f"accel_offset_{axis}"]) / config["accel_scale"]
                for raw, axis in zip(sample.accel, "xyz")
            ),
            gyro=tuple(
                math.radians(
                    (raw - config[f"gyro_offset_{axis}"]) / config["gyro_scale"]
                )
                for raw, axis in zip(sample.gyro, "xyz")
            ),
            mag=calibrated_mag,
        )
        accel = self.calibrated_sensor_data.accel
        gyro = self.calibrated_sensor_data.gyro
        mag = self.calibrated_sensor_data.mag
        self.get_logger().info(
            "Processed Sensor Data: "
            f"Accel=({accel[0]:.2f}, {accel[1]:.2f}, {accel[2]:.2f}), "
            f"Gyro=({gyro[0]:.2f}, {gyro[1]:.2f}, {gyro[2]:.2f}), "
            f"Mag=({mag[0]:.2f}, {mag[1]:.2f}, {mag[2]:.2f})"
        )


def main(args: list[str] | None = None) -> None:
    rclpy.init(args=args)
    node = StateEstimatorNode()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
