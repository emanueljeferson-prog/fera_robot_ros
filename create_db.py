#!/usr/bin/env python3
"""
Cria o banco de dados robot_data.db (SQLite) com as tabelas:
    - imu       (timestamp_sec, timestamp_nanosec, accel_x/y/z, gyro_x/y/z, mag_x/y/z)
    - gnss      (timestamp_sec, timestamp_nanosec, latitude, longitude, elevation)
    - odometry  (timestamp_sec, timestamp_nanosec, velocity_left, velocity_right)
    - system    (timestamp_sec, timestamp_nanosec, temperature, battery_voltage)
    - configurations (parâmetros de configurations.yaml)

Uso:
    python3 create_db.py [caminho/para/robot_data.db] [--config caminho/configurations.yaml]

Se nenhum caminho for passado, cria "robot_data.db" no diretório atual.
"""

import argparse
import math
import sqlite3
from pathlib import Path
from typing import Any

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
    "mag_scale",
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

MATRIX_FIELDS = tuple(
    f"mag_soft_iron_{row}{column}"
    for row in range(3)
    for column in range(3)
)

orientation_measurement__COVARIANCE_FIELDS = tuple(
    f"orientation_measurement__covariance_{row}{column}"
    for row in range(3)
    for column in range(3)
)

SCHEMA = {
    "imu": """
        CREATE TABLE IF NOT EXISTS imu (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            timestamp_sec INTEGER NOT NULL,
            timestamp_nanosec INTEGER NOT NULL,
            accel_x INTEGER,
            accel_y INTEGER,
            accel_z INTEGER,
            gyro_x INTEGER,
            gyro_y INTEGER,
            gyro_z INTEGER,
            mag_x INTEGER,
            mag_y INTEGER,
            mag_z INTEGER
        );
    """,
    "gnss": """
        CREATE TABLE IF NOT EXISTS gnss (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            timestamp_sec INTEGER NOT NULL,
            timestamp_nanosec INTEGER NOT NULL,
            latitude REAL,
            longitude REAL,
            elevation REAL
        );
    """,
    "odometry": """
        CREATE TABLE IF NOT EXISTS odometry (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            timestamp_sec INTEGER NOT NULL,
            timestamp_nanosec INTEGER NOT NULL,
            velocity_left INTEGER,
            velocity_right INTEGER
        );
    """,
    "system": """
        CREATE TABLE IF NOT EXISTS system (
            id INTEGER PRIMARY KEY AUTOINCREMENT,
            timestamp_sec INTEGER NOT NULL,
            timestamp_nanosec INTEGER NOT NULL,
            temperature INTEGER,
            battery_voltage INTEGER
        );
    """,
    "configurations": """
        CREATE TABLE IF NOT EXISTS configurations (
            id INTEGER PRIMARY KEY CHECK (id = 1),
            accel_offset_x REAL NOT NULL,
            accel_offset_y REAL NOT NULL,
            accel_offset_z REAL NOT NULL,
            gyro_offset_x REAL NOT NULL,
            gyro_offset_y REAL NOT NULL,
            gyro_offset_z REAL NOT NULL,
            mag_offset_x REAL NOT NULL,
            mag_offset_y REAL NOT NULL,
            mag_offset_z REAL NOT NULL,
            accel_scale REAL NOT NULL,
            gyro_scale REAL NOT NULL,
            mag_scale REAL NOT NULL,
            gnss_reference_lat REAL NOT NULL,
            gnss_reference_lon REAL NOT NULL,
            gnss_reference_alt REAL NOT NULL,
            semi_major_axis REAL NOT NULL,
            semi_minor_axis REAL NOT NULL,
            eccentricity REAL NOT NULL,
            flattening REAL NOT NULL,
            gravity REAL NOT NULL,
            magnetic_declination REAL NOT NULL,
            magnetic_inclination REAL NOT NULL,
            magnetic_field_strength REAL NOT NULL,
            scale_factor_encoder_right REAL NOT NULL,
            scale_factor_encoder_left REAL NOT NULL,
            mag_soft_iron_00 REAL NOT NULL,
            mag_soft_iron_01 REAL NOT NULL,
            mag_soft_iron_02 REAL NOT NULL,
            mag_soft_iron_10 REAL NOT NULL,
            mag_soft_iron_11 REAL NOT NULL,
            mag_soft_iron_12 REAL NOT NULL,
            mag_soft_iron_20 REAL NOT NULL,
            mag_soft_iron_21 REAL NOT NULL,
            mag_soft_iron_22 REAL NOT NULL,
            orientation_measurement__covariance_00 REAL NOT NULL,
            orientation_measurement__covariance_01 REAL NOT NULL,
            orientation_measurement__covariance_02 REAL NOT NULL,
            orientation_measurement__covariance_10 REAL NOT NULL,
            orientation_measurement__covariance_11 REAL NOT NULL,
            orientation_measurement__covariance_12 REAL NOT NULL,
            orientation_measurement__covariance_20 REAL NOT NULL,
            orientation_measurement__covariance_21 REAL NOT NULL,
            orientation_measurement__covariance_22 REAL NOT NULL
        );
    """,
}

# Índices por timestamp, úteis para consultas por intervalo de tempo
INDEXES = {
    "imu": "CREATE INDEX IF NOT EXISTS idx_imu_timestamp ON imu (timestamp_sec, timestamp_nanosec);",
    "gnss": "CREATE INDEX IF NOT EXISTS idx_gnss_timestamp ON gnss (timestamp_sec, timestamp_nanosec);",
    "odometry": "CREATE INDEX IF NOT EXISTS idx_odometry_timestamp ON odometry (timestamp_sec, timestamp_nanosec);",
    "system": "CREATE INDEX IF NOT EXISTS idx_system_timestamp ON system (timestamp_sec, timestamp_nanosec);",
}


def load_configurations(config_path: str | Path) -> dict[str, float]:
    with Path(config_path).open(encoding="utf-8") as configuration_file:
        configuration: Any = yaml.safe_load(configuration_file)

    if not isinstance(configuration, dict):
        raise ValueError("O arquivo deve conter um mapa YAML de configurações")

    values: dict[str, float] = {}
    for name in CONFIGURATION_FIELDS:
        value = configuration.get(name)
        if isinstance(value, bool) or not isinstance(value, (int, float)):
            raise ValueError(f"Campo ausente ou inválido: {name}")
        numeric_value = float(value)
        if not math.isfinite(numeric_value):
            raise ValueError(f"Valor não finito para o campo: {name}")
        values[name] = numeric_value

    for scale_name in ("accel_scale", "gyro_scale", "mag_scale"):
        if values[scale_name] == 0.0:
            raise ValueError(f"O campo {scale_name} não pode ser zero")

    matrix = configuration.get("mag_soft_iron_matrix")
    if matrix is None:
        values.update({
            "mag_soft_iron_00": 1.0 / values["mag_scale"],
            "mag_soft_iron_01": 0.0,
            "mag_soft_iron_02": 0.0,
            "mag_soft_iron_10": 0.0,
            "mag_soft_iron_11": 1.0 / values["mag_scale"],
            "mag_soft_iron_12": 0.0,
            "mag_soft_iron_20": 0.0,
            "mag_soft_iron_21": 0.0,
            "mag_soft_iron_22": 1.0 / values["mag_scale"],
        })
    else:
        if not isinstance(matrix, list) or len(matrix) != 3:
            raise ValueError("mag_soft_iron_matrix deve ser uma matriz 3x3")
        for row_index, row in enumerate(matrix):
            if not isinstance(row, list) or len(row) != 3:
                raise ValueError("mag_soft_iron_matrix deve ser uma matriz 3x3")
            for column_index, value in enumerate(row):
                if (
                    isinstance(value, bool)
                    or not isinstance(value, (int, float))
                    or not math.isfinite(float(value))
                ):
                    raise ValueError(
                        "mag_soft_iron_matrix deve conter somente números finitos"
                    )
                values[f"mag_soft_iron_{row_index}{column_index}"] = float(value)

    covariance = configuration.get("orientation_measurement__covariance")
    if not isinstance(covariance, list) or len(covariance) != 3:
        raise ValueError("orientation_measurement__covariance deve ser uma matriz 3x3")
    for row_index, row in enumerate(covariance):
        if not isinstance(row, list) or len(row) != 3:
            raise ValueError("orientation_measurement__covariance deve ser uma matriz 3x3")
        for column_index, value in enumerate(row):
            if (
                isinstance(value, bool)
                or not isinstance(value, (int, float))
                or not math.isfinite(float(value))
            ):
                raise ValueError(
                    "orientation_measurement__covariance deve conter somente números finitos"
                )
            values[
                f"orientation_measurement__covariance_{row_index}{column_index}"
            ] = float(value)

    return values


def insert_configurations(
    cursor: sqlite3.Cursor, configurations: dict[str, float]
) -> None:
    columns = (
        *CONFIGURATION_FIELDS,
        *MATRIX_FIELDS,
        *orientation_measurement__COVARIANCE_FIELDS,
    )
    placeholders = ", ".join("?" for _ in columns)
    updates = ", ".join(
        f"{column} = excluded.{column}" for column in columns
    )
    cursor.execute(
        f"""
        INSERT INTO configurations (id, {", ".join(columns)})
        VALUES (1, {placeholders})
        ON CONFLICT(id) DO UPDATE SET {updates};
        """,
        tuple(configurations[column] for column in columns),
    )


def ensure_configuration_columns(cursor: sqlite3.Cursor) -> None:
    existing_columns = {
        row[1] for row in cursor.execute("PRAGMA table_info(configurations)")
    }
    for column in orientation_measurement__COVARIANCE_FIELDS:
        if column not in existing_columns:
            cursor.execute(
                f"ALTER TABLE configurations ADD COLUMN {column} REAL NOT NULL DEFAULT 0.0"
            )


def create_database(
    db_path: str | Path,
    config_path: str | Path | None = None,
) -> None:
    configuration_file = (
        Path(config_path) if config_path else Path(__file__).with_name("configurations.yaml")
    )
    configurations = load_configurations(configuration_file)
    path = Path(db_path)
    path.parent.mkdir(parents=True, exist_ok=True)

    conn = sqlite3.connect(str(path))
    try:
        cursor = conn.cursor()
        for table_name, create_stmt in SCHEMA.items():
            cursor.execute(create_stmt)
            if table_name in INDEXES:
                cursor.execute(INDEXES[table_name])
            print(f"[OK] Tabela '{table_name}' criada/verificada.")

        ensure_configuration_columns(cursor)
        insert_configurations(cursor, configurations)
        print(f"[OK] Configurações carregadas de '{configuration_file}'.")
        conn.commit()
    finally:
        conn.close()

    print(f"\n✅ Banco de dados criado em: {path.resolve()}")


if __name__ == "__main__":
    parser = argparse.ArgumentParser(description="Cria as tabelas do banco SQLite.")
    parser.add_argument("db_path", nargs="?", default="robot_data.db")
    parser.add_argument(
        "--config",
        dest="config_path",
        help="caminho para configurations.yaml (padrão: ao lado deste script)",
    )
    args = parser.parse_args()
    create_database(args.db_path, args.config_path)
