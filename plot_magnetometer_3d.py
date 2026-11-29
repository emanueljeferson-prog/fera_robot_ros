#!/usr/bin/env python3
"""Ajusta e plota a calibração 3D do magnetômetro da tabela imu.

Uso:
    python3 plot_magnetometer_3d.py [caminho/para/robot_data.db]

Dependências:
    sudo apt install python3-numpy python3-matplotlib

O ajuste estima b e W para mc = W @ (m - b), usando vetores-coluna.
"""

import argparse
import sqlite3
from pathlib import Path
from typing import NamedTuple


class EllipsoidFit(NamedTuple):
    b: tuple[float, float, float]
    W: tuple[tuple[float, float, float], ...]
    rms_residual: float


def load_magnetometer_data(database_path: Path) -> tuple[list[int], list[int], list[int]]:
    """Carrega as amostras magnéticas válidas do banco, em ordem de inserção."""
    if not database_path.is_file():
        raise FileNotFoundError(f"Banco de dados não encontrado: {database_path}")

    try:
        with sqlite3.connect(
            f"file:{database_path.resolve()}?mode=ro",
            uri=True,
        ) as connection:
            rows = connection.execute(
                """
                SELECT mag_x, mag_y, mag_z
                FROM imu
                WHERE mag_x IS NOT NULL
                  AND mag_y IS NOT NULL
                  AND mag_z IS NOT NULL
                ORDER BY id
                """
            ).fetchall()
    except sqlite3.Error as error:
        raise ValueError(f"Não foi possível ler os dados magnéticos: {error}") from error

    if not rows:
        raise ValueError("Não há amostras magnéticas válidas na tabela 'imu'.")

    mag_x, mag_y, mag_z = zip(*rows)
    return list(mag_x), list(mag_y), list(mag_z)


def fit_ellipsoid(
    mag_x: list[int],
    mag_y: list[int],
    mag_z: list[int],
) -> EllipsoidFit:
    """Ajusta uma elipsoide geral e deriva W para mc = W @ (m - b)."""
    try:
        import numpy as np
    except ImportError as error:
        raise RuntimeError(
            "NumPy não está instalado. Instale com: sudo apt install python3-numpy"
        ) from error

    points = np.column_stack((mag_x, mag_y, mag_z)).astype(float)
    if len(points) < 9:
        raise ValueError("São necessárias pelo menos 9 amostras para ajustar a elipsoide.")

    offsets = points.mean(axis=0)
    scales = points.std(axis=0)
    if np.any(scales == 0):
        raise ValueError("As amostras não variam em todos os três eixos.")

    normalized = (points - offsets) / scales
    x, y, z = normalized.T
    design = np.column_stack(
        (x * x, y * y, z * z, 2 * x * y, 2 * x * z, 2 * y * z, x, y, z)
    )
    coefficients, _, rank, _ = np.linalg.lstsq(
        design,
        np.ones(len(points)),
        rcond=None,
    )
    if rank < 9:
        raise ValueError(
            "As amostras não cobrem suficientemente o espaço 3D para determinar "
            "os parâmetros da elipsoide."
        )

    qxx, qyy, qzz, qxy, qxz, qyz = coefficients[:6]
    quadratic = np.array(
        [
            [qxx, qxy, qxz],
            [qxy, qyy, qyz],
            [qxz, qyz, qzz],
        ]
    )
    linear = coefficients[6:]
    try:
        center_normalized = -0.5 * np.linalg.solve(quadratic, linear)
    except np.linalg.LinAlgError as error:
        raise ValueError("Não foi possível determinar o centro da elipsoide.") from error

    normalization = 1 + center_normalized @ quadratic @ center_normalized
    if normalization <= 0 or not np.isfinite(normalization):
        raise ValueError(
            "O ajuste não resultou em uma elipsoide válida. Verifique se as "
            "amostras cobrem uma elipsoide completa."
        )
    shape_normalized = quadratic / normalization
    shape = shape_normalized / scales[:, None] / scales[None, :]
    eigenvalues, eigenvectors = np.linalg.eigh(shape)
    if np.any(eigenvalues <= 0):
        raise ValueError(
            "O ajuste não resultou em uma elipsoide válida. Verifique se as "
            "amostras cobrem uma elipsoide completa."
        )

    center = offsets + scales * center_normalized
    W = (eigenvectors * np.sqrt(eigenvalues)) @ eigenvectors.T
    centered_points = points - center
    model_values = np.einsum(
        "ni,ij,nj->n",
        centered_points,
        shape,
        centered_points,
    )
    rms_residual = float(np.sqrt(np.mean((model_values - 1) ** 2)))

    return EllipsoidFit(
        b=tuple(float(value) for value in center),
        W=tuple(tuple(float(value) for value in row) for row in W),
        rms_residual=rms_residual,
    )


def plot_magnetometer(mag_x: list[int], mag_y: list[int], mag_z: list[int]) -> None:
    """Exibe dados brutos e calibrados em gráficos 3D."""
    try:
        import matplotlib.pyplot as plt
        import numpy as np
    except ImportError as error:
        raise RuntimeError(
            "Matplotlib não está instalado. Instale com: sudo apt install "
            "python3-matplotlib"
        ) from error

    fit = fit_ellipsoid(mag_x, mag_y, mag_z)
    W = np.asarray(fit.W)
    b = np.asarray(fit.b)
    print("Parâmetros de calibração mc = W @ (m - b):")
    print(f"  b = {b}")
    print("  W =")
    print(W)
    print(f"  RMS do resíduo (modelo = 1): {fit.rms_residual:.6g}")

    sample_numbers = range(len(mag_x))
    raw_figure = plt.figure()
    raw_axis = raw_figure.add_subplot(111, projection="3d")
    points = raw_axis.scatter(
        mag_x,
        mag_y,
        mag_z,
        c=sample_numbers,
        cmap="viridis",
        marker="o",
    )
    theta = np.linspace(0, 2 * np.pi, 48)
    phi = np.linspace(0, np.pi, 24)
    theta_grid, phi_grid = np.meshgrid(theta, phi)
    sphere_points = np.stack(
        (
            np.sin(phi_grid) * np.cos(theta_grid),
            np.sin(phi_grid) * np.sin(theta_grid),
            np.cos(phi_grid),
        )
    ).reshape(3, -1)
    ellipsoid_points = b[:, None] + np.linalg.solve(W, sphere_points)
    ellipsoid_x, ellipsoid_y, ellipsoid_z = (
        coordinate.reshape(phi_grid.shape) for coordinate in ellipsoid_points
    )
    raw_axis.plot_surface(
        ellipsoid_x,
        ellipsoid_y,
        ellipsoid_z,
        color="red",
        alpha=0.2,
        linewidth=0,
    )
    raw_axis.set_title("Dados brutos e elipsoide ajustada")
    raw_axis.set_xlabel("mag_x")
    raw_axis.set_ylabel("mag_y")
    raw_axis.set_zlabel("mag_z")
    raw_figure.colorbar(points, ax=raw_axis, label="Ordem da amostra")

    calibrated_points = (W @ (np.column_stack((mag_x, mag_y, mag_z)) - b).T).T
    normalized_x, normalized_y, normalized_z = calibrated_points.T
    normalized_figure = plt.figure()
    normalized_axis = normalized_figure.add_subplot(111, projection="3d")
    normalized_points = normalized_axis.scatter(
        normalized_x,
        normalized_y,
        normalized_z,
        c=sample_numbers,
        cmap="viridis",
        marker="o",
    )
    normalized_axis.plot_surface(
        sphere_points[0].reshape(phi_grid.shape),
        sphere_points[1].reshape(phi_grid.shape),
        sphere_points[2].reshape(phi_grid.shape),
        color="red",
        alpha=0.2,
        linewidth=0,
    )
    normalized_axis.set_title("Magnetômetro calibrado (esfera unitária)")
    normalized_axis.set_xlabel("mc_x")
    normalized_axis.set_ylabel("mc_y")
    normalized_axis.set_zlabel("mc_z")
    normalized_axis.set_xlim(-1.2, 1.2)
    normalized_axis.set_ylim(-1.2, 1.2)
    normalized_axis.set_zlim(-1.2, 1.2)
    normalized_figure.colorbar(
        normalized_points,
        ax=normalized_axis,
        label="Ordem da amostra",
    )
    plt.show()


def main() -> None:
    parser = argparse.ArgumentParser(
        description="Plota em 3D os dados mag_x, mag_y e mag_z da tabela imu."
    )
    parser.add_argument(
        "database",
        nargs="?",
        type=Path,
        default=Path("robot_data.db"),
        help="arquivo SQLite (padrão: robot_data.db no diretório atual)",
    )
    args = parser.parse_args()

    try:
        mag_x, mag_y, mag_z = load_magnetometer_data(args.database)
        plot_magnetometer(mag_x, mag_y, mag_z)
    except (FileNotFoundError, RuntimeError, ValueError) as error:
        parser.error(str(error))


if __name__ == "__main__":
    main()
