from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np
import pandas as pd

MATRIX_COLUMNS = [f"m{i}{j}" for i in range(3) for j in range(3)]


def angles_from_rotation(matrix: np.ndarray) -> tuple[float, float]:
    """Азимут и угол места из матрицы поворота ротора.

    params:
        matrix: матрица R_BR (ротор -> база/статор)

    returns:
        phi: азимут, рад
        theta: угол места, рад
    """
    phi = math.atan2(-matrix[0, 1], matrix[1, 1])
    theta = math.atan2(matrix[2, 0], matrix[2, 2])
    return phi, theta


def load_marker_corners(path: Path) -> dict[int, np.ndarray]:
    """Углы маркеров в системе координат ротора.

    params:
        path: путь к scene.json

    returns:
        corners: словарь marker_id -> массив 4x3 в СК ротора
    """
    scene = json.loads(path.read_text(encoding="utf-8"))
    result: dict[int, np.ndarray] = {}
    for marker in scene["markers"]:
        if marker["body"] != "Rotor":
            continue
        transform = np.asarray(marker["T_RM"], dtype=float)
        corners = np.asarray(marker["corners_local"], dtype=float)
        corners_h = np.hstack([corners, np.ones((4, 1))])
        result[int(marker["id"])] = (transform @ corners_h.T).T[:, :3]
    return result


def load_reference_transform(
    path: Path,
    marker_id: int,
) -> np.ndarray | None:
    """Переход маркер статора -> статор.

    params:
        path: путь к scene.json
        marker_id: ID опорного маркера на статоре

    returns:
        transform: матрица T_SM или None, если маркер не найден
    """
    scene = json.loads(path.read_text(encoding="utf-8"))
    for marker in scene["markers"]:
        if int(marker["id"]) != marker_id:
            continue
        if marker["body"] != "Stator":
            return None
        return np.asarray(marker["T_SM"], dtype=float)
    return None


def fit_rigid(
    local: np.ndarray,
    world: np.ndarray,
) -> tuple[np.ndarray, np.ndarray, float]:
    """Реализация алгоритма Кабша.

    params:
        local: точки в СК ротора, Nx3
        world: те же точки в мировой СК, Nx3

    returns:
        rotation: матрица поворота R_WR
        translation: вектор переноса t_WR
        rms: среднеквадратичная невязка, м
    """
    local_center = local.mean(axis=0)
    world_center = world.mean(axis=0)
    covariance = (local - local_center).T @ (world - world_center)
    u, _, vt = np.linalg.svd(covariance)
    sign = np.sign(np.linalg.det(vt.T @ u.T))
    rotation = vt.T @ np.diag([1.0, 1.0, sign]) @ u.T
    translation = world_center - rotation @ local_center
    residual = local @ rotation.T + translation - world
    rms = float(np.sqrt(np.mean(np.sum(residual**2, axis=1))))
    return rotation, translation, rms


def angles_from_animation(path: Path) -> pd.DataFrame:
    """Извлечение углов ротора из ground_truth/animation.csv.

    params:
        path: путь к ground_truth/animation.csv

    returns:
        angles: таблица с frame, t, phi и theta
    """
    data = pd.read_csv(path)
    rotor = data[data["body"] == "Rotor"]
    rows = []
    for _, row in rotor.iterrows():
        matrix = row[MATRIX_COLUMNS].to_numpy(dtype=float).reshape(3, 3)
        phi, theta = angles_from_rotation(matrix)
        rows.append(
            {
                "frame": int(row["frame"]),
                "t": float(row["t"]),
                "phi_rad": phi,
                "theta_rad": theta,
                "phi_deg": math.degrees(phi),
                "theta_deg": math.degrees(theta),
            }
        )
    return pd.DataFrame(rows)


def angles_from_world_corners(
    path: Path,
    marker_corners: dict[int, np.ndarray],
    reference_transform: np.ndarray | None = None,
) -> pd.DataFrame:
    """Вычисление углов ротора по измеренным 3D-углам маркеров.

    params:
        path: путь к world_corners.csv
        marker_corners: локальные углы маркеров в СК ротора
        reference_transform: переход маркер статора -> статор

    returns:
        angles: таблица с frame, t, camera, phi, theta, n_points и rms_m
    """
    data = pd.read_csv(path)
    rows = []
    for frame, group in data.groupby("frame", sort=True):
        local = []
        world = []
        for marker_id, marker_rows in group.groupby("marker_id"):
            marker_id = int(marker_id)
            if marker_id not in marker_corners:
                continue
            row = marker_rows.iloc[0]
            corners_world = np.array(
                [
                    [row[f"x{i}"], row[f"y{i}"], row[f"z{i}"]]
                    for i in range(4)
                ],
                dtype=float,
            )
            local.append(marker_corners[marker_id])
            world.append(corners_world)

        local_array = np.vstack(local)
        world_array = np.vstack(world)
        rotation, _, rms = fit_rigid(local_array, world_array)
        if reference_transform is not None:
            rotation = reference_transform[:3, :3] @ rotation
        phi, theta = angles_from_rotation(rotation)

        first = group.iloc[0]
        rows.append(
            {
                "frame": int(frame),
                "t": float(first["t"]),
                "camera": str(first["camera"]),
                "phi_rad": phi,
                "theta_rad": theta,
                "phi_deg": math.degrees(phi),
                "theta_deg": math.degrees(theta),
                "n_points": len(local_array),
                "rms_m": rms,
            }
        )
    return pd.DataFrame(rows)


def angles_from_projection_pnp(
    projections_path: Path,
    poses_path: Path,
    marker_corners: dict[int, np.ndarray],
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    reference_transform: np.ndarray,
) -> pd.DataFrame:
    """Вычисление углов ротора через один solvePnP по всем видимым маркерам.

    params:
        projections_path: путь к projections.csv
        poses_path: путь к cam1_poses.csv
        marker_corners: углы маркеров в СК ротора
        camera_matrix: матрица внутренних параметров
        dist_coeffs: коэффициенты дисторсии
        reference_transform: переход маркер статора -> статор

    returns:
        angles: таблица с frame, t, camera, phi, theta, n_points и rms_m
    """
    projections = pd.read_csv(projections_path)
    poses = pd.read_csv(poses_path, sep=";")

    for column in ("frame_index", "x_cam", "y_cam", "z_cam",
                   "rvec_cam_x", "rvec_cam_y", "rvec_cam_z"):
        poses[column] = pd.to_numeric(poses[column], errors="coerce")

    ref_mask = (
        poses["is_reference"]
        .astype(str)
        .str.lower()
        .isin(("true", "1", "1.0"))
    )
    refs_by_frame: dict[int, np.ndarray] = {}
    for _, row in poses[ref_mask].iterrows():
        if not np.all(np.isfinite(
            [row["x_cam"], row["y_cam"], row["z_cam"],
             row["rvec_cam_x"], row["rvec_cam_y"], row["rvec_cam_z"]]
        )):
            continue
        T_cv_ref = np.eye(4)
        T_cv_ref[:3, :3] = cv2.Rodrigues(
            np.array([
                row["rvec_cam_x"],
                row["rvec_cam_y"],
                row["rvec_cam_z"],
            ], dtype=np.float64)
        )[0]
        T_cv_ref[:3, 3] = [
            row["x_cam"], row["y_cam"], row["z_cam"]
        ]
        refs_by_frame[int(row["frame_index"]) - 1] = T_cv_ref

    frame_ids = sorted(int(frame) for frame in projections["frame"].unique())
    if not frame_ids:
        return pd.DataFrame()

    ref_for_frame: dict[int, np.ndarray] = {}
    current_ref: np.ndarray | None = None
    for frame in range(frame_ids[0], frame_ids[-1] + 1):
        if frame in refs_by_frame:
            current_ref = refs_by_frame[frame]
        if current_ref is not None:
            ref_for_frame[frame] = current_ref

    rows = []
    for frame, group in projections.groupby("frame", sort=True):
        frame = int(frame)
        T_cv_ref = ref_for_frame.get(frame)
        if T_cv_ref is None:
            continue

        object_points = []
        image_points = []
        for _, row in group.iterrows():
            marker_id = int(row["marker_id"])
            if marker_id not in marker_corners:
                continue
            object_points.append(marker_corners[marker_id])
            image_points.append(
                np.array([
                    [row[f"u{i}"], row[f"v{i}"]]
                    for i in range(4)
                ], dtype=np.float64)
            )

        if not object_points:
            continue

        object_array = np.vstack(object_points).astype(np.float64)
        image_array = np.vstack(image_points).astype(np.float64)
        flag = (
            cv2.SOLVEPNP_IPPE_SQUARE
            if len(object_array) == 4
            else cv2.SOLVEPNP_SQPNP
        )
        ok, rvec, tvec = cv2.solvePnP(
            object_array,
            image_array,
            camera_matrix,
            dist_coeffs,
            flags=flag,
        )
        if not ok:
            ok, rvec, tvec = cv2.solvePnP(
                object_array,
                image_array,
                camera_matrix,
                dist_coeffs,
                flags=cv2.SOLVEPNP_EPNP,
            )
        if not ok:
            continue

        T_cv_rotor = np.eye(4)
        T_cv_rotor[:3, :3] = cv2.Rodrigues(rvec)[0]
        T_cv_rotor[:3, 3] = tvec.flatten()

        T_sr = (
            reference_transform
            @ np.linalg.inv(T_cv_ref)
            @ T_cv_rotor
        )
        phi, theta = angles_from_rotation(T_sr[:3, :3])

        projected, _ = cv2.projectPoints(
            object_array, rvec, tvec, camera_matrix, dist_coeffs
        )
        reprojection = np.linalg.norm(
            projected.reshape(-1, 2) - image_array,
            axis=1,
        )
        rms_px = float(np.sqrt(np.mean(reprojection**2)))

        object_h = np.hstack([object_array, np.ones((len(object_array), 1))])
        depth = (T_cv_rotor @ object_h.T)[2]
        rms_m = rms_px * float(np.median(np.abs(depth))) / camera_matrix[0, 0]

        first = group.iloc[0]
        rows.append(
            {
                "frame": frame,
                "t": float(first["t"]),
                "camera": str(first["camera"]),
                "phi_rad": phi,
                "theta_rad": theta,
                "phi_deg": math.degrees(phi),
                "theta_deg": math.degrees(theta),
                "n_points": len(object_array),
                "rms_m": rms_m,
            }
        )

    return pd.DataFrame(rows)
