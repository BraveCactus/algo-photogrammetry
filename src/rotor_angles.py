from __future__ import annotations

import json
import math
from pathlib import Path

import cv2
import numpy as np
import pandas as pd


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


def angles_from_projection_pnp(
    projections_path: Path,
    poses_path: Path,
    marker_corners: dict[int, np.ndarray],
    camera_matrix: np.ndarray,
    dist_coeffs: np.ndarray,
    reference_transform: np.ndarray,
) -> pd.DataFrame:
    """Вычисление углов ротора через один solvePnP по видимым маркерам.

    Кадры с одним маркером пропускаются: PnP по четырём точкам неустойчив.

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

    ref_mask = (
        poses["is_reference"]
        .astype(str)
        .str.lower()
        .isin(("true", "1", "1.0"))
    )
    refs_by_frame: dict[int, np.ndarray] = {}
    for _, row in poses[ref_mask].iterrows():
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
    skipped_no_ref = 0
    skipped_few_markers = 0
    skipped_pnp = 0
    for frame, group in projections.groupby("frame", sort=True):
        frame = int(frame)
        T_cv_ref = ref_for_frame.get(frame)
        if T_cv_ref is None:
            skipped_no_ref += 1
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

        if len(object_points) < 2:
            skipped_few_markers += 1
            continue

        object_array = np.vstack(object_points).astype(np.float64)
        image_array = np.vstack(image_points).astype(np.float64)
        ok, rvec, tvec = cv2.solvePnP(
            object_array,
            image_array,
            camera_matrix,
            dist_coeffs,
            flags=cv2.SOLVEPNP_SQPNP,
        )
        if not ok:
            skipped_pnp += 1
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

    if skipped_no_ref or skipped_few_markers or skipped_pnp:
        print(
            "Rotor angles: пропущено кадров — "
            f"без опорного маркера: {skipped_no_ref}, "
            f"меньше двух маркеров: {skipped_few_markers}, "
            f"PnP не сошёлся: {skipped_pnp}"
        )

    return pd.DataFrame(rows)
