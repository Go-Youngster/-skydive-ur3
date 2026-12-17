"""UR3 (CB3) 运动学工具：DH 正运动学、几何雅可比、旋转向量换算。

注意：这里用的是 UR3（CB3）参数，不是 UR3e（UR3e 的 d1/d4/d6 不同）。
真实机器人上的 TCP 位姿一律以控制器读数为准；本模块只用于模拟模式和工具系变换。
"""

from __future__ import annotations

import numpy as np

UR3_DH = {
    "d": [0.1519, 0.0, 0.0, 0.11235, 0.08535, 0.0819],
    "a": [0.0, -0.24365, -0.21325, 0.0, 0.0, 0.0],
    "alpha": [np.pi / 2, 0.0, 0.0, np.pi / 2, -np.pi / 2, 0.0],
}


def skew(v) -> np.ndarray:
    x, y, z = v
    return np.array([[0.0, -z, y], [z, 0.0, -x], [-y, x, 0.0]])


def rotvec_to_matrix(rv) -> np.ndarray:
    rv = np.asarray(rv, dtype=float)
    th = float(np.linalg.norm(rv))
    if th < 1e-12:
        return np.eye(3)
    K = skew(rv / th)
    return np.eye(3) + np.sin(th) * K + (1.0 - np.cos(th)) * (K @ K)


def matrix_to_rotvec(R) -> np.ndarray:
    R = np.asarray(R, dtype=float)
    c = np.clip((np.trace(R) - 1.0) / 2.0, -1.0, 1.0)
    th = float(np.arccos(c))
    if th < 1e-9:
        return np.zeros(3)
    if np.pi - th < 1e-4:
        # 接近 180°：sin(th)≈0，改用对称部分求轴
        i = int(np.argmax(np.diag(R)))
        k = np.zeros(3)
        k[i] = np.sqrt(max((R[i, i] + 1.0) / 2.0, 0.0))
        for j in range(3):
            if j != i:
                k[j] = (R[i, j] + R[j, i]) / (4.0 * k[i])
        return k / np.linalg.norm(k) * th
    k = np.array([R[2, 1] - R[1, 2], R[0, 2] - R[2, 0], R[1, 0] - R[0, 1]]) / (2.0 * np.sin(th))
    return k * th


def axis_rotation(axis: int, angle: float) -> np.ndarray:
    rv = np.zeros(3)
    rv[axis] = angle
    return rotvec_to_matrix(rv)


def matrix_to_rpy(R) -> np.ndarray:
    """UR 示教器的 RPY 约定：R = Rz(yaw) @ Ry(pitch) @ Rx(roll)。"""
    R = np.asarray(R, dtype=float)
    roll = np.arctan2(R[2, 1], R[2, 2])
    pitch = np.arctan2(-R[2, 0], np.hypot(R[2, 1], R[2, 2]))
    yaw = np.arctan2(R[1, 0], R[0, 0])
    return np.array([roll, pitch, yaw])


def pose_to_matrix(pose) -> np.ndarray:
    T = np.eye(4)
    T[:3, :3] = rotvec_to_matrix(pose[3:6])
    T[:3, 3] = pose[:3]
    return T


def matrix_to_pose(T) -> np.ndarray:
    return np.concatenate([T[:3, 3], matrix_to_rotvec(T[:3, :3])])


def _dh(theta: float, d: float, a: float, alpha: float) -> np.ndarray:
    ct, st = np.cos(theta), np.sin(theta)
    ca, sa = np.cos(alpha), np.sin(alpha)
    return np.array(
        [
            [ct, -st * ca, st * sa, a * ct],
            [st, ct * ca, -ct * sa, a * st],
            [0.0, sa, ca, d],
            [0.0, 0.0, 0.0, 1.0],
        ]
    )


def fk_frames(q, dh=UR3_DH) -> list[np.ndarray]:
    """返回基座系下 7 个坐标系（基座 + 6 个关节末端），最后一个即法兰。"""
    T = np.eye(4)
    frames = [T.copy()]
    for i in range(6):
        T = T @ _dh(q[i], dh["d"][i], dh["a"][i], dh["alpha"][i])
        frames.append(T.copy())
    return frames


def fk(q, tcp_offset=None, dh=UR3_DH) -> np.ndarray:
    T = fk_frames(q, dh)[-1]
    if tcp_offset is not None:
        T = T @ pose_to_matrix(tcp_offset)
    return matrix_to_pose(T)


def jacobian(q, tcp_offset=None, dh=UR3_DH) -> np.ndarray:
    """基座系下的 6x6 几何雅可比，[v; w] = J @ qd。"""
    frames = fk_frames(q, dh)
    T_end = frames[-1] @ pose_to_matrix(tcp_offset) if tcp_offset is not None else frames[-1]
    p_end = T_end[:3, 3]
    J = np.zeros((6, 6))
    for i in range(6):
        z = frames[i][:3, 2]
        o = frames[i][:3, 3]
        J[:3, i] = np.cross(z, p_end - o)
        J[3:, i] = z
    return J


def dls_joint_velocity(J: np.ndarray, twist: np.ndarray, damping: float = 0.02) -> np.ndarray:
    """阻尼最小二乘：奇异附近也不会给出爆炸的关节速度。"""
    JJt = J @ J.T
    return J.T @ np.linalg.solve(JJt + (damping**2) * np.eye(6), twist)
