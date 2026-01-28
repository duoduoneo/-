# robotics_transforms.py
import numpy as np


def rotz(deg):
    """绕z轴旋转（角度制），返回旋转矩阵"""
    rad = np.deg2rad(deg)
    c = np.cos(rad)
    s = np.sin(rad)
    return np.array([
        [c, -s, 0],
        [s, c, 0],
        [0, 0, 1]
    ])

def roty(deg):
    """绕y轴旋转（角度制），返回旋转矩阵"""
    rad = np.deg2rad(deg)
    c = np.cos(rad)
    s = np.sin(rad)
    return np.array([
        [c, 0, s],
        [0, 1, 0],
        [-s, 0, c]
    ])

def ScrewToAxis(q, s, h):
    """螺旋轴转轴表示（简化实现，适配原代码逻辑）"""
    S = np.zeros((6,))
    S[:3] = s
    S[3:] = np.cross(q, s) + h * s
    return S

def VecTose3(V):
    """6维向量转se(3)李代数矩阵"""
    se3 = np.zeros((4, 4))
    se3[:3, :3] = np.array([
        [0, -V[2], V[1]],
        [V[2], 0, -V[0]],
        [-V[1], V[0], 0]
    ])
    se3[:3, 3] = V[3:]
    return se3

def MatrixExp6(se3):
    """se(3)李代数指数映射为SE(3)齐次变换矩阵"""
    omega = se3[:3, :3]
    v = se3[:3, 3]
    theta = np.linalg.norm(omega) if np.linalg.norm(omega) != 0 else 1e-8
    omega_hat = omega / theta

    # 旋转部分（罗德里格斯公式）
    R = np.eye(3) + np.sin(theta) * omega_hat + (1 - np.cos(theta)) * np.dot(omega_hat, omega_hat)

    # 平移部分
    G = np.eye(3) * theta + (1 - np.cos(theta)) * omega_hat + (theta - np.sin(theta)) * np.dot(omega_hat, omega_hat)
    p = np.dot(G, v) / theta

    # 齐次变换矩阵
    T = np.eye(4)
    T[:3, :3] = R
    T[:3, 3] = p
    return T

def TransToRp(T):
    """齐次变换矩阵分解为旋转矩阵R和平移向量p"""
    R = T[:3, :3]
    p = T[:3, 3]
    return R, p