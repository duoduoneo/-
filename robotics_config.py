import numpy as np
import matplotlib.pyplot as plt

from robotics_transforms import (
    rotz, roty, ScrewToAxis,
    VecTose3, MatrixExp6, TransToRp
)

def init_segment_params(common_struct):
    # 初始化三段机械臂的姿态参数
    segment1_params = {
        'theta': 0,  # 第一段弯曲20°
        'phi': 0,  # 第一段无旋转
        'structure_param': common_struct
    }
    segment2_params = {
        'theta': 0,  # 第二段弯曲30°
        'phi': 0,  # 第二段旋转90°
        'structure_param': common_struct
    }
    segment3_params = {
        'theta': 0,  # 第三段弯曲15°
        'phi': 0,  # 第三段旋转180°
        'structure_param': common_struct
    }
    return segment1_params, segment2_params, segment3_params

def get_origin_T():
    """获取机械臂基座初始位姿（世界坐标系）"""
    origin_T = np.eye(4)
    origin_T[:3, 3] = [10, 10, 0]  # 初始位置
    origin_T[:3, :3] = rotz(0)     # 初始旋转
    return origin_T

def init_3d_plot():
    """初始化3D绘图环境（交互模式）"""
    plt.ion()  # 开启交互模式
    fig = plt.figure('三段式连续体机械臂仿真')
    ax = fig.add_subplot(111, projection='3d')
    ax.set_aspect('equal')
    # 初始化坐标轴范围
    ax.set_xlim([-100, 100])
    ax.set_ylim([-100, 100])
    ax.set_zlim([0, 500])
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.grid(True)
    return fig, ax

def update_3d_plot(ax, receive_count):
    """
    清空并更新3D绘图坐标轴
    :param ax: 3D坐标轴对象
    :param receive_count: 数据接收计数（用于标题）
    """
    ax.clear()
    # 重置坐标轴属性
    ax.set_xlim([-100, 100])
    ax.set_ylim([-100, 100])
    ax.set_zlim([0, 500])
    ax.set_xlabel('X')
    ax.set_ylabel('Y')
    ax.set_zlabel('Z')
    ax.set_title(f'Three-Segment Continuum Robot Simulation (count: {receive_count})')
    ax.grid(True)
    ax.set_aspect('equal')

def update_segment_params(segment_params, segments_angles, segment_name):
    """
    更新单段机械臂的姿态参数
    :param segment_params: 待更新的分段参数字典
    :param segments_angles: 解算后的所有分段角度
    :param segment_name: 分段名称（如"segment_1"）
    """
    seg_angles = segments_angles[segment_name]
    segment_params["theta"] = seg_angles["theta_deg"]
    segment_params["phi"] = seg_angles["phi_deg"]


def three_segment_ik(segment1_params, segment2_params, segment3_params, origin_T, ax):
    """
    三段式机械臂逆运动学总控，返回9个舵机角度
    :param segment1_params: 第一段参数（字典，含theta/phi/structure_param）
    :param segment2_params: 第二段参数
    :param segment3_params: 第三段参数
    :param origin_T: 机械臂整体基座变换矩阵
    :param ax: 3D绘图轴对象
    :return: 9个舵机角度（list）：[s1_1, s1_2, s1_3, s2_1, s2_2, s2_3, s3_1, s3_2, s3_3]
    """
    # 第一段逆运动学（基座是整体原点）
    s1_theta, s1_phi = segment1_params['theta'], segment1_params['phi']
    s1_struct = segment1_params['structure_param']
    s1_1, s1_2, s1_3, s1_end_T = single_segment_ik(s1_theta, s1_phi, s1_struct, origin_T, ax, 1)

    # 第二段逆运动学（基座是第一段末端）
    s2_theta, s2_phi = segment2_params['theta'], segment2_params['phi']
    s2_struct = segment2_params['structure_param']
    s2_1, s2_2, s2_3, s2_end_T = single_segment_ik(s2_theta, s2_phi, s2_struct, s1_end_T, ax, 2)

    # 第三段逆运动学（基座是第二段末端）
    s3_theta, s3_phi = segment3_params['theta'], segment3_params['phi']
    s3_struct = segment3_params['structure_param']
    s3_1, s3_2, s3_3, s3_end_T = single_segment_ik(s3_theta, s3_phi, s3_struct, s2_end_T, ax, 3)

    # 整合9个舵机角度
    all_theta = [s1_1, s1_2, s1_3, s2_1, s2_2, s2_3, s3_1, s3_2, s3_3]
    return all_theta

def single_segment_ik(theta_deg, phi_deg, structure_param, base_T, ax, segment_id):
    """
    单段机械臂的逆运动学（适配三段式，返回本段3个舵机角度+本段末端变换矩阵）
    :param theta_deg: 本段弯曲角（角度制）
    :param phi_deg: 本段旋转角（角度制）
    :param structure_param: 本段硬件参数（字典）
    :param base_T: 本段的基座齐次变换矩阵（前一段的末端）
    :param ax: 3D绘图轴对象
    :param segment_id: 段编号（1/2/3），用于绘图区分颜色
    :return: theta1, theta2, theta3（本段3个舵机角度）, end_T（本段末端变换矩阵）
    """
    # 盘片圆形轮廓点计算
    circle_R = structure_param['r_disk']
    circle_ang = np.arange(0, 361, 18)
    circle_x = np.sin(np.deg2rad(circle_ang)) * circle_R
    circle_y = np.cos(np.deg2rad(circle_ang)) * circle_R
    circle_z = np.zeros_like(circle_x)
    circle_position = np.vstack([circle_x, circle_y, circle_z])

    temp_flag = 0
    if theta_deg in (0, 360):
        theta_deg = 0.01
        temp_flag = 1

    # 变量转存与单位转换
    theta_rad = np.deg2rad(theta_deg)
    phi_rad = np.deg2rad(phi_deg)
    d = structure_param['r_hole']
    roller_r = structure_param['r_reel']
    lc = structure_param['lc']  # 本段中心弹性体长度
    n = structure_param['n']    # 本段分段数（建模用）

    # 计算旋转轴与等效连杆
    r = lc / theta_rad
    q = np.dot(rotz(phi_deg), np.array([r, 0, 0]))
    s = np.dot(rotz(phi_deg), np.array([0, -1, 0]))
    S = ScrewToAxis(q, s, 0)

    l_length = 2 * r * np.sin(theta_rad / 2)
    dir = np.dot(rotz(phi_deg), np.dot(roty(-90 + theta_deg / 2), np.array([1, 0, 0])))
    l = l_length * dir

    # 计算各分段的旋转变换
    V1 = -S * theta_rad * 0 / n
    V2 = -S * theta_rad * 1 / n
    V3 = -S * theta_rad * 2 / n
    V4 = -S * theta_rad * 3 / n

    # 计算拉绳长度
    vector1 = np.dot(rotz(0), np.array([0, d, 0]))
    vector2 = np.dot(rotz(120), np.array([0, d, 0]))
    vector3 = np.dot(rotz(240), np.array([0, d, 0]))

    r1 = r - np.dot(vector1, q) / r
    r2 = r - np.dot(vector2, q) / r
    r3 = r - np.dot(vector3, q) / r

    l1 = n * (r1 * np.sin(theta_rad / n / 2)) * 2
    l2 = n * (r2 * np.sin(theta_rad / n / 2)) * 2
    l3 = n * (r3 * np.sin(theta_rad / n / 2)) * 2

    # 计算齐次变换矩阵
    def compute_T(V):
        se3 = VecTose3(V)
        return MatrixExp6(se3)

    T = np.zeros((4, 4, 4))
    T[:, :, 0] = compute_T(V1)
    T[:, :, 1] = compute_T(V2)
    T[:, :, 2] = compute_T(V3)
    T[:, :, 3] = compute_T(V4)

    # 孔位初始位置
    hole1_1 = vector1
    hole1_2 = vector2
    hole1_3 = vector3
    hole1_O = np.array([0, 0, 0])

    # 绘图逻辑（按段区分颜色）
    color_map = {1: 'b', 2: 'g', 3: 'r'}  # 第一段蓝、第二段绿、第三段红
    segment_color = color_map[segment_id]
    holes_before = np.zeros((4, 3))

    for index3 in range(n + 1):
        # 当前盘片的齐次变换矩阵（基于本段基座）
        T_curr = np.dot(base_T, T[:, :, index3])
        R, p = TransToRp(T_curr)

        # 绘制盘片轮廓（按段上色）
        circle_1_position = np.dot(R, circle_position) + p.reshape(3, 1)
        ax.plot(circle_1_position[0, :], circle_1_position[1, :], circle_1_position[2, :], segment_color)

        # 计算孔位并绘制连线
        hole_1 = np.dot(T_curr, np.hstack([hole1_1, 1]))[:3]
        hole_2 = np.dot(T_curr, np.hstack([hole1_2, 1]))[:3]
        hole_3 = np.dot(T_curr, np.hstack([hole1_3, 1]))[:3]
        hole_O = np.dot(T_curr, np.hstack([hole1_O, 1]))[:3]
        holes = np.vstack([hole_1, hole_2, hole_3, hole_O])

        # 孔位到盘心的连线
        for index4 in range(3):
            ax.plot([hole_O[0], holes[index4, 0]],
                    [hole_O[1], holes[index4, 1]],
                    [hole_O[2], holes[index4, 2]], 'k')
            # 相邻盘片孔位连线
            if index3 > 0:
                ax.plot([holes_before[index4, 0], holes[index4, 0]],
                        [holes_before[index4, 1], holes[index4, 1]],
                        [holes_before[index4, 2], holes[index4, 2]], '--', color=segment_color)

        holes_before = holes

    # 绘制中心弹性体
    T_new = np.dot(base_T, T[:, :, 0])
    arc_num = 10
    for index5 in range(1, arc_num + 1):
        V_ = -S * theta_rad * index5 / arc_num
        se3 = VecTose3(V_)
        T_curr = np.dot(base_T, MatrixExp6(se3))
        ax.plot([T_new[0, 3], T_curr[0, 3]],
                [T_new[1, 3], T_curr[1, 3]],
                [T_new[2, 3], T_curr[2, 3]], 'k', linewidth=1.2)
        T_new = T_curr

    # 修正绳长并计算舵机角度
    if temp_flag == 1:
        l1 = lc
        l2 = lc
        l3 = lc

    theta1 = (l1 - lc) / roller_r * 180 / np.pi
    theta2 = (l2 - lc) / roller_r * 180 / np.pi
    theta3 = (l3 - lc) / roller_r * 180 / np.pi

    # 计算本段末端变换矩阵（用于作为下一段的基座）
    end_T = np.dot(base_T, compute_T(-S * theta_rad))

    return theta1, theta2, theta3, end_T



