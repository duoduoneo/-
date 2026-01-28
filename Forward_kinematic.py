import math


# ---------------------- 正向运动学函数（复用） ----------------------
def forward_kinematic(L1, L2, L3, L0, R):
    """
    输入:
        L1, L2, L3 - 三根绳索的当前长度
        L0 - 未弯曲时的原始长度
        R - 绳索到中心轴的距离
    输出:
        theta - 弯曲角(弧度)
        phi - 旋转角(弧度)
    """
    # 计算长度变化量（相对原始长度）
    dL1 = L1 - L0
    dL2 = L2 - L0
    dL3 = L3 - L0

    # 去除纯伸缩分量（使用与平均值的偏差来解算弯曲）
    dL_mean = (dL1 + dL2 + dL3) / 3
    e1 = dL1 - dL_mean
    e2 = dL2 - dL_mean
    e3 = dL3 - dL_mean

    # 计算弯曲角（仅由差值决定）
    theta = math.sqrt(e1 ** 2 + e2 ** 2 + e3 ** 2) / R

    # 处理接近直线的情况（避免除零错误）
    if theta < 1e-6:
        phi = 0.0
        return theta, phi

    # 计算旋转角（使用差值）
    a = (-e1 - e2 + 2 * e3) / (3 * R * theta)
    b = (e1 - e2) / (math.sqrt(3) * R * theta)
    phi = math.atan2(b, a)

    return theta, phi


# ---------------------- ADC值转绳索长度（需根据硬件校准） ----------------------
def adc_to_length(adc_value, scale=0.01, offset=10.0):
    """
    将ADC值转换为实际绳索长度（示例转换关系，需根据硬件校准）
    输入:
        adc_value - 12位ADC值（0-4095）
        scale     - 比例系数（长度/ADC单位）
        offset    - 零位偏移（原始长度L0）
    输出:
        length    - 绳索实际长度（单位：cm/m，需统一）
    """
    # 示例公式：长度 = 偏移量 + ADC值 × 比例系数
    return offset + adc_value * scale


# ---------------------- 多分段角度解算主函数 ----------------------
def calculate_segments_angles(ropes_adc, L0, R, scale=0.01, offset=10.0):
    """
    将9路ADC值拆分为3个分段，计算每个分段的弯曲角和旋转角
    输入:
        ropes_adc - 9路绳索的ADC值列表
        L0        - 绳索原始长度（未弯曲）
        R         - 绳索到中心轴的距离
        scale     - ADC转长度的比例系数
        offset    - ADC转长度的偏移量
    输出:
        segments_result - 字典，包含3个分段的角度结果
    """
    # 拆分9路数据为3个分段（每3根为一个分段）
    segment1_adc = ropes_adc[0:3]  # 分段1：绳索1、2、3
    segment2_adc = ropes_adc[3:6]  # 分段2：绳索4、5、6
    segment3_adc = ropes_adc[6:9]  # 分段3：绳索7、8、9

    segments_result = {}
    # 遍历每个分段计算角度
    for i, seg_adc in enumerate([segment1_adc, segment2_adc, segment3_adc], 1):
        # ADC值转实际长度
        L1 = adc_to_length(seg_adc[0], scale, offset)
        L2 = adc_to_length(seg_adc[1], scale, offset)
        L3 = adc_to_length(seg_adc[2], scale, offset)

        # 调用正向运动学计算角度
        theta, phi = forward_kinematic(L1, L2, L3, L0, R)

        # 保存结果（弧度+角度转换）
        segments_result[f"segment_{i}"] = {
            "theta_rad": round(theta, 6),
            "theta_deg": round(math.degrees(theta), 2),
            "phi_rad": round(phi, 6),
            "phi_deg": round(math.degrees(phi), 2),
            "ropes_length": [round(L1, 4), round(L2, 4), round(L3, 4)]  # 该分段3根绳索长度
        }

    return segments_result









