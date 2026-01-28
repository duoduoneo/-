import matplotlib.pyplot as plt
from robotics_config import three_segment_ik, init_segment_params, get_origin_T, init_3d_plot, update_3d_plot, \
    update_segment_params
from Forward_kinematic import calculate_segments_angles
from Receive_pack import receive_nine_ropes_data, init_serial

def main():

    # 串口配置
    SERIAL_PORT = "COM8"  # Windows：COMx | Linux：/dev/ttyUSB0 | Mac：/dev/tty.usbserial-xxx
    BAUDRATE = 115200
    TIMEOUT = 1
    FRAME_HEADER = b'\xAA\x05\xAF\xF1'  # 帧头（需与硬件一致）
    PACKET_LENGTH = 24  # 整帧长度：4(帧头)+1(长度)+18(9路数据)+1(校验和)=24？需根据实际硬件调整
    DATA_BYTES = 18  # 9路数据×2字节=18字节（需与硬件一致）

    # 绳索参数（需根据实际硬件校准）
    L0 = 10.0  # 绳索原始长度（cm）
    R = 2.0  # 绳索到中心轴的距离（cm）
    ADC_SCALE = 0.001  # ADC值转长度的比例系数（示例：1 ADC单位 = 0.001 cm）
    ADC_OFFSET = 10.0  # 长度偏移量（对应ADC=0时的长度）

    # 定义每段机械臂的硬件参数（可自定义不同段的参数）
    common_struct = {
        'r_disk': 17.5,  # 盘片半径
        'r_hole': 15,  # 绳孔距离
        'r_reel': 4,  # 缠绳辊半径
        'lc': 47 * 3,  # 每段中心弹性体长度
        'n': 1  # 每段建模分段数
    }

    ser = init_serial(SERIAL_PORT, BAUDRATE, TIMEOUT)  # 初始化串口
    segment1_params, segment2_params, segment3_params = init_segment_params(common_struct)
    origin_T = get_origin_T()
    fig, ax = init_3d_plot()

    #主循环
    receive_count = 0
    try:
        while True:
            ropes_adc, ts = receive_nine_ropes_data(ser, FRAME_HEADER, PACKET_LENGTH, DATA_BYTES)
            receive_count += 1

            # 计算3个分段的弯曲角、旋转角
            segments_angles = calculate_segments_angles(ropes_adc, L0, R, ADC_SCALE, ADC_OFFSET)

            # 3. 核心：将解算结果实时赋值给三个参数字典（关键步骤）
            update_segment_params(segment1_params, segments_angles, "segment_1")
            update_segment_params(segment2_params, segments_angles, "segment_2")
            update_segment_params(segment3_params, segments_angles, "segment_3")

            # 实时更新绘图
            update_3d_plot(ax, receive_count)

            # 5. 计算9个舵机角度并绘图
            all_theta = three_segment_ik(segment1_params, segment2_params, segment3_params, origin_T, ax)

            # 6. 输出9个舵机角度
            print("=== 9个舵机角度（°） ===")
            print(f"第一段舵机：舵机1={all_theta[0]:.2f}, 舵机2={all_theta[1]:.2f}, 舵机3={all_theta[2]:.2f}")
            print(f"第二段舵机：舵机4={all_theta[3]:.2f}, 舵机5={all_theta[4]:.2f}, 舵机6={all_theta[5]:.2f}")
            print(f"第三段舵机：舵机7={all_theta[6]:.2f}, 舵机8={all_theta[7]:.2f}, 舵机9={all_theta[8]:.2f}")

            # 刷新画布（核心！）
            plt.draw()
            plt.pause(0.01)  # 暂停极短时间，保证画面刷新（可根据需求调整，如0.001）

    except KeyboardInterrupt:  # 捕获Ctrl+C退出信号
        print("\n程序被手动终止！")
    finally:
        # 收尾工作：关闭串口、关闭交互模式、显示最终图像
        ser.close()
        plt.ioff()  # 关闭交互模式
        plt.show()  # 显示最终状态（可选）
        print(f"串口已关闭，共接收{receive_count}帧数据！")

if __name__ == "__main__":
    main()