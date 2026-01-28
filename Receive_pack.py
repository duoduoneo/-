import serial
import time

def init_serial(port, baudrate=115200, timeout=1):
    #初始化串口并返回串口对象
    ser = serial.Serial(
        port=SERIAL_PORT,
        baudrate=BAUDRATE,
        parity=serial.PARITY_NONE,
        stopbits=serial.STOPBITS_ONE,
        bytesize=serial.EIGHTBITS,
        timeout=TIMEOUT
    )
    print(f"成功打开串口: {SERIAL_PORT}")
    return ser


def receive_nine_ropes_data(s: serial.Serial, header: bytes, packet_len: int, data_bytes: int):
    """
    从串口读取一帧数据，解析出9路绳索长度对应的ADC值
    输入:
        s           - 已初始化的Serial对象
        header      - 帧头字节串（如b'\xAA\x05\xAF\xF1'）
        packet_len  - 整帧长度（字节）
        data_bytes  - 负载数据字节数（应为9*2=18，需根据硬件调整）
    输出:
        ropes_adc   - 1x9的列表，9路绳索的12位ADC值（0-4095）
        timestamp   - 采集时间戳
    """
    data_buffer = bytearray()
    ropes_adc = []
    timestamp = None
    found = False
    header_len = len(header)

    while not found:
        if s.in_waiting > 0:
            new_data = s.read(s.in_waiting)
            data_buffer.extend(new_data)
            buffer_len = len(data_buffer)

            # 查找帧头
            header_index = -1
            for i in range(buffer_len - header_len + 1):
                if data_buffer[i:i + header_len] == header:
                    header_index = i
                    break

            if header_index != -1:
                # 检查帧完整性
                if buffer_len >= header_index + packet_len:
                    packet = data_buffer[header_index:header_index + packet_len]

                    # 校验数据长度字段（第5字节，索引4）
                    if packet[4] == data_bytes:
                        # 校验和检查
                        sum_calc = sum(packet[:-1])
                        if sum_calc % 256 == packet[-1]:
                            found = True
                            timestamp = time.time()

                            # 解析9个12位ADC值（大端模式）
                            ropes_adc = [0] * 9
                            for k in range(9):
                                high_idx = 4 + 2 * k + 1  # 帧头后第5字节开始（索引4），每个值占2字节
                                low_idx = high_idx + 1
                                val16 = (packet[high_idx] << 8) | packet[low_idx]
                                ropes_adc[k] = min(4095, val16)  # 限制为12位范围
                        else:
                            del data_buffer[:header_index + 1]  # 校验和失败，滑动缓冲区
                    else:
                        del data_buffer[:header_index + 1]  # 长度不匹配，滑动缓冲区

            # 限制缓冲区大小，防止溢出
            if len(data_buffer) > 4096:
                data_buffer = data_buffer[-1024:]
        else:
            time.sleep(0.01)

    return ropes_adc, timestamp
