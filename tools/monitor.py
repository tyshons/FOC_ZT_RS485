#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
FOC_ZT_RS485 上位机串口实时监控工具

读取主控 F407 的 USART1 (USB_TTL, 115200 8N1) 输出, 实时解析并显示:
  - 位置帧 (12B): 两轴角度
  - 遥测帧 (33B): 速度 / iq / id / 功率
  - 健康帧 (57B): 故障码 / SSI 帧龄 / SSI 错误计数 / 通信计数

用法:
  python monitor.py                          # 自动列出并选择 COM 口
  python monitor.py COM4                     # 直接指定 COM 口
  python monitor.py COM4 115200              # 指定 COM 口和波特率
  python monitor.py --log dump.csv           # 同时把数据存到 CSV
"""

import sys
import struct
import time
import argparse
import threading

try:
    import serial
    from serial.tools import list_ports
except ImportError:
    print("缺少 pyserial, 请先安装:  pip install pyserial")
    sys.exit(1)

# ---- 协议常量 (与 legacy_protocol.h / rs485_protocol.h 一致) ----
TT_HEAD0, TT_HEAD1 = 0xA5, 0x5A
TT_TAIL0, TT_TAIL1 = 0x0D, 0x0A
TT_MODE_EXT = 5
TT_EXT_TELEMETRY_REPORT = 0x12
TT_EXT_HEALTH_REPORT = 0x18

RS_LINK_FAULT = 4

# 故障码名称 (与原上位机故障名称表对应)
FAULT_NAMES = {
    0: "无故障",
    1: "开机等待SSI超时",
    2: "运行中SSI超时",
    3: "PWM启动失败",
    4: "RS485失联",
}

AXIS_NAMES = {0: "水平轴SP", 1: "俯仰轴FY"}


class FrameParser:
    """流式解析 legacy 协议帧, 返回 (kind, mode, function, full_frame) 或 None.

    协议特点:
      - 位置帧: A5 5A + 8字节(两轴float) + 0D 0A, 共12字节, 无mode/func, 无校验和
      - 遥测帧: A5 5A 05 12 + 数据 + 校验 + 0D 0A, 共33字节
      - 健康帧: A5 5A 05 18 + 数据 + 校验 + 0D 0A, 共57字节
      扩展帧 [2]=0x05(TT_MODE_EXT), 位置帧 [2] 是角度数据(通常非0x05).
    """

    # 扩展帧长表: function -> 帧长 (mode 均为 TT_MODE_EXT=0x05)
    EXT_FRAME_LEN = {
        TT_EXT_TELEMETRY_REPORT: 33,
        TT_EXT_HEALTH_REPORT: 57,
    }
    POS_FRAME_LEN = 12

    def __init__(self):
        self.buf = bytearray()

    def feed(self, byte):
        self.buf.append(byte)
        # 丢弃缓冲区开头不是帧头的字节
        while len(self.buf) >= 2 and not (self.buf[0] == TT_HEAD0 and self.buf[1] == TT_HEAD1):
            self.buf.pop(0)
        if len(self.buf) < 4:
            return None
        # 判断帧类型: [2]==0x05 是扩展帧, 否则按位置帧处理
        if self.buf[2] == TT_MODE_EXT:
            func = self.buf[3]
            size = self.EXT_FRAME_LEN.get(func)
            if size is None:
                self.buf.pop(0)  # 未知扩展帧, 丢弃重找
                return None
            if len(self.buf) < size:
                return None
            frame = bytes(self.buf[:size])
            self.buf = self.buf[size:]
            if not self._valid_ext(frame, size):
                return None
            return ("ext", TT_MODE_EXT, func, frame)
        else:
            size = self.POS_FRAME_LEN
            if len(self.buf) < size:
                return None
            frame = bytes(self.buf[:size])
            self.buf = self.buf[size:]
            if not self._valid_pos(frame):
                return None
            return ("pos", 0, 0, frame)

    @staticmethod
    def _valid_pos(frame):
        return frame[0] == TT_HEAD0 and frame[1] == TT_HEAD1 and \
               frame[10] == TT_TAIL0 and frame[11] == TT_TAIL1

    @staticmethod
    def _valid_ext(frame, size):
        if frame[0] != TT_HEAD0 or frame[1] != TT_HEAD1:
            return False
        if frame[size - 2] != TT_TAIL0 or frame[size - 1] != TT_TAIL1:
            return False
        checksum = sum(frame[2:size - 3]) & 0xFF
        return frame[size - 3] == checksum


class State:
    """保存两轴的最新快照."""

    def __init__(self):
        self.angle = [0.0, 0.0]
        self.speed = [0.0, 0.0]
        self.iq = [0.0, 0.0]
        self.id = [0.0, 0.0]
        self.power = [0, 0]
        self.fault = [0, 0]
        self.ssi_age = [0, 0]
        self.ssi_start_err = [0, 0]
        self.ssi_rejected = [0, 0]
        self.ssi_errors = [0, 0]
        self.valid_host = 0
        self.invalid_host = 0
        self.dropped = 0
        self.host_rx_err = 0
        self.frame_count = 0
        self.bad_frames = 0
        self.pos_count = 0
        self.tel_count = 0
        self.hlth_count = 0


def f32(b, off):
    return struct.unpack_from("<f", b, off)[0]


def u32(b, off):
    return struct.unpack_from("<I", b, off)[0]


def handle_frame(kind, mode, func, frame, state):
    state.frame_count += 1
    if kind == "pos":
        # 位置帧: A5 5A + 8字节两轴角度(float) + 0D 0A
        state.angle[0] = f32(frame, 2)
        state.angle[1] = f32(frame, 6)
        state.pos_count += 1
    elif kind == "ext" and func == TT_EXT_TELEMETRY_REPORT:
        for a in range(2):
            state.speed[a] = f32(frame, 4 + 4 * a)
            state.iq[a] = f32(frame, 12 + 8 * a)
            state.id[a] = f32(frame, 16 + 8 * a)
            state.power[a] = frame[28 + a]
        state.tel_count += 1
    elif kind == "ext" and func == TT_EXT_HEALTH_REPORT:
        for a in range(2):
            state.fault[a] = frame[4 + a]
            state.ssi_age[a] = u32(frame, 6 + 4 * a)
            state.ssi_start_err[a] = u32(frame, 14 + 4 * a)
            state.ssi_rejected[a] = u32(frame, 22 + 4 * a)
            state.ssi_errors[a] = u32(frame, 30 + 4 * a)
        state.valid_host = u32(frame, 38)
        state.invalid_host = u32(frame, 42)
        state.dropped = u32(frame, 46)
        state.host_rx_err = u32(frame, 50)
        state.hlth_count += 1


def fault_name(code):
    return FAULT_NAMES.get(code, f"未知故障{code}")


def render(state, dt, logfile):
    # 清屏 (Windows ANSI)
    sys.stdout.write("\033[2J\033[H")
    out = []
    out.append("=" * 68)
    out.append("  FOC_ZT_RS485 主从系统实时监控  (Ctrl+C 退出)")
    out.append("=" * 68)
    out.append(f"  帧统计: 位置帧 {state.pos_count} | 遥测帧 {state.tel_count} | "
               f"健康帧 {state.hlth_count} | 坏帧 {state.bad_frames} | 运行 {dt:.0f}s")
    out.append("-" * 68)

    for a in range(2):
        nm = AXIS_NAMES[a]
        online = state.fault[a] != RS_LINK_FAULT
        status = "在线" if online else "离线(RS485失联)"
        out.append(f"【{nm}】状态: {status}")
        out.append(f"    角度: {state.angle[a]:>10.3f} °   速度: {state.speed[a]:>9.3f} °/s")
        out.append(f"    iq: {state.iq[a]:>10.4f} A      id: {state.id[a]:>10.4f} A    功率级: {state.power[a]}")
        out.append(f"    故障码: {state.fault[a]} ({fault_name(state.fault[a])})")
        out.append(f"    SSI帧龄: {state.ssi_age[a]:>5d} ms | 启动错误 {state.ssi_start_err[a]:>6d} | "
                   f"拒绝样本 {state.ssi_rejected[a]:>6d} | 通信错误 {state.ssi_errors[a]:>6d}")
        out.append("-" * 68)

    out.append(f"  上位机通信: 有效帧 {state.valid_host} | 无效帧 {state.invalid_host} | "
               f"丢弃/发送错误 {state.dropped} | RX错误 {state.host_rx_err}")
    out.append("=" * 68)
    text = "\n".join(out)
    sys.stdout.write(text + "\n")

    if logfile:
        logfile.write(f"{time.time():.3f}," + ",".join(
            [f"{state.angle[0]:.4f}", f"{state.angle[1]:.4f}",
             f"{state.speed[0]:.4f}", f"{state.speed[1]:.4f}",
             f"{state.iq[0]:.4f}", f"{state.iq[1]:.4f}",
             f"{state.fault[0]}", f"{state.fault[1]}",
             f"{state.ssi_age[0]}", f"{state.ssi_age[1]}",
             f"{state.ssi_errors[0]}", f"{state.ssi_errors[1]}"]) + "\n")


def list_ports():
    ports = list(list_ports.comports())
    if not ports:
        print("未检测到可用串口。请确认 USB-TTL 已连接。")
        return []
    print("检测到以下串口:")
    for i, p in enumerate(ports):
        print(f"  [{i}] {p.device}  -  {p.description}")
    return ports


def main():
    ap = argparse.ArgumentParser(description="FOC_ZT_RS485 串口实时监控")
    ap.add_argument("port", nargs="?", help="COM 口, 如 COM4")
    ap.add_argument("baud", nargs="?", type=int, default=115200, help="波特率, 默认 115200")
    ap.add_argument("--log", help="CSV 日志文件路径")
    args = ap.parse_args()

    port = args.port
    if port is None:
        ports = list_ports()
        if not ports:
            return
        try:
            idx = int(input("请输入串口序号 (或直接回车退出): ").strip())
        except (ValueError, EOFError):
            return
        if idx < 0 or idx >= len(ports):
            print("序号无效")
            return
        port = ports[idx].device

    logfile = None
    if args.log:
        logfile = open(args.log, "w", encoding="utf-8")
        logfile.write("t,angle_sp,angle_fy,speed_sp,speed_fy,iq_sp,iq_fy,"
                      "fault_sp,fault_fy,age_sp,age_fy,ssierr_sp,ssierr_fy\n")

    print(f"打开串口 {port} @ {args.baud} ...")
    try:
        ser = serial.Serial(port, args.baud, timeout=0.05)
    except Exception as e:
        print(f"打开串口失败: {e}")
        if logfile:
            logfile.close()
        return

    parser = FrameParser()
    state = State()
    t0 = time.time()
    last_render = 0.0

    try:
        while True:
            data = ser.read(ser.in_waiting or 1)
            for b in data:
                res = parser.feed(b)
                if res is not None:
                    handle_frame(res[0], res[1], res[2], res[3], state)
            now = time.time()
            if now - last_render >= 0.2:
                render(state, now - t0, logfile)
                if logfile:
                    logfile.flush()
                last_render = now
    except KeyboardInterrupt:
        print("\n已退出。")
    finally:
        ser.close()
        if logfile:
            logfile.close()


if __name__ == "__main__":
    main()
