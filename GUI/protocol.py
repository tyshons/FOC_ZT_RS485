"""Shared serial protocol builders, parsers, and angle helpers for Dual-Axis Turntable Phase 2."""

import struct
import numpy as np

# 与下位机 FOC_Control.h 保持一致：俯仰有效区间默认沿角度增大方向从 300° 跨 0° 到 150°（运行时可调）。
FY_SOFT_LIMIT_MIN_DEG = 300.0
FY_SOFT_LIMIT_MAX_DEG = 150.0


def get_fy_soft_limits():
    """返回当前生效的俯仰软限位 (min_deg, max_deg)。"""
    return float(FY_SOFT_LIMIT_MIN_DEG), float(FY_SOFT_LIMIT_MAX_DEG)


def set_fy_soft_limits(min_deg, max_deg):
    """更新上位机运行时俯仰软限位（沿角度增大方向从 min_deg 到 max_deg，跨度 5°~355°）。"""
    global FY_SOFT_LIMIT_MIN_DEG, FY_SOFT_LIMIT_MAX_DEG
    lo = normalize_angle_deg(min_deg)
    hi = normalize_angle_deg(max_deg)
    span = (hi - lo) % 360.0
    if not (5.0 <= span <= 355.0):
        raise ValueError("俯仰有效行程跨度必须在 5° 到 355° 之间")
    FY_SOFT_LIMIT_MIN_DEG = lo
    FY_SOFT_LIMIT_MAX_DEG = hi
    return lo, hi


def normalize_angle_deg(angle_deg):
    """把角度归一化到 [0, 360)。"""
    return float(angle_deg) % 360.0


def fy_angle_inside_limit(angle_deg):
    """判断角度是否处于俯仰轴允许区间。"""
    angle = normalize_angle_deg(angle_deg)
    if FY_SOFT_LIMIT_MIN_DEG <= FY_SOFT_LIMIT_MAX_DEG:
        return FY_SOFT_LIMIT_MIN_DEG <= angle <= FY_SOFT_LIMIT_MAX_DEG
    return angle >= FY_SOFT_LIMIT_MIN_DEG or angle <= FY_SOFT_LIMIT_MAX_DEG


def clamp_fy_target_angle(angle_deg):
    """把俯仰目标限制在允许区间，越界时取距离最近的边界。"""
    angle = normalize_angle_deg(angle_deg)
    if fy_angle_inside_limit(angle):
        return angle

    forward_to_min = (FY_SOFT_LIMIT_MIN_DEG - angle) % 360.0
    backward_to_max = (angle - FY_SOFT_LIMIT_MAX_DEG) % 360.0
    if forward_to_min <= backward_to_max:
        return FY_SOFT_LIMIT_MIN_DEG
    return FY_SOFT_LIMIT_MAX_DEG


def fy_limited_angle_error(target_deg, actual_deg):
    """按 300°→0°→150° 允许行程计算带方向的位置误差。"""
    target_position = (
        clamp_fy_target_angle(target_deg) - FY_SOFT_LIMIT_MIN_DEG
    ) % 360.0
    actual = normalize_angle_deg(actual_deg)
    if fy_angle_inside_limit(actual):
        actual_position = (actual - FY_SOFT_LIMIT_MIN_DEG) % 360.0
        return target_position - actual_position

    forward_to_min = (FY_SOFT_LIMIT_MIN_DEG - actual) % 360.0
    backward_to_max = (actual - FY_SOFT_LIMIT_MAX_DEG) % 360.0
    if forward_to_min <= backward_to_max:
        return forward_to_min
    return -backward_to_max


# ----------------------------------------------------------------------
# Basic Servo / Tracking / Power / Payload / PID Frame Builders
# ----------------------------------------------------------------------
def build_axis_power_frame(axis, enable):
    """构造 7 字节单轴使能/停机帧。"""
    body = [0x01 if enable else 0x00, int(axis)]
    chk = sum(body) & 0xFF
    return bytes([0xA5, 0x5A] + body + [chk, 0x0D, 0x0A])


def build_tracking_enable_command(enabled):
    """构造上位机到下位机的跟踪模式开关帧。"""
    frame = bytearray([0xA5, 0x5A, 0x03, 0x04, 0x01 if enabled else 0x00])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_dual_angle_frame(az_deg, el_deg):
    """构造双轴目标角度指令帧。"""
    frame = bytearray([0xA5, 0x5A, 0x02, 0x01])
    frame.extend(struct.pack("<f", float(az_deg)))
    frame.extend(struct.pack("<f", float(el_deg)))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_single_angle_frame(axis, angle_deg):
    """构造单轴目标角度指令帧。"""
    frame = bytearray([0xA5, 0x5A, 0x02, 0x01, int(axis)])
    frame.extend(struct.pack("<f", float(angle_deg)))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_speed_frame(axis, speed_rpm):
    """构造单轴速度目标指令帧 (RPM)。"""
    frame = bytearray([0xA5, 0x5A, 0x02, 0x02, int(axis)])
    frame.extend(struct.pack("<f", float(speed_rpm)))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_target_query_frame():
    """构造 0x05/0x13 期望角度查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x13])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_pid_query_frame(mode_code, axis_code, loop_code=0xFF):
    """构造 0x05/0x10 PID 参数查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x10, int(mode_code), int(axis_code), int(loop_code)])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_pid_set_frame(mode_code, feature_code, axis_code, loop_code, params):
    """构造 PID 参数下发帧，并校核固件允许范围。"""
    if any(not np.isfinite(x) or not 0.0 <= float(x) <= bound
           for x, bound in zip(params, (100.0, 1000.0, 1.0))):
        raise ValueError("PID 参数超出固件允许范围 (Kp:0~100, Ki:0~1000, Kd:0~1)")
    frame = bytearray([
        0xA5, 0x5A, int(mode_code), int(feature_code),
        int(axis_code), int(loop_code),
    ])
    for value in params:
        frame.extend(struct.pack("<f", float(value)))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_payload_feature_frame(current_mode, feature_name, turn_on):
    """构造光电载荷（可见光/红外/激光测距）控制帧。"""
    if current_mode == "tracking":
        mode_byte = 0x03
        code_map = {"visible_light": 0x00, "infrared": 0x01, "laser": 0x02}
    else:
        mode_byte = 0x02
        code_map = {"visible_light": 0x03, "infrared": 0x04, "laser": 0x05}
    frame = bytearray([0xA5, 0x5A, mode_byte, code_map[feature_name], 0x01 if turn_on else 0x00])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


# ----------------------------------------------------------------------
# Electrical Angle & ADC Current Calibration Protocol (0x05/0x19, 0x20, 0x21)
# ----------------------------------------------------------------------
ELECTRICAL_CALIBRATION_ACTION_START = 0x01
ELECTRICAL_CALIBRATION_ACTION_CAPTURE = 0x02
ELECTRICAL_CALIBRATION_ACTION_STOP = 0x03
ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET = 0x04

ELECTRICAL_CALIBRATION_ACTION_NAMES = {
    ELECTRICAL_CALIBRATION_ACTION_START: "开始固定Ud标定",
    ELECTRICAL_CALIBRATION_ACTION_CAPTURE: "采集偏置并停机",
    ELECTRICAL_CALIBRATION_ACTION_STOP: "停止标定并停机",
    ELECTRICAL_CALIBRATION_ACTION_SET_OFFSET: "手动应用偏置",
}

FOC_FAULT_NAMES = {
    0: "无故障",
    1: "开机等待SSI超时",
    2: "运行中SSI数据超时",
    3: "PWM启动失败",
    4: "RS485失联，实际功率状态未知",
    5: "相电流异常",
    6: "母线电压异常",
    7: "控制中断停滞",
    8: "标定超时",
    9: "控制计算异常",
}


def build_electrical_calibration_command(action, axis, value=0.0):
    """构造 13 字节 0x05/0x20 电角度标定控制帧。"""
    action = int(action)
    axis = int(axis)
    value = float(value)
    if action not in ELECTRICAL_CALIBRATION_ACTION_NAMES:
        raise ValueError("未知的电角度标定动作")
    if axis not in (0x00, 0x01):
        raise ValueError("电角度标定轴必须为方位或俯仰")
    if not np.isfinite(value):
        raise ValueError("电角度标定参数必须是有限数")
    if action == ELECTRICAL_CALIBRATION_ACTION_START and value <= 0.0:
        raise ValueError("标定Ud必须大于0")

    frame = bytearray([0xA5, 0x5A, 0x05, 0x20, action, axis])
    frame.extend(struct.pack("<f", value))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_electrical_calibration_query_frame():
    """构造 7 字节 0x05/0x20 标定状态查询帧（同时用作 Phase 2 主机心跳帧）。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x20])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_adc_phase_current_query_frame(axis):
    """构造 8 字节 0x05/0x19 指定轴三相电流查询帧。"""
    axis = int(axis)
    if axis not in (0x00, 0x01):
        raise ValueError("ADC电流查询轴必须为方位或俯仰")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x19, axis])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_adc_current_offset_calibration_frame(axis):
    """构造 9 字节 0x05/0x19 指定轴电流零点重采帧。"""
    axis = int(axis)
    if axis not in (0x00, 0x01):
        raise ValueError("ADC电流零点标定轴必须为方位或俯仰")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x19, axis, 0x01])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_adc_phase_current_report_frame(frame):
    """解析 21 字节 0x05/0x19 指定轴三相处理电流回报。"""
    frame = bytes(frame)
    if len(frame) != 21:
        raise ValueError("ADC三相电流帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x19" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("ADC三相电流帧头尾错误")
    if (sum(frame[2:18]) & 0xFF) != frame[18]:
        raise ValueError("ADC三相电流帧校验失败")
    if frame[4] not in (0x00, 0x01):
        raise ValueError("ADC三相电流帧轴号错误")
    currents = struct.unpack("<fff", frame[6:18])
    if not all(np.isfinite(value) for value in currents):
        raise ValueError("ADC三相电流帧包含无效数值")
    return {
        "axis": frame[4],
        "calibrated": bool(frame[5]),
        "current_u": currents[0],
        "current_v": currents[1],
        "current_w": currents[2],
    }


def parse_electrical_calibration_report_frame(frame):
    """解析 37 字节 0x05/0x21 双轴电角度标定状态帧。"""
    frame = bytes(frame)
    if len(frame) != 37:
        raise ValueError("电角度标定状态帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x21" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("电角度标定状态帧头尾错误")
    if (sum(frame[2:34]) & 0xFF) != frame[34]:
        raise ValueError("电角度标定状态帧校验失败")

    values = struct.unpack("<ffffff", frame[8:32])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("电角度标定状态帧包含无效数值")
    return {
        "active_mask": frame[4],
        "last_action": frame[5],
        "last_axis": frame[6],
        "accepted": bool(frame[7]),
        "current_angle_sp": values[0],
        "current_angle_fy": values[1],
        "offset_sp": values[2],
        "offset_fy": values[3],
        "ud_target_sp": values[4],
        "ud_target_fy": values[5],
        "power_state_sp": frame[32],
        "power_state_fy": frame[33],
    }


# ----------------------------------------------------------------------
# Position-Domain Experiment, ESO, LFF & Sweep Protocol (0x05/0x15..0x1F)
# ----------------------------------------------------------------------
EXPERIMENT_MODE_NAMES = {
    0: "基线",
    1: "ESO",
    2: "固定前馈",
    3: "ESO + 固定前馈",
    4: "ESO + 学习前馈",
    5: "完整组合",
    6: "固定前馈扫频",
}

EXPERIMENT_SWEEP_STATE_NAMES = {
    0: "空闲/等待整圈",
    1: "正注入稳定（验收完整圈）",
    2: "正注入测量（累计合格圈）",
    3: "负注入稳定（验收完整圈）",
    4: "负注入测量（累计合格圈）",
    5: "全部完成",
}


def build_experiment_config_frame(mode, flags, learning_mode,
                                  start_order, end_order, injection_a,
                                  noise_seed=0x13579BDF):
    """构造下位机 0x05/0x15 实验配置帧。"""
    mode = int(mode)
    flags = int(flags)
    learning_mode = int(learning_mode)
    start_order = int(start_order)
    end_order = int(end_order)
    injection_a = float(injection_a)
    noise_seed = int(noise_seed)

    if mode not in EXPERIMENT_MODE_NAMES:
        raise ValueError("实验模式必须在0到6之间")
    if not 0 <= flags <= 0x1F:
        raise ValueError("实验标志超出范围")
    if not 0 <= learning_mode <= 2:
        raise ValueError("学习模式必须在0到2之间")
    if not 1 <= start_order <= 40:
        raise ValueError("起始阶次必须在1到40之间")
    if not start_order <= end_order <= 40:
        raise ValueError("结束阶次必须不小于起始阶次且不超过40")
    injection_limit = 0.10 if mode == 6 else 0.20
    if not np.isfinite(injection_a) or not 0.0 <= injection_a <= injection_limit:
        raise ValueError(f"注入幅值必须在0到{injection_limit:.2f} A之间")
    if not 1 <= noise_seed <= 0xFFFFFFFF:
        raise ValueError("随机扰动种子必须在1到4294967295之间")

    frame = bytearray([
        0xA5, 0x5A, 0x05, 0x15, mode, flags, learning_mode,
        start_order, end_order,
    ])
    frame.extend(struct.pack("<f", injection_a))
    frame.extend(struct.pack("<I", noise_seed))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_experiment_query_frame():
    """构造下位机 0x05/0x15 实验状态查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x15])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_experiment_report_frame(frame):
    """解析下位机 33 字节 0x05/0x16 实验状态帧。"""
    frame = bytes(frame)
    if len(frame) != 33:
        raise ValueError("实验状态帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x16" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("实验状态帧头尾错误")
    if (sum(frame[2:30]) & 0xFF) != frame[30]:
        raise ValueError("实验状态帧校验失败")

    values = struct.unpack("<ffff", frame[14:30])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("实验状态帧包含无效电流")

    return {
        "active_mode": frame[4],
        "requested_mode": frame[5],
        "runtime_enabled": bool(frame[6]),
        "learning_active": bool(frame[7]),
        "learning_requested": bool(frame[8]),
        "learning_mode": frame[9],
        "sweep_state": frame[10],
        "active_order": frame[11],
        "sweep_complete": bool(frame[12]),
        "completed_order_count": frame[13],
        "iq_feedback_a": values[0],
        "iq_fixed_ff_a": values[1],
        "iq_learning_ff_a": values[2],
        "iq_eso_a": values[3],
    }


def build_eso_config_frame(bandwidth_rad_s, compensation_gain, current_limit_a):
    """构造下位机 0x05/0x1B ESO 运行时配置帧。"""
    bandwidth_rad_s = float(bandwidth_rad_s)
    compensation_gain = float(compensation_gain)
    current_limit_a = float(current_limit_a)
    values = (bandwidth_rad_s, compensation_gain, current_limit_a)
    if not all(np.isfinite(value) for value in values):
        raise ValueError("ESO参数必须是有限数")
    if not 5.0 <= bandwidth_rad_s <= 60.0:
        raise ValueError("ESO带宽必须在5到60 rad/s之间")
    if not 0.0 <= compensation_gain <= 1.0:
        raise ValueError("ESO补偿增益必须在0到1之间")
    if not 0.0 <= current_limit_a <= 2.0:
        raise ValueError("ESO独立限幅必须在0到2 A之间")

    frame = bytearray([0xA5, 0x5A, 0x05, 0x1B, 0x01])
    frame.extend(struct.pack("<fff", *values))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_eso_query_frame():
    """构造下位机 0x05/0x1B ESO 状态查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1B])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_eso_report_frame(frame):
    """解析下位机 67 字节 0x05/0x1C ESO 配置和状态帧。"""
    frame = bytes(frame)
    if len(frame) != 67:
        raise ValueError("ESO状态帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x1C" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("ESO状态帧头尾错误")
    if (sum(frame[2:64]) & 0xFF) != frame[64]:
        raise ValueError("ESO状态帧校验失败")

    values = struct.unpack("<ffffffffffff", frame[8:56])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("ESO状态帧包含无效数值")
    saturation_count, update_count = struct.unpack("<II", frame[56:64])
    return {
        "active_mode": frame[4],
        "eso_active": bool(frame[5]),
        "saturated": bool(frame[6]),
        "config_accepted": bool(frame[7]),
        "bandwidth_rad_s": values[0],
        "compensation_gain": values[1],
        "current_limit_a": values[2],
        "iq_eso_raw_a": values[3],
        "iq_eso_a": values[4],
        "iq_composite_a": values[5],
        "iq_feedback_a": values[6],
        "iq_fixed_ff_a": values[7],
        "z1_rad_s": values[8],
        "z2_rad_s2": values[9],
        "speed_error_rad_s": values[10],
        "residual_torque_nm": values[11],
        "saturation_count": saturation_count,
        "update_count": update_count,
    }


def build_lff_query_frame():
    """构造下位机 0x05/0x1D 学习前馈状态查询帧。"""
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1D])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_lff_report_frame(frame):
    """解析新 80 字节或旧 51 字节 0x05/0x1D 学习前馈状态帧。"""
    frame = bytes(frame)
    if len(frame) not in (51, 80):
        raise ValueError("学习前馈状态帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x1D" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("学习前馈状态帧头尾错误")
    checksum_index = 48 if len(frame) == 51 else 77
    if (sum(frame[2:checksum_index]) & 0xFF) != frame[checksum_index]:
        raise ValueError("学习前馈状态帧校验失败")

    current_bin = struct.unpack("<H", frame[10:12])[0]
    counters = struct.unpack("<IIII", frame[12:28])
    values = struct.unpack("<fffff", frame[28:48])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("学习前馈状态帧包含无效数值")
    status = {
        "active_mode": frame[4],
        "learning_active": bool(frame[5]),
        "learning_requested": bool(frame[6]),
        "learning_mode": frame[7],
        "active_table_index": frame[8],
        "selected_order_count": frame[9],
        "current_bin": current_bin,
        "revolution_count": counters[0],
        "covered_revolution_count": counters[1],
        "update_count": counters[2],
        "dropped_revolution_count": counters[3],
        "last_coverage": values[0],
        "rho_mean": values[1],
        "table_rms_current_a": values[2],
        "table_peak_current_a": values[3],
        "iq_learning_ff_a": values[4],
    }
    if len(frame) == 80:
        extended = struct.unpack("<ffffff", frame[48:72])
        if not all(np.isfinite(value) for value in extended):
            raise ValueError("学习前馈状态帧扩展字段包含无效数值")
        noise_seed = struct.unpack("<I", frame[72:76])[0]
        state_flags = frame[76]
        status.update({
            "global_rho": extended[0],
            "iq_learning_dc_a": extended[1],
            "iq_learning_ac_a": extended[2],
            "table_mean_current_a": extended[3],
            "iq_training_noise_a": extended[4],
            "training_noise_amplitude_a": extended[5],
            "training_noise_seed": noise_seed,
            "training_noise_enabled": bool(state_flags & 0x01),
            "learning_frozen": bool(state_flags & 0x02),
        })
    else:
        status.update({
            "global_rho": status["rho_mean"],
            "iq_learning_dc_a": 0.0,
            "iq_learning_ac_a": status["iq_learning_ff_a"],
            "table_mean_current_a": 0.0,
            "iq_training_noise_a": 0.0,
            "training_noise_amplitude_a": 0.0,
            "training_noise_seed": 0,
            "training_noise_enabled": False,
            "learning_frozen": (
                not status["learning_requested"] and status["update_count"] > 0
            ),
        })
    return status


def build_lff_order_query_frame(order):
    """构造 0x05/0x1E 单阶学习诊断查询帧。"""
    order = int(order)
    if not 0 <= order <= 40:
        raise ValueError("学习诊断阶次必须在0到40之间")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1E, order])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_lff_order_report_frame(frame):
    """解析 35 字节 0x05/0x1E 单阶学习诊断回报。"""
    frame = bytes(frame)
    if len(frame) != 35:
        raise ValueError("学习逐阶诊断帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x1E" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("学习逐阶诊断帧头尾错误")
    if (sum(frame[2:32]) & 0xFF) != frame[32]:
        raise ValueError("学习逐阶诊断帧校验失败")
    values = struct.unpack("<fffff", frame[8:28])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("学习逐阶诊断帧包含无效数值")
    if frame[4] > 40:
        raise ValueError("学习逐阶诊断帧阶次超出范围")
    return {
        "order": frame[4],
        "selected": bool(frame[5]),
        "learning_mode": frame[6],
        "rho": values[0],
        "residual_cos_current_a": values[1],
        "residual_sin_current_a": values[2],
        "learned_cos_current_a": values[3],
        "learned_sin_current_a": values[4],
        "update_count": struct.unpack("<I", frame[28:32])[0],
    }


def build_lff_table_query_frame(start_bin):
    """构造 0x05/0x1F 学习交流表分块查询帧。"""
    start_bin = int(start_bin)
    if not 0 <= start_bin < 720:
        raise ValueError("学习表起始位置槽必须在0到719之间")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1F])
    frame.extend(struct.pack("<H", start_bin))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_lff_table_report_frame(frame):
    """解析 79 字节 0x05/0x1F 学习交流表分块回报。"""
    frame = bytes(frame)
    if len(frame) != 79:
        raise ValueError("学习表分块帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x1F" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("学习表分块帧头尾错误")
    if (sum(frame[2:76]) & 0xFF) != frame[76]:
        raise ValueError("学习表分块帧校验失败")
    count = frame[6]
    if count > 16:
        raise ValueError("学习表分块数量错误")
    values = struct.unpack("<ffffffffffffffff", frame[12:76])
    dc_current_a = struct.unpack("<f", frame[8:12])[0]
    if (not np.isfinite(dc_current_a) or
            not all(np.isfinite(value) for value in values[:count])):
        raise ValueError("学习表分块包含无效数值")
    return {
        "start_bin": struct.unpack("<H", frame[4:6])[0],
        "count": count,
        "active_table_index": frame[7],
        "dc_current_a": dc_current_a,
        "ac_current_a": list(values[:count]),
    }


def build_sweep_result_query_frame(order):
    """构造按机械阶次读取固定前馈扫频结果的 0x05/0x1A 查询帧。"""
    order = int(order)
    if not 1 <= order <= 40:
        raise ValueError("扫频结果阶次必须在1到40之间")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x1A, order])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_sweep_result_report_frame(frame):
    """解析下位机 37 字节 0x05/0x1A 单阶扫频结果帧。"""
    frame = bytes(frame)
    if len(frame) != 37:
        raise ValueError("扫频结果帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x1A" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("扫频结果帧头尾错误")
    if (sum(frame[2:34]) & 0xFF) != frame[34]:
        raise ValueError("扫频结果帧校验失败")
    order = frame[4]
    if not 1 <= order <= 40:
        raise ValueError("扫频结果帧阶次超出范围")
    values = struct.unpack("<fffffff", frame[6:34])
    if not all(np.isfinite(value) for value in values):
        raise ValueError("扫频结果帧包含无效数值")
    return {
        "order": order,
        "valid": bool(frame[5]),
        "baseline_cos_rpm": values[0],
        "baseline_sin_rpm": values[1],
        "response_cos_rpm_per_a": values[2],
        "response_sin_rpm_per_a": values[3],
        "response_magnitude_rpm_per_a": values[4],
        "recommended_cos_current_a": values[5],
        "recommended_sin_current_a": values[6],
        "recommended_magnitude_a": float(np.hypot(values[5], values[6])),
    }


# ----------------------------------------------------------------------
# Persistent Flash Config & FY Soft Limit Protocol (0x05 / 0x22)
# ----------------------------------------------------------------------
CONFIG_ACTION_QUERY = 0x00
CONFIG_ACTION_SAVE_FLASH = 0x01
CONFIG_ACTION_RESET_DEFAULTS = 0x02
CONFIG_ACTION_SET_FY_LIMITS = 0x03

CONFIG_ACTION_NAMES = {
    CONFIG_ACTION_QUERY: "配置查询",
    CONFIG_ACTION_SAVE_FLASH: "保存到 Flash",
    CONFIG_ACTION_RESET_DEFAULTS: "恢复出厂默认并清空 Flash",
    CONFIG_ACTION_SET_FY_LIMITS: "设置俯仰软限位",
}


def build_config_query_frame(axis):
    """构造 8 字节 0x05/0x22 配置与 Flash 状态查询帧。"""
    axis = int(axis)
    if axis not in (0x00, 0x01):
        raise ValueError("轴号必须为 0 (SP) 或 1 (FY)")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x22, axis])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_config_save_flash_frame(axis):
    """构造 9 字节 0x05/0x22 保存当前轴参数到内部 Flash 指令帧（需停机态）。"""
    axis = int(axis)
    if axis not in (0x00, 0x01):
        raise ValueError("轴号必须为 0 (SP) 或 1 (FY)")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x22, axis, CONFIG_ACTION_SAVE_FLASH])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_config_reset_flash_frame(axis):
    """构造 9 字节 0x05/0x22 恢复出厂默认并清空 Flash 指令帧（需停机态）。"""
    axis = int(axis)
    if axis not in (0x00, 0x01):
        raise ValueError("轴号必须为 0 (SP) 或 1 (FY)")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x22, axis, CONFIG_ACTION_RESET_DEFAULTS])
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def build_fy_limits_set_frame(min_deg, max_deg):
    """构造 17 字节 0x05/0x22 设置俯仰软限位指令帧（需俯仰轴停机态）。"""
    lo = normalize_angle_deg(min_deg)
    hi = normalize_angle_deg(max_deg)
    span = (hi - lo) % 360.0
    if not (5.0 <= span <= 355.0):
        raise ValueError("俯仰有效行程跨度必须在 5° 到 355° 之间")
    frame = bytearray([0xA5, 0x5A, 0x05, 0x22, 0x01, CONFIG_ACTION_SET_FY_LIMITS])
    frame.extend(struct.pack("<ff", lo, hi))
    frame.append(sum(frame[2:]) & 0xFF)
    frame.extend(b"\x0D\x0A")
    return bytes(frame)


def parse_config_report_frame(frame):
    """解析 23 字节 0x05/0x22 配置与 Flash 状态回报帧。"""
    frame = bytes(frame)
    if len(frame) != 23:
        raise ValueError("配置状态帧长度错误")
    if frame[:4] != b"\xA5\x5A\x05\x22" or frame[-2:] != b"\x0D\x0A":
        raise ValueError("配置状态帧头尾错误")
    if (sum(frame[2:20]) & 0xFF) != frame[20]:
        raise ValueError("配置状态帧校验失败")
    if frame[4] not in (0x00, 0x01):
        raise ValueError("配置状态帧轴号错误")
    fy_min, fy_max = struct.unpack("<ff", frame[8:16])
    if not (np.isfinite(fy_min) and np.isfinite(fy_max)):
        raise ValueError("配置状态帧包含无效限位值")
    seq = struct.unpack("<I", frame[16:20])[0]
    return {
        "axis": frame[4],
        "last_action": frame[5],
        "accepted": bool(frame[6]),
        "flash_valid": bool(frame[7] & 0x01),
        "fy_limit_min_deg": float(fy_min),
        "fy_limit_max_deg": float(fy_max),
        "flash_sequence": int(seq),
    }
