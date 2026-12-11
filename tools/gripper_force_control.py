#!/usr/bin/env python3
# GEN4 高速板接触力控制器：从 Mini PC 读取 USB CDC，通过现有 HTTP 接口控制夹爪。
# 槽号按协议为 1–4。法向力使用传感器坐标系 Fz [N]，全开时去零。
# 本程序显示闭合度 [%]（0=全开）；现有驱动接收开度 [%]（100=全开）。
from __future__ import annotations

import argparse
from collections import deque
from dataclasses import dataclass
import json
import math
import statistics
import struct
import sys
import time
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


DEFAULT_PORT = "/dev/serial/by-id/usb-PaxiniAdapte3_Paxini__Adapter_EA506A773F1B-if00"
FRAME_HEADER = bytes.fromhex("AA 56 00 21 07 00")  # 帧头、保留字节和小端长度字段。
FRAME_SIZE = 1831  # 完整帧字节数，含 LRC。
SLOT_SIZE = 456  # 每槽含三轴合力和 150 个分布力测点。
FORCE_LSB = 0.05  # 力分辨率 [N/码]。
FEEDBACK_TIMEOUT = 0.25  # 允许使用的力与夹爪反馈最大年龄 [s]。
CONTROL_PERIOD = 0.10  # 开度指令最快 10 Hz，USB 采样独立按到达速率读取。
OPEN_TOLERANCE = 0.2  # 确认全开时允许的闭合度误差 [百分点]。
POSITION_STEP = 0.1  # TG9801 开度指令分辨率 [百分点]。
MIN_ADJUSTMENT = 0.2  # 实机能稳定执行的最小开度调整 [百分点]。


class ForceDecoder:
    """将任意切块的串口字节还原成四槽力帧，实例由一个读取循环持有。"""

    # 建立空解析缓冲区，无参数，无返回值。
    def __init__(self):
        self.buffer = bytearray()  # 保留下一次读取所需的未完成帧。
        self.frames = 0  # 累计通过 LRC 的帧数。
        self.bad_lrc = 0  # 累计校验失败的候选帧数。

    # 接收 bytes 数据块，逐个产出四槽 (Fx, Fy, Fz) [N]；全零槽返回 None。
    def feed(self, data):
        self.buffer.extend(data)
        start = 0
        while True:
            index = self.buffer.find(FRAME_HEADER, start)
            if index < 0:
                del self.buffer[:max(start, len(self.buffer) - len(FRAME_HEADER) + 1)]
                return
            if len(self.buffer) - index < FRAME_SIZE:
                del self.buffer[:index]
                return
            frame = self.buffer[index:index + FRAME_SIZE]
            if sum(frame) & 0xff:
                self.bad_lrc += 1
                start = index + 1
                continue
            self.frames += 1
            start = index + FRAME_SIZE
            slots = []
            for slot in range(4):
                offset = len(FRAME_HEADER) + slot * SLOT_SIZE
                if any(frame[offset:offset + SLOT_SIZE]):
                    raw = struct.unpack_from("<hhh", frame, offset)
                    slots.append(tuple(value * FORCE_LSB for value in raw))
                else:
                    slots.append(None)
            yield slots


class ForceReader:
    """读取已打开的串口并记录四槽最近状态，控制用其中一个槽。"""

    # 接收 PySerial 串口及从 1 开始的槽号，初始化采样缓存，无返回值。
    def __init__(self, stream, slot=1):
        self.stream = stream  # 串口生命周期由调用者管理。
        self.slot = slot - 1  # 槽号转换为内部从 0 开始的索引。
        self.decoder = ForceDecoder()
        self.read_bytes = 0  # 累计串口收包字节，用于区分断流和协议错位。
        self.last_valid = 0.0  # 所选槽最后有效帧的单调接收时刻 [s]。
        self.newest = None  # 最新有效帧的四槽 XYZ [N]，含表示断流的空槽。
        self.window = deque(maxlen=5)  # 近期有效 Fz [N]，中位数抑制单帧尖峰。

    # 读取当前串口字节并返回解析迭代器，每项为一帧四槽 XYZ [N]。
    def read_frames(self):
        data = self.stream.read(max(1, min(self.stream.in_waiting, 65536)))
        self.read_bytes += len(data)
        return self.decoder.feed(data)

    # 产出所选槽本批有效的 Fz [N] 列表，刷新最近有效读数和接收时间。
    def poll(self):
        valid = []
        for slots in self.read_frames():
            self.newest = slots
            value = slots[self.slot]
            if value is None:
                self.window.clear()
                valid.clear()
                continue
            self.last_valid = time.monotonic()
            self.window.append(value[2])
            valid.append(value[2])
        return valid

    # 返回所选槽的滤波 Fz 和最近一帧 Fz [N]；无数据、空槽或过期时抛错。
    def force(self):
        if not self.window or time.monotonic() - self.last_valid > FEEDBACK_TIMEOUT:
            raise RuntimeError("力传感器槽位无数据或反馈已过期")
        return statistics.median(self.window), self.window[-1]


@dataclass(frozen=True)
class GripperState:
    """来自现有驱动的实时夹爪反馈，供单次控制判断使用。"""

    closure: float  # 实测闭合度 [%]，全开为 0。
    moving: bool  # 驱动报告的运动状态。
    pending: bool  # 有已接收但尚未写入底层的命令。
    open_only: bool  # 驱动启用了仅全开限制。


class GripperBusy(RuntimeError):
    """驱动明确拒绝新指令，因为上一条指令尚未处理完。"""


class Gripper:
    """复用现有夹爪 HTTP 接口，右爪走 Modbus 桥，左爪走实机网页网关。"""

    # 接收所选夹爪和 HTTP 根地址，准备访问配置，无返回值。
    def __init__(self, side, url):
        self.side = side  # left 为网页网关，right 为右爪 Modbus 桥。
        self.url = url.rstrip("/")  # 地址包含 HTTP 协议、主机和可选端口。

    # 访问相对路径 path，body 非空时发送 JSON，返回响应字典，保留服务端错误原因。
    def request(self, path, body=None):
        data = None if body is None else json.dumps(body).encode()
        headers = {"Content-Type": "application/json"}
        if path == "/api/action":
            headers["Origin"] = self.url  # 与回环网页网关的同源检查一致。
        request = Request(self.url + path, data, headers)
        try:
            with urlopen(request, timeout=0.4) as response:
                return json.load(response)
        except HTTPError as exc:
            try:
                payload = json.load(exc)
                reason = payload.get("error") or payload.get("message") or str(exc)
            except ValueError:
                reason = str(exc)
            if exc.code in (400, 409) and "正在处理" in reason:
                raise GripperBusy(reason) from exc
            raise RuntimeError(f"夹爪接口拒绝请求：{reason}") from exc

    # 只读获取夹爪实际状态；离线、过期、故障或非实机会话时抛错。
    def state(self):
        if self.side == "left":
            snapshot = self.request("/api/state")
            if snapshot.get("source") != "abcp" or snapshot.get("phase") != "online" or snapshot.get("role") != 1:
                raise RuntimeError("左爪网关需要已连接的实机 Mini PC 会话")
            device = snapshot.get("gripper") or {}
        else:
            device = self.request("/state")
        if not device.get("present") or device.get("ageMs", math.inf) > FEEDBACK_TIMEOUT * 1000:
            raise RuntimeError("夹爪反馈离线或已过期")
        if device.get("fresh") is False or device.get("error") or device.get("commandError"):
            raise RuntimeError(f"夹爪反馈故障：{device.get('commandError') or device.get('error') or '过期'}")
        if device.get("initialized") is False and not device.get("openOnly"):
            raise RuntimeError("夹爪未初始化，请先在控制界面处理设备状态")
        position = float(device.get("position", math.nan))
        if not 0 <= position <= 100:
            raise RuntimeError("夹爪开度反馈不在 0–100% 内")
        return GripperState(100.0 - position, bool(device.get("moving")),
                            bool(device.get("commandPending")), bool(device.get("openOnly")))

    # 发送闭合度、速度和驱动力度档位 [%]；力度 0 沿用设备值，无返回值。
    def move(self, closure, speed, drive_force=0):
        command = {"position": round(100.0 - closure, 1), "speed": speed, "force": drive_force}
        if self.side == "left":
            self.request("/api/action", {"action": "gripper-left", **command})
        else:
            self.request("/move", command)


# 在时限内读取夹爪状态，等待全开且停止；gripper 为接口，timeout 为秒，无返回值。
def wait_open(gripper, timeout=15.0):
    deadline = time.monotonic() + timeout
    while time.monotonic() < deadline:
        state = gripper.state()
        if not state.pending and not state.moving and state.closure <= OPEN_TOLERANCE:
            return
        time.sleep(CONTROL_PERIOD)
    raise RuntimeError("没有收到夹爪全开位置确认")


# 发送全开位置并核对到位；上一条指令明确仍在排队时最多等待 3 秒，无返回值。
def release(gripper, speed):
    deadline = time.monotonic() + 3.0
    while True:
        try:
            gripper.move(0.0, speed)
            break
        except GripperBusy:
            if time.monotonic() >= deadline:
                raise
            time.sleep(CONTROL_PERIOD)
    wait_open(gripper)


# 在已确认全开的夹爪上采集稳定零点，返回 Fz 中位数 [N]。读数不足时抛错。
def tare(reader, gripper):
    samples = []
    started = time.monotonic()
    next_check = started
    while time.monotonic() - started < 2.0:
        now = time.monotonic()
        if now >= next_check:
            state = gripper.state()
            if state.moving or state.pending or state.closure > OPEN_TOLERANCE:
                raise RuntimeError("取零过程中夹爪离开全开位置")
            next_check = now + CONTROL_PERIOD
        samples.extend(reader.poll())
    reader.force()
    if len(samples) < 40:
        raise RuntimeError(f"全开取零数据不足：2 秒内仅收到 {len(samples)} 个有效样本")
    return statistics.median(samples)


# 根据当前闭合度、实测力和目标力计算下一档闭合度 [%]；在死区内返回 None。
def next_closure(closure, force, target, deadband, maximum):
    error = target - force
    if abs(error) <= deadband:
        return None
    # 未接触时按小步找接触；受力后由比例项决定收紧或放松，并限制单次变化。
    if force < min(0.15, target / 2) and error > 0:
        step = 0.4
    else:
        step = min(0.3, max(MIN_ADJUSTMENT, abs(error) * 0.25))
    return round(min(maximum, max(0.0, closure + math.copysign(step, error))), 1)


# 在给定的机械闭合上限内控制力；达到指定保持时间后退出，由调用方负责松开。
def regulate(reader, gripper, args, zero):
    deadline = time.monotonic() + args.timeout
    next_check = 0.0
    next_print = 0.0
    stable_since = None  # 连续处于力容差内的起始单调时刻 [s]。
    commanded = None  # 最后发送的闭合度 [%]，用于等待小步动作反馈。
    command_origin = 0.0  # 下发最近一次小步前的实测闭合度 [%]。
    sent_at = 0.0  # 最后一次开度发送时刻 [s]。
    while time.monotonic() < deadline:
        samples = reader.poll()
        now = time.monotonic()
        filtered, raw = reader.force()
        if max(samples, default=raw) - zero >= args.max_force:
            raise RuntimeError(f"超过接触力上限 {args.max_force:.2f} N")
        force = filtered - zero
        if abs(force - args.target) > args.deadband:
            stable_since = None
        elif stable_since is None:
            stable_since = now
        if now < next_check:
            continue
        next_check = now + CONTROL_PERIOD
        state = gripper.state()
        if time.monotonic() - reader.last_valid > FEEDBACK_TIMEOUT:
            raise RuntimeError("等待夹爪状态期间力反馈已过期")
        if state.open_only or state.closure > args.max_close + OPEN_TOLERANCE:
            raise RuntimeError("夹爪已启用仅全开限制或超出闭合上限")
        if now >= next_print:
            print(f"闭合度 {state.closure:5.1f}%  接触力 {force:+.2f} N  目标 {args.target:.2f} N", flush=True)
            next_print = now + 0.5
        if stable_since is not None and now - stable_since >= args.hold_seconds:
            return
        # 设备的到位标志较宽，继续闭合前以实际位置至少前进一个反馈刻度为准。
        still_closing = (commanded is not None and commanded > command_origin and
                         state.closure - command_origin < POSITION_STEP / 2)
        if state.pending or (force < args.target and (state.moving or still_closing)):
            if commanded is not None and now - sent_at > 1.5:
                raise RuntimeError("夹爪小步运动未得到位置反馈")
            continue
        target = next_closure(state.closure, force, args.target, args.deadband, args.max_close)
        if target is None:
            continue
        if target == round(state.closure, 1):
            raise RuntimeError("到达开度边界，无法继续向目标接触力调整")
        gripper.move(target, args.speed, args.drive_force if commanded is None else 0)
        commanded, sent_at = target, now
        command_origin = state.closure
    raise RuntimeError("在规定时间内未完成接触力保持")


# 确认选定槽位在线，以全开位置取零后启动闭环；正常结束和中途失败均尝试全开并核对位置。
def hold(reader, gripper, args):
    state = gripper.state()
    if state.open_only:
        raise RuntimeError("右爪驱动处于仅全开模式，闭环需要允许闭合的已验证行程")
    deadline = time.monotonic() + 2.0
    while not reader.window and time.monotonic() < deadline:
        reader.poll()
    reader.force()
    if state.closure > OPEN_TOLERANCE or state.moving:
        gripper.move(0.0, args.speed)
    wait_open(gripper)
    zero = tare(reader, gripper)
    print(f"已取零：闭合度 0%，槽位 {args.slot} 全开 Fz = {zero:.2f} N", flush=True)
    try:
        regulate(reader, gripper, args, zero)
    finally:
        try:
            release(gripper, args.speed)
            print("夹爪已回到全开零位", flush=True)
        except (OSError, RuntimeError, ValueError) as exc:
            raise RuntimeError(f"未能确认夹爪全开：{exc}") from exc


# 只读采集指定秒数，汇总每槽最后的三轴力 [N]、有效帧数和校验错误，无返回值。
def monitor(reader, seconds):
    counts = [0] * 4
    last = [None] * 4
    started = time.monotonic()
    while time.monotonic() - started < seconds:
        for slots in reader.read_frames():
            for index, value in enumerate(slots):
                if value is not None:
                    counts[index] += 1
                    last[index] = value
    elapsed = time.monotonic() - started
    frames = reader.decoder.frames
    print(f"{reader.read_bytes} 字节，{frames} 有效帧（{frames / elapsed:.1f} Hz），{reader.decoder.bad_lrc} 次 LRC 失败")
    for index, value in enumerate(last):
        force = "无数据" if value is None else " ".join(f"{axis}={v:+.2f} N" for axis, v in zip(("Fx", "Fy", "Fz"), value))
        print(f"槽位 {index + 1}  {counts[index]}/{frames} 有效  {force}")
    if not frames:
        raise RuntimeError("未收到有效力传感器帧")


# 定义命令行，校验力、行程和时间范围；返回参数对象，非法输入由 argparse 退出。
def parse_args():
    parser = argparse.ArgumentParser(description="GEN4 夹爪接触力闭环（全开闭合度为 0%）")
    parser.add_argument("--port", default=DEFAULT_PORT, help="高速板串口路径")
    modes = parser.add_subparsers(dest="mode", required=True)
    read = modes.add_parser("monitor", help="只读监测四个槽位")
    read.add_argument("--seconds", type=float, default=3.0, help="采样时间 [s]")
    control = modes.add_parser("hold", help="全开取零，执行闭环并自动回全开")
    control.add_argument("--side", choices=("right", "left"), default="right")
    control.add_argument("--url", help="右爪 HTTP 桥或左爪网页网关的根地址")
    control.add_argument("--slot", type=int, choices=range(1, 5), required=True, help="已确认对应的槽号（1–4）")
    control.add_argument("--target", type=float, required=True, help="目标接触力 [N]")
    control.add_argument("--max-close", type=float, required=True, help="机械允许的最大闭合度，按 0.1%% 对齐")
    control.add_argument("--speed", type=int, default=5, help="驱动速度档位 [%%]（1–100）")
    control.add_argument("--drive-force", type=int, default=20, help="驱动夹持力度档位 [%%]（20–100）")
    control.add_argument("--deadband", type=float, default=0.10, help="允许的接触力误差 [N]")
    control.add_argument("--max-force", type=float, help="实测接触力上限 [N]，默认目标加 0.5 N")
    control.add_argument("--hold-seconds", type=float, default=5.0, help="进入容差后连续保持时长 [s]")
    control.add_argument("--timeout", type=float, default=60.0, help="接触与保持总超时 [s]")
    args = parser.parse_args()
    if args.mode == "monitor":
        if not 0 < args.seconds <= 300:
            read.error("采样时间需在 (0, 300] 秒内")
        return args
    if args.max_force is None:
        args.max_force = args.target + 0.5
    if not (0 < args.deadband < args.target < args.max_force <= 25 and
            0 < args.max_close <= 100 and args.max_close == round(args.max_close, 1) and
            1 <= args.speed <= 100 and 20 <= args.drive_force <= 100 and
            0 < args.hold_seconds < args.timeout <= 600):
        control.error("检查力目标与上限、0.1% 行程精度、速度/力度档位和控制时长")
    if args.side == "left" and args.url is None:
        control.error("左爪需要 --url 指向可达的实机网页网关")
    return args


# 打开串口并执行所选模式；成功返回 0，连接或控制失败返回 1，Ctrl+C 返回 130。
def main():
    args = parse_args()
    try:
        import serial

        with serial.Serial(args.port, 921600, timeout=0.02, exclusive=True) as stream:
            reader = ForceReader(stream, getattr(args, "slot", 1))
            if args.mode == "monitor":
                monitor(reader, args.seconds)
            else:
                gripper = Gripper(args.side, args.url or "http://192.168.3.182:7900")
                hold(reader, gripper, args)
    except ImportError:
        print("缺少 PySerial，请安装 python3-serial", file=sys.stderr)
        return 1
    except (OSError, URLError, RuntimeError, ValueError) as exc:
        print(f"执行失败：{exc}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0


if __name__ == "__main__":
    sys.exit(main())
