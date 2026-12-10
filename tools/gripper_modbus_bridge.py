#!/usr/bin/env python3
# 右夹爪 Modbus RTU 桥（部署在 3.182 底盘/升降板，取代厂商 parm-gripper 服务）。
# 串口：/dev/ttyS3（RS485-2），115200 8N1，从站地址 2（右夹爪 TG9801）。
# 对局域网提供 HTTP JSON：GET /state、GET /health、POST /move，默认监听 0.0.0.0:7900。
# 寄存器映射与数值换算与左爪 C++ 实现（tools/gripper_modbus.hpp）一致：
#   写 0x000F 速度原始值 [200,1500]、0x0010 位置原始值 [0,1000]（0=全开，1000=全闭）、
#   0x0012 夹持力 [%]；不写 0x000E 启动位（实机验证会触发设备初始化/回零）；
#   读 0x0008 位置反馈、0x000E..0x0012 参数块、0x0023 模式字、0x002F 启动反馈。
# 线程模型：单工作线程独占串口轮询 10 Hz；HTTP 线程只读写缓存与指令邮箱。
from __future__ import annotations

import json
import os
import select
import termios
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Optional

SERIAL_PORT = os.environ.get("GRIPPER_SERIAL", "/dev/ttyS3")   # 右夹爪串口。
SLAVE_ID = int(os.environ.get("GRIPPER_SLAVE", "2"))           # 右夹爪 Modbus 从站。
HTTP_HOST = os.environ.get("GRIPPER_BIND", "0.0.0.0")          # 监听地址（机器人内网）。
HTTP_PORT = int(os.environ.get("GRIPPER_HTTP_PORT", "7900"))

POLL_PERIOD_S = 0.05       # 在线轮询周期 [s]：20 Hz 位置反馈与指令重发。
FULL_BLOCK_EVERY = 2       # 每 2 拍（约 100 ms）读一次参数块/模式/启动反馈。
OFFLINE_RETRY_S = 1.0      # 离线探测周期 [s]。
RESPONSE_TIMEOUT_S = 0.2   # 单帧应答超时 [s]。
FRAME_GAP_S = 0.005        # 相邻 Modbus 事务间隔 [s]。
WRITE_TIMEOUT_S = 0.2      # 请求写入超时 [s]。
FRESH_S = 0.5              # 状态新鲜度窗口 [s]。
MAX_FAILURES = 3           # 连续失败次数达到后判定离线。
REOPEN_AFTER = 10          # 连续失败达到后重开串口，恢复 tty 异常。

REG_POSITION = 0x0008  # 位置反馈原始值 [0,1000]。
REG_START = 0x000E     # 启动/初始化位（已确认写 1 会触发回零，禁用写入，仅随参数块读取）。
REG_SPEED = 0x000F     # 速度原始值 [200,1500]。
REG_TARGET = 0x0010    # 设备内目标位置原始值 [0,1000]。
REG_FORCE = 0x0012     # 夹持力 [%]（20..100）。
REG_MODE = 0x0023      # 模式/状态字。
REG_ERROR = 0x002F     # 位置启动反馈（正常值 1；非错误码）。

_lock = threading.Lock()
_state = {
    "present": False,   # 最近一次全量轮询成功且新鲜。
    "moving": False,    # 目标与实测差超过 0.5%。
    "error": 0,         # 设备错误码（0x002F）。
    "position": 0.0,    # 实测开度 [%]。
    "target": 0.0,      # 设备内目标开度 [%]。
    "force": 0.0,       # 夹持力回读 [%]。
    "last_ok": 0.0,     # 最近一次成功轮询的单调时刻 [s]。
}
_command: Optional[dict] = None  # 待执行指令 {position, speed, force}。
_command_seq = 0                 # 指令入队序号。
_init_requested = False          # 显式初始化请求（写 0x000E=1，触发回零）。


def crc16(data: bytes) -> int:
    """计算 Modbus RTU CRC16（反射多项式 0xA001）。"""
    crc = 0xFFFF
    for byte in data:
        crc ^= byte
        for _ in range(8):
            crc = (crc >> 1) ^ 0xA001 if crc & 1 else crc >> 1
    return crc


def open_port() -> int:
    """打开串口并配置为 115200 8N1 原始模式，返回非阻塞 fd。"""
    fd = os.open(SERIAL_PORT, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0  # 关闭输入处理（原始模式）。
    attrs[1] = 0  # 关闭输出处理。
    attrs[2] &= ~(termios.PARENB | termios.CSTOPB | termios.CSIZE | getattr(termios, "CRTSCTS", 0))
    attrs[2] |= termios.CLOCAL | termios.CREAD | termios.CS8
    attrs[3] = 0  # 关闭本地模式（无回显）。
    speed = getattr(termios, "B115200")
    attrs[4] = speed
    attrs[5] = speed
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def write_all(fd: int, data: bytes) -> None:
    """把 data 全部写入串口；超时抛 TimeoutError，写错误抛 OSError。"""
    view = memoryview(data)
    deadline = time.monotonic() + WRITE_TIMEOUT_S
    while view:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("串口写入超时")
        _, writable, _ = select.select([], [fd], [], remaining)
        if not writable:
            continue
        written = os.write(fd, view)
        view = view[written:]


def read_exact(fd: int, length: int) -> bytes:
    """在应答超时内读满 length 字节；超时抛 TimeoutError，读错误抛 OSError。"""
    deadline = time.monotonic() + RESPONSE_TIMEOUT_S
    received = bytearray()
    while len(received) < length:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("Modbus 应答超时")
        readable, _, _ = select.select([fd], [], [], remaining)
        if not readable:
            continue
        chunk = os.read(fd, length - len(received))
        if chunk:
            received.extend(chunk)
    return bytes(received)


def transact(fd: int, request: bytes, response_length: int) -> bytes:
    """一次 Modbus 事务：清输入、写请求、读定长应答并校验从站与 CRC。"""
    termios.tcflush(fd, termios.TCIFLUSH)
    write_all(fd, request)
    response = read_exact(fd, response_length)
    expected_crc = int.from_bytes(response[-2:], "little")
    if crc16(response[:-2]) != expected_crc or response[0] != SLAVE_ID or response[1] & 0x80:
        raise ValueError("Modbus 应答校验失败")
    time.sleep(FRAME_GAP_S)
    return response


def read_registers(fd: int, address: int, count: int) -> list[int]:
    """FC03 读保持寄存器。"""
    request = bytes((SLAVE_ID, 0x03, address >> 8, address & 0xFF, count >> 8, count & 0xFF))
    request += crc16(request).to_bytes(2, "little")
    response = transact(fd, request, 5 + 2 * count)
    if response[1] != 0x03 or response[2] != count * 2:
        raise ValueError("FC03 应答长度异常")
    return [int.from_bytes(response[3 + i * 2:5 + i * 2], "big") for i in range(count)]


def write_register(fd: int, address: int, value: int) -> None:
    """FC06 写单个寄存器，要求设备回显地址与值。"""
    request = bytes((SLAVE_ID, 0x06, address >> 8, address & 0xFF, value >> 8, value & 0xFF))
    request += crc16(request).to_bytes(2, "little")
    response = transact(fd, request, 8)
    if response[1] != 0x06 or response[2:6] != request[2:6]:
        raise ValueError("FC06 回显不匹配")


def write_registers(fd: int, address: int, values: list[int]) -> None:
    """FC16 写多个连续寄存器，要求设备回显起始地址与数量。"""
    count = len(values)
    request = bytearray((SLAVE_ID, 0x10, address >> 8, address & 0xFF,
                         count >> 8, count & 0xFF, count * 2))
    for value in values:
        request += value.to_bytes(2, "big")
    request += crc16(bytes(request)).to_bytes(2, "little")
    response = transact(fd, bytes(request), 8)
    if response[1] != 0x10 or response[2:6] != request[2:6]:
        raise ValueError("FC16 回显不匹配")


def apply_command(fd: int, command: dict) -> bool:
    """下发一条运动指令；返回是否全部写入成功。

    注意：不写 0x000E 启动位——实机验证该位会触发设备初始化/回零运动，
    正常位置控制只需写力度与速度/位置块。
    """
    force = float(command.get("force", 0.0))
    if force >= 20.0:
        write_register(fd, REG_FORCE, int(round(min(force, 100.0))))
    speed = min(max(float(command["speed"]), 1.0), 100.0)
    speed_raw = int(round((speed - 1.0) * 1300.0 / 99.0 + 200.0))
    position = min(max(float(command["position"]), 0.0), 100.0)
    position_raw = int(round((100.0 - position) * 10.0))
    write_registers(fd, REG_SPEED, [min(max(speed_raw, 200), 1500), min(max(position_raw, 0), 1000)])
    return True


def worker() -> None:
    """串口轮询线程：10 Hz 全量读取并应用最新指令；设备离线时 1 Hz 重试。"""
    global _command, _command_seq, _state, _init_requested
    fd = -1
    online = False
    failures = 0
    applied_seq = 0
    active = None  # 已成功下发的指令；每周期重发（设备约 2.5 s 无指令会自行缓慢闭合）。
    cycle = 0      # 轮询拍计数，用于降低参数块读取频率。
    while True:
        if fd < 0:
            try:
                fd = open_port()
            except OSError:
                time.sleep(2.0)
                continue
        was_online = online
        ok = True
        pos_raw = None
        block = None
        full = was_online and cycle % FULL_BLOCK_EVERY == 0
        try:
            pos_raw = read_registers(fd, REG_POSITION, 1)[0]
            if full:
                block = read_registers(fd, REG_START, 5)
                _ = read_registers(fd, REG_MODE, 1)[0]  # 模式字暂不参与判定。
                _ = read_registers(fd, REG_ERROR, 1)[0]  # 启动反馈，非错误码。
        except (OSError, TimeoutError, ValueError):
            ok = False
        if ok:
            applied_now = False
            with _lock:
                do_init = _init_requested
                _init_requested = False
            if do_init:
                # 显式初始化：设备重新上电后可能需要写 0x000E=1 回零（闭合后重新全开）。
                try:
                    write_register(fd, REG_START, 1)
                    time.sleep(0.02)
                    active = None
                    applied_seq = _command_seq
                except (OSError, TimeoutError, ValueError):
                    ok = False
            with _lock:
                command = _command
                seq = _command_seq
            if command is not None and seq != applied_seq:
                try:
                    apply_command(fd, command)
                    applied_seq = seq
                    active = command
                    applied_now = True
                except (OSError, TimeoutError, ValueError):
                    ok = False
            if ok and active is not None and not applied_now:
                # 周期性重发当前目标，防止设备端指令超时后自行闭合。
                try:
                    apply_command(fd, active)
                except (OSError, TimeoutError, ValueError):
                    ok = False
        if ok:
            now = time.monotonic()
            with _lock:
                _state["position"] = min(max((1000.0 - pos_raw) / 10.0, 0.0), 100.0)
                if full:
                    _state["force"] = float(block[4])
                    # 0x002F 为「位置启动反馈」（正常值 1），不是错误码；错误位待厂商寄存器表确认。
                    _state["error"] = 0
                elif not was_online:
                    _state["target"] = _state["position"]  # 刚恢复通信：以当前位置作为显示目标。
                _state["moving"] = abs(_state["target"] - _state["position"]) > 1.0  # 设备到位死区约 ±1%。
                _state["last_ok"] = now
            online = True
            failures = 0
            cycle += 1
            time.sleep(POLL_PERIOD_S)
        else:
            failures += 1
            if failures >= MAX_FAILURES:
                online = False
            if failures >= REOPEN_AFTER:
                try:
                    os.close(fd)
                except OSError:
                    pass
                fd = -1
                failures = 0
            cycle = 0
            time.sleep(POLL_PERIOD_S if online else OFFLINE_RETRY_S)


def snapshot() -> dict:
    """生成网页夹爪面板所需状态；坐标/单位与之前 ZMQ 桥保持一致。"""
    with _lock:
        data = dict(_state)
    age = time.monotonic() - data["last_ok"] if data["last_ok"] else None
    present = age is not None and age <= FRESH_S
    return {
        "present": present,
        "moving": bool(present and data["moving"]),
        "error": data["error"],
        "position": data["position"],
        "target": data["target"],
        "force": data["force"],
        "ageMs": int(age * 1000) if age is not None else 4000000,
    }


class Handler(BaseHTTPRequestHandler):
    """局域网 HTTP 接口：状态查询与目标下发。"""

    def log_message(self, fmt: str, *args) -> None:  # 静默访问日志。
        pass

    def _json(self, status: int, value: dict) -> None:
        body = json.dumps(value).encode("utf-8")
        self.send_response(status)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self) -> None:  # noqa: N802（标准库回调命名）
        if self.path == "/state":
            self._json(200, snapshot())
        elif self.path == "/health":
            self._json(200, {"ok": True})
        else:
            self._json(404, {"error": "not found"})

    def do_POST(self) -> None:  # noqa: N802
        global _command, _command_seq, _init_requested
        if self.path == "/init":
            # 初始化只在设备重新上电后需要；触发后设备会回零（先闭合再全开）。
            with _lock:
                _init_requested = True
                _command = None
                _state["target"] = _state["position"]
            return self._json(200, {"status": "accepted"})
        if self.path != "/move":
            return self._json(404, {"error": "not found"})
        try:
            length = int(self.headers.get("Content-Length") or 0)
        except ValueError:
            return self._json(400, {"error": "请求长度非法"})
        if length <= 0 or length > 512:
            return self._json(400, {"error": "请求长度非法"})
        try:
            command = json.loads(self.rfile.read(length))
            position = float(command["position"])
            speed = float(command.get("speed", 35))
            force = float(command.get("force", 0))
        except (json.JSONDecodeError, KeyError, TypeError, ValueError):
            return self._json(400, {"error": "指令参数非法"})
        if not 0.0 <= position <= 100.0:
            return self._json(400, {"error": "开度需在 0–100%"})
        if not 1.0 <= speed <= 100.0:
            return self._json(400, {"error": "速度需在 1–100%"})
        if force != 0.0 and not 20.0 <= force <= 100.0:
            return self._json(400, {"error": "力度需为 0（不改）或 20–100%"})
        if not snapshot()["present"]:
            return self._json(503, {"error": "右夹爪离线"})
        with _lock:
            _command = {"position": position, "speed": speed, "force": force}
            _command_seq += 1
            _state["target"] = position  # 立即反映目标，面板显示运动中。
        self._json(200, {"status": "accepted"})


def main() -> None:
    """启动轮询线程与 HTTP 服务（阻塞）。"""
    threading.Thread(target=worker, daemon=True).start()
    server = ThreadingHTTPServer((HTTP_HOST, HTTP_PORT), Handler)
    server.serve_forever()


if __name__ == "__main__":
    main()
