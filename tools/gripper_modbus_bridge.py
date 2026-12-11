#!/usr/bin/env python3
# 右夹爪 Modbus RTU 桥（部署在 3.182 底盘/升降板，取代厂商 parm-gripper 服务）。
# 串口：/dev/ttyS3（RS485-2），115200 8N1，从站地址 2（右夹爪 TG9801）。
# 对局域网提供 HTTP JSON：GET /state、GET /health、POST /move，默认监听 0.0.0.0:7900。
# 寄存器映射与数值换算与左爪 C++ 实现（tools/gripper_modbus.hpp）一致：
#   写 0x000F 速度原始值 [200,1500]、0x0010 位置原始值 [0,1000]（0=全开，1000=全闭）、
#   0x0012 夹持力 [%]；不写 0x000E 启动位（实机验证会触发设备初始化/回零）；
#   读 0x0008 位置反馈、0x0012 力度、0x002F 启动反馈。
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
OPEN_ONLY = os.environ.get("GRIPPER_OPEN_ONLY") == "1"  # 外贴传感器且闭合下限未知时，只开放向全开方向的指令。

POLL_PERIOD_S = 0.05       # 在线轮询周期 [s]：20 Hz 位置反馈与指令重发。
FULL_BLOCK_EVERY = 2       # 每 2 拍（约 100 ms）读一次参数块/模式/启动反馈。
OFFLINE_RETRY_S = 1.0      # 离线探测周期 [s]。
RESPONSE_TIMEOUT_S = 0.2   # 单帧应答超时 [s]。
FRAME_GAP_S = 0.005        # 相邻 Modbus 事务间隔 [s]。
WRITE_TIMEOUT_S = 0.2      # 请求写入超时 [s]。
FRESH_S = 0.5              # 状态新鲜度窗口 [s]。
MAX_FAILURES = 3           # 连续失败次数达到后判定离线。
REOPEN_AFTER = 3          # 连续失败达到后重开串口，尽快从开机/总线异常中恢复。

REG_POSITION = 0x0008  # 位置反馈原始值 [0,1000]。
REG_START = 0x000E     # 启动/初始化位，仅在收到显式回零请求时写 1。
REG_SPEED = 0x000F     # 速度原始值 [200,1500]。
REG_TARGET = 0x0010    # 设备内目标位置原始值 [0,1000]。
REG_FORCE = 0x0012     # 夹持力 [%]（20..100）。
REG_STARTED = 0x002F   # 位置启动反馈；可用于显式回零确认，不代表设备掉电或拒绝控制。

_lock = threading.Lock()
_state = {
    "moving": False,    # 已下发目标与实测差超过 1%。
    "initialized": False,  # 兼容现有状态接口，表示位置启动反馈最近一次是否为 1。
    "command_pending": False,  # 最新的初始化或运动命令尚未获得 Modbus 应答。
    "command_error": "",  # 最近一次控制写入失败原因，独立于读反馈。
    "position": 0.0,    # 实测开度 [%]。
    "target": 0.0,      # 设备内目标开度 [%]。
    "force": 0.0,       # 夹持力回读 [%]。
    "last_ok": 0.0,     # 最近一次成功轮询的单调时刻 [s]。
}
_command: Optional[dict] = None  # 待执行指令 {position, speed, force}。
_command_seq = 0                 # 指令入队序号。
_init_requested = False          # 显式初始化请求（写 0x000E=1，触发回零）。
_last_loop = time.monotonic()    # 工作线程最近一次循环心跳 [s]。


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
    """通过 fd 发送 request；读取 response_length 字节的正常应答，设备异常码以异常返回。"""
    termios.tcflush(fd, termios.TCIFLUSH)
    write_all(fd, request)
    header = read_exact(fd, 2)
    # Modbus RTU 的异常应答只有 5 字节，按正常帧长度等待会丢失设备给出的异常码。
    frame_length = 5 if header[1] & 0x80 else response_length
    response = header + read_exact(fd, frame_length - len(header))
    expected_crc = int.from_bytes(response[-2:], "little")
    if crc16(response[:-2]) != expected_crc or response[0] != SLAVE_ID:
        raise ValueError("Modbus 应答校验失败")
    if response[1] == (request[1] | 0x80):
        raise ValueError(f"Modbus 功能码 0x{request[1]:02X} 被拒绝（异常码 0x{response[2]:02X}）")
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
    """独占右爪串口，无参数或返回值；分别更新位置遥测和写入结果，连续读取失败时重开串口。"""
    global _command, _command_seq, _state, _init_requested, _last_loop
    fd = -1
    online = False
    failures = 0
    applied_seq = 0
    active = None  # 已成功下发的指令；每周期重发（设备约 2.5 s 无指令会自行缓慢闭合）。
    cycle = 0      # 轮询拍计数，用于降低非位置寄存器的读取频率。
    init_deadline = 0.0  # 显式回零后等待启动反馈变为 1 的单调时刻上限 [s]。
    while True:
        _last_loop = time.monotonic()  # 工作线程心跳；看门狗据此识别线程卡死。
        if init_deadline and _last_loop >= init_deadline:
            init_deadline = 0.0
            with _lock:
                _state["command_pending"] = False
                _state["command_error"] = "右夹爪回零超时，未收到初始化完成反馈"
        if fd < 0:
            try:
                fd = open_port()
            except OSError:
                time.sleep(2.0)
                continue
        was_online = online
        try:
            pos_raw = read_registers(fd, REG_POSITION, 1)[0]
        except (OSError, TimeoutError, ValueError):
            failures += 1
            if failures >= MAX_FAILURES:
                online = False
                active = None
                init_deadline = 0.0
                with _lock:
                    _state["initialized"] = False
                    if _state["command_pending"]:
                        _init_requested = False
                        applied_seq = _command_seq
                        _state["command_pending"] = False
                        _state["command_error"] = "右夹爪反馈中断，指令已取消"
            if failures >= REOPEN_AFTER:
                os.close(fd)
                fd = -1
                failures = 0
            cycle = 0
            time.sleep(POLL_PERIOD_S if online else OFFLINE_RETRY_S)
            continue

        # 位置读成功即刷新在线状态。参数读取及控制写入有自己的失败语义。
        with _lock:
            _state["position"] = min(max((1000.0 - pos_raw) / 10.0, 0.0), 100.0)
            if not was_online and not _state["command_pending"] and active is None:
                _state["target"] = _state["position"]
            _state["last_ok"] = time.monotonic()
        online = True
        failures = 0

        full = not was_online or cycle % FULL_BLOCK_EVERY == 0
        if full:
            try:
                started = read_registers(fd, REG_STARTED, 1)[0]
            except (OSError, TimeoutError, ValueError):
                started = None
            with _lock:
                _state["initialized"] = started == 1
                if started == 1 and init_deadline:
                    init_deadline = 0.0
                    _state["command_pending"] = False
            try:
                force = read_registers(fd, REG_FORCE, 1)[0]
            except (OSError, TimeoutError, ValueError):
                pass
            else:
                with _lock:
                    _state["force"] = float(force)

        with _lock:
            do_init = _init_requested
            _init_requested = False
            command = _command
            seq = _command_seq
        new_command = command is not None and seq != applied_seq
        command_error = ""
        try:
            if do_init:
                active = None
                write_register(fd, REG_START, 1)  # 仅响应显式请求，设备将回零。
                init_deadline = time.monotonic() + 8.0
                with _lock:
                    _state["initialized"] = False
            elif new_command:
                applied_seq = seq  # 每条新命令只尝试一次，失败后由用户重新提交。
                active = None
                apply_command(fd, command)
                active = command
            elif active is not None:
                # 启动反馈可能随设备状态变化。保持指令以 Modbus 写入结果为准，避免正常保位被中断。
                apply_command(fd, active)
        except (OSError, TimeoutError, ValueError) as error:
            command_error = str(error)
            active = None
            print(f"右夹爪指令失败：{command_error}", flush=True)

        with _lock:
            if seq == _command_seq:
                if new_command or (do_init and command_error):
                    _state["command_pending"] = False
                if command_error:
                    _state["command_error"] = command_error
                elif new_command:
                    _state["target"] = command["position"]
            _state["moving"] = active is not None and abs(_state["target"] - _state["position"]) > 1.0
        cycle += 1
        time.sleep(POLL_PERIOD_S)


def snapshot() -> dict:
    """生成网页夹爪面板所需状态；坐标/单位与之前 ZMQ 桥保持一致。"""
    with _lock:
        data = dict(_state)
    age = time.monotonic() - data["last_ok"] if data["last_ok"] else None
    present = age is not None and age <= FRESH_S
    return {
        "present": present,
        "moving": bool(present and data["moving"]),
        "error": 0,  # 保留网关字段，启动反馈和控制写入失败分别报告。
        "initialized": present and data["initialized"],
        "openOnly": OPEN_ONLY,
        "commandPending": data["command_pending"],
        "commandError": data["command_error"],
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
            if OPEN_ONLY:
                return self._json(409, {"error": "右夹爪处于仅全开模式，回零会使夹爪闭合"})
            # 初始化只在设备重新上电后需要；触发后设备会回零（先闭合再全开）。
            if not snapshot()["present"]:
                return self._json(503, {"error": "右夹爪离线"})
            with _lock:
                if _state["command_pending"]:
                    return self._json(409, {"error": "右夹爪正在处理上一条命令"})
                _command_seq += 1
                _init_requested = True
                _command = None
                _state["initialized"] = False
                _state["command_pending"] = True
                _state["command_error"] = ""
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
        if OPEN_ONLY:
            if position != 100.0:
                return self._json(409, {"error": "右夹爪处于仅全开模式，禁止下发闭合目标"})
            force = 0.0  # 恢复时不写力度寄存器，只写速度与全开位置。
        if not snapshot()["present"]:
            return self._json(503, {"error": "右夹爪离线"})
        with _lock:
            if _state["command_pending"]:
                return self._json(409, {"error": "右夹爪正在处理上一条命令"})
            _command = {"position": position, "speed": speed, "force": force}
            _command_seq += 1
            _state["command_pending"] = True
            _state["command_error"] = ""
        self._json(200, {"status": "accepted"})


def _watchdog() -> None:
    """看门狗：工作线程超过 6 s 无心跳则退出进程，由 systemd 自动重启。"""
    while True:
        time.sleep(2.0)
        if time.monotonic() - _last_loop > 6.0:
            print("gripper worker stalled; exiting for systemd restart", flush=True)
            os._exit(1)


def main() -> None:
    """启动轮询线程、看门狗与 HTTP 服务（阻塞）。"""
    threading.Thread(target=worker, daemon=True).start()
    threading.Thread(target=_watchdog, daemon=True).start()
    server = ThreadingHTTPServer((HTTP_HOST, HTTP_PORT), Handler)
    server.serve_forever()


if __name__ == "__main__":
    main()
