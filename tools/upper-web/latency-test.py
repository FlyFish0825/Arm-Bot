#!/usr/bin/env python3
# ABCP 端到端延迟测试：在上位机（Mini PC）上运行，测量到板卡的真实链路延迟。
# 指标：
#   1. TCP 管理往返 RTT（GET_STATUS 往返，纯网络+板端处理）
#   2. 遥测频率与反馈年龄（板端控制拍打戳）
#   3. 指令→反馈端到端延迟：发送位置阶跃，测到遥测首次反映位移的时间
# 用法：ABCP_PSK_HEX=<hex> python3 latency-test.py --host 192.168.3.118 [--joint 0] [--step 0.004] [--trials 5]
# 仅使用标准库；位置阶跃很小（默认 0.004 rad），板端另有 0.2 rad/s 限速。
import argparse
import hashlib
import hmac as hmaclib
import os
import socket
import struct
import sys
import time

MAGIC = 0x41424350
VERSION = 0x0100
HDR, AUTH, CRC = 32, 32, 4

TYPE = {
    "hello": 0x0001, "helloAck": 0x0002, "heartbeat": 0x0003, "heartbeatAck": 0x0004,
    "getCapabilities": 0x0010, "capabilities": 0x0011, "getStatus": 0x0012, "status": 0x0013,
    "setMode": 0x0020, "arm": 0x0021, "disarm": 0x0022, "stop": 0x0023, "reset": 0x0024,
    "result": 0x0030, "fault": 0x0031, "position": 0x0100, "velocity": 0x0101,
    "motion": 0x0200, "diagnostics": 0x0201, "system": 0x0202,
}
LOAD = {
    0x0001: 4, 0x0002: 4, 0x0003: 0, 0x0004: 0, 0x0010: 0, 0x0011: 12, 0x0012: 0,
    0x0013: 16, 0x0020: 4, 0x0021: 0, 0x0022: 0, 0x0023: 0, 0x0024: 0, 0x0030: 4,
    0x0031: 8, 0x0100: 116, 0x0101: 116, 0x0200: 452, 0x0201: 284, 0x0202: 32,
}

_CRC = []
for i in range(256):
    r = i
    for _ in range(8):
        r = (r >> 1) ^ (0x82F63B78 if r & 1 else 0)
    _CRC.append(r)


def crc32c(data):
    r = 0xFFFFFFFF
    for b in data:
        r = _CRC[(r ^ b) & 0xFF] ^ (r >> 8)
    return r ^ 0xFFFFFFFF


def encode(mtype, payload, sequence, session, key):
    header = struct.pack(">IHHIIQQ", MAGIC, VERSION, mtype, len(payload), sequence,
                         session, time.perf_counter_ns())
    content = header + payload
    frame = content + struct.pack(">I", crc32c(content))
    if mtype < 0x0200:
        frame += hmaclib.new(key, content, hashlib.sha256).digest()
    return frame


def decode(buf, key):
    magic, ver, mtype, plen, seq, session, _ts = struct.unpack(">IHHIIQQ", buf[:32])
    if magic != MAGIC or ver != VERSION or LOAD.get(mtype) != plen or len(buf) < 32 + plen + 4:
        raise ValueError("ABCP 帧非法")
    end = 32 + plen
    content = buf[:end]
    if struct.unpack(">I", buf[end:end + 4])[0] != crc32c(content):
        raise ValueError("CRC 失败")
    if mtype < 0x0200:
        if not hmaclib.compare_digest(buf[end + 4:end + 4 + AUTH],
                                      hmaclib.new(key, content, hashlib.sha256).digest()):
            raise ValueError("HMAC 失败")
    return mtype, seq, session, buf[32:end]


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--host", default="192.168.3.118")
    parser.add_argument("--joint", type=int, default=0)
    parser.add_argument("--step", type=float, default=0.004)
    parser.add_argument("--detect", type=float, default=0.0002)  # 判定“已响应”的最小位移 [rad]。
    parser.add_argument("--trials", type=int, default=10)
    parser.add_argument("--rtt-samples", type=int, default=20)
    args = parser.parse_args()

    hexkey = os.environ.get("ABCP_PSK_HEX", "")
    if len(hexkey) % 2 or not hexkey:
        print("请设置 ABCP_PSK_HEX")
        return 1
    key = bytes.fromhex(hexkey)

    # ---- TCP 管理会话 ----
    tcp = socket.create_connection((args.host, 5700), timeout=3)
    tcp.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    seq = 0
    session = 0
    pending = b""

    def send(mtype, payload=b""):
        nonlocal seq
        seq += 1
        tcp.sendall(encode(mtype, payload, seq, session, key))

    def recv_frame(timeout=2.0):
        nonlocal pending
        tcp.settimeout(timeout)
        deadline = time.perf_counter() + timeout
        while True:
            if len(pending) >= 32:
                plen = struct.unpack(">I", pending[8:12])[0]
                mtype = struct.unpack(">H", pending[6:8])[0]
                total = 32 + plen + 4 + (32 if mtype < 0x0200 else 0)
                if len(pending) >= total:
                    frame, pending = pending[:total], pending[total:]
                    return decode(frame, key)
            remain = deadline - time.perf_counter()
            if remain <= 0:
                raise TimeoutError("等待消息超时")
            tcp.settimeout(remain)
            chunk = tcp.recv(4096)
            if not chunk:
                raise ConnectionError("连接关闭")
            pending += chunk

    hello = struct.pack(">HBB", VERSION, 1, 0)  # MiniPc 角色。
    send(TYPE["hello"], hello)
    mtype, _, session, payload = recv_frame()
    if mtype != TYPE["helloAck"] or payload[0] != 2:
        print("HELLO 被拒绝")
        return 2
    print(f"握手成功：会话 {session}")

    def request(mtype, payload=b""):
        send(mtype, payload)
        while True:
            rtype, _, _, rpayload = recv_frame()
            if rtype == TYPE["result"]:
                rp_type = struct.unpack(">H", rpayload[:2])[0]
                if rp_type == mtype:
                    return rpayload
            elif rtype == TYPE["status"]:
                return rpayload

    send(TYPE["getCapabilities"])
    recv_frame()
    request(TYPE["setMode"], bytes([1, 0, 0, 0]))
    result = request(TYPE["arm"])
    if result[2] != 2:
        print(f"使能被拒绝：state={result[2]} reason={result[3]}")
        return 2

    # ---- TCP RTT ----
    rtts = []
    for _ in range(args.rtt_samples):
        t0 = time.perf_counter()
        send(TYPE["getStatus"])
        recv_frame()
        rtts.append((time.perf_counter() - t0) * 1000.0)
    rtts.sort()

    # ---- UDP 遥测 ----
    udp = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    udp.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    udp.bind(("0.0.0.0", 5702))
    udp.settimeout(0.001)

    telemetry = {}
    telemetry_count = 0
    age_sum = 0.0

    def poll_telemetry(timeout=0.001):
        nonlocal telemetry_count, age_sum
        end = time.perf_counter() + timeout
        got = None
        while True:
            try:
                udp.settimeout(max(0.0001, end - time.perf_counter()))
                data, _addr = udp.recvfrom(2048)
            except socket.timeout:
                return got
            except OSError:
                return got
            try:
                mtype, _, _, payload = decode(data, key)
            except ValueError:
                continue
            if mtype != TYPE["motion"]:
                continue
            telemetry_count += 1
            positions = [struct.unpack_from(">d", payload, 4 + 32 * i)[0] for i in range(14)]
            age_us = struct.unpack_from(">I", payload, 4 + 32 * args.joint + 24)[0]
            age_sum += age_us / 1000.0
            got = positions
            if time.perf_counter() >= end:
                return got

    # 等首个遥测。
    t_wait = time.perf_counter()
    base_positions = None
    while base_positions is None and time.perf_counter() - t_wait < 2.0:
        base_positions = poll_telemetry(0.05)
    if base_positions is None:
        print("未收到遥测")
        return 3

    # 稳定 300 ms。
    warm_start = time.perf_counter()
    warm_count = telemetry_count
    while time.perf_counter() - warm_start < 0.3:
        got = poll_telemetry(0.05)
        if got:
            base_positions = got
    warm_rate = (telemetry_count - warm_count) / 0.3
    mean_age = age_sum / max(1, telemetry_count)

    # ---- 指令→反馈端到端延迟 ----
    latencies = []
    motion_seq = 0
    current = base_positions
    for trial in range(args.trials):
        direction = 1.0 if trial % 2 == 0 else -1.0
        target_value = current[args.joint] + direction * args.step
        t0 = time.perf_counter()
        detected = None
        last_send = 0.0
        while time.perf_counter() - t0 < 0.8:
            now = time.perf_counter()
            if now - last_send >= 0.005:  # 每 5 ms 重复发送，防止单包丢失。
                targets = list(current)
                targets[args.joint] = target_value
                payload = struct.pack(">I", 50) + b"".join(struct.pack(">d", v) for v in targets)
                motion_seq += 1
                udp.sendto(encode(TYPE["position"], payload, motion_seq, session, key),
                           (args.host, 5701))
                last_send = now
            got = poll_telemetry(0.001)
            if got:
                delta = got[args.joint] - current[args.joint]
                if direction * delta > args.detect:
                    detected = (time.perf_counter() - t0) * 1000.0
                    current = got
                    break
        print(f"  第 {trial + 1} 次：{'%.1f ms' % detected if detected is not None else '未检测到响应'}")
        if detected is not None:
            latencies.append(detected)

    request(TYPE["disarm"])
    udp.close()
    tcp.close()

    print(f"TCP 管理 RTT：min {rtts[0]:.2f} / p50 {rtts[len(rtts)//2]:.2f} / max {rtts[-1]:.2f} ms")
    print(f"遥测：{warm_rate:.1f} Hz，平均反馈年龄 {mean_age:.1f} ms")
    if latencies:
        lat = sorted(latencies)
        print(f"指令→反馈端到端延迟（{len(latencies)} 次）：min {lat[0]:.1f} / "
              f"p50 {lat[len(lat)//2]:.1f} / max {lat[-1]:.1f} ms")
    else:
        print("未测到指令响应")
        return 4
    return 0


if __name__ == "__main__":
    sys.exit(main())
