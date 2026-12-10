// 实现 ABCP V1.0 线协议。整数和浮点数使用网络字节序，控制帧签名覆盖包头和负载。
import { createHmac, timingSafeEqual } from 'node:crypto';
import { JOINT_NAMES } from './joints.mjs';

// 协议类型码，取值与 upper_protocol.hpp 一致。
export const TYPE = Object.freeze({
    hello: 0x0001, helloAck: 0x0002, heartbeat: 0x0003, heartbeatAck: 0x0004,
    getCapabilities: 0x0010, capabilities: 0x0011, getStatus: 0x0012, status: 0x0013,
    setMode: 0x0020, arm: 0x0021, disarm: 0x0022, stop: 0x0023, reset: 0x0024,
    result: 0x0030, fault: 0x0031, gripperCommand: 0x0040, position: 0x0100,
    velocity: 0x0101, motion: 0x0200, diagnostics: 0x0201, system: 0x0202,
    gripper: 0x0203,
});

// 各消息的固定负载大小 [字节]，也用于在读取 TCP 包头后拒绝错误长度。
const LOAD_SIZE = new Map([
    [TYPE.hello, 4], [TYPE.helloAck, 4], [TYPE.heartbeat, 0], [TYPE.heartbeatAck, 0],
    [TYPE.getCapabilities, 0], [TYPE.capabilities, 12], [TYPE.getStatus, 0], [TYPE.status, 16],
    [TYPE.setMode, 4], [TYPE.arm, 0], [TYPE.disarm, 0], [TYPE.stop, 0], [TYPE.reset, 0],
    [TYPE.result, 4], [TYPE.fault, 8], [TYPE.gripperCommand, 16], [TYPE.position, 116],
    [TYPE.velocity, 116], [TYPE.motion, 452], [TYPE.diagnostics, 284], [TYPE.system, 32],
    [TYPE.gripper, 40],
]);

export const VERSION = 0x0100; // ABCP V1.0 的编码版本。
const MAGIC = 0x41424350; // 包头 ASCII 魔数 ABCP。
const HEADER_SIZE = 32; // 固定包头长度 [字节]。
const AUTH_SIZE = 32; // HMAC-SHA256 标签长度 [字节]。
const CRC_SIZE = 4; // CRC32C 字段长度 [字节]。
const CRC_TABLE = new Uint32Array(256); // Castagnoli 反射多项式查找表。
for (let index = 0; index < CRC_TABLE.length; index++) {
    let remainder = index;
    for (let bit = 0; bit < 8; bit++) {
        remainder = (remainder >>> 1) ^ ((remainder & 1) ? 0x82f63b78 : 0);
    }
    CRC_TABLE[index] = remainder;
}

// 计算字节序列 bytes 的标准 CRC32C，返回无符号 32 位数。
export function crc32c(bytes) {
    let remainder = 0xffffffff;
    for (const byte of bytes) remainder = CRC_TABLE[(remainder ^ byte) & 0xff] ^ (remainder >>> 8);
    return (remainder ^ 0xffffffff) >>> 0;
}

// 按 type 和 payload 打包，sequence 为 u32，session 为 u64，key 为控制帧的共享密钥。
// 返回可直接发送的 Buffer，未知消息或负载长度错误时抛出异常。
export function encode(type, payload, sequence, session, key) {
    if (LOAD_SIZE.get(type) !== payload.length) throw new Error('ABCP 负载长度错误');
    const header = Buffer.alloc(HEADER_SIZE);
    header.writeUInt32BE(MAGIC);
    header.writeUInt16BE(VERSION, 4);
    header.writeUInt16BE(type, 6);
    header.writeUInt32BE(payload.length, 8);
    header.writeUInt32BE(sequence, 12);
    header.writeBigUInt64BE(session, 16);
    header.writeBigUInt64BE(process.hrtime.bigint(), 24);
    const content = Buffer.concat([header, payload]);
    const crc = Buffer.alloc(CRC_SIZE);
    crc.writeUInt32BE(crc32c(content));
    const frame = [content, crc];
    if (type < TYPE.motion) frame.push(createHmac('sha256', key).update(content).digest());
    return Buffer.concat(frame);
}

// 从至少含一个完整包头的 bytes 读取类型和负载大小，返回整帧字节数。
// control 指定当前通道的认证规则，包头、类型或通道错误时抛出异常。
function frameSize(bytes, control) {
    if (bytes.length < HEADER_SIZE || bytes.readUInt32BE() !== MAGIC || bytes.readUInt16BE(4) !== VERSION) {
        throw new Error('ABCP 包头或版本不匹配');
    }
    const type = bytes.readUInt16BE(6);
    const payloadSize = bytes.readUInt32BE(8);
    if (LOAD_SIZE.get(type) !== payloadSize || (type < TYPE.motion) !== control) {
        throw new Error('ABCP 消息类型或负载长度错误');
    }
    return HEADER_SIZE + payloadSize + CRC_SIZE + (control ? AUTH_SIZE : 0);
}

// 校验并解包一个完整帧。bytes 为原始字节，control 标记是否校验 HMAC，key 为共享密钥。
// 返回消息类型、u32 序号、u64 会话号及负载切片，校验失败时抛出异常。
export function decode(bytes, control, key) {
    if (frameSize(bytes, control) !== bytes.length) throw new Error('ABCP 帧长度错误');
    const end = HEADER_SIZE + bytes.readUInt32BE(8);
    const content = bytes.subarray(0, end);
    if (bytes.readUInt32BE(end) !== crc32c(content)) throw new Error('ABCP CRC32C 校验失败');
    if (control) {
        const expected = createHmac('sha256', key).update(content).digest();
        if (!timingSafeEqual(bytes.subarray(end + CRC_SIZE), expected)) throw new Error('ABCP HMAC 校验失败');
    }
    return {
        type: bytes.readUInt16BE(6), sequence: bytes.readUInt32BE(12),
        session: bytes.readBigUInt64BE(16), payload: bytes.subarray(HEADER_SIZE, end),
    };
}

// 为一个 TCP 会话创建切帧器。输入 key 和逐帧回调 onFrame，返回接收 Buffer 的函数。
// 返回的函数保留拆包尾部、逐条处理粘包，收到非 TCP 类型或非法帧时抛出异常。
export function tcpReader(key, onFrame) {
    let pending = Buffer.alloc(0); // 当前 TCP 会话尚未收齐的字节。
    return function receive(bytes) {
        pending = pending.length ? Buffer.concat([pending, bytes]) : bytes;
        while (pending.length >= HEADER_SIZE) {
            if (pending.readUInt16BE(6) >= TYPE.position) throw new Error('TCP 管理通道收到 UDP 消息');
            const size = frameSize(pending, true);
            if (pending.length < size) break;
            const frame = decode(pending.subarray(0, size), true, key);
            pending = pending.subarray(size);
            onFrame(frame);
        }
    };
}

// 比较 u32 序号 current 与 previous，支持从 0xffffffff 回绕至 0，返回是否更新。
export function isNewer(current, previous) {
    return previous === null || ((current - previous) | 0) > 0;
}

// 将 targets 按 ABCP 关节线序编码为 14 个 f64 位置 [rad]，返回 116 字节负载。
export function positionPayload(targets) {
    const payload = Buffer.alloc(LOAD_SIZE.get(TYPE.position));
    payload.writeUInt32BE(50); // 单包目标有效期 [ms]，由接收端本地计时。
    targets.forEach((target, index) => payload.writeDoubleBE(target, 4 + index * 8));
    return payload;
}

// 把 452 字节运动遥测 payload 解析为安全状态、控制模式和 14 个按线序排列的关节。
// 关节位置 [rad]、速度 [rad/s]、电流 [A]，ageMs 为相对发送时刻的反馈年龄 [ms]。
export function readMotion(payload) {
    const joints = JOINT_NAMES.map((name, index) => {
        const offset = 4 + index * 32; // 每条关节记录在负载内的起始字节。
        const position = payload.readDoubleBE(offset);
        const velocity = payload.readDoubleBE(offset + 8);
        const current = payload.readDoubleBE(offset + 16);
        const ageMs = payload.readUInt32BE(offset + 24) / 1000;
        const flags = payload[offset + 28];
        const valid = Boolean(flags & 1) && [position, velocity, current].every(Number.isFinite);
        return { position: valid ? position : null, velocity: valid ? velocity : null,
            current: valid ? current : null, valid, enabled: Boolean(flags & 2), ageMs };
    });
    return { safety: payload[0], mode: payload[1], joints };
}

// 把夹爪目标编码为 16 字节指令负载：
// [0] 手号（1=左）,[1] 速度 [%] 1..100,[2] 夹持力 [%] 0 或 20..100,
// [3] 标志位（bit0=设备初始化）,[8..16] f64 目标开度 [%] 0..100。
export function gripperPayload(position, speed, force, init = false) {
    const payload = Buffer.alloc(LOAD_SIZE.get(TYPE.gripperCommand));
    payload[0] = 1;
    payload[1] = speed;
    payload[2] = force;
    payload[3] = init ? 1 : 0;
    payload.writeDoubleBE(position, 8);
    return payload;
}

// 解析 40 字节夹爪遥测：在线标志、运动标志、错误码、开度/目标/力度 [%] 与反馈年龄 [ms]。
export function readGripper(payload) {
    return {
        present: payload[0] === 1,
        moving: payload[1] === 1,
        error: payload.readUInt32BE(4),
        position: payload.readDoubleBE(8),
        target: payload.readDoubleBE(16),
        force: payload.readDoubleBE(24),
        ageMs: payload.readUInt32BE(32) / 1000, // 板端负载为微秒。
    };
}
