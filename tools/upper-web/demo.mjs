// 本地 ABCP 演示板。通过回环 TCP/UDP 执行真实编解码，只更新内存中的模拟关节。
import { createSocket } from 'node:dgram';
import { createServer } from 'node:net';
import { decode, encode, isNewer, tcpReader, TYPE, VERSION } from './abcp.mjs';
import { DEG_TO_RAD, MOTOR_JOINT_DIRECTION } from './joints.mjs';

const LOOPBACK = '127.0.0.1'; // 演示服务只使用本机回环，无需占用实机协议端口。
const EMPTY = Buffer.alloc(0); // 心跳消息没有负载。

// 启动演示板。key 为共享密钥，telemetryPort 是网页网关的本地遥测监听端口。
// 返回随机分配的 TCP/UDP 端口与 close 清理函数，监听失败时拒绝 Promise。
export async function startDemo(key, telemetryPort) {
    const udp = createSocket('udp4');
    const positions = [10, -25, 10, -40, 5, 15, 0, -10, 25, -10, -40, -5, -15, 0]
        .map((angle, index) => angle * DEG_TO_RAD * MOTOR_JOINT_DIRECTION[index]); // 模拟板内部存放电机角 [rad]。
    const velocities = positions.map(() => 0); // 电机坐标下的瞬时关节速度 [rad/s]。
    let tcp = null; // 演示板只接受一个管理会话。
    let session = 0n; // 会话号只在管理 TCP 有效时使用。
    let nextSession = 1n;
    let sequence = 0; // 演示板的 TCP 和 UDP 共用递增序号。
    let motionSequence = null; // 本会话最近接收的 UDP 目标序号。
    let safety = 1; // ABCP 状态，初始为 Idle。
    let mode = 0; // ABCP 控制模式，初始为 Disabled。
    let role = 0; // HELLO 请求中的客户端角色。
    let lastContact = 0; // 最近一次管理通信的本地单调时间 [ms]。
    let deadline = 0; // 最新位置目标的本地失效时刻 [ms]。
    let targets = null; // 最新一组模拟目标 [rad]。
    let gripperPosition = 100; // 模拟夹爪实测开度 [%]，100=全开。
    let gripperTarget = 100; // 模拟夹爪目标开度 [%]。
    let gripperSpeed = 35; // 模拟速度档位 [%]。
    let gripperForce = 30; // 模拟夹持力 [%]。
    let ticks = 0; // 20 ms 周期计数，用于 10 Hz 夹爪遥测。

    // 将 type 和 payload 写入当前模拟管理连接，使用会话号和递增序号。
    function send(type, payload = EMPTY) {
        sequence = (sequence + 1) >>> 0;
        tcp?.write(encode(type, payload, sequence, session, key));
    }

    // 处理一条已验证的 TCP 消息 frame。返回值为空，错误会关闭模拟会话。
    function receive({ type, session: frameSession, payload }) {
        lastContact = performance.now();
        if (!session && type === TYPE.hello && frameSession === 0n && payload.readUInt16BE() === VERSION) {
            role = payload[2];
            session = nextSession++;
            send(TYPE.helloAck, Buffer.from([2, 0, VERSION >>> 8, VERSION & 0xff]));
            return;
        }
        if (!session || frameSession !== session) throw new Error('演示会话不匹配');
        if (type === TYPE.heartbeat) {
            send(TYPE.heartbeatAck);
        } else if (type === TYPE.getCapabilities) {
            const capabilities = Buffer.alloc(12);
            capabilities.writeUInt16BE(positions.length);
            capabilities[2] = 1; // 演示只实现关节位置模式。
            capabilities.writeUInt32BE(2000, 4);
            capabilities.writeUInt16BE(100, 8);
            send(TYPE.capabilities, capabilities);
        } else if (type === TYPE.getStatus) {
            const status = Buffer.alloc(16);
            status[0] = safety;
            status[1] = mode;
            status[2] = safety === 2 ? 1 : 0;
            status.writeFloatBE(2000, 4);
            send(TYPE.status, status);
        } else if (type === TYPE.gripperCommand) {
            let reason = 0;
            if (role !== 1) reason = 2;
            else {
                gripperSpeed = payload[1];
                gripperForce = payload[2];
                gripperTarget = payload.readDoubleBE(8);
            }
            const result = Buffer.from([type >>> 8, type & 0xff, reason ? 3 : 2, reason]);
            send(TYPE.result, result);
        } else if ([TYPE.setMode, TYPE.arm, TYPE.disarm, TYPE.stop, TYPE.reset].includes(type)) {
            let reason = 0;
            if (role !== 1) reason = 2;
            else if (type === TYPE.setMode && safety === 1 && payload[0] === 1) mode = 1;
            else if (type === TYPE.arm && safety === 1 && mode === 1) safety = 2;
            else if (type === TYPE.stop || type === TYPE.disarm || type === TYPE.reset) {
                targets = null;
                if (type !== TYPE.stop) safety = 1;
            } else {
                reason = 3;
            }
            const result = Buffer.from([type >>> 8, type & 0xff, reason ? 3 : 2, reason]);
            send(TYPE.result, result);
        }
    }

    const server = createServer((socket) => {
        if (tcp) return socket.end();
        tcp = socket;
        tcp.setNoDelay(true);
        lastContact = performance.now();
        const parser = tcpReader(key, receive);
        socket.on('data', (bytes) => {
            try {
                parser(bytes);
            } catch {
                socket.destroy();
            }
        });
        socket.on('error', () => socket.destroy());
        socket.on('close', () => {
            tcp = targets = motionSequence = null;
            session = 0n;
            safety = 1;
            mode = 0;
        });
    });

    udp.on('message', (bytes) => {
        if (!session || role !== 1 || safety !== 2 || mode !== 1) return;
        let frame;
        try {
            frame = decode(bytes, true, key);
        } catch {
            return;
        }
        if (frame.type !== TYPE.position || frame.session !== session || !isNewer(frame.sequence, motionSequence)) return;
        motionSequence = frame.sequence;
        deadline = performance.now() + frame.payload.readUInt32BE();
        targets = positions.map((_, index) => frame.payload.readDoubleBE(4 + index * 8));
    });

    await new Promise((resolve, reject) => {
        udp.once('error', reject);
        udp.bind(0, LOOPBACK, resolve);
    });
    await new Promise((resolve, reject) => {
        server.once('error', reject);
        server.listen(0, LOOPBACK, resolve);
    });

    // 演示遥测按 50 Hz 发布，关节以 0.02 s 的模拟周期跟随新鲜的目标。
    // 夹爪以速度档位决定的斜率跟随目标，并按 10 Hz 发布独立的夹爪遥测。
    const timer = setInterval(() => {
        const now = performance.now();
        if (now - lastContact > 3500) tcp?.destroy();
        if (!session) return;
        if (now > deadline) targets = null;
        const step = Math.max(1, gripperSpeed) * 0.02; // 速度 100% 时约 100%/s。
        gripperPosition += Math.max(-step, Math.min(step, gripperTarget - gripperPosition));
        const payload = Buffer.alloc(452);
        payload[0] = safety;
        payload[1] = mode;
        positions.forEach((position, index) => {
            const change = targets ? (targets[index] - position) * 0.45 : 0;
            positions[index] += change;
            velocities[index] = change / 0.02;
            const offset = 4 + index * 32;
            payload.writeDoubleBE(positions[index], offset);
            payload.writeDoubleBE(velocities[index], offset + 8);
            payload[offset + 28] = safety === 2 ? 3 : 1;
        });
        sequence = (sequence + 1) >>> 0;
        udp.send(encode(TYPE.motion, payload, sequence, session), telemetryPort, LOOPBACK);
        ticks++;
        if (ticks % 5 === 0) {
            const grip = Buffer.alloc(40);
            grip[0] = 1; // 模拟板始终在线。
            grip[1] = Math.abs(gripperTarget - gripperPosition) > 0.3 ? 1 : 0;
            grip.writeUInt32BE(0, 4); // 无错误。
            grip.writeDoubleBE(gripperPosition, 8);
            grip.writeDoubleBE(gripperTarget, 16);
            grip.writeDoubleBE(gripperForce, 24);
            grip.writeUInt32BE(0, 32); // 反馈年龄 0 ms。
            sequence = (sequence + 1) >>> 0;
            udp.send(encode(TYPE.gripper, grip, sequence, session), telemetryPort, LOOPBACK);
        }
    }, 20);

    return {
        managementPort: server.address().port,
        motionPort: udp.address().port,
        // 释放本地演示 TCP、UDP 和计时器，无输入或返回值。
        close() {
            clearInterval(timer);
            tcp?.destroy();
            server.close();
            udp.close();
        },
    };
}
