// 维护一个 ABCP 管理会话、遥测接收和位置点动。浏览器只续租点动，网关生成 14 轴目标。
import { createSocket } from 'node:dgram';
import { createConnection } from 'node:net';
import { decode, encode, gripperPayload, isNewer, positionPayload, readGripper, readMotion, tcpReader, TYPE, VERSION } from './abcp.mjs';
import { DEG_TO_RAD, MOTOR_JOINT_DIRECTION } from './joints.mjs';

const EMPTY = Buffer.alloc(0); // 无负载管理请求的公共字节序列。
const FEEDBACK_TIMEOUT = 250; // 遥测断流与单轴反馈过期阈值 [ms]。
const JOG_LEASE = 250; // 浏览器停止续租后，允许发送目标的最长时间 [ms]。
const JOG_SPEED = 8 * DEG_TO_RAD; // 点动目标斜率 [rad/s]。
const JOG_LEAD = 2 * DEG_TO_RAD; // 目标允许领先最新实测位置的最大角差 [rad]。
const REJECTIONS = [
    '无', '认证失败', '角色无权限', '控制模式不符', '未使能', '安全锁定', '参数错误',
    '序号过期', '有效期已过', '超时', '请求忙', '能力不支持', '夹爪离线',
];

// 一个网关仅持有一个 ABCP 会话。config 包含通信端口、目标地址、角色与密钥，limits 按线序存放 [rad] 限位。
export class AbcpClient {
    // 初始化 UDP 遥测套接字和会话状态。构造不发包，调用 bind 后才监听遥测。
    constructor(config, limits) {
        this.config = config;
        this.limits = limits;
        this.udp = createSocket('udp4'); // 共用 UDP 套接字给会话收遥测、发运动目标。
        this.tcp = null; // 当前管理连接，断开后其会话号与运动令牌同时废止。
        this.phase = 'idle'; // 页面链路状态：idle、connecting、online 或 error。
        this.notice = '';
        this.session = 0n;
        this.sequence = 0; // TCP 管理消息序号 [u32]。
        this.motionSequence = 0; // UDP 运动目标序号 [u32]，独立于 TCP。
        this.telemetrySequence = null; // 当前会话最后接收的运动遥测序号。
        this.gripperSequence = null; // 当前会话最后接收的夹爪遥测序号（独立计数）。
        this.capabilities = null;
        this.status = null;
        this.feedback = null; // 最近一帧 URDF 坐标系的运动遥测及本机单调时钟接收时间。
        this.gripper = null; // 最近一帧夹爪遥测及本机接收时间，字段见 readGripper。
        this.fault = null; // 由 FAULT_EVENT 锁存，复位请求成功后清除。
        this.pending = new Map(); // 等待 COMMAND_RESULT 的管理请求，按消息类型关联。
        this.jog = null; // 单浏览器持有的点动令牌、完整目标、续租期限与下次发送时间。
        this.poll = null; // 当前会话的心跳、超时与点动发送计时器。
        this.lastHeartbeat = 0; // 最近收到管理心跳或其应答的单调时刻 [ms]。
        this.nextHeartbeat = 0; // 下一次查询和发送心跳的单调时刻 [ms]。
        this.udp.on('message', (bytes, sender) => this.receiveTelemetry(bytes, sender.address));
    }

    // 绑定本机遥测端口，返回实际端口号；端口冲突等绑定错误通过 Promise 拒绝。
    async bind() {
        await new Promise((resolve, reject) => {
            this.udp.once('error', reject);
            this.udp.bind(this.config.telemetryPort, this.config.demo ? '127.0.0.1' : '0.0.0.0', () => {
                this.udp.off('error', reject);
                resolve();
            });
        });
        this.udp.on('error', (error) => this.disconnect(`UDP 错误：${error.message}`));
        return this.udp.address().port;
    }

    // 建立 TCP 并发送 HELLO。连接结果由快照报告，重复操作复用现有连接。
    connect() {
        if (this.tcp) return;
        this.phase = 'connecting';
        this.notice = '';
        this.sequence = 0;
        this.motionSequence = 0;
        const socket = createConnection({ host: this.config.host, port: this.config.managementPort });
        this.tcp = socket;
        socket.setNoDelay(true);
        this.lastHeartbeat = performance.now();
        const parser = tcpReader(this.config.key, (frame) => this.receiveManagement(frame));
        socket.on('data', (bytes) => {
            if (this.tcp !== socket) return;
            try {
                parser(bytes);
            } catch (error) {
                this.disconnect(error.message);
            }
        });
        socket.on('connect', () => {
            if (this.tcp !== socket) return;
            const hello = Buffer.from([VERSION >>> 8, VERSION & 0xff, this.config.role, 0]);
            this.send(TYPE.hello, hello);
        });
        socket.on('error', (error) => {
            if (this.tcp === socket) this.disconnect(`ABCP 连接失败：${error.message}`);
        });
        socket.on('close', () => {
            if (this.tcp === socket) this.disconnect('ABCP 管理连接已关闭');
        });
        this.poll = setInterval(() => this.tick(), 5);
    }

    // 释放管理连接、取消点动及未完成请求。reason 为空表示手动断开，否则为链路错误提示。
    disconnect(reason = '') {
        const socket = this.tcp;
        this.tcp = null;
        socket?.destroy();
        clearInterval(this.poll);
        this.phase = reason ? 'error' : 'idle';
        this.notice = reason;
        this.session = 0n;
        this.telemetrySequence = null;
        this.gripperSequence = null;
        this.feedback = this.status = this.capabilities = this.fault = this.jog = null;
        this.gripper = null;
        for (const request of this.pending.values()) {
            clearTimeout(request.timeout);
            request.reject(new Error(reason || 'ABCP 会话已断开'));
        }
        this.pending.clear();
    }

    // 关闭上位机客户端及 UDP 监听，无返回值。
    close() {
        this.disconnect();
        this.udp.close();
    }

    // 向当前 TCP 会话发送认证管理消息。type 为线协议类型，payload 为字节负载。
    send(type, payload = EMPTY) {
        if (!this.tcp) return;
        this.sequence = (this.sequence + 1) >>> 0;
        this.tcp.write(encode(type, payload, this.sequence, this.session, this.config.key));
    }

    // 处理校验通过的管理 frame。异步结果只完成同类型的等待请求，协议错误会抛出。
    receiveManagement({ type, session, payload }) {
        if (!this.tcp) return;
        if (this.phase === 'connecting') {
            if (type !== TYPE.helloAck || payload[0] !== 2 || payload.readUInt16BE(2) !== VERSION || !session) {
                throw new Error(`ABCP HELLO 未接受（${REJECTIONS[payload[1]] ?? payload[1] ?? '回应错误'}）`);
            }
            this.session = session;
            this.phase = 'online';
            this.lastHeartbeat = performance.now();
            this.nextHeartbeat = this.lastHeartbeat;
            this.send(TYPE.getCapabilities);
            this.send(TYPE.getStatus);
            return;
        }
        if (session !== this.session) throw new Error('ABCP 管理消息会话号不匹配');
        switch (type) {
            case TYPE.heartbeat:
                this.lastHeartbeat = performance.now();
                this.send(TYPE.heartbeatAck);
                break;
            case TYPE.heartbeatAck:
                this.lastHeartbeat = performance.now();
                break;
            case TYPE.capabilities:
                this.capabilities = {
                    jointCount: payload.readUInt16BE(),
                    modeBits: payload[2],
                    periodUs: payload.readUInt32BE(4),
                    maxRate: payload.readUInt16BE(8),
                };
                break;
            case TYPE.status:
                this.status = { safety: payload[0], mode: payload[1], armed: payload[2] === 1,
                    periodUs: payload.readFloatBE(4) };
                if (this.status.safety !== 2 || this.status.mode !== 1) this.jog = null;
                break;
            case TYPE.result: {
                const kind = payload.readUInt16BE();
                const request = this.pending.get(kind);
                if (!request || payload[2] < 2) break;
                this.pending.delete(kind);
                clearTimeout(request.timeout);
                if (payload[2] === 2) {
                    if (kind === TYPE.reset) this.fault = null;
                    request.resolve();
                } else {
                    request.reject(new Error(`下位机拒绝：${REJECTIONS[payload[3]] ?? payload[3]}`));
                }
                this.send(TYPE.getStatus);
                break;
            }
            case TYPE.fault:
                this.fault = { code: payload.readUInt32BE(), safety: payload[4] };
                this.jog = null;
                break;
        }
    }

    // 接收指定板卡 address 发来的遥测 bytes（运动 50 Hz / 夹爪 10 Hz 共用 UDP 端口）。
    // 两种消息各自维护序号；有误、过时或会话不符的包按最新值语义丢弃。
    receiveTelemetry(bytes, address) {
        if (this.phase !== 'online' || address !== this.config.host) return;
        let frame;
        try {
            frame = decode(bytes, false);
        } catch {
            return;
        }
        if (frame.session !== 0n && frame.session !== this.session) return;
        if (frame.type === TYPE.gripper) {
            if (!isNewer(frame.sequence, this.gripperSequence)) return;
            this.gripperSequence = frame.sequence;
            this.gripper = { ...readGripper(frame.payload), receivedAt: performance.now() };
            return;
        }
        if (frame.type !== TYPE.motion || !isNewer(frame.sequence, this.telemetrySequence)) return;
        this.telemetrySequence = frame.sequence;
        const motion = readMotion(frame.payload);
        // 在入站边界转换关节运动量，确保模型渲染、限位和点动基准都使用 URDF 坐标。
        motion.joints.forEach((joint, index) => {
            if (joint.valid) {
                joint.position *= MOTOR_JOINT_DIRECTION[index];
                joint.velocity *= MOTOR_JOINT_DIRECTION[index];
            }
        });
        this.feedback = { ...motion, receivedAt: performance.now() };
        if (this.feedback.safety !== 2 || this.feedback.mode !== 1) this.jog = null;
    }

    // 判断 now 的整帧遥测是否新鲜。now 为本机单调时间 [ms]，返回布尔值。
    freshAt(now) {
        return Boolean(this.feedback && now - this.feedback.receivedAt <= FEEDBACK_TIMEOUT);
    }

    // 检查 now 时刻的 14 轴位置反馈。返回首个无效、过期或超限关节的说明，通过时返回空字符串。
    // 反馈与 URDF 限位均用 [rad] 比较，提示转换为 [°]，与页面关节数值一致。
    positionFeedbackIssue(now) {
        if (!this.freshAt(now)) return '等待新鲜的 ABCP 运动遥测';
        const elapsed = now - this.feedback.receivedAt;
        for (const [index, joint] of this.feedback.joints.entries()) {
            const label = `${index < 7 ? '左' : '右'}臂 J${index % 7 + 1}`;
            if (!joint.valid || joint.ageMs + elapsed > FEEDBACK_TIMEOUT) return `${label} 反馈无效或已过期`;
            const [lower, upper] = this.limits[index];
            if (joint.position < lower || joint.position > upper) {
                const interval = `[${(lower / DEG_TO_RAD).toFixed(1)}°, ${(upper / DEG_TO_RAD).toFixed(1)}°]`;
                return `${label} 实测 ${(joint.position / DEG_TO_RAD).toFixed(1)}° 超出 URDF 限位 ${interval}`;
            }
        }
        return '';
    }

    // 校验 now 是否允许发送位置目标。需能力确认、Ready、位置模式与 14 个有效使能关节。
    canJog(now) {
        if (this.config.role !== 1 || this.fault || !this.freshAt(now) ||
            this.capabilities?.jointCount !== this.limits.length || !(this.capabilities.modeBits & 1) ||
            !this.capabilities.maxRate || this.status?.armed === false ||
            this.feedback.safety !== 2 || this.feedback.mode !== 1) return false;
        return !this.positionFeedbackIssue(now) && this.feedback.joints.every((joint) => joint.enabled);
    }

    // 发送管理请求 action 并等待完成/拒绝。每种类型只保留一个请求，超时后废止会话。
    manage(action) {
        const type = { position: TYPE.setMode, arm: TYPE.arm, disarm: TYPE.disarm,
            stop: TYPE.stop, reset: TYPE.reset }[action];
        if (!type || this.phase !== 'online' || this.config.role !== 1) throw new Error('当前会话无法发送控制请求');
        if (this.pending.has(type)) throw new Error('同类请求正在处理');
        if (action === 'position' || action === 'arm') {
            const issue = this.positionFeedbackIssue(performance.now());
            if (issue) throw new Error(issue);
            if (this.fault || this.feedback.safety !== 1) throw new Error('板卡需处于空闲状态');
            if (this.capabilities?.jointCount !== this.limits.length || !(this.capabilities.modeBits & 1)) {
                throw new Error('板卡未确认 14 轴位置模式');
            }
            if (action === 'arm' && this.feedback.mode !== 1) throw new Error('请选择位置模式');
        }
        this.jog = null;
        return new Promise((resolve, reject) => {
            const timeout = setTimeout(() => this.disconnect('等待下位机执行结果超时'), 2500);
            this.pending.set(type, { resolve, reject, timeout });
            this.send(type, action === 'position' ? Buffer.from([1, 0, 0, 0]) : EMPTY);
        });
    }

    // 发送夹爪运动指令：position [%] 0..100、speed [%] 1..100、force [%] 0（不改）或 20..100。
    // 与手臂使能状态无关；需要已连接会话、Mini PC 角色且板端夹爪在线。
    gripperMove({ position, speed, force = 0 }) {
        if (this.phase !== 'online' || this.config.role !== 1) throw new Error('当前会话无法控制夹爪');
        if (!Number.isFinite(position) || position < 0 || position > 100) {
            throw new Error('夹爪开度需在 0–100%');
        }
        if (!Number.isInteger(speed) || speed < 1 || speed > 100) throw new Error('夹爪速度需在 1–100%');
        if (!Number.isInteger(force) || (force !== 0 && (force < 20 || force > 100))) {
            throw new Error('夹持力需为 0（不修改）或 20–100%');
        }
        const type = TYPE.gripperCommand;
        if (this.pending.has(type)) throw new Error('夹爪指令正在处理');
        return new Promise((resolve, reject) => {
            const timeout = setTimeout(() => this.disconnect('等待夹爪指令结果超时'), 2500);
            this.pending.set(type, { resolve, reject, timeout });
            this.send(type, gripperPayload(position, speed, force));
        });
    }

    // 建立点动请求。id 为浏览器生成的令牌，index 为线序索引 0～13，direction 为 -1/+1。
    // 捕获全部关节的实测位置，首个续租到达前保持静止；不满足条件时抛出异常。
    startJog(id, index, direction) {
        const now = performance.now();
        if (this.jog && now > this.jog.deadline) this.jog = null;
        if (this.jog || !this.canJog(now) || this.pending.size || !/^[-\da-z]{36}$/.test(id) ||
            !Number.isInteger(index) || !this.limits[index] || ![-1, 1].includes(direction)) {
            throw new Error('当前无法点动，请检查使能状态、反馈和其他控制请求');
        }
        this.jog = { id, index, direction, targets: this.feedback.joints.map((joint) => joint.position),
            deadline: now + JOG_LEASE, next: null, last: now };
    }

    // 续租 id 对应的点动。已结束、过期或会话异常时抛出异常，不恢复旧目标。
    renewJog(id) {
        const now = performance.now();
        if (!this.jog || id !== this.jog.id || now > this.jog.deadline || !this.canJog(now)) {
            throw new Error('点动已结束');
        }
        this.jog.deadline = now + JOG_LEASE;
        if (this.jog.next === null) {
            this.jog.next = now;
            this.jog.last = now;
        }
    }

    // 释放匹配 id 的点动令牌并立即停止生成目标。返回值为空，迟到的松手消息不影响其他点动。
    releaseJog(id) {
        if (this.jog?.id === id) this.jog = null;
    }

    // 运行管理心跳与点动发送调度，每 5 ms 检查一次；迟到时只发送最新一帧。
    tick() {
        const now = performance.now();
        if (now - this.lastHeartbeat > 3500) {
            this.disconnect(this.phase === 'connecting' ? '等待 ABCP HELLO_ACK 超时' : 'ABCP 心跳超时');
            return;
        }
        if (this.phase !== 'online') return;
        if (now >= this.nextHeartbeat) {
            this.nextHeartbeat = now + 1000;
            this.send(TYPE.heartbeat);
            this.send(TYPE.getStatus);
        }
        const jog = this.jog;
        if (!jog) return;
        if (now > jog.deadline || !this.canJog(now)) {
            this.jog = null;
            return;
        }
        if (jog.next === null || now < jog.next) return;
        const period = 1000 / Math.min(100, this.capabilities.maxRate); // 位置目标最小发送间隔 [ms]。
        const elapsed = Math.min(now - jog.last, period * 2) / 1000; // 限制调度抖动引入的目标跳变 [s]。
        jog.next = now + period;
        jog.last = now;
        const index = jog.index;
        const actual = this.feedback.joints[index].position;
        const target = jog.targets[index] + jog.direction * JOG_SPEED * elapsed;
        const [lower, upper] = this.limits[index];
        jog.targets[index] = Math.min(upper, actual + JOG_LEAD, Math.max(lower, actual - JOG_LEAD, target));
        this.motionSequence = (this.motionSequence + 1) >>> 0;
        // ABCP 板端接收电机坐标，完整目标向量在编码前统一转换，未点动的轴保持各自实测位置。
        const motorTargets = jog.targets.map((target, axis) => target * MOTOR_JOINT_DIRECTION[axis]);
        const frame = encode(TYPE.position, positionPayload(motorTargets), this.motionSequence, this.session, this.config.key);
        this.udp.send(frame, this.config.motionPort, this.config.host);
    }

    // 生成网页状态快照，包含有效反馈及能力信息。反馈断流时清除数据有效标记。
    snapshot() {
        const now = performance.now();
        const fresh = this.freshAt(now);
        const joints = this.feedback?.joints.map((joint) => ({
            ...joint,
            valid: fresh && joint.valid && joint.ageMs + now - this.feedback.receivedAt <= FEEDBACK_TIMEOUT,
        })) ?? null;
        return {
            source: this.config.demo ? 'demo' : 'abcp',
            endpoint: `${this.config.host}:${this.config.managementPort}`,
            role: this.config.role,
            phase: this.phase, notice: this.notice, fresh, joints, fault: this.fault,
            gripper: this.gripper
                ? { ...this.gripper, fresh: now - this.gripper.receivedAt <= FEEDBACK_TIMEOUT }
                : null,
            safety: this.fault?.safety ?? (fresh ? this.feedback.safety : this.status?.safety),
            mode: fresh ? this.feedback.mode : this.status?.mode,
            positionIssue: this.positionFeedbackIssue(now),
            canJog: this.canJog(now) && !this.pending.size,
            capabilities: this.capabilities,
        };
    }
}
