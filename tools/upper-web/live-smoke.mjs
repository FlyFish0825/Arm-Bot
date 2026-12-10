// ABCP V1.0 端到端冒烟测试（单文件、无第三方依赖，Node 18+）。
// 流程：TCP 握手 → 能力/状态 → 位置模式 → 使能 → 收遥测 → 单关节小幅往返 → 去使能。
// 用法：
//   ABCP_PSK_HEX=<十六进制共享密钥> node live-smoke.mjs --host 192.168.3.118 [--joint 0] [--delta 0.01]
// 安全：默认单关节 ±0.01 rad、约 3 秒完成；板端还有 0.2 rad/s 限速与 ±3 rad 位置钳制。
import { createHmac, timingSafeEqual } from 'node:crypto';
import { createSocket } from 'node:dgram';
import { createConnection } from 'node:net';

const TYPE = {
  hello: 0x0001, helloAck: 0x0002, heartbeat: 0x0003, heartbeatAck: 0x0004,
  getCapabilities: 0x0010, capabilities: 0x0011, getStatus: 0x0012, status: 0x0013,
  setMode: 0x0020, arm: 0x0021, disarm: 0x0022, stop: 0x0023, reset: 0x0024,
  result: 0x0030, fault: 0x0031, position: 0x0100, velocity: 0x0101,
  motion: 0x0200, diagnostics: 0x0201, system: 0x0202,
};
const VERSION = 0x0100;
const MAGIC = 0x41424350;
const HEADER = 32;
const AUTH = 32;
const CRC = 4;

const CRC_TABLE = new Uint32Array(256);
for (let i = 0; i < 256; i++) {
  let remainder = i;
  for (let bit = 0; bit < 8; bit++) remainder = (remainder >>> 1) ^ ((remainder & 1) ? 0x82f63b78 : 0);
  CRC_TABLE[i] = remainder;
}
const crc32c = (bytes) => {
  let remainder = 0xffffffff;
  for (const byte of bytes) remainder = CRC_TABLE[(remainder ^ byte) & 0xff] ^ (remainder >>> 8);
  return (remainder ^ 0xffffffff) >>> 0;
};
const encode = (type, payload, sequence, session, key) => {
  const header = Buffer.alloc(HEADER);
  header.writeUInt32BE(MAGIC);
  header.writeUInt16BE(VERSION, 4);
  header.writeUInt16BE(type, 6);
  header.writeUInt32BE(payload.length, 8);
  header.writeUInt32BE(sequence, 12);
  header.writeBigUInt64BE(session, 16);
  header.writeBigUInt64BE(process.hrtime.bigint(), 24);
  const content = Buffer.concat([header, payload]);
  const crc = Buffer.alloc(CRC);
  crc.writeUInt32BE(crc32c(content));
  const frame = [content, crc];
  if (type < TYPE.motion) frame.push(createHmac('sha256', key).update(content).digest());
  return Buffer.concat(frame);
};
const decode = (bytes, key) => {
  if (bytes.length < HEADER || bytes.readUInt32BE(0) !== MAGIC || bytes.readUInt16BE(4) !== VERSION) {
    throw new Error('ABCP 包头或版本不匹配');
  }
  const end = HEADER + bytes.readUInt32BE(8);
  const content = bytes.subarray(0, end);
  if (bytes.readUInt32BE(end) !== crc32c(content)) throw new Error('CRC32C 校验失败');
  const type = bytes.readUInt16BE(6);
  if (type < TYPE.motion) {
    const expected = createHmac('sha256', key).update(content).digest();
    if (!timingSafeEqual(bytes.subarray(end + CRC), expected)) throw new Error('HMAC 校验失败');
  }
  return { type, sequence: bytes.readUInt32BE(12), session: bytes.readBigUInt64BE(16),
    payload: bytes.subarray(HEADER, end) };
};
const positionPayload = (targets) => {
  const payload = Buffer.alloc(116);
  payload.writeUInt32BE(50);
  targets.forEach((t, i) => payload.writeDoubleBE(t, 4 + i * 8));
  return payload;
};
const readMotion = (payload) => ({
  safety: payload[0], mode: payload[1],
  joints: Array.from({ length: 14 }, (_, i) => {
    const offset = 4 + i * 32;
    const flags = payload[offset + 28];
    const valid = Boolean(flags & 1);
    return {
      position: valid ? payload.readDoubleBE(offset) : null,
      velocity: valid ? payload.readDoubleBE(offset + 8) : null,
      current: valid ? payload.readDoubleBE(offset + 16) : null,
      enabled: Boolean(flags & 2),
      ageMs: payload.readUInt32BE(offset + 24) / 1000,
    };
  }),
});

const argOf = (name, fallback) => {
  const index = process.argv.indexOf(name);
  return index >= 0 && process.argv[index + 1] ? process.argv[index + 1] : fallback;
};
const HOST = argOf('--host', '192.168.3.118');
const JOINT = Number(argOf('--joint', '0'));
const DELTA = Number(argOf('--delta', '0.01'));
const HEX = process.env.ABCP_PSK_HEX ?? '';
if (!/^(?:[0-9a-f]{2})+$/i.test(HEX)) {
  console.error('请设置 ABCP_PSK_HEX（与板端一致的十六进制密钥）');
  process.exit(1);
}
if (!Number.isInteger(JOINT) || JOINT < 0 || JOINT >= 14 || !Number.isFinite(DELTA)) {
  console.error('--joint 必须在 0~13，--delta 必须是有限数');
  process.exit(1);
}
const KEY = Buffer.from(HEX, 'hex');
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

async function main() {
  // ---- TCP 管理通道 ----
  const tcp = createConnection({ host: HOST, port: 5700 });
  tcp.setNoDelay(true);
  let session = 0n;
  let tcpSequence = 0;
  let pendingBytes = Buffer.alloc(0);
  const inbox = [];
  const waiters = [];
  tcp.on('data', (bytes) => {
    pendingBytes = Buffer.concat([pendingBytes, bytes]);
    while (pendingBytes.length >= HEADER) {
      const payloadSize = pendingBytes.readUInt32BE(8);
      const type = pendingBytes.readUInt16BE(6);
      const total = HEADER + payloadSize + CRC + (type < TYPE.motion ? AUTH : 0);
      if (pendingBytes.length < total) break;
      const frame = decode(pendingBytes.subarray(0, total), KEY);
      pendingBytes = pendingBytes.subarray(total);
      const waiter = waiters.shift();
      if (waiter) waiter(frame); else inbox.push(frame);
    }
  });
  const nextFrame = (timeoutMs = 2000) => (inbox.length ? Promise.resolve(inbox.shift()) :
    new Promise((resolve, reject) => {
      const timer = setTimeout(() => reject(new Error('等待消息超时')), timeoutMs);
      waiters.push((frame) => { clearTimeout(timer); resolve(frame); });
    }));
  const send = (type, payload = Buffer.alloc(0)) => {
    tcpSequence += 1;
    tcp.write(encode(type, payload, tcpSequence, session, KEY));
  };
  const request = async (type, payload, expectType) => {
    send(type, payload);
    const frame = await nextFrame();
    if (frame.type !== expectType) throw new Error(`期望 0x${expectType.toString(16)}，收到 0x${frame.type.toString(16)}`);
    return frame;
  };

  await new Promise((resolve, reject) => { tcp.once('connect', resolve); tcp.once('error', reject); });
  const hello = Buffer.alloc(4);
  hello.writeUInt16BE(VERSION);
  hello[2] = 1; // MiniPc：唯一运动指令出口。
  send(TYPE.hello, hello);
  const helloAck = await nextFrame();
  if (helloAck.type !== TYPE.helloAck || helloAck.payload[0] !== 2) throw new Error('HELLO 被拒绝');
  session = helloAck.session;
  console.log(`握手成功，会话 ${session}`);

  const capsFrame = await request(TYPE.getCapabilities, undefined, TYPE.capabilities);
  const caps = {
    jointCount: capsFrame.payload.readUInt16BE(0),
    modeBits: capsFrame.payload[2],
    periodUs: capsFrame.payload.readUInt32BE(4),
    maxRate: capsFrame.payload.readUInt16BE(8),
  };
  console.log(`能力：${caps.jointCount} 轴，模式位 0x${caps.modeBits.toString(16)}，控制周期 ${caps.periodUs} us，最大指令 ${caps.maxRate} Hz`);

  const statusFrame = await request(TYPE.getStatus, undefined, TYPE.status);
  console.log(`状态：safety=${statusFrame.payload[0]} mode=${statusFrame.payload[1]} armed=${statusFrame.payload[2]}`);

  // ---- 位置模式 + 使能 ----
  let result = await request(TYPE.setMode, Buffer.from([1, 0, 0, 0]), TYPE.result);
  console.log(`切换位置模式：state=${result.payload[2]} reason=${result.payload[3]}`);
  if (result.payload[2] !== 2) throw new Error('切换模式被拒绝');
  result = await request(TYPE.arm, undefined, TYPE.result);
  console.log(`使能：state=${result.payload[2]} reason=${result.payload[3]}`);
  if (result.payload[2] !== 2) throw new Error('使能被拒绝');

  // ---- UDP 遥测 + 位置控制 ----
  const telemetry = createSocket('udp4');
  let telemetryCount = 0;
  let latest = null;
  let totalAge = 0;
  telemetry.on('message', (bytes) => {
    try {
      const frame = decode(bytes, KEY);
      if (frame.type !== TYPE.motion) return;
      latest = readMotion(frame.payload);
      telemetryCount += 1;
      if (latest.joints[JOINT].ageMs) totalAge += latest.joints[JOINT].ageMs;
    } catch { /* 忽略坏包 */ }
  });
  await new Promise((resolve) => telemetry.bind(5702, '0.0.0.0', resolve));
  await sleep(300);
  if (!latest) throw new Error('未收到运动遥测');
  const base = latest.joints.map((joint) => joint.position ?? 0);
  const start = base[JOINT];
  console.log(`遥测正常：safety=${latest.safety} mode=${latest.mode}，关节 ${JOINT + 1} 起始 ${start.toFixed(4)} rad，平均年龄 ${(totalAge / Math.max(1, telemetryCount)).toFixed(1)} ms`);

  let motionSequence = 0; // 运动序号，严格递增。
  const sendTarget = (targets) => {
    motionSequence = (motionSequence + 1) >>> 0;
    telemetry.send(encode(TYPE.position, positionPayload(targets), motionSequence, session, KEY), 5701, HOST);
  };
  let minPosition = start;
  let maxPosition = start;
  const track = () => {
    if (latest) {
      const value = latest.joints[JOINT].position;
      if (value !== null) { minPosition = Math.min(minPosition, value); maxPosition = Math.max(maxPosition, value); }
    }
  };
  // 去程 1 秒、保持 0.5 秒、回程 1 秒，每 20 ms 发一包目标。
  const targets = base.slice();
  for (let step = 1; step <= 50; step++) {
    targets[JOINT] = start + (DELTA * step) / 50;
    sendTarget(targets);
    track();
    await sleep(20);
  }
  for (let step = 0; step < 25; step++) { sendTarget(targets); track(); await sleep(20); }
  for (let step = 49; step >= 0; step--) {
    targets[JOINT] = start + (DELTA * step) / 50;
    sendTarget(targets);
    track();
    await sleep(20);
  }
  await sleep(300);
  console.log(`运动完成：反馈范围 [${minPosition.toFixed(4)}, ${maxPosition.toFixed(4)}] rad，位移 ${(maxPosition - minPosition).toFixed(4)} rad`);
  console.log(`遥测统计：${telemetryCount} 包 / 约 3.3 s（≈${(telemetryCount / 3.3).toFixed(0)} Hz）`);

  // ---- 去使能并断开 ----
  result = await request(TYPE.disarm, undefined, TYPE.result);
  console.log(`去使能：state=${result.payload[2]} reason=${result.payload[3]}`);
  telemetry.close();
  tcp.end();

  const moved = maxPosition - minPosition;
  const expected = Math.abs(DELTA);
  const pass = moved > expected * 0.5 && latest.safety === 2;
  console.log(pass ? '冒烟测试通过' : '冒烟测试未达预期');
  process.exit(pass ? 0 : 2);
}

main().catch((error) => { console.error('失败：' + error.message); process.exit(1); });
