// ABCP 通信速率测试：在指定发送频率下，测量 HAL 实际控制频率、遥测频率与反馈年龄。
// 用法：ABCP_PSK_HEX=<hex> node rate-test.mjs --host 127.0.0.1 --rate 100 --seconds 3 [--joint 0] [--delta 0.01]
// 判定：HAL 实际频率不低于目标频率的 80%，且关节有跟随位移。
import { createConnection } from 'node:net';
import { createSocket } from 'node:dgram';
import { encode, decode, tcpReader, positionPayload, readMotion, TYPE, VERSION } from './abcp.mjs';

const argOf = (name, fallback) => {
  const index = process.argv.indexOf(name);
  return index >= 0 && process.argv[index + 1] ? process.argv[index + 1] : fallback;
};
const HOST = argOf('--host', '127.0.0.1');
const RATE = Number(argOf('--rate', '50'));
const SECONDS = Number(argOf('--seconds', '3'));
const JOINT = Number(argOf('--joint', '0'));
const DELTA = Number(argOf('--delta', '0.01'));
const HEX = process.env.ABCP_PSK_HEX ?? '';
if (!/^(?:[0-9a-f]{2})+$/i.test(HEX) || !Number.isFinite(RATE) || RATE < 1 || SECONDS <= 0) {
  console.error('需要 ABCP_PSK_HEX，且 --rate/--seconds 合法');
  process.exit(1);
}
const key = Buffer.from(HEX, 'hex');
const sleep = (ms) => new Promise((resolve) => setTimeout(resolve, ms));

const tcp = createConnection({ host: HOST, port: 5700 });
tcp.setNoDelay(true);
let session = 0n;
let sequence = 0;
const inbox = [];
const waiters = [];
const onFrame = (frame) => {
  const waiter = waiters.shift();
  if (waiter) waiter(frame); else inbox.push(frame);
};
const receive = tcpReader(key, onFrame);
tcp.on('data', (bytes) => { try { receive(bytes); } catch (error) { console.error(error.message); process.exit(1); } });
const nextFrame = (timeoutMs = 2000) => (inbox.length ? Promise.resolve(inbox.shift()) :
  new Promise((resolve, reject) => {
    const timer = setTimeout(() => reject(new Error('等待消息超时')), timeoutMs);
    waiters.push((frame) => { clearTimeout(timer); resolve(frame); });
  }));
const send = (type, payload = Buffer.alloc(0)) => {
  sequence += 1;
  tcp.write(encode(type, payload, sequence, session, key));
};
const request = async (type, payload, expectType) => {
  send(type, payload);
  const frame = await nextFrame();
  if (frame.type !== expectType) throw new Error(`期望 0x${expectType.toString(16)}，收到 0x${frame.type.toString(16)}`);
  return frame;
};

async function main() {
  await new Promise((resolve, reject) => { tcp.once('connect', resolve); tcp.once('error', reject); });
  const hello = Buffer.alloc(4);
  hello.writeUInt16BE(VERSION);
  hello[2] = 1;
  send(TYPE.hello, hello);
  const ack = await nextFrame();
  if (ack.type !== TYPE.helloAck || ack.payload[0] !== 2) throw new Error('HELLO 被拒绝');
  session = ack.session;

  await request(TYPE.getCapabilities, undefined, TYPE.capabilities);
  let result = await request(TYPE.setMode, Buffer.from([1, 0, 0, 0]), TYPE.result);
  if (result.payload[2] !== 2) throw new Error('切换模式被拒绝');
  result = await request(TYPE.arm, undefined, TYPE.result);
  if (result.payload[2] !== 2) throw new Error('使能被拒绝');

  // 遥测接收。
  const telemetry = createSocket('udp4');
  let latest = null;
  let telemetryCount = 0;
  let ageSum = 0;
  telemetry.on('message', (bytes) => {
    try {
      const frame = decode(bytes, key);
      if (frame.type !== TYPE.motion) return;
      latest = readMotion(frame.payload);
      telemetryCount += 1;
      ageSum += latest.joints[JOINT].ageMs ?? 0;
    } catch { /* 忽略 */ }
  });
  await new Promise((resolve) => telemetry.bind(5702, '0.0.0.0', resolve));
  await sleep(600);  // 使能/故障恢复期间服务会短暂停止发遥测，等待足够长。
  if (!latest) throw new Error('未收到遥测');
  const base = latest.joints.map((joint) => joint.position ?? 0);
  const start = base[JOINT];

  // 采样 HAL 控制拍数。
  const sampleStatus = async () => {
    const frame = await request(TYPE.getStatus, undefined, TYPE.status);
    return { count: Number(frame.payload.readBigUInt64BE(8)), at: Date.now() };
  };
  const status0 = await sampleStatus();

  // 按目标频率发送三角波目标。
  const interval = 1000 / RATE;
  const steps = Math.ceil((SECONDS * 1000) / interval);
  let motionSequence = 0;
  let sent = 0;
  let minPos = start;
  let maxPos = start;
  for (let step = 0; step < steps; step++) {
    const phase = (step / steps) * 2; // 0..2：去程再回程。
    const factor = phase <= 1 ? phase : 2 - phase;
    const targets = base.slice();
    targets[JOINT] = start + DELTA * factor;
    motionSequence = (motionSequence + 1) >>> 0;
    telemetry.send(encode(TYPE.position, positionPayload(targets), motionSequence, session, key), 5701, HOST);
    sent += 1;
    if (latest) {
      const value = latest.joints[JOINT].position;
      if (value !== null) { minPos = Math.min(minPos, value); maxPos = Math.max(maxPos, value); }
    }
    await sleep(interval);
  }
  const status1 = await sampleStatus();
  await sleep(200);

  const seconds = (status1.at - status0.at) / 1000;
  const halRate = (status1.count - status0.count) / seconds;
  const telemetryRate = telemetryCount / (seconds + 0.4);
  const meanAge = ageSum / Math.max(1, telemetryCount);
  const moved = maxPos - minPos;

  console.log(`目标发送频率 ${RATE} Hz：实际发送 ${(sent / seconds).toFixed(1)} Hz（${sent} 包）`);
  console.log(`HAL 实际控制频率 ${halRate.toFixed(1)} Hz（${status1.count - status0.count} 拍 / ${seconds.toFixed(2)} s）`);
  console.log(`遥测 ${telemetryRate.toFixed(1)} Hz，平均反馈年龄 ${meanAge.toFixed(1)} ms`);
  console.log(`关节 ${JOINT + 1} 位移 ${moved.toFixed(4)} rad（目标 ${DELTA}），范围 [${minPos.toFixed(4)}, ${maxPos.toFixed(4)}]`);

  await request(TYPE.disarm, undefined, TYPE.result).catch(() => {});
  telemetry.close();
  tcp.end();
  const pass = halRate >= RATE * 0.8 && moved > DELTA * 0.5;
  console.log(pass ? `结论：${RATE} Hz 可行` : `结论：${RATE} Hz 未达标`);
  process.exit(pass ? 0 : 2);
}

main().catch((error) => { console.error('失败：' + error.message); process.exit(1); });
