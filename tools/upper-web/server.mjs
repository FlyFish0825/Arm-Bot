// 本地 HTTP 上位机入口。提供同源网页、URDF 和状态流，原始 ABCP TCP/UDP 由网关处理。
// 实机模式下右夹爪状态来自 3.182 板上的自研 Modbus 桥（HTTP JSON）。
import { randomBytes } from 'node:crypto';
import { createReadStream } from 'node:fs';
import { readFile, stat } from 'node:fs/promises';
import { createServer } from 'node:http';
import { isIP } from 'node:net';
import { dirname, extname, resolve, sep } from 'node:path';
import { fileURLToPath } from 'node:url';
import { AbcpClient } from './client.mjs';
import { startDemo } from './demo.mjs';
import { JOINT_NAMES } from './joints.mjs';

const ROOT = dirname(fileURLToPath(import.meta.url)); // 上位机源码根目录。
const MODEL = resolve(ROOT, '../../models/omnibot_config/description'); // 实机网页导出的整机 URDF 与 STL。
const URDF = 'scene.urdf'; // 网页渲染和网关限位检查使用同一份模型。
const THREE = resolve(ROOT, 'node_modules/three'); // 本机安装的 Three.js 资源。
const LOOPBACK = '127.0.0.1';
const LIVE = process.argv.includes('--live');
const ROLE = process.argv.includes('--observer') ? 2 : 1; // ABCP MiniPc 或 JetsonObserver。
const PORT = portFromEnv('ABCP_WEB_PORT', 8765);
const GRIPPER_URL = process.env.GRIPPER_API_URL ?? 'http://192.168.3.182:7900'; // 右爪 Modbus 桥。
const BRIDGE_FRESH = 500; // 桥状态过期阈值 [ms]。
const ALLOWED_HOSTS = new Set([`localhost:${PORT}`, `${LOOPBACK}:${PORT}`]);
const TYPES = { '.html': 'text/html', '.mjs': 'text/javascript', '.js': 'text/javascript',
    '.css': 'text/css', '.urdf': 'application/xml', '.stl': 'model/stl' };

// 读取环境变量 name 指定的端口；缺失时返回 fallback，取值必须在 1～65535。
function portFromEnv(name, fallback) {
    const port = Number(process.env[name] ?? fallback);
    if (!Number.isInteger(port) || port < 1 || port > 65535) throw new Error(`${name} 必须是有效端口`);
    return port;
}

// 从整机 URDF 的 14 个具名 joint 提取限位，返回按线序排列的 [下限, 上限] [rad]。
// 若模型中缺关节、限位缺失或非法，启动失败以防止发送错误的目标范围。
async function readLimits() {
    const xml = await readFile(resolve(MODEL, URDF), 'utf8');
    return JOINT_NAMES.map((name) => {
        const joint = new RegExp(`<joint\\b[^>]*\\bname="${name}"[^>]*>([\\s\\S]*?)</joint>`).exec(xml);
        const limit = joint?.[1].match(/<limit\b[^>]*>/)?.[0];
        const lower = Number(limit?.match(/\blower="([^"]+)"/)?.[1]);
        const upper = Number(limit?.match(/\bupper="([^"]+)"/)?.[1]);
        if (!Number.isFinite(lower) || !Number.isFinite(upper) || lower >= upper) {
            throw new Error(`URDF 关节 ${name} 缺少有效限位`);
        }
        return [lower, upper];
    });
}

// 按 status 码发送 JSON 对象 value，禁止缓存动态状态。返回值为空。
function sendJson(response, status, value) {
    response.writeHead(status, { 'Content-Type': 'application/json; charset=utf-8', 'Cache-Control': 'no-store' });
    response.end(JSON.stringify(value));
}

// 读取小体积的 JSON 指令。request 为同源 HTTP 请求，格式错误或超过 512 字节时抛出。
async function readCommand(request) {
    let text = '';
    request.setEncoding('utf8');
    for await (const chunk of request) {
        text += chunk;
        if (text.length > 512) throw new Error('操作请求过长');
    }
    const command = JSON.parse(text);
    if (!command || typeof command.action !== 'string') throw new Error('操作请求格式错误');
    return command;
}

// 将请求动作交给 client。command 包含 action 和可选点动/夹爪参数，完成后返回；失败向调用方抛出。
// 实机模式下 'gripper' 走右夹爪桥（3.182 的 ZMQ 服务），演示模式仍由模拟板处理。
async function execute(client, { action, id, index, direction, position, speed, force }) {
    switch (action) {
        case 'connect': client.connect(); break;
        case 'disconnect': client.disconnect(); break;
        case 'position':
        case 'arm':
        case 'disarm':
        case 'stop':
        case 'reset': await client.manage(action); break;
        case 'gripper-left': await client.gripperMove({ position, speed, force }); break;
        case 'gripper-right':
            if (!LIVE) throw new Error('演示模式没有右夹爪');
            await bridgeRequest('move', { position, speed, force });
            break;
        case 'gripper-right-init':
            if (!LIVE) throw new Error('演示模式没有右夹爪');
            await bridgeRequest('init', {});
            break;
        case 'jog-start': client.startJog(id, index, direction); break;
        case 'jog-renew': client.renewJog(id); break;
        case 'jog-release': client.releaseJog(id); break;
        default: throw new Error('未知操作');
    }
}

// 右夹爪桥（3.182 上的自研 Modbus 服务）状态缓存与轮询。
let bridgePoll = null;
let rightGripper = null;
let bridgeBusy = false;

// 从右爪桥拉取状态；桥未就绪或慢响应时保留旧快照，由 fresh 标记过期。
async function pollBridge() {
    if (bridgeBusy) return;
    bridgeBusy = true;
    try {
        const response = await fetch(`${GRIPPER_URL}/state`, { signal: AbortSignal.timeout(400) });
        if (response.ok) rightGripper = { data: await response.json(), receivedAt: performance.now() };
    } catch {
        // 网络或桥暂不可用：保留旧数据，过期由 pageSnapshot 标记。
    } finally {
        bridgeBusy = false;
    }
}

// 向右爪桥 path 提交初始化或开度请求，body 为 JSON 参数；接收失败时抛出桥返回的原因。
async function bridgeRequest(path, body) {
    const response = await fetch(`${GRIPPER_URL}/${path}`, {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify(body),
        signal: AbortSignal.timeout(2500),
    });
    const result = await response.json().catch(() => ({}));
    if (!response.ok) throw new Error(result.error || '右夹爪指令失败');
}

// 生成网页快照：左夹爪状态来自 ABCP 客户端（this.gripper），实机模式再并入右夹爪桥数据。
function pageSnapshot(client) {
    const snapshot = client.snapshot();
    if (LIVE) {
        const age = rightGripper ? performance.now() - rightGripper.receivedAt : Infinity;
        snapshot.gripperRight = rightGripper
            ? { ...rightGripper.data, fresh: age <= BRIDGE_FRESH }
            : null;
    } else {
        snapshot.gripperRight = null;
    }
    return snapshot;
}

// 将 HTTP path 限定到上位机前端资源、单个 URDF/STL 目录或 Three.js。未匹配时返回空字符串。
function assetPath(path) {
    if (path === '/') return resolve(ROOT, 'public/index.html');
    if (path === '/joints.mjs') return resolve(ROOT, 'joints.mjs');
    if (/^\/(app|model)\.mjs$|^\/style\.css$/.test(path)) return resolve(ROOT, 'public', path.slice(1));
    if (path === `/robot/${URDF}` || /^\/robot\/meshes\/(?:[\w-]+\/)*[\w.-]+\.stl$/i.test(path)) {
        const file = resolve(MODEL, path.slice('/robot/'.length));
        if (file.startsWith(MODEL + sep)) return file;
    }
    if (/^\/three\/(build|examples\/jsm)\/[\w./-]+\.js$/.test(path)) {
        const file = resolve(THREE, path.slice('/three/'.length));
        if (file.startsWith(THREE + sep)) return file;
    }
    return '';
}

// 发送静态文件。file 为已验证的绝对路径，不存在的文件返回 404。
async function serveAsset(response, file) {
    const info = file && await stat(file).catch(() => null);
    if (!info?.isFile()) return sendJson(response, 404, { error: '资源不存在' });
    const type = TYPES[extname(file).toLowerCase()];
    response.writeHead(200, { 'Content-Type': type, 'Content-Length': info.size, 'Cache-Control': 'no-cache' });
    const stream = createReadStream(file);
    stream.on('error', () => response.destroy());
    response.on('close', () => stream.destroy());
    stream.pipe(response);
}

// 启动本地网关和可选模拟板。读取环境中的端口及共享密钥，打印可访问的本地 URL。
async function main() {
    const host = LIVE ? (process.env.ABCP_HOST || '192.168.3.118') : LOOPBACK;
    const hex = process.env.ABCP_PSK_HEX ?? '';
    if (isIP(host) !== 4) throw new Error('ABCP_HOST 必须是 IPv4 地址');
    if (LIVE && !/^(?:[0-9a-f]{2})+$/i.test(hex)) throw new Error('请设置与板卡一致的 ABCP_PSK_HEX');
    const config = { host, role: ROLE, demo: !LIVE,
        key: LIVE ? Buffer.from(hex, 'hex') : randomBytes(32),
        managementPort: portFromEnv('ABCP_TCP_PORT', 5700), motionPort: portFromEnv('ABCP_MOTION_PORT', 5701),
        telemetryPort: LIVE ? portFromEnv('ABCP_TELEMETRY_PORT', 5702) : 0 };
    const client = new AbcpClient(config, await readLimits());
    const telemetryPort = await client.bind();
    const demo = LIVE ? null : await startDemo(config.key, telemetryPort);
    if (demo) {
        config.managementPort = demo.managementPort;
        config.motionPort = demo.motionPort;
    }
    if (LIVE) {
        // 实机模式：每 100 ms 刷新一次 3.182 右爪桥的状态快照。
        bridgePoll = setInterval(pollBridge, 100);
    }

    const server = createServer(async (request, response) => {
        try {
            if (!ALLOWED_HOSTS.has(request.headers.host)) {
                return sendJson(response, 403, { error: '仅允许本机访问' });
            }
            const path = new URL(request.url, `http://${request.headers.host}`).pathname;
            if (request.method === 'POST' && path === '/api/action') {
                if (request.headers.origin !== `http://${request.headers.host}` ||
                    request.headers['content-type']?.split(';')[0] !== 'application/json') {
                    return sendJson(response, 403, { error: '操作请求必须来自本地网页' });
                }
                await execute(client, await readCommand(request));
                return sendJson(response, 200, { ok: true });
            }
            if (request.method !== 'GET') return sendJson(response, 405, { error: '请求方法无效' });
            if (path === '/api/state') return sendJson(response, 200, pageSnapshot(client));
            if (path === '/api/events') {
                response.writeHead(200, { 'Content-Type': 'text/event-stream; charset=utf-8', 'Cache-Control': 'no-store' });
                response.flushHeaders();
                // 按 50 Hz 向浏览器推送最新快照；慢浏览器跳过中间数据。
                const timer = setInterval(() => {
                    if (!response.writableNeedDrain) response.write(`data: ${JSON.stringify(pageSnapshot(client))}\n\n`);
                }, 20);
                response.on('close', () => clearInterval(timer));
                return;
            }
            await serveAsset(response, assetPath(path));
        } catch (error) {
            if (!response.headersSent) sendJson(response, 400, { error: error.message });
            else response.destroy();
        }
    });
    const close = () => {
        client.close();
        demo?.close();
        if (bridgePoll) clearInterval(bridgePoll);
        server.close();
        server.closeAllConnections();
    };
    server.once('error', (error) => {
        console.error(error.message);
        process.exitCode = 1;
        close();
    });
    server.listen(PORT, LOOPBACK, () => {
        if (demo) client.connect();
        console.log(`ArmBot ${LIVE ? 'ABCP 实机' : 'ABCP 演示'} http://${LOOPBACK}:${PORT}`);
    });
    process.once('SIGINT', close);
    process.once('SIGTERM', close);
}

main().catch((error) => {
    console.error(error.message);
    process.exit(1);
});
