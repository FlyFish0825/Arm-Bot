// 双臂网页上位机。页面显示接收的 ABCP 遥测，点动按钮只管理浏览器续租。
import { createRobotView } from './model.mjs';
import { DEG_TO_RAD, JOINT_NAMES } from '/joints.mjs';

// 查找 ID 对应的网页节点；所有 ID 由 index.html 定义。
const byId = (id) => document.getElementById(id);
const LINK = { idle: '等待连接', connecting: '正在连接', online: '已连接', error: '连接异常' };
const SAFETY = ['未初始化', '空闲', '已使能', '故障', '急停'];
const MODES = ['未启用', '关节位置', '关节速度'];
const ACTIONS = { position: '位置模式', arm: '使能', disarm: '去使能', stop: '停止', reset: '故障复位' };
const controls = Object.fromEntries([...document.querySelectorAll('[data-action]')]
    .map((button) => [button.dataset.action, button]));
const rows = []; // 关节行按 ABCP 线序排列。
let view = null; // 模型加载后的 Three.js 视图接口。
let loadLabel = '正在加载模型';
let state = null; // 最新网关快照。
let held = null; // 当前按住的按钮、点动令牌以及续租计时器。
let pending = ''; // 用户正在等待完成的管理指令。
let message = null; // 当前管理操作的结果提示。
let streamOnline = false;
let hadPose = false; // 反馈丢失后用来区分最后反馈位姿和初始预览。

// 构建 prefix 对应的夹爪面板，action 为请求动作，返回节点与提交状态。
function createGripperPanel(prefix, action) {
    const panel = {
        action,
        range: byId(`${prefix}-range`), value: byId(`${prefix}-range-value`),
        speed: byId(`${prefix}-speed`), force: byId(`${prefix}-force-input`),
        sendButton: byId(`${prefix}-send`), openButton: byId(`${prefix}-open`),
        closeButton: byId(`${prefix}-close`), notice: byId(`${prefix}-notice`),
        link: byId(`${prefix}-link`), position: byId(`${prefix}-position`),
        target: byId(`${prefix}-target`), forceValue: byId(`${prefix}-force`),
        motion: byId(`${prefix}-motion`),
        pending: false, message: null,
    };
    panel.range.addEventListener('input', () => {
        panel.value.textContent = `${panel.range.value}%`;
    });
    // 发送目标开度 [%]：速度/力度取输入框整数值，力度 0 表示沿用设备上次值。
    panel.send = async (position) => {
        if (panel.pending) return;
        panel.pending = true;
        panel.message = null;
        render();
        try {
            await request(action, {
                position,
                speed: Math.round(Number(panel.speed.value)),
                force: Math.round(Number(panel.force.value)),
            });
            if (action === 'gripper-left') panel.message = { text: `已发送：目标开度 ${position}%`, error: false };
        } catch (error) {
            panel.message = { text: error.message, error: true };
        } finally {
            panel.pending = false;
            render();
        }
    };
    panel.sendButton.addEventListener('click', () => void panel.send(Number(panel.range.value)));
    panel.openButton.addEventListener('click', () => {
        panel.range.value = '100';
        panel.value.textContent = '100%';
        void panel.send(100);
    });
    panel.closeButton.addEventListener('click', () => {
        panel.range.value = '0';
        panel.value.textContent = '0%';
        void panel.send(0);
    });
    return panel;
}

const gripLeft = createGripperPanel('gripper-left', 'gripper-left');
const gripRight = createGripperPanel('gripper-right', 'gripper-right');

// 渲染单个夹爪面板。source 为快照中的夹爪状态；controllable 表示当前会话允许下发。
function renderGripperPanel(panel, source, controllable, offlineHint, blockedHint) {
    const data = source?.fresh ? source : null;
    const online = Boolean(data?.present);
    const openOnly = Boolean(source?.openOnly);
    const pendingCommand = panel.pending || Boolean(data?.commandPending);
    show(panel.link, !source ? '—' : online ? '在线' : '离线');
    show(panel.position, data ? `${data.position.toFixed(1)}%` : '—');
    show(panel.target, data ? `${data.target.toFixed(1)}%` : '—');
    show(panel.forceValue, data ? `${data.force.toFixed(0)}%` : '—');
    show(panel.motion, online
        ? (data.commandError ? '指令失败' : pendingCommand ? '等待确认'
            : data.error ? `错误 ${data.error}` : data.moving ? '运动中' : '到位')
        : '—');
    const canSend = Boolean(controllable && online && !pendingCommand);
    panel.sendButton.disabled = !canSend || openOnly;
    panel.openButton.disabled = !canSend;
    panel.closeButton.disabled = !canSend || openOnly;
    panel.range.disabled = openOnly;
    panel.force.disabled = openOnly;
    const fallback = !source ? '等待夹爪遥测' :
        !data ? '夹爪遥测已过期' :
        !online ? offlineHint :
        !controllable ? blockedHint :
        pendingCommand ? '正在等待执行结果…' :
        openOnly ? '仅允许全开 · 待确认传感器安全开度' :
        '可控制 · 0% 全闭 / 100% 全开';
    show(panel.notice, data?.commandError || panel.message?.text || fallback);
    panel.notice.dataset.error = String(Boolean(panel.message?.error ||
        data?.commandError || (data && data.error) || (data && !data.present)));
}

// 更新 textContent，内容相同则保留现有节点，避免状态流频繁重绘和重复播报。
function show(element, value) {
    if (element.textContent !== value) element.textContent = value;
}

// 通过同源网关执行 action。params 为附加指令参数，返回成功 Promise，失败含网关错误。
async function request(action, params = {}, keepalive = false) {
    const response = await fetch('/api/action', {
        method: 'POST', headers: { 'Content-Type': 'application/json' },
        body: JSON.stringify({ action, ...params }), keepalive,
    });
    const result = await response.json();
    if (!response.ok) throw new Error(result.error || '操作失败');
}

// 更新当前显示提示。text 为用户可读状态，error 标记是否为错误。
function notify(text, error = false) {
    message = { text, error };
    render();
}

// 结束当前按住操作，并向网关释放对应令牌。重复调用时不发送请求。
function release() {
    const jog = held;
    if (!jog) return;
    held = null;
    clearTimeout(jog.timer);
    jog.button.dataset.held = 'false';
    request('jog-release', { id: jog.id }, true).catch(() => {});
}

// 开始单关节点动。button 是按住的按钮，index 为 ABCP 线序，direction 取 -1 或 +1。
// 网关收到续租后才发送目标，松手或页面失去焦点时立即释放。
async function press(button, index, direction) {
    if (held || !state?.canJog || pending || !streamOnline) return;
    const jog = { id: crypto.randomUUID(), button, timer: null };
    held = jog;
    button.dataset.held = 'true';
    message = null;
    try {
        await request('jog-start', { id: jog.id, index, direction });
        if (held !== jog) {
            await request('jog-release', { id: jog.id }, true);
            return;
        }
        // 等上一次续租应答后再安排下一次，避免后台或网络卡顿引入旧请求积压。
        const renew = async () => {
            if (held !== jog) return;
            try {
                await request('jog-renew', { id: jog.id });
                if (held === jog) jog.timer = setTimeout(renew, 65);
            } catch (error) {
                if (held === jog) {
                    release();
                    notify(error.message, true);
                }
            }
        };
        await renew();
    } catch (error) {
        if (held === jog) {
            release();
            notify(error.message, true);
        }
    }
}

// 为按住式点动按钮建立鼠标、触控和键盘事件，并在取消或失焦时释放点动。
function bindJog(button, index, direction, label) {
    button.type = 'button';
    button.disabled = true;
    button.textContent = direction < 0 ? '−' : '+';
    button.setAttribute('aria-label', `${label} ${direction < 0 ? '反向' : '正向'}点动`);
    button.addEventListener('pointerdown', (event) => {
        if (event.button !== 0) return;
        button.setPointerCapture(event.pointerId);
        void press(button, index, direction);
    });
    // 抬起和取消事件可能按顺序重复到达，校验本按钮持有的令牌后释放。
    const releaseButton = () => {
        if (held?.button === button) release();
    };
    for (const event of ['pointerup', 'pointercancel', 'lostpointercapture', 'blur']) {
        button.addEventListener(event, releaseButton);
    }
    button.addEventListener('keydown', (event) => {
        if (event.key !== ' ' && event.key !== 'Enter') return;
        event.preventDefault();
        if (!event.repeat) void press(button, index, direction);
    });
    button.addEventListener('keyup', (event) => {
        if (event.key === ' ' || event.key === 'Enter') releaseButton();
    });
}

// 按照协议线序创建左右各七个关节行，并保存角度和按钮节点给 render。
function buildRows() {
    JOINT_NAMES.forEach((name, index) => {
        const left = name.startsWith('left');
        const title = `J${index % 7 + 1}`;
        const row = document.createElement('div');
        row.className = 'joint';
        const label = document.createElement('span');
        label.className = 'joint-label';
        label.textContent = title;
        const angle = document.createElement('span');
        angle.className = 'joint-angle';
        angle.textContent = '—';
        const buttons = [-1, 1].map((direction) => {
            const button = document.createElement('button');
            bindJog(button, index, direction, `${left ? '左' : '右'}臂 ${title}`);
            return button;
        });
        row.append(label, angle, ...buttons);
        byId(left ? 'left-joints' : 'right-joints').append(row);
        rows.push({ angle, buttons });
    });
}

// 将最新网关状态显示为角度、模型位姿和操作能力。过期或无效的数据以空值显示。
function render() {
    const live = streamOnline && state;
    const demo = state?.source === 'demo';
    const fresh = Boolean(live && state.fresh);
    const phase = live ? state.phase : (state ? 'error' : 'idle');
    byId('link-state').dataset.state = phase;
    show(byId('link-state').lastElementChild, live && phase === 'online' && !fresh ? '等待遥测' : LINK[phase]);
    show(byId('source'), demo ? 'ABCP 演示' : 'ABCP V1.0');
    show(byId('endpoint'), demo ? '本地模拟板' : (state?.endpoint ?? 'ABCP V1.0'));
    controls.connect.dataset.action = ['online', 'connecting'].includes(phase) ? 'disconnect' : 'connect';
    show(controls.connect, controls.connect.dataset.action === 'disconnect' ? '断开连接' : '连接板卡');
    controls.connect.disabled = !streamOnline || Boolean(pending);
    show(byId('mode'), live ? (MODES[state.mode] ?? '—') : '—');
    show(byId('safety'), live ? (SAFETY[state.safety] ?? '—') : '—');
    const feedback = fresh ? state.joints : null;
    const validCount = feedback?.filter((joint) => joint.valid).length ?? 0;
    hadPose ||= validCount > 0;
    show(byId('valid-joints'), `${validCount} / ${rows.length}`);
    rows.forEach(({ angle, buttons }, index) => {
        const joint = feedback?.[index];
        const valid = Boolean(joint?.valid);
        show(angle, valid ? (joint.position / DEG_TO_RAD).toFixed(1) : '—');
        angle.dataset.valid = String(valid);
        for (const button of buttons) button.disabled = !live || !state.canJog || Boolean(pending);
    });
    if (held && (!live || !state.canJog)) release();
    view?.update(feedback);
    show(byId('model-status'), !view ? loadLabel :
        validCount === rows.length ? (demo ? '模拟遥测' : '实机遥测') :
        (fresh ? '部分反馈缺失' : hadPose ? '最后反馈位姿' : 'URDF 初始位姿'));

    const online = live && phase === 'online';
    const writable = online && state.role === 1 && !pending;
    const positionSupported = state?.capabilities?.jointCount === rows.length && Boolean(state.capabilities.modeBits & 1);
    const positionIssue = fresh ? state.positionIssue : '';
    const readyToSet = writable && positionSupported && validCount === rows.length &&
        state.safety === 1 && !positionIssue;
    controls.position.disabled = !readyToSet || state.mode === 1;
    controls.arm.disabled = !readyToSet || state.mode !== 1;
    controls.disarm.disabled = !writable || state.safety !== 2;
    controls.stop.disabled = !online || state.role !== 1 || pending === 'stop';
    controls.reset.hidden = !online || ![3, 4].includes(state.safety);
    controls.reset.disabled = !writable;
    const fallback = state?.fault ? `下位机故障码 0x${state.fault.code.toString(16)}` :
        phase === 'error' ? state?.notice || '网页状态流已断开' :
        !fresh ? '等待 ABCP 遥测' :
        state.role === 2 ? '观察者会话' :
        !positionSupported ? '板卡未确认 14 轴位置模式' :
        positionIssue ? positionIssue :
        state.canJog ? '可点动 · 目标斜率 8°/s' :
        state.safety === 2 ? '等待全部关节确认使能' : '选择位置模式后使能';
    const visibleMessage = phase === 'error' || state?.fault || positionIssue ? null : message;
    show(byId('notice'), visibleMessage?.text ?? fallback);
    byId('notice').dataset.error = String(visibleMessage?.error ??
        (phase === 'error' || Boolean(state?.fault) || Boolean(positionIssue && state.role === 1)));

    // 夹爪面板：左夹爪随 ABCP 会话（Mini PC 角色），右夹爪走本地桥、不依赖 ABCP 会话。
    renderGripperPanel(gripLeft, state?.gripper ?? null,
        Boolean(live && phase === 'online' && state.role === 1),
        '左夹爪离线：检查供电与 RS-485 接线', '连接 ABCP 并取得控制权后可操作');
    renderGripperPanel(gripRight, state?.gripperRight ?? null, Boolean(state),
        '右夹爪离线：检查 3.182 服务与供电接线', '等待网关就绪');
}

buildRows();
render();
for (const button of Object.values(controls)) {
    button.addEventListener('click', async () => {
        const action = button.dataset.action;
        const label = ACTIONS[action];
        release();
        message = null;
        const ticket = action; // 停止允许抢占等待中的界面操作，迟到的应答不覆盖停止结果。
        pending = ticket;
        render();
        try {
            await request(action);
            if (pending === ticket && label) message = { text: `${label}完成`, error: false };
        } catch (error) {
            if (pending === ticket) message = { text: error.message, error: true };
        } finally {
            if (pending === ticket) pending = '';
            render();
        }
    });
}

const events = new EventSource('/api/events');
events.onmessage = (event) => {
    streamOnline = true;
    state = JSON.parse(event.data);
    render();
};
events.onerror = () => {
    streamOnline = false;
    release();
    render();
};
window.addEventListener('blur', release);
window.addEventListener('pagehide', release);
document.addEventListener('visibilitychange', () => {
    if (document.hidden) release();
});
byId('reset-view').addEventListener('click', () => view?.resetView());
createRobotView(byId('viewport')).then((robotView) => {
    view = robotView;
    render();
}).catch((error) => {
    loadLabel = error.message;
    render();
});
