import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { TYPES, WORLD, EPSILON, newShape, lengthOf, validShape, transformOf, solidGeometry,
    gapBetweenCapsules, projectFile, parseProject, exportMjcf } from './geometry.js';
import { loadRobot, setJointPose, bodyLabel as schoolBodyLabel, readStl, decode64, encode64,
    applyReferenceOpacity } from './model.js';
import { readModelSource, loadExternalModel, exportAnnotatedGlb } from './interchange.js';

const $ = id => document.getElementById(id);
const input = JSON.parse($('workbench-data').textContent);
$('workbench-data').remove();
const clone = value => structuredClone(value);
const vector = array => new THREE.Vector3(...array);
const round = number => Math.round(number * 100) / 100;
const coords = point => point.toArray().map(round);
const X = new THREE.Vector3(1, 0, 0), Y = new THREE.Vector3(0, 1, 0), Z = new THREE.Vector3(0, 0, 1);
const planeAxes = { XY: [X, Y, Z], XZ: [X, Z, Y], YZ: [Y, Z, X] };
const storageKey = 'school-envelope-workbench-v1';
const armGroup = side => [...model.bodies.keys()].filter(id => id.startsWith(`${side}_arm_link`));
const escape = value => String(value).replace(/[&<>"']/g, char => ({
    '&': '&amp;', '<': '&lt;', '>': '&gt;', '"': '&quot;', "'": '&#39;'
})[char]);

const scene = new THREE.Scene();
scene.background = new THREE.Color(0x192b3b);
scene.add(new THREE.HemisphereLight(0xd8efff, 0x4a6775, 1.9));
const keyLight = new THREE.DirectionalLight(0xf6fbff, 2.2);
keyLight.position.set(1300, -900, 2000);
scene.add(keyLight);
const rim = new THREE.DirectionalLight(0x82c9de, 1.0);
rim.position.set(-1300, 900, 1000);
scene.add(rim);
const floor = new THREE.GridHelper(6400, 64, 0x476479, 0x30485b);
floor.rotateX(Math.PI / 2);
floor.position.z = -5;
scene.add(floor);
const camera = new THREE.OrthographicCamera(-950, 950, 720, -720, 1, 20000);
camera.up.copy(Z);
let renderer;
try { renderer = new THREE.WebGLRenderer({ antialias: true }); }
catch (error) {
    $('boot').textContent = '当前浏览器无法创建 WebGL 视图。请使用支持 WebGL 2 的 Edge 或 Chrome。';
    throw error;
}
renderer.setPixelRatio(Math.min(devicePixelRatio, 1.8));
renderer.outputColorSpace = THREE.SRGBColorSpace;
renderer.toneMapping = THREE.ACESFilmicToneMapping;
renderer.domElement.setAttribute('aria-label', '三维模型和编辑手柄');
$('screen').append(renderer.domElement);
const canvas = renderer.domElement;
let orbit = createOrbit();
orbit.target.set(0, 0, 880);
camera.position.set(2100, -2050, 1850);
orbit.update();
const helpers = new THREE.Group();
const planeHelpers = new THREE.Group();
scene.add(helpers, planeHelpers);
const ray = new THREE.Raycaster();
const ndc = new THREE.Vector2();

let model;
let schoolModel;
let switchingScene = false;
let project = projectFile(clone(input.shapes), []);
let activeBody = 'left_arm_link1';
let selected = null;
let tool = 'select';
let activeView = 'iso';
let planeMode = 'XY';
let face = null;
let draft = null;
let drag = null;
let draftMesh = null;
let toastTimer;
let span = 2050;
let renderNeeded = true;
const undo = [], redo = [];
const shapeMeshes = new Map(), referenceMeshes = new Map();
const hiddenBodies = new Set();
const expandedBodies = new Set([activeBody]);
const openSections = new Set(['左臂']);
const presetColors = { capsule: 0x33d8cb, cylinder: 0x73a9ff, sphere: 0xffc478, box: 0xd290f1 };

function createOrbit() {
    const control = new OrbitControls(camera, canvas);
    control.mouseButtons = { LEFT: null, MIDDLE: THREE.MOUSE.ROTATE, RIGHT: THREE.MOUSE.PAN };
    control.enableDamping = true;
    control.zoomToCursor = true;
    control.minZoom = 0.08;
    control.maxZoom = 25;
    return control;
}

function bindOrbit() {
    orbit.addEventListener('change', invalidate);
    orbit.addEventListener('start', () => { activeView = ''; showButtons(); });
    orbit.addEventListener('end', () => {
        rebuildPlane();
        rebuildHandles();
        showButtons();
    });
}

function note(message) {
    $('toast').textContent = message;
    $('toast').hidden = false;
    clearTimeout(toastTimer);
    toastTimer = setTimeout(() => { $('toast').hidden = true; }, 4000);
}

function invalidate() { renderNeeded = true; }
function bodyLabel(id) { return model?.bodies.get(id)?.label ?? schoolBodyLabel(id); }
function chosen() { return project.shapes.find(shape => shape.id === selected) ?? null; }
function edited() { return draft?.shape ?? chosen(); }
function record() { return clone(project); }
function saveLocal() {
    try { localStorage.setItem(storageKey, JSON.stringify(project)); }
    catch { /* 较大的 STL 仍可随项目文件保存。 */ }
}

function changed(previous, options = {}) {
    if (previous) {
        undo.push(previous);
        if (undo.length > 40) undo.shift();
        redo.length = 0;
    }
    saveLocal();
    if (options.render !== false) refreshAll();
}

async function history(direction) {
    if (switchingScene) return;
    cancelDraft();
    const from = direction === 'undo' ? undo : redo;
    const to = direction === 'undo' ? redo : undo;
    if (!from.length) return;
    const previous = record();
    try {
        await openProjectData(from.at(-1));
        from.pop();
        to.push(previous);
        saveLocal();
        showButtons();
    } catch (error) { note(error.message); }
}

function sameMainModel(source) {
    if (!source) return model === schoolModel;
    const existing = model?.source;
    return existing?.id === source.id && existing.name === source.name && existing.files.length === source.files.length &&
        source.files.every((asset, i) => asset.base64 === existing.files[i].base64 &&
            asset.name === existing.files[i].name && asset.unit === existing.files[i].unit);
}

async function openProjectData(payload, importAsNew = false) {
    if (switchingScene) throw new Error('正在载入模型，请稍候。');
    const source = readModelSource(payload?.source);
    const switchModel = !sameMainModel(source);
    let next = model;
    if (switchModel) {
        switchingScene = true;
        $('boot').textContent = '正在载入主模型…';
        $('boot').hidden = false;
        try {
            next = source ? await loadExternalModel(source, message => { $('boot').textContent = message; }) : schoolModel;
            next.source = source;
        } finally {
            switchingScene = false;
            $('boot').hidden = true;
        }
    }
    const result = parseProject(importAsNew ? projectFile(next.importedShapes ?? [], [], source)
        : payload, next.bodies);
    if (switchModel) endDrag(true);
    project = projectFile(result.shapes, result.references, source);
    if (switchModel) {
        setTool('select');
        for (const id of [...shapeMeshes.keys()]) release(shapeMeshes, id);
        for (const id of [...referenceMeshes.keys()]) release(referenceMeshes, id);
        model?.robot.removeFromParent();
        if (model && model !== schoolModel) {
            const materials = new Set();
            const textures = new Set();
            for (const mesh of model.surfaces) {
                mesh.geometry.dispose();
                for (const mat of Array.isArray(mesh.material) ? mesh.material : [mesh.material]) materials.add(mat);
            }
            for (const mat of materials) {
                for (const value of Object.values(mat)) if (value?.isTexture) textures.add(value);
                mat.dispose();
            }
            for (const texture of textures) texture.dispose();
        }
        model = next;
        scene.add(model.robot);
        model.robot.updateMatrixWorld(true);
        hiddenBodies.clear();
        expandedBodies.clear();
        selected = null;
        planeMode = 'XY';
        $('offset').value = 0;
        $('isolate').checked = false;
        $('bodySelect').innerHTML = [...model.bodies.keys()].map(id =>
            `<option value="${escape(id)}">${escape(bodyLabel(id))}</option>`).join('');
        const firstBody = model === schoolModel ? 'left_arm_link1' : model.surfaces[0]?.userData.body ?? WORLD;
        setBody(firstBody);
        $('modelName').textContent = model.name;
        $('exportXml').hidden = model !== schoolModel;
        $('restoreSeed').textContent = model === schoolModel ? '载入当前胶囊' : '载入学校双臂';
    } else {
        setTool('select');
        if (!chosen()) selected = null;
    }
    refreshAll();
    if (switchModel) fitView('iso');
}

function clean(group) {
    for (const object of [...group.children]) {
        object.removeFromParent();
        object.geometry?.dispose();
        object.material?.dispose();
    }
}

function release(map, id) {
    const object = map.get(id);
    if (!object) return;
    object.removeFromParent();
    object.geometry.dispose();
    object.material.dispose();
    map.delete(id);
}

function colorFor(shape, highlighted) {
    if (highlighted) return 0xffc96b;
    if (shape.type === 'capsule' && shape.body.startsWith('right_')) return 0x66aefa;
    return presetColors[shape.type];
}

function makeMesh(shape, preview = false) {
    const frame = transformOf(shape);
    const object = new THREE.Mesh(solidGeometry(shape, frame), new THREE.MeshPhongMaterial({
        color: colorFor(shape, preview || shape.id === selected),
        shininess: 45, transparent: true, opacity: preview ? 0.38 : shape.id === selected ? 0.61 : 0.33,
        depthWrite: false, side: THREE.FrontSide
    }));
    object.position.copy(frame.center);
    object.quaternion.copy(frame.orientation);
    object.renderOrder = preview || shape.id === selected ? 4 : 2;
    object.userData.shape = shape.id;
    model.bodies.get(shape.body).group.add(object);
    return object;
}

function updateShape(shape) {
    release(shapeMeshes, shape.id);
    if (validShape(shape)) shapeMeshes.set(shape.id, makeMesh(shape));
}

function updateVisibility() {
    const isolate = $('isolate').checked;
    const ghost = $('ghostModel').checked;
    const canShow = id => !hiddenBodies.has(id) && (!isolate || id === activeBody);
    for (const shape of project.shapes) {
        const object = shapeMeshes.get(shape.id);
        if (object) object.visible = $('showShapes').checked && shape.visible && canShow(shape.body);
    }
    for (const object of model.surfaces) {
        object.visible = $('showModel').checked && canShow(object.userData.body);
        applyReferenceOpacity(object, ghost);
    }
    for (const [id, object] of referenceMeshes) {
        const ref = project.references.find(item => item.id === id);
        object.visible = ref && $('showModel').checked && canShow(ref.body);
    }
    invalidate();
}

function refreshReferences() {
    for (const id of [...referenceMeshes.keys()]) {
        const { content, body, unit } = referenceMeshes.get(id).userData;
        if (!project.references.some(ref => ref.id === id && ref.base64 === content && ref.body === body && ref.unit === unit)) {
            release(referenceMeshes, id);
        }
    }
    const failed = [];
    for (const ref of project.references) {
        if (referenceMeshes.has(ref.id)) continue;
        try {
            const mesh = new THREE.Mesh(readStl(decode64(ref.base64), ref.unit),
                new THREE.MeshStandardMaterial({ color: 0x9cceb2, roughness: 0.8, side: THREE.DoubleSide }));
            mesh.userData = { body: ref.body, content: ref.base64, unit: ref.unit };
            model.bodies.get(ref.body).group.add(mesh);
            referenceMeshes.set(ref.id, mesh);
        } catch {
            failed.push(ref.name);
        }
    }
    if (failed.length) note(`参考 STL 无法读取 · ${failed.join('、')}`);
    $('referenceList').innerHTML = project.references.map(ref =>
        `<div class="reference-row"><span title="${escape(ref.name)}">${escape(ref.name)} · ${escape(bodyLabel(ref.body))}</span><button class="text-button" data-reference="${escape(ref.id)}" aria-label="移除参考">移除</button></div>`).join('');
}

function refreshShapes() {
    for (const id of [...shapeMeshes.keys()]) release(shapeMeshes, id);
    for (const shape of project.shapes) updateShape(shape);
    updateVisibility();
}

function setBody(id) {
    if (!model.bodies.has(id)) return;
    if (activeBody !== id) {
        cancelDraft();
        if (planeMode === 'face' && face?.body !== id) planeMode = 'XY';
    }
    activeBody = id;
    $('bodySelect').value = id;
    expandedBodies.add(id);
    openSections.add(model !== schoolModel ? '导入部件' :
        id.startsWith('left_') ? '左臂' : id.startsWith('right_') ? '右臂' : '机身与世界系');
}

function selectShape(id) {
    const shape = project.shapes.find(item => item.id === id);
    if (!shape) return;
    cancelDraft();
    setTool('select');
    setBody(shape.body);
    selected = id;
    refreshAll();
}

function refreshTree() {
    const query = $('search').value.trim().toLowerCase();
    const buckets = model !== schoolModel ? [['导入部件', [...model.bodies.keys()]]] : [
        ['左臂', armGroup('left')], ['右臂', armGroup('right')],
        ['机身与世界系', [...model.bodies.keys()].filter(id => !id.startsWith('left_') && !id.startsWith('right_'))]
    ];
    const tree = $('tree');
    tree.innerHTML = buckets.map(([name, ids]) => {
        const rows = ids.map(id => {
            const matches = !query || `${bodyLabel(id)} ${id}`.toLowerCase().includes(query);
            const shapes = project.shapes.filter(shape => shape.body === id &&
                (matches || `${shape.name} ${TYPES[shape.type]}`.toLowerCase().includes(query)));
            if (!matches && !shapes.length) return '';
            const expanded = expandedBodies.has(id) || Boolean(query);
            const hidden = hiddenBodies.has(id);
            return `<div class="tree-row ${activeBody === id ? 'current' : ''}">
                <button class="twist" data-expand="${id}" aria-label="${expanded ? '折叠' : '展开'}${bodyLabel(id)}">${expanded ? '▾' : '▸'}</button>
                <button class="row-label" data-body="${id}">${bodyLabel(id)}</button>
                <button class="visibility" data-body-visible="${id}" aria-label="${hidden ? '显示' : '隐藏'}${bodyLabel(id)}">${hidden ? '○' : '◉'}</button>
            </div>${expanded ? shapes.map(shape => `<div class="tree-row nested ${selected === shape.id ? 'current' : ''}">
                <button class="row-label" data-shape="${escape(shape.id)}" title="${escape(TYPES[shape.type])}">${escape(shape.name)}</button>
                <button class="visibility" data-shape-visible="${escape(shape.id)}" aria-label="${shape.visible ? '隐藏' : '显示'}${escape(shape.name)}">${shape.visible ? '◉' : '○'}</button>
            </div>`).join('') : ''}`;
        }).join('');
        return rows ? `<details data-section="${name}" ${openSections.has(name) || query ? 'open' : ''}>
            <summary>${name}</summary>${rows}</details>` : '';
    }).join('') || '<p class="empty">没有匹配的名称。</p>';
    $('treeCount').textContent = `${project.shapes.length} 个几何`;
}

function showButtons() {
    for (const button of document.querySelectorAll('[data-tool]')) {
        button.classList.toggle('active', button.dataset.tool === tool);
        button.setAttribute('aria-pressed', String(button.dataset.tool === tool));
    }
    for (const button of document.querySelectorAll('[data-plane]')) button.classList.toggle('active', button.dataset.plane === planeMode);
    for (const button of document.querySelectorAll('[data-view]')) button.classList.toggle('active', button.dataset.view === activeView);
    $('facePlane').classList.toggle('active', tool === 'face' || planeMode === 'face');
    $('undo').disabled = !undo.length;
    $('redo').disabled = !redo.length;
    $('duplicate').disabled = $('remove').disabled = !chosen();
}

function numberField(label, key, value, min = '', step = 0.1) {
    return `<label class="field">${label}<input type="number" data-prop="${key}" value="${round(value)}" step="${step}" ${min === '' ? '' : `min="${min}"`}></label>`;
}

function pointFields(label, field, coords) {
    return `<div class="field-caption">${label}</div><div class="triplet">${coords.map((v, index) =>
        numberField(['X','Y','Z'][index], `${field}.${index}`, v)).join('')}</div>`;
}

function refreshProperties() {
    const shape = edited();
    const form = $('properties');
    $('shapeType').textContent = shape ? TYPES[shape.type] : '';
    $('shapeType').hidden = !shape;
    $('geometryHeading').textContent = draft ? '新建尺寸' : '几何尺寸';
    if (!shape) {
        const creation = Object.hasOwn(TYPES, tool)
            ? '<button type="button" id="numericDraft">按尺寸创建</button>' : '';
        form.innerHTML = `<p class="empty">${creation ? '在草图平面点选，或直接输入尺寸。' : '选择模型树或视图中的几何体。'}</p>${creation}`;
        return;
    }
    const pointTitle = shape.type === 'sphere' ? '球心 · 连杆局部' : '端点 A · 连杆局部';
    form.innerHTML = `<label class="field">名称<input type="text" data-prop="name" maxlength="80" value="${escape(shape.name)}"></label>
        ${pointFields(pointTitle, 'a', shape.a)}
        ${shape.type === 'sphere' ? '' : pointFields('端点 B · 连杆局部', 'b', shape.b)}
        ${shape.type === 'box' ? `<div class="two">${numberField('宽度', 'width', shape.width, EPSILON)}${numberField('高度', 'height', shape.height, EPSILON)}</div>`
            : numberField('半径', 'radius', shape.radius, EPSILON)}
        ${shape.type === 'sphere' ? '' : numberField('轴线长度', 'length', lengthOf(shape), EPSILON)}
        ${shape.type === 'box' ? numberField('绕轴旋转（°）', 'roll', shape.roll, '', 1) : ''}
        ${draft ? '<button type="button" class="primary" id="commitDraft">确认创建</button>' : ''}`;
}

function refreshPose() {
    const j = model.bodies.get(activeBody)?.joint;
    if (!j) {
        $('poseFields').innerHTML = '<p class="empty">当前坐标系没有独立关节。</p>';
        return;
    }
    const [min, max] = j.range.map(THREE.MathUtils.radToDeg);
    const value = THREE.MathUtils.radToDeg(j.value);
    $('poseFields').innerHTML = `<div class="pose-row">
        <input id="poseRange" type="range" aria-label="关节角度" min="${min}" max="${max}" value="${value}" step="0.1">
        <input id="poseNumber" type="number" aria-label="关节角度（度）" min="${min}" max="${max}" value="${round(value)}" step="1">
    </div>`;
}

function refreshAll() {
    if (!model) return;
    refreshTree();
    refreshReferences();
    refreshShapes();
    refreshProperties();
    refreshPose();
    rebuildPlane();
    rebuildHandles();
    refreshGap();
    showButtons();
    showPhase();
}

function refreshGap() {
    const shape = chosen();
    const label = $('gap');
    label.hidden = true;
    if (shape?.type !== 'capsule' || !/^(left|right)_arm_link/.test(shape.body)) return;
    const link = model.bodies.get(shape.body);
    const candidates = project.shapes.filter(other => other.type === 'capsule' && other.body !== WORLD &&
        (other.body === link.parent || model.bodies.get(other.body).parent === link.id));
    if (!candidates.length) return;
    const worldEnds = shape => {
        const { group } = model.bodies.get(shape.body);
        return [group.localToWorld(vector(shape.a)), group.localToWorld(vector(shape.b)), shape.radius];
    };
    const first = worldEnds(shape);
    let contact;
    let min = Infinity;
    for (const other of candidates) {
        const d = gapBetweenCapsules(...first, ...worldEnds(other));
        if (d < min) { min = d; contact = other; }
    }
    label.hidden = false;
    label.classList.toggle('warn', min < 0);
    label.textContent = `${min < 0 ? '相邻胶囊重叠' : '相邻胶囊间隙'} ${Math.abs(min).toFixed(2)} mm · ${bodyLabel(contact.body)}`;
}

function sketchPlane() {
    const group = model.bodies.get(activeBody).group;
    const rotation = group.getWorldQuaternion(new THREE.Quaternion());
    const axes = planeAxes[planeMode];
    const local = axes ? { u: axes[0], v: axes[1], n: axes[2], origin: new THREE.Vector3() } : face;
    const shift = Number($('offset').value) || 0;
    const n = local.n.clone().applyQuaternion(rotation).normalize();
    const origin = group.localToWorld(local.origin.clone()).addScaledVector(n, shift);
    const u = local.u.clone().applyQuaternion(rotation).normalize();
    const v = local.v.clone().applyQuaternion(rotation).normalize();
    return { group, origin, u, v, n, plane: new THREE.Plane().setFromNormalAndCoplanarPoint(n, origin) };
}

function line(points, color, { opacity = 1, depthTest = true, order = 5 } = {}) {
    const geometry = new THREE.BufferGeometry().setFromPoints(points);
    const object = new THREE.Line(geometry,
        new THREE.LineBasicMaterial({ color, opacity, transparent: opacity < 1, depthTest }));
    object.renderOrder = order;
    return object;
}

function rebuildPlane() {
    clean(planeHelpers);
    if (!$('showPlane').checked) { invalidate(); return; }
    const { origin, u, v } = sketchPlane();
    const active = tool !== 'select';
    const spacing = Math.max(0.25, Number($('gridStep').value) || 10);
    const outer = Math.max(90, Math.min(540, span / camera.zoom * 0.16));
    const step = spacing * Math.max(1, Math.ceil(outer / (16 * spacing)));
    const positions = [];
    for (let i = -Math.floor(outer / step); i <= Math.floor(outer / step); ++i) {
        const row = origin.clone().addScaledVector(u, i * step);
        const col = origin.clone().addScaledVector(v, i * step);
        positions.push(row.clone().addScaledVector(v, -outer), row.addScaledVector(v, outer),
            col.clone().addScaledVector(u, -outer), col.addScaledVector(u, outer));
    }
    const grid = new THREE.LineSegments(new THREE.BufferGeometry().setFromPoints(positions),
        new THREE.LineBasicMaterial({ color: 0x69c0cc, transparent: true, opacity: active ? 0.4 : 0.15 }));
    planeHelpers.add(grid);
    planeHelpers.add(line([origin.clone().addScaledVector(u, -outer), origin.clone().addScaledVector(u, outer)], 0x62c8d5,
        { opacity: active ? 0.9 : 0.45 }));
    planeHelpers.add(line([origin.clone().addScaledVector(v, -outer), origin.clone().addScaledVector(v, outer)], 0x62c8d5,
        { opacity: active ? 0.9 : 0.45 }));
    invalidate();
}

function handleSize() {
    return Math.max(1, span / camera.zoom / Math.max(240, canvas.clientHeight) * 6);
}

function addHandle(position, key, color) {
    const radius = handleSize();
    const mesh = new THREE.Mesh(new THREE.SphereGeometry(radius, 14, 9),
        new THREE.MeshBasicMaterial({ color, depthTest: false, depthWrite: false }));
    mesh.position.copy(position);
    mesh.renderOrder = 9;
    mesh.userData.handle = key;
    helpers.add(mesh);
}

function rebuildHandles() {
    clean(helpers);
    const shape = edited();
    if (!shape || (!draft && !shapeMeshes.get(shape.id)?.visible)) { invalidate(); return; }
    const body = model.bodies.get(shape.body).group;
    const frame = transformOf(shape);
    const a = body.localToWorld(frame.a.clone());
    const b = body.localToWorld(frame.b.clone());
    const width = shape.type === 'box' ? shape.width / 2 : shape.radius;
    const sizePoint = body.localToWorld(frame.center.clone().addScaledVector(frame.x, width));
    if (shape.type !== 'sphere') helpers.add(line([a, b], 0xffd994, { depthTest: false }));
    helpers.add(line([body.localToWorld(frame.center.clone()), sizePoint], 0xffd994, { depthTest: false }));
    if (!draft) {
        addHandle(a, 'a', 0xffffff);
        if (shape.type !== 'sphere') addHandle(b, 'b', 0x8ff7ee);
        addHandle(sizePoint, 'size', 0xffc56e);
    }
    invalidate();
}

function resetDraftMesh() {
    if (!draftMesh) return;
    draftMesh.removeFromParent();
    draftMesh.geometry.dispose();
    draftMesh.material.dispose();
    draftMesh = null;
}

function drawDraft() {
    resetDraftMesh();
    if (draft && validShape(draft.shape)) draftMesh = makeMesh(draft.shape, true);
    rebuildHandles();
}

function cancelDraft() {
    draft = null;
    resetDraftMesh();
}

function setTool(name) {
    cancelDraft();
    tool = name;
    if (tool !== 'select') selected = null;
    canvas.style.cursor = tool === 'select' ? 'default' : 'crosshair';
}

function changeTool(name) {
    setTool(name);
    refreshAll();
}

function showPhase() {
    let message = '单击选择 · 拖动 A、B 或尺寸手柄';
    if (tool === 'face') message = '点选 STL 表面 · 建立草图参考平面 · Esc 取消';
    else if (Object.hasOwn(TYPES, tool)) {
        const stage = draft?.stage ?? 0;
        if (!stage) message = tool === 'sphere' ? '点选球心' : '点选轴线起点 A';
        else if (stage === 1) message = '点选轴线终点 B';
        else message = tool === 'box' ? '移动定义宽度 · 单击或 Enter 完成' : '移动定义半径 · 单击或 Enter 完成';
        message = `${TYPES[tool]} · ${message}`;
    }
    $('phase').textContent = message;
    $('status').textContent = `${bodyLabel(activeBody)} · ${planeMode === 'face' ? '模型面' : planeMode} 参考 · mm`;
}

function interactionRay(event) {
    const rect = canvas.getBoundingClientRect();
    ndc.set((event.clientX - rect.left) / rect.width * 2 - 1, 1 - (event.clientY - rect.top) / rect.height * 2);
    scene.updateMatrixWorld(true);
    ray.setFromCamera(ndc, camera);
    return rect;
}

function pixelAt(point, rect) {
    const projected = point.clone().project(camera);
    return [(projected.x + 1) / 2 * rect.width + rect.left, (1 - projected.y) / 2 * rect.height + rect.top];
}

function referencePoints(body, ignore) {
    const own = model.bodies.get(body);
    const points = [own.group.localToWorld(new THREE.Vector3())];
    if (own.joint) points.push(own.group.localToWorld(own.joint.anchor.clone()));
    for (const neighbor of model.bodies.values()) {
        if (neighbor.parent === body && neighbor.joint) {
            points.push(neighbor.group.localToWorld(neighbor.joint.anchor.clone()));
        }
    }
    for (const shape of project.shapes) {
        if (shape.body !== body || shape.id === ignore || !shape.visible) continue;
        points.push(own.group.localToWorld(vector(shape.a)));
        if (shape.type !== 'sphere') points.push(own.group.localToWorld(vector(shape.b)));
    }
    return points;
}

function pointerPoint(event, rect, frame, snapped, ignore) {
    const position = ray.ray.intersectPlane(frame.plane, new THREE.Vector3());
    if (!position) return null;
    if (snapped && $('refSnap').checked) {
        let closest = null, distance = 12;
        for (const world of referencePoints(activeBody, ignore)) {
            const projected = frame.plane.projectPoint(world, new THREE.Vector3());
            const [x, y] = pixelAt(projected, rect);
            const offset = Math.hypot(x - event.clientX, y - event.clientY);
            if (offset < distance) { closest = projected; distance = offset; }
        }
        if (closest) return closest;
    }
    if (snapped && $('gridSnap').checked) {
        const offset = position.clone().sub(frame.origin);
        const step = Number($('gridStep').value) || 10;
        const a = Math.round(offset.dot(frame.u) / step) * step;
        const b = Math.round(offset.dot(frame.v) / step) * step;
        return frame.origin.clone().addScaledVector(frame.u, a).addScaledVector(frame.v, b);
    }
    return position;
}

function startDraft(point = null, numeric = false) {
    const frame = sketchPlane();
    const local = frame.group.worldToLocal((point ?? frame.origin).clone());
    const count = project.shapes.filter(s => s.body === activeBody && s.type === tool).length;
    const shape = newShape(activeBody, tool, `${TYPES[tool]} ${count + 1}`);
    shape.a = coords(local);
    shape.b = coords(frame.group.worldToLocal((point ?? frame.origin).clone().addScaledVector(frame.u, 80)));
    shape.up = coords(frame.n.clone().applyQuaternion(frame.group.getWorldQuaternion(new THREE.Quaternion()).invert()));
    draft = { shape, stage: numeric || tool === 'sphere' ? 2 : 1 };
    refreshProperties();
    drawDraft();
    showPhase();
}

function finishDraft() {
    if (!draft) return;
    if (!validShape(draft.shape)) { note('请设置有效的轴线长度和尺寸。'); return; }
    const before = record(), shape = draft.shape;
    project.shapes.push(shape);
    expandedBodies.add(shape.body);
    setTool('select');
    selected = shape.id;
    changed(before);
    note(`已创建 ${shape.name}`);
}

function measureSize(shape, p) {
    const frame = transformOf(shape);
    if (shape.type === 'sphere') {
        shape.radius = round(Math.max(EPSILON, frame.a.distanceTo(p)));
    } else if (shape.type === 'box') {
        const side = p.clone().sub(frame.center);
        shape.width = round(Math.max(EPSILON, 2 * Math.abs(side.dot(frame.x))));
    } else {
        const side = p.clone().sub(frame.a);
        const axisDistance = side.clone().addScaledVector(frame.z, -side.dot(frame.z)).length();
        shape.radius = round(Math.max(EPSILON, axisDistance));
    }
}

function previewFromPointer(event, rect) {
    const frame = sketchPlane();
    const point = pointerPoint(event, rect, frame, !draft || draft.stage === 1, null);
    if (!point) return;
    const current = frame.group.worldToLocal(point.clone());
    $('cursor').textContent = `X ${round(current.x)}   Y ${round(current.y)}   Z ${round(current.z)}`;
    if (!draft) return;
    const shape = draft.shape;
    if (draft.stage === 1) {
        shape.b = coords(current);
        updateValueFields(shape, ['b', 'length']);
    } else {
        measureSize(shape, current);
        updateValueFields(shape, [shape.type === 'box' ? 'width' : 'radius']);
    }
    drawDraft();
}

function updateValueFields(shape, fields) {
    for (const field of fields) {
        if (['a', 'b'].includes(field)) {
            shape[field].forEach((value, index) => {
                const input = $('properties').querySelector(`[data-prop="${field}.${index}"]`);
                if (input) input.value = round(value);
            });
        } else {
            const input = $('properties').querySelector(`[data-prop="${field}"]`);
            if (input) input.value = round(field === 'length' ? lengthOf(shape) : shape[field]);
        }
    }
}

function chooseFace() {
    const hits = ray.intersectObjects([...model.surfaces, ...referenceMeshes.values()].filter(object => object.visible));
    const hit = hits[0];
    if (!hit?.face) { note('请点选一个可见的 STL 或模型表面。'); return; }
    setBody(hit.object.userData.body);
    const group = model.bodies.get(activeBody).group;
    const normalMatrix = new THREE.Matrix3().getNormalMatrix(hit.object.matrixWorld);
    const normal = hit.face.normal.clone().applyNormalMatrix(normalMatrix).applyQuaternion(
        group.getWorldQuaternion(new THREE.Quaternion()).invert()).normalize();
    const basis = Math.abs(normal.dot(X)) < 0.85 ? X : Y;
    const u = basis.clone().addScaledVector(normal, -basis.dot(normal)).normalize();
    face = { body: activeBody, origin: group.worldToLocal(hit.point.clone()), n: normal, u, v: normal.clone().cross(u) };
    planeMode = 'face';
    $('offset').value = 0;
    setTool('select');
    refreshAll();
    note('模型面已设为草图平面');
}

function startDrag(event, hit) {
    const shape = chosen();
    const key = hit.object.userData.handle;
    const position = hit.object.position.clone();
    const frame = sketchPlane();
    const viewing = camera.getWorldDirection(new THREE.Vector3());
    if (key === 'size' || Math.abs(frame.n.dot(viewing)) < 0.07) {
        frame.n = viewing;
        frame.u = X.clone().applyQuaternion(camera.quaternion);
        frame.v = Y.clone().applyQuaternion(camera.quaternion);
    }
    frame.origin = position;
    frame.plane.setFromNormalAndCoplanarPoint(frame.n, position);
    const pointer = ray.ray.intersectPlane(frame.plane, new THREE.Vector3());
    if (!pointer) return;
    drag = { key, frame, shape, original: record(), offset: position.sub(pointer), pointer: event.pointerId };
    orbit.enabled = false;
    canvas.setPointerCapture(event.pointerId);
}

function moveDrag(event, rect) {
    const { frame, key, shape, offset } = drag;
    const point = pointerPoint(event, rect, frame, false, shape.id);
    if (!point) return;
    point.add(offset);
    if (key !== 'size') {
        if ($('refSnap').checked) {
            let min = 11;
            for (const candidate of referencePoints(activeBody, shape.id)) {
                const [x, y] = pixelAt(candidate, rect);
                const distance = Math.hypot(x - event.clientX, y - event.clientY);
                if (distance < min) { min = distance; point.copy(candidate); }
            }
        }
        const p = frame.group.worldToLocal(point);
        const other = vector(shape[key === 'a' ? 'b' : 'a']);
        if (shape.type === 'sphere' || p.distanceTo(other) >= EPSILON) shape[key] = coords(p);
    } else {
        measureSize(shape, frame.group.worldToLocal(point));
    }
    updateValueFields(shape, ['a', 'b', 'radius', 'width', 'length']);
    updateShape(shape);
    updateVisibility();
    rebuildHandles();
    refreshGap();
}

function endDrag(revert = false) {
    if (!drag) return;
    const { original, pointer } = drag;
    drag = null;
    orbit.enabled = true;
    if (canvas.hasPointerCapture(pointer)) canvas.releasePointerCapture(pointer);
    if (revert) {
        project = original;
        refreshAll();
        return;
    }
    if (JSON.stringify(original.shapes) !== JSON.stringify(project.shapes)) changed(original);
}

function canvasDown(event) {
    if (!model || event.button !== 0) return;
    const rect = interactionRay(event);
    if (tool === 'face') { chooseFace(); return; }
    if (tool !== 'select') {
        const frame = sketchPlane();
        const point = pointerPoint(event, rect, frame, !draft || draft.stage === 1, null);
        if (!point) { note('当前视角与平面平行，请点击“正对草图”。'); return; }
        if (!draft) { startDraft(point); return; }
        const local = frame.group.worldToLocal(point);
        if (draft.stage === 1) {
            if (local.distanceTo(vector(draft.shape.a)) < EPSILON) {
                note('端点 B 需要与端点 A 分开。');
                return;
            }
            draft.shape.b = coords(local);
            draft.stage = 2;
            drawDraft();
            refreshProperties();
            showPhase();
        } else {
            if (local.distanceTo(vector(draft.shape.a)) > EPSILON) measureSize(draft.shape, local);
            finishDraft();
        }
        return;
    }
    const handle = ray.intersectObjects(helpers.children.filter(object => object.userData.handle))[0];
    if (handle) { startDrag(event, handle); return; }
    const hit = ray.intersectObjects([...shapeMeshes.values()].filter(object => object.visible))[0];
    if (hit) { selectShape(hit.object.userData.shape); return; }
    const surface = ray.intersectObjects([...model.surfaces, ...referenceMeshes.values()].filter(object => object.visible))[0];
    if (surface) setBody(surface.object.userData.body);
    selected = null;
    refreshAll();
}

function parseProperty(event) {
    const field = event.target;
    const key = field.dataset.prop;
    const current = edited();
    if (!current || !key) return;
    const replaced = clone(current);
    if (key === 'name') {
        replaced.name = field.value.trim().slice(0, 80) || TYPES[current.type];
    } else {
        const value = field.valueAsNumber;
        if (!Number.isFinite(value)) { refreshProperties(); return; }
        if (key.includes('.')) {
            const [point, axis] = key.split('.');
            replaced[point][Number(axis)] = value;
        } else if (key === 'length') {
            const { a, z } = transformOf(replaced);
            if (value < EPSILON) { note('轴线长度须大于零。'); refreshProperties(); return; }
            replaced.b = coords(a.addScaledVector(z, value));
        } else {
            replaced[key] = value;
        }
    }
    if (!validShape(replaced)) {
        note('尺寸无效。端点须相隔，半径、宽度和高度须为正数。');
        refreshProperties();
        return;
    }
    if (draft) {
        draft.shape = replaced;
        if (draft.stage < 2 && key.startsWith('b.')) draft.stage = 2;
        drawDraft();
        updateValueFields(replaced, ['a', 'b', 'length']);
        showPhase();
    } else {
        const before = record();
        Object.assign(current, replaced);
        changed(before, { render: false });
        updateShape(current);
        updateVisibility();
        refreshTree();
        updateValueFields(current, ['a', 'b', 'length']);
        rebuildHandles();
        refreshGap();
        showButtons();
    }
}

function directionFor(view) {
    if (view === 'front') return new THREE.Vector3(1, 0, 0);
    if (view === 'right') return new THREE.Vector3(0, -1, 0);
    if (view === 'top') return new THREE.Vector3(0.0001, 0, 1);
    if (view === 'plane') {
        const { u, v } = sketchPlane();
        return u.clone().cross(v).normalize();
    }
    return new THREE.Vector3(1, -1.1, 0.66).normalize();
}

function resize() {
    const w = $('screen').clientWidth, h = $('screen').clientHeight;
    if (!w || !h) return;
    const aspect = w / h;
    camera.left = -span * aspect / 2;
    camera.right = span * aspect / 2;
    camera.top = span / 2;
    camera.bottom = -span / 2;
    camera.updateProjectionMatrix();
    renderer.setSize(w, h, false);
    invalidate();
}

function fitView(view = activeView, keepDirection = false) {
    if (!model) return;
    const tracked = chosen();
    const fitObjects = $('isolate').checked
        ? [...model.bodies.get(activeBody).surfaces, ...shapeMeshes.values()].filter(object => object.visible)
        : [...model.surfaces, ...referenceMeshes.values(), ...shapeMeshes.values()].filter(object => object.visible);
    const bounds = new THREE.Box3();
    const targetMesh = tracked && shapeMeshes.get(tracked.id);
    if (keepDirection && targetMesh?.visible) bounds.expandByObject(targetMesh);
    else for (const object of fitObjects) bounds.expandByObject(object);
    if (bounds.isEmpty()) bounds.setFromCenterAndSize(new THREE.Vector3(0, 0, 850), new THREE.Vector3(900, 1500, 1500));
    const sphere = bounds.getBoundingSphere(new THREE.Sphere());
    const direction = keepDirection ? camera.position.clone().sub(orbit.target).normalize() : directionFor(view);
    if (!keepDirection) activeView = view;
    const aspect = $('screen').clientWidth / Math.max($('screen').clientHeight, 1);
    const focusSketch = view === 'plane' && !keepDirection;
    const up = keepDirection ? camera.up.clone() : focusSketch ? sketchPlane().v
        : view === 'top' ? Y : Z;
    if (up.dot(camera.up) < 0.999999) {
        orbit.dispose();
        camera.up.copy(up);
        orbit = createOrbit();
        bindOrbit();
    }
    if (focusSketch) {
        orbit.target.copy(sketchPlane().origin);
        span = Math.min(660, Math.max(220, (span / camera.zoom) * 0.7));
    } else {
        orbit.target.copy(sphere.center);
        const x = up.clone().cross(direction).normalize();
        const y = direction.clone().cross(x);
        const half = bounds.getSize(new THREE.Vector3()).multiplyScalar(0.5);
        const projected = axis => Math.abs(axis.x) * half.x + Math.abs(axis.y) * half.y + Math.abs(axis.z) * half.z;
        span = Math.max(140, 2.12 * Math.max(projected(x) / Math.max(0.1, aspect), projected(y)));
    }
    camera.zoom = 1;
    camera.position.copy(orbit.target).addScaledVector(direction, Math.max(2200, sphere.radius * 2));
    orbit.update();
    resize();
    rebuildPlane();
    rebuildHandles();
    showButtons();
}

function updateCompass() {
    const quaternion = camera.quaternion.clone().invert();
    for (const [index, axis] of [X,Y,Z].entries()) {
        const a = axis.clone().applyQuaternion(quaternion);
        const label = $('axisLabels').children[index];
        label.style.left = `${37 + a.x * 21}px`;
        label.style.bottom = `${34 + a.y * 21}px`;
    }
}

function updateHandleLabels() {
    const handles = new Map(helpers.children.filter(object => object.userData.handle)
        .map(object => [object.userData.handle, object]));
    const shape = chosen();
    for (const label of $('handleLabels').children) {
        const key = label.dataset.handleLabel;
        const handle = handles.get(key);
        if (!handle || !shape) { label.hidden = true; continue; }
        const screen = handle.position.clone().project(camera);
        label.hidden = Math.abs(screen.x) > 1 || Math.abs(screen.y) > 1;
        label.textContent = key === 'a' ? shape.type === 'sphere' ? 'C' : 'A'
            : key === 'b' ? 'B' : shape.type === 'box' ? 'W' : 'R';
        label.style.left = `${(screen.x + 1) / 2 * canvas.clientWidth}px`;
        label.style.top = `${(1 - screen.y) / 2 * canvas.clientHeight}px`;
    }
}

function duplicateShape() {
    const original = chosen();
    if (!original) return;
    const before = record();
    const shape = { ...clone(original), id: newShape(original.body, original.type, '').id, name: `${original.name} 副本` };
    const displacement = sketchPlane().u.applyQuaternion(model.bodies.get(activeBody).group.getWorldQuaternion(new THREE.Quaternion()).invert())
        .multiplyScalar(Math.max(10, Number($('gridStep').value)));
    shape.a = coords(vector(shape.a).add(displacement));
    shape.b = coords(vector(shape.b).add(displacement));
    project.shapes.push(shape);
    selected = shape.id;
    changed(before);
}

function removeShape() {
    if (!chosen()) return;
    const before = record();
    project.shapes = project.shapes.filter(shape => shape.id !== selected);
    selected = null;
    changed(before);
}

function download(name, content, mimeType) {
    const url = URL.createObjectURL(new Blob([content], { type: mimeType }));
    const a = document.createElement('a');
    a.href = url;
    a.download = name;
    a.click();
    setTimeout(() => URL.revokeObjectURL(url), 4000);
}

function saveProject() {
    download('胶囊体项目.json', JSON.stringify(project, null, 2), 'application/json');
    note('项目已导出');
}

async function openNewModel() {
    if (switchingScene) return;
    const files = [...$('modelInput').files];
    const status = $('modelImportStatus');
    if (!files.length) { status.textContent = '请选择至少一个模型文件。'; return; }
    $('confirmModel').disabled = true;
    $('restoreSchool').disabled = true;
    try {
        const unit = $('modelUnit').value;
        status.textContent = '正在读取所选模型…';
        const before = record();
        const assets = [];
        for (const [i, file] of files.entries()) {
            status.textContent = `正在读取模型文件 · ${i + 1}/${files.length}`;
            assets.push({ name: file.name, unit, base64: encode64(new Uint8Array(await file.arrayBuffer())) });
        }
        const source = { id: newShape(WORLD, 'capsule', '').id,
            name: files.length === 1 ? files[0].name.replace(/\.[^.]+$/, '') : `${files[0].name} 等 ${files.length} 个部件`,
            files: assets };
        await openProjectData(projectFile([], [], source), true);
        changed(before, { render: false });
        showButtons();
        $('modelDialog').close();
        note('已载入主模型 · 可在模型树选择部件并开始标记');
    } catch (error) { status.textContent = error.message; }
    finally {
        $('confirmModel').disabled = false;
        $('restoreSchool').disabled = false;
    }
}

async function restoreSchool() {
    if (switchingScene) return;
    const previous = record();
    try {
        await openProjectData(projectFile(clone(input.shapes), []));
        changed(previous, { render: false });
        showButtons();
        $('modelDialog').close();
        note('已载入学校双臂及当前胶囊');
    } catch (error) { note(error.message); }
}

async function saveGlb() {
    const button = $('exportGlb');
    button.disabled = true;
    try {
        const source = model;
        const name = source.name.replace(/[<>:"/\\|?*\u0000-\u001f]/g, '_').slice(0, 70) || '模型';
        const mesh = await exportAnnotatedGlb(source, clone(project.shapes));
        download(`${name}-已标记.glb`, mesh, 'model/gltf-binary');
        note('已导出主模型和全部标记');
    } catch (error) { note(`GLB 导出失败 · ${error.message}`); }
    finally { button.disabled = false; }
}

function poseEvent(event) {
    const element = event.target;
    if (element.id !== 'poseRange' && element.id !== 'poseNumber') return;
    const body = model.bodies.get(activeBody);
    if (!Number.isFinite(element.valueAsNumber)) return;
    setJointPose(body, THREE.MathUtils.degToRad(element.valueAsNumber));
    const value = THREE.MathUtils.radToDeg(body.joint.value);
    if (element.id === 'poseRange') $('poseNumber').value = round(value);
    else $('poseRange').value = value;
    if (event.type === 'change') $('poseNumber').value = round(value);
    rebuildPlane();
    drawDraft();
    refreshGap();
}

function connectUi() {
    for (const button of document.querySelectorAll('[data-tool]')) {
        button.addEventListener('click', () => changeTool(button.dataset.tool));
    }
    for (const button of document.querySelectorAll('[data-view]')) {
        button.addEventListener('click', () => fitView(button.dataset.view));
    }
    for (const button of document.querySelectorAll('[data-plane]')) {
        button.addEventListener('click', () => {
            cancelDraft();
            if (tool === 'face') setTool('select');
            planeMode = button.dataset.plane;
            $('offset').value = 0;
            refreshAll();
        });
    }
    $('facePlane').addEventListener('click', () => changeTool(tool === 'face' ? 'select' : 'face'));
    $('fit').addEventListener('click', () => fitView(activeView, true));
    $('undo').addEventListener('click', () => history('undo'));
    $('redo').addEventListener('click', () => history('redo'));
    $('duplicate').addEventListener('click', duplicateShape);
    $('remove').addEventListener('click', removeShape);

    $('properties').addEventListener('change', parseProperty);
    $('properties').addEventListener('submit', event => {
        event.preventDefault();
        document.activeElement.blur();
        finishDraft();
    });
    $('properties').addEventListener('click', event => {
        if (event.target.id === 'numericDraft') startDraft(null, true);
        if (event.target.id === 'commitDraft') finishDraft();
    });
    $('poseFields').addEventListener('input', event => {
        if (event.target.id === 'poseRange') poseEvent(event);
    });
    $('poseFields').addEventListener('change', poseEvent);
    $('resetPose').addEventListener('click', () => {
        for (const body of model.bodies.values()) if (body.joint) setJointPose(body, 0);
        refreshAll();
    });
    $('bodySelect').addEventListener('change', () => {
        setBody($('bodySelect').value);
        selected = null;
        refreshAll();
        if ($('isolate').checked) fitView(activeView, true);
    });
    $('search').addEventListener('input', refreshTree);
    $('tree').addEventListener('click', event => {
        const button = event.target.closest('button');
        if (!button) {
            const summary = event.target.closest('summary');
            if (summary && !$('search').value.trim()) {
                const details = summary.parentElement;
                const section = details.dataset.section;
                if (details.open) openSections.delete(section);
                else openSections.add(section);
            }
            return;
        }
        const { expand, body, bodyVisible, shape, shapeVisible } = button.dataset;
        if (expand) {
            if (expandedBodies.has(expand)) expandedBodies.delete(expand);
            else expandedBodies.add(expand);
            refreshTree();
        } else if (body) {
            setBody(body);
            selected = null;
            refreshAll();
            if ($('isolate').checked) fitView(activeView, true);
        } else if (bodyVisible) {
            if (hiddenBodies.has(bodyVisible)) hiddenBodies.delete(bodyVisible);
            else hiddenBodies.add(bodyVisible);
            refreshTree();
            updateVisibility();
            rebuildHandles();
        } else if (shape) {
            selectShape(shape);
        } else if (shapeVisible) {
            const before = record();
            const item = project.shapes.find(s => s.id === shapeVisible);
            item.visible = !item.visible;
            changed(before);
        }
    });
    for (const id of ['showModel', 'ghostModel', 'showShapes', 'isolate']) {
        $(id).addEventListener('change', () => {
            updateVisibility();
            rebuildHandles();
            if (id === 'isolate') fitView(activeView, true);
        });
    }
    for (const id of ['gridStep', 'offset', 'showPlane']) {
        $(id).addEventListener('change', rebuildPlane);
    }
    $('newBlank').addEventListener('click', () => {
        const previous = record();
        project.shapes = [];
        setTool('select');
        selected = null;
        changed(previous);
        note('已清空工作包络，可撤销');
    });
    $('restoreSeed').addEventListener('click', restoreSchool);
    $('restoreSchool').addEventListener('click', restoreSchool);
    $('openModel').addEventListener('click', () => {
        $('modelInput').value = '';
        $('modelImportStatus').textContent = '';
        $('modelDialog').showModal();
    });
    $('closeModel').addEventListener('click', () => $('modelDialog').close());
    $('confirmModel').addEventListener('click', openNewModel);
    $('exportGlb').addEventListener('click', saveGlb);
    $('saveProject').addEventListener('click', saveProject);
    $('openProject').addEventListener('click', () => $('projectInput').click());
    $('projectInput').addEventListener('change', async event => {
        const file = event.target.files[0];
        event.target.value = '';
        if (!file) return;
        try {
            const loaded = JSON.parse(await file.text());
            const before = record();
            await openProjectData(loaded);
            changed(before, { render: false });
            showButtons();
            note(`已打开 ${file.name}`);
        } catch (error) { note(error.message); }
    });
    $('exportXml').addEventListener('click', () => {
        try {
            download('school_envelopes.xml', exportMjcf(input.xml, project.shapes, input.sceneXml), 'application/xml');
            note('已导出 MuJoCo 场景');
        } catch (error) { note(error.message); }
    });

    $('openStl').addEventListener('click', () => $('stlInput').click());
    $('stlInput').addEventListener('change', async event => {
        const file = event.target.files[0];
        const body = activeBody, unit = $('stlUnit').value;
        event.target.value = '';
        if (!file) return;
        try {
            if (file.size > 20000000) throw new Error('单个参考 STL 请小于 20 MB。');
            const bytes = new Uint8Array(await file.arrayBuffer());
            const check = readStl(bytes, unit);
            check.dispose();
            const before = record();
            project.references.push({ id: newShape(body, 'capsule', '').id, name: file.name,
                body, unit, base64: encode64(bytes) });
            changed(before);
            note(`参考 STL 已挂载到${bodyLabel(body)}`);
        } catch (error) { note(`STL 无法导入 · ${error.message}`); }
    });
    $('referenceList').addEventListener('click', event => {
        const id = event.target.closest('[data-reference]')?.dataset.reference;
        if (!id) return;
        const before = record();
        project.references = project.references.filter(ref => ref.id !== id);
        changed(before);
    });
    $('helpButton').addEventListener('click', () => $('help').showModal());
    $('closeHelp').addEventListener('click', () => $('help').close());

    canvas.addEventListener('pointerdown', event => {
        if (event.button === 1) orbit.mouseButtons.MIDDLE = event.ctrlKey ? THREE.MOUSE.PAN : THREE.MOUSE.ROTATE;
    }, { capture: true });
    canvas.addEventListener('pointerdown', canvasDown);
    canvas.addEventListener('pointermove', event => {
        if (event.buttons && !drag) return;
        const rect = interactionRay(event);
        if (drag) moveDrag(event, rect);
        else if (Object.hasOwn(TYPES, tool)) previewFromPointer(event, rect);
        else if (tool === 'select') {
            const hovered = ray.intersectObjects(helpers.children.filter(object => object.userData.handle)).length;
            canvas.style.cursor = hovered ? 'move' : 'default';
        }
    });
    canvas.addEventListener('pointerup', () => endDrag());
    canvas.addEventListener('pointercancel', () => endDrag(true));
    canvas.addEventListener('lostpointercapture', () => endDrag());
    canvas.addEventListener('pointerleave', () => { $('cursor').textContent = ''; });
    document.addEventListener('keydown', event => {
        if ($('help').open || $('modelDialog').open || switchingScene) return;
        const key = event.key.toLowerCase();
        const typing = ['INPUT', 'SELECT', 'TEXTAREA'].includes(event.target.tagName);
        if ((event.ctrlKey || event.metaKey) && key === 's') {
            event.preventDefault();
            saveProject();
            return;
        }
        if (typing && key !== 'escape') return;
        if (event.ctrlKey || event.metaKey) {
            if (key === 'z') { event.preventDefault(); history(event.shiftKey ? 'redo' : 'undo'); }
            if (key === 'y') { event.preventDefault(); history('redo'); }
            if (key === 'd') { event.preventDefault(); duplicateShape(); }
            return;
        }
        const shortcuts = { v: 'select', c: 'capsule', y: 'cylinder', s: 'sphere', b: 'box' };
        if (shortcuts[key]) changeTool(shortcuts[key]);
        if (key === 'enter' && draft) { event.preventDefault(); finishDraft(); }
        if (key === 'escape') {
            if (drag) endDrag(true);
            else changeTool('select');
        }
        if (key === 'delete') removeShape();
        if (key === 'f') fitView(activeView, true);
    });
    bindOrbit();
    new ResizeObserver(resize).observe($('screen'));
}

function frame() {
    orbit.update();
    if (renderNeeded) {
        renderer.render(scene, camera);
        updateCompass();
        updateHandleLabels();
        renderNeeded = false;
    }
    requestAnimationFrame(frame);
}

async function start() {
    schoolModel = await loadRobot(scene, input, message => { $('boot').textContent = message; });
    model = schoolModel;
    $('bodySelect').innerHTML = [...model.bodies.keys()].map(id => `<option value="${id}">${bodyLabel(id)}</option>`).join('');
    try {
        const saved = localStorage.getItem(storageKey);
        if (saved) {
            await openProjectData(JSON.parse(saved));
        }
    } catch { /* 损坏的浏览器缓存不会影响启动或打开磁盘项目。 */ }
    setBody(activeBody);
    selected = project.shapes.find(shape => shape.body === activeBody)?.id ?? null;
    refreshAll();
    resize();
    fitView('iso');
    connectUi();
    $('boot').hidden = true;
    document.body.dataset.ready = 'true';
    frame();
}

start().catch(error => {
    $('boot').textContent = `模型加载失败 · ${error.message}`;
    console.error(error);
});
