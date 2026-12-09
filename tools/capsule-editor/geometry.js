import * as THREE from 'three';

export const TYPES = Object.freeze({ capsule: '胶囊', cylinder: '圆柱', sphere: '球体', box: '盒体' });
export const WORLD = 'world';
export const EPSILON = 0.1;
const yAxis = new THREE.Vector3(0, 1, 0);
const projectFormat = 'school-envelope-workbench';
const bounded = (value, max) => typeof value === 'number' && Number.isFinite(value) && Math.abs(value) <= max;
const coordinates = (value, max = 100000) => Array.isArray(value) && value.length === 3 && value.every(v => bounded(v, max));
const vector = a => new THREE.Vector3(...a);

export function newShape(body, type, name) {
    return { id: globalThis.crypto?.randomUUID?.() ?? `${Date.now()}-${Math.random().toString(36).slice(2)}`,
        body, type, name, a: [0, 0, 0], b: [0, 80, 0], radius: 20, width: 50, height: 35,
        roll: 0, up: [0, 0, 1], visible: true };
}

export function lengthOf(shape) {
    return vector(shape.a).distanceTo(vector(shape.b));
}

export function validShape(shape) {
    return Object.hasOwn(TYPES, shape.type) && coordinates(shape.a) && coordinates(shape.b) &&
        coordinates(shape.up, 2) && ['radius', 'width', 'height'].every(key => bounded(shape[key], 10000) && shape[key] >= EPSILON) &&
        bounded(shape.roll, 3600) && (shape.type === 'sphere' || lengthOf(shape) >= EPSILON);
}

// 从毫米制的本体坐标生成画面与 XML 共用的几何姿态。
export function transformOf(shape) {
    const a = vector(shape.a), b = vector(shape.b);
    const center = shape.type === 'sphere' ? a.clone() : a.clone().lerp(b, 0.5);
    const z = b.clone().sub(a);
    const length = z.length();
    if (length < 1e-9) z.set(0, 1, 0);
    else z.divideScalar(length);
    const y = vector(shape.up).addScaledVector(z, -vector(shape.up).dot(z));
    if (y.lengthSq() < 1e-8) y.copy(Math.abs(z.z) < 0.85 ? new THREE.Vector3(0, 0, 1) : yAxis)
        .addScaledVector(z, -y.dot(z));
    y.normalize().applyAxisAngle(z, THREE.MathUtils.degToRad(shape.roll));
    const x = y.clone().cross(z).normalize();
    const orientation = new THREE.Quaternion().setFromRotationMatrix(new THREE.Matrix4().makeBasis(x, y, z));
    return { a, b, center, x, y, z, length, orientation };
}

export function solidGeometry(shape, frame) {
    const length = Math.max(frame.length, EPSILON);
    switch (shape.type) {
        case 'capsule':
            return new THREE.CapsuleGeometry(shape.radius, length, 7, 24).rotateX(Math.PI / 2);
        case 'cylinder':
            return new THREE.CylinderGeometry(shape.radius, shape.radius, length, 26).rotateX(Math.PI / 2);
        case 'sphere':
            return new THREE.SphereGeometry(shape.radius, 26, 16);
        case 'box':
            return new THREE.BoxGeometry(shape.width, shape.height, length);
        default:
            throw new Error('未知几何类型。');
    }
}

export function gapBetweenCapsules(a0, a1, ar, b0, b1, br) {
    const u = a1.clone().sub(a0), v = b1.clone().sub(b0), w = a0.clone().sub(b0);
    const aa = u.dot(u), ee = v.dot(v), f = v.dot(w), c = u.dot(w), b = u.dot(v);
    const clamp = x => THREE.MathUtils.clamp(x, 0, 1);
    let s = 0, t = 0;
    if (aa <= 1e-12) {
        t = ee <= 1e-12 ? 0 : clamp(f / ee);
    } else if (ee <= 1e-12) {
        s = clamp(-c / aa);
    } else {
        const det = aa * ee - b * b;
        s = det > 1e-12 ? clamp((b * f - c * ee) / det) : 0;
        t = (b * s + f) / ee;
        if (t < 0 || t > 1) {
            t = clamp(t);
            s = clamp((b * t - c) / aa);
        }
    }
    return w.addScaledVector(u, s).addScaledVector(v, -t).length() - ar - br;
}

export function projectFile(shapes, references, source = null) {
    return { format: projectFormat, version: 1, unit: 'mm', shapes, references, source };
}

export function parseProject(text, bodyIds) {
    const payload = typeof text === 'string' ? JSON.parse(text) : text;
    if (payload?.format !== projectFormat || payload.version !== 1 || payload.unit !== 'mm' ||
        !Array.isArray(payload.shapes) || payload.shapes.length > 2000 || !Array.isArray(payload.references ?? [])) {
        throw new Error('项目格式或单位不受支持。');
    }
    const used = new Set();
    const shapes = payload.shapes.map((s, index) => {
        if (typeof s?.id !== 'string' || !s.id || used.has(s.id) || !bodyIds.has(s.body) ||
            typeof s.name !== 'string' || !validShape(s)) throw new Error(`第 ${index + 1} 个几何体的数据无效。`);
        used.add(s.id);
        return { id: s.id, name: s.name.slice(0, 80), type: s.type, body: s.body,
            a: [...s.a], b: [...s.b], radius: s.radius, width: s.width, height: s.height,
            roll: s.roll, up: [...s.up], visible: s.visible !== false };
    });
    const references = (payload.references ?? []).map(ref => {
        if (typeof ref?.id !== 'string' || used.has(ref.id) || !bodyIds.has(ref.body) ||
            typeof ref.name !== 'string' || typeof ref.base64 !== 'string' ||
            ref.base64.length > 28000000 || !['m','mm'].includes(ref.unit)) {
            throw new Error('STL 参考数据无效。');
        }
        used.add(ref.id);
        return { id: ref.id, name: ref.name.slice(0, 100), body: ref.body, base64: ref.base64, unit: ref.unit };
    });
    return { shapes, references, source: payload.source ?? null };
}

const nums = (list, scale = 1) => list.map(n => String(+((n * scale).toFixed(8)))).join(' ');

export function exportMjcf(xml, shapes, sceneXml) {
    const parser = new DOMParser();
    const doc = parser.parseFromString(xml, 'application/xml');
    const world = doc.querySelector('worldbody');
    const bodies = new Map([...world.querySelectorAll('body')].map(b => [b.getAttribute('name'), b]));
    bodies.set(WORLD, world);
    for (const [index, shape] of shapes.entries()) {
        if (!validShape(shape) || !bodies.has(shape.body)) throw new Error('存在无法导出的形状。');
        const frame = transformOf(shape);
        const geom = doc.createElement('geom');
        geom.setAttribute('name', `workbench_envelope_${index + 1}`);
        geom.setAttribute('type', shape.type);
        // 作为几何标注写入模型，原模型的质量和接触配置继续由原有 geoms 决定。
        for (const [key, value] of Object.entries({ group: '4', contype: '0', conaffinity: '0', mass: '0',
            rgba: '0.05 0.72 0.74 0.38' })) geom.setAttribute(key, value);
        if (shape.type === 'capsule' || shape.type === 'cylinder') {
            geom.setAttribute('fromto', nums([...shape.a, ...shape.b], 0.001));
            geom.setAttribute('size', nums([shape.radius], 0.001));
        } else {
            geom.setAttribute('pos', nums(frame.center.toArray(), 0.001));
            if (shape.type === 'sphere') {
                geom.setAttribute('size', nums([shape.radius], 0.001));
            } else {
                const q = frame.orientation;
                geom.setAttribute('quat', nums([q.w, q.x, q.y, q.z]));
                geom.setAttribute('size', nums([shape.width, shape.height, frame.length], 0.0005));
            }
        }
        bodies.get(shape.body).append(doc.createTextNode('\n      '), geom, doc.createTextNode('\n    '));
    }
    if (!sceneXml) return new XMLSerializer().serializeToString(doc);
    const full = parser.parseFromString(sceneXml, 'application/xml');
    const include = [...full.querySelectorAll('include')].find(node => node.getAttribute('file') === 'school.xml');
    if (!include) throw new Error('找不到学校装配的场景入口。');
    include.replaceWith(...[...doc.documentElement.children].map(node => full.importNode(node, true)));
    return new XMLSerializer().serializeToString(full);
}
