import * as THREE from 'three';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { WORLD } from './geometry.js';

export function bodyLabel(id) {
    const arm = /^(left|right)_arm_link([1-7])$/.exec(id);
    if (arm) return `${arm[1] === 'left' ? '左' : '右'}臂 · J${arm[2]}`;
    return ({ world: '装配世界系', body_middle_link: '机身中部', head_link1: '头部基座',
        head_link2: '头部' })[id] ?? id;
}

const values = (element, attr, fallback) => element.getAttribute(attr)?.trim().split(/\s+/).map(Number) ?? fallback;
const pos = (element, attr) => new THREE.Vector3(...values(element, attr, [0, 0, 0])).multiplyScalar(1000);
const stlLoader = new STLLoader();

export function decode64(text) {
    if (typeof Uint8Array.fromBase64 === 'function') return Uint8Array.fromBase64(text);
    return Uint8Array.from(atob(text), ch => ch.charCodeAt(0));
}

export function encode64(bytes) {
    if (typeof bytes.toBase64 === 'function') return bytes.toBase64();
    let string = '';
    for (let i = 0; i < bytes.length; i += 16384) {
        string += String.fromCharCode(...bytes.subarray(i, i + 16384));
    }
    return btoa(string);
}

export function readStl(bytes, unit) {
    const geometry = stlLoader.parse(bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength));
    if (unit === 'm') geometry.scale(1000, 1000, 1000);
    geometry.computeBoundingSphere();
    if (!geometry.getAttribute('position')?.count || !Number.isFinite(geometry.boundingSphere?.radius)) {
        geometry.dispose();
        throw new Error('STL 没有可显示的有效三角面。');
    }
    return geometry;
}

async function inflate(text) {
    const stream = new Blob([decode64(text)]).stream().pipeThrough(new DecompressionStream('gzip'));
    return new Uint8Array(await new Response(stream).arrayBuffer());
}

const material = (color, roughness = 0.54) => new THREE.MeshStandardMaterial({
    color, roughness, metalness: 0.18, side: THREE.DoubleSide
});
const originalAppearance = new WeakMap();

export function applyReferenceOpacity(mesh, ghost) {
    const materials = Array.isArray(mesh.material) ? mesh.material : [mesh.material];
    for (const surface of materials) {
        if (!originalAppearance.has(surface)) {
            const { opacity, transparent, depthWrite } = surface;
            originalAppearance.set(surface, { opacity, transparent, depthWrite });
        }
        const initial = originalAppearance.get(surface);
        Object.assign(surface, ghost ? {
            opacity: initial.opacity * (mesh.userData.table ? 0.24 : 0.53), transparent: true, depthWrite: false
        } : initial);
    }
    mesh.renderOrder = ghost ? 1 : 0;
}

export function materialForSource(material) {
    const copy = material.clone();
    Object.assign(copy, originalAppearance.get(material));
    return copy;
}

export async function loadRobot(scene, input, status) {
    const robot = new THREE.Group();
    robot.name = 'School assembly';
    scene.add(robot);

    const meshes = new Map();
    const sources = Object.entries(input.stls);
    for (const [index, [id, compressed]] of sources.entries()) {
        meshes.set(id, readStl(await inflate(compressed), 'm'));
        if (index % 4 === 0) status(`正在读取模型 · ${index + 1}/${sources.length}`);
    }

    const bodies = new Map();
    bodies.set(WORLD, { id: WORLD, group: robot, parent: null, joint: null, surfaces: [] });
    const surfaces = [];
    const colors = {
        left: material(0xb4c8d2), right: material(0xa7bac5),
        static: material(0x798e9d), table: material(0x718190, 0.72)
    };
    const doc = new DOMParser().parseFromString(input.xml, 'application/xml');
    const top = doc.querySelector('worldbody');
    if (!top) throw new Error('缺少 MuJoCo 装配树。');

    function setTransform(object, element) {
        object.position.copy(pos(element, 'pos'));
        const [w, x, y, z] = values(element, 'quat', [1, 0, 0, 0]);
        object.quaternion.set(x, y, z, w).normalize();
    }

    function walk(element, frame, owner) {
        for (const child of element.children) {
            if (child.tagName === 'body' || child.tagName === 'frame') {
                const group = new THREE.Group();
                setTransform(group, child);
                frame.add(group);
                if (child.tagName === 'frame') {
                    walk(child, group, owner);
                } else {
                    const id = child.getAttribute('name');
                    const j = [...child.children].find(node => node.tagName === 'joint');
                    const joint = j ? { name: j.getAttribute('name'), anchor: pos(j, 'pos'),
                        axis: new THREE.Vector3(...values(j, 'axis', [0, 0, 1])).normalize(),
                        range: values(j, 'range', [-Math.PI, Math.PI]), restPosition: group.position.clone(),
                        restRotation: group.quaternion.clone(), value: 0 } : null;
                    const body = { id, group, joint, parent: owner.id, surfaces: [] };
                    bodies.set(id, body);
                    walk(child, group, body);
                }
            } else if (child.tagName === 'geom') {
                const type = child.getAttribute('type');
                const meshName = child.getAttribute('mesh');
                const table = owner.id === WORLD && type === 'box';
                const mesh = type === 'mesh' ? meshes.get(meshName) : type === 'box'
                    ? new THREE.BoxGeometry(...values(child, 'size', [0, 0, 0]).map(v => v * 2000)) : null;
                if (!mesh) continue;
                const appearance = table ? colors.table : colors[owner.id.split('_')[0]] ?? colors.static;
                const object = new THREE.Mesh(mesh, appearance);
                object.userData = { body: owner.id, table, meshName };
                setTransform(object, child);
                frame.add(object);
                owner.surfaces.push(object);
                surfaces.push(object);
            }
        }
    }
    walk(top, robot, bodies.get(WORLD));
    robot.updateMatrixWorld(true);
    return { robot, bodies, surfaces, key: 'school', name: '学校双臂装配' };
}

export function setJointPose(body, radians) {
    const j = body.joint;
    if (!j) return;
    const angle = THREE.MathUtils.clamp(radians, ...j.range);
    const movement = new THREE.Quaternion().setFromAxisAngle(j.axis, angle);
    const shift = j.anchor.clone().sub(j.anchor.clone().applyQuaternion(movement)).applyQuaternion(j.restRotation);
    body.group.position.copy(j.restPosition).add(shift);
    body.group.quaternion.copy(j.restRotation).multiply(movement);
    body.group.updateWorldMatrix(true, true);
    j.value = angle;
}
