import * as THREE from 'three';
import { OBJLoader } from 'three/addons/loaders/OBJLoader.js';
import { GLTFLoader } from 'three/addons/loaders/GLTFLoader.js';
import { GLTFExporter } from 'three/addons/exporters/GLTFExporter.js';
import { WORLD, transformOf, solidGeometry, validShape } from './geometry.js';
import { bodyLabel, decode64, readStl, materialForSource } from './model.js';

const types = ['stl', 'obj', 'glb', 'gltf'];
const identity = new THREE.Matrix4().elements;
const toZUp = new THREE.Matrix4().makeRotationX(Math.PI / 2);
const fromZUp = new THREE.Quaternion().setFromAxisAngle(new THREE.Vector3(1, 0, 0), -Math.PI / 2);
const flatScale = new THREE.Vector3(1, 1, 1);
const markerPalette = { capsule: 0x17c4a9, cylinder: 0x659ce7, sphere: 0xf3a743, box: 0xb785df };
const named = (value, fallback) => typeof value === 'string' && value.trim() ? value.trim().slice(0, 100) : fallback;
const extOf = name => name.split('.').pop().toLowerCase();

export function readModelSource(raw) {
    if (raw == null) return null;
    if (typeof raw.id !== 'string' || !raw.id || typeof raw.name !== 'string' ||
        !Array.isArray(raw.files) || !raw.files.length) {
        throw new Error('项目的主模型信息无效。');
    }
    for (const asset of raw.files) {
        if (typeof asset?.name !== 'string' || !types.includes(extOf(asset.name)) || !['m', 'mm'].includes(asset.unit) ||
            typeof asset.base64 !== 'string' || !asset.base64) throw new Error('项目含有无效的模型文件。');
    }
    return raw;
}

async function openSource(asset) {
    const kind = extOf(asset.name);
    const bytes = decode64(asset.base64);
    if (kind === 'stl') {
        const mesh = new THREE.Mesh(readStl(bytes, asset.unit),
            new THREE.MeshStandardMaterial({ color: 0xb7c8d0, roughness: 0.56, side: THREE.DoubleSide }));
        mesh.name = asset.name.replace(/\.[^.]+$/, '');
        return { group: mesh, basis: new THREE.Matrix4() };
    }
    if (kind === 'obj') {
        const group = new OBJLoader().parse(new TextDecoder().decode(bytes));
        const scale = asset.unit === 'm' ? 1000 : 1;
        return { group, basis: new THREE.Matrix4().makeScale(scale, scale, scale) };
    }
    const manager = new THREE.LoadingManager();
    manager.setURLModifier(url => {
        if (url.startsWith('blob:') || url.startsWith('data:')) return url;
        throw new Error('glTF 需要外部资源，请将模型另存为包含网格与贴图的单文件 GLB。');
    });
    const buffer = bytes.buffer.slice(bytes.byteOffset, bytes.byteOffset + bytes.byteLength);
    const gltf = await new GLTFLoader(manager).parseAsync(buffer, '');
    return { group: gltf.scene, basis: new THREE.Matrix4().makeScale(1000, 1000, 1000).multiply(toZUp) };
}

function flipWinding(geometry) {
    const index = geometry.getIndex();
    if (index) {
        for (let i = 0; i + 2 < index.count; i += 3) {
            const first = index.getX(i + 1);
            index.setX(i + 1, index.getX(i + 2));
            index.setX(i + 2, first);
        }
        index.needsUpdate = true;
        return;
    }
    const count = geometry.getAttribute('position').count;
    const triangles = Array.from({ length: count }, (_, i) => i % 3 === 1 ? i + 1 : i % 3 === 2 ? i - 1 : i);
    geometry.setIndex(triangles);
}

function freezeGeometry(mesh, matrix) {
    const geometry = mesh.geometry.clone();
    if (mesh.isSkinnedMesh || mesh.morphTargetInfluences?.some(value => Math.abs(value) > 1e-8)) {
        const positions = geometry.getAttribute('position');
        const vertex = new THREE.Vector3();
        for (let i = 0; i < positions.count; i++) {
            mesh.getVertexPosition(i, vertex);
            positions.setXYZ(i, vertex.x, vertex.y, vertex.z);
        }
        geometry.deleteAttribute('skinWeight');
        geometry.deleteAttribute('skinIndex');
        geometry.morphAttributes = {};
        geometry.computeVertexNormals();
    }
    geometry.applyMatrix4(matrix);
    if (matrix.determinant() < 0) flipWinding(geometry);
    geometry.computeBoundingSphere();
    return geometry;
}

export async function loadExternalModel(source, status) {
    const robot = new THREE.Group();
    robot.name = source.name;
    const bodies = new Map([[WORLD, { id: WORLD, label: '装配世界系', group: robot, parent: null, joint: null, surfaces: [] }]]);
    const surfaces = [];
    const importedShapes = [];
    for (const [number, asset] of source.files.entries()) {
        status(`正在读取模型 · ${number + 1}/${source.files.length}`);
        const { group, basis } = await openSource(asset);
        group.updateMatrixWorld(true);
        const attachmentByNode = new Map();
        const attachmentByKey = new Map();
        let partNumber = 0;
        let markNumber = 0;
        function createPart(matrix, label, key) {
            const id = `part_${number + 1}_${++partNumber}`;
            const part = new THREE.Group();
            matrix.decompose(part.position, part.quaternion, new THREE.Vector3());
            part.name = label;
            part.updateMatrix();
            robot.add(part);
            const item = { id, label, group: part, parent: WORLD, joint: null, surfaces: [] };
            bodies.set(id, item);
            if (key !== undefined) attachmentByKey.set(key, item);
            return item;
        }
        // 工作台导出的 GLB 在节点 extras 中保存原来的挂载坐标系与标记参数。
        group.traverse(node => {
            const attachment = node.userData.envelopeAttachment;
            if (typeof attachment?.id !== 'string' || attachmentByKey.has(attachment.id)) return;
            const frame = new THREE.Matrix4().multiplyMatrices(basis, node.matrixWorld);
            const isRoot = attachment.id === WORLD &&
                frame.elements.every((value, i) => Math.abs(value - identity[i]) < 1e-6);
            const item = isRoot ? bodies.get(WORLD) : createPart(frame, named(attachment.label, asset.name), attachment.id);
            if (isRoot) attachmentByKey.set(attachment.id, item);
            attachmentByNode.set(node, item);
        });
        group.traverse(node => {
            const marker = node.userData.envelopeGeometry;
            if (marker?.schema === 1 && marker.shape && validShape(marker.shape) && attachmentByKey.has(marker.shape.body)) {
                const { shape } = marker;
                importedShapes.push({ ...shape, id: `mark_${number + 1}_${++markNumber}`,
                    body: attachmentByKey.get(shape.body).id, name: named(shape.name, '导入标记') });
                return;
            }
            if (!node.isMesh || !node.geometry?.getAttribute('position')?.count) return;
            let parent = node;
            while (parent && !attachmentByNode.has(parent)) parent = parent.parent;
            const slots = node.isInstancedMesh ? node.count : 1;
            for (let i = 0; i < slots; ++i) {
                const matrix = new THREE.Matrix4().multiplyMatrices(basis, node.matrixWorld);
                if (node.isInstancedMesh) {
                    const local = new THREE.Matrix4();
                    node.getMatrixAt(i, local);
                    matrix.multiply(local);
                }
                const label = named(node.name, asset.name.replace(/\.[^.]+$/, '')) + (slots > 1 ? ` #${i + 1}` : '');
                const item = attachmentByNode.get(parent) ?? createPart(matrix, label);
                const conversion = item.group.matrix.clone().invert().multiply(matrix);
                const mesh = new THREE.Mesh(freezeGeometry(node, conversion), node.material);
                mesh.name = label;
                mesh.userData = { body: item.id };
                item.group.add(mesh);
                item.surfaces.push(mesh);
                surfaces.push(mesh);
            }
        });
    }
    if (!surfaces.length) throw new Error('没有找到可编辑的三角网格。');
    robot.updateMatrixWorld(true);
    return { robot, bodies, surfaces, importedShapes, key: source.id, name: source.name };
}

export async function exportAnnotatedGlb(model, shapes) {
    const root = new THREE.Scene();
    const assembly = new THREE.Group();
    // 视口内部为 Z 向上、毫米制；标准 glTF 使用 Y 向上、米制。
    assembly.scale.setScalar(0.001);
    assembly.quaternion.copy(fromZUp);
    assembly.name = model.name;
    root.add(assembly);
    const baseMeshes = new Set(model.surfaces);
    const attachments = new Map([...model.bodies.values()].map(body => [body.group, body]));
    const copied = new Map();
    function copy(source, parent) {
        if (source.isMesh && !baseMeshes.has(source)) return;
        const target = source.clone(false);
        target.visible = true;
        if (source.isMesh) {
            target.material = Array.isArray(source.material) ? source.material.map(materialForSource)
                : materialForSource(source.material);
        }
        parent.add(target);
        const body = attachments.get(source);
        if (body) {
            copied.set(body.id, target);
            target.userData.envelopeAttachment = { id: body.id, label: body.label ?? bodyLabel(body.id) };
            if (!target.name) target.name = body.label ?? bodyLabel(body.id);
        }
        for (const child of source.children) copy(child, target);
    }
    copy(model.robot, assembly);
    const markerGroups = new Map();
    const resources = [];
    try {
        for (const shape of shapes) {
            if (!validShape(shape) || !copied.has(shape.body)) throw new Error('存在无法导出的标记。');
            if (!markerGroups.has(shape.body)) {
                const group = new THREE.Group();
                group.name = '碰撞标记';
                copied.get(shape.body).add(group);
                markerGroups.set(shape.body, group);
            }
            const frame = transformOf(shape);
            const mesh = new THREE.Mesh(solidGeometry(shape, frame), new THREE.MeshStandardMaterial({
                color: markerPalette[shape.type], opacity: 0.62, transparent: true, depthWrite: false, roughness: 0.55
            }));
            mesh.name = shape.name;
            mesh.position.copy(frame.center);
            mesh.quaternion.copy(frame.orientation);
            mesh.userData.envelopeGeometry = { schema: 1, shape };
            markerGroups.get(shape.body).add(mesh);
            resources.push(mesh.geometry, mesh.material);
        }
        return await new GLTFExporter().parseAsync(root, { binary: true, onlyVisible: false });
    } finally {
        for (const resource of resources) resource.dispose();
        assembly.traverse(node => {
            if (!node.isMesh || node.userData.envelopeGeometry) return;
            for (const material of Array.isArray(node.material) ? node.material : [node.material]) material.dispose();
        });
    }
}
