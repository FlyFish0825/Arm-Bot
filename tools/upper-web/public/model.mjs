// 从仓库 URDF 搭建连杆树。URDF 使用米和弧度，保留 Z 向上的机器人坐标约定。
import * as THREE from 'three';
import { OrbitControls } from 'three/addons/controls/OrbitControls.js';
import { STLLoader } from 'three/addons/loaders/STLLoader.js';
import { JOINT_NAMES } from '/joints.mjs';

const MODEL_URL = new URL('/robot/scene.urdf', location.origin); // URDF 和相对 STL 路径的基准。
const PACKAGE_PREFIX = 'package://omnibot_config/description/'; // 将原始 ROS 包路径映射到同源模型目录。

// 读取 XML element 的三元属性 attr。缺失时返回 fallback，坐标单位由调用位置决定。
function vector(element, attr, fallback = [0, 0, 0]) {
    const text = element?.getAttribute(attr);
    return text ? text.trim().split(/\s+/).map(Number) : fallback;
}

// 将 URDF origin 变换施加到 object。xyz 为父系 [m]，rpy 为固定轴 X→Y→Z [rad]。
function applyOrigin(object, origin) {
    object.position.set(...vector(origin, 'xyz'));
    object.rotation.set(...vector(origin, 'rpy'), 'ZYX');
}

// 解析 URDF 并加载 STL。返回根 Group 和按 ABCP 线序排列的转轴，缺少模型时拒绝。
async function loadRobot() {
    const response = await fetch(MODEL_URL);
    if (!response.ok) throw new Error('无法读取 scene.urdf');
    const xml = new DOMParser().parseFromString(await response.text(), 'application/xml');
    const definition = xml.documentElement;
    if (definition.localName !== 'robot') throw new Error('URDF 格式错误');
    const robot = new THREE.Group();
    const links = new Map();
    const joints = new Map();
    const meshLoads = [];
    const loader = new STLLoader();
    const materials = {
        left: new THREE.MeshStandardMaterial({ color: 0x72c5bb, roughness: 0.48, metalness: 0.23 }),
        right: new THREE.MeshStandardMaterial({ color: 0x759ee8, roughness: 0.48, metalness: 0.23 }),
        body: new THREE.MeshStandardMaterial({ color: 0xb3c0d2, roughness: 0.55, metalness: 0.19 }),
    };

    for (const link of definition.querySelectorAll(':scope > link')) {
        const name = link.getAttribute('name');
        const group = new THREE.Group();
        group.name = name;
        links.set(name, group);
        robot.add(group);
        // 显示视觉网格，未配置 visual 的连杆使用碰撞网格。
        const visual = link.querySelectorAll(':scope > visual');
        const geometries = visual.length ? visual : link.querySelectorAll(':scope > collision');
        for (const geometry of geometries) {
            const stl = geometry.querySelector('geometry > mesh');
            if (!stl) continue;
            const filename = stl.getAttribute('filename');
            const path = filename.startsWith(PACKAGE_PREFIX) ? filename.slice(PACKAGE_PREFIX.length) : filename;
            const url = new URL(path, MODEL_URL);
            const side = name.includes('left') ? 'left' : name.includes('right') ? 'right' : 'body';
            meshLoads.push(loader.loadAsync(url.href).then((shape) => {
                const mesh = new THREE.Mesh(shape, materials[side]);
                applyOrigin(mesh, geometry.querySelector('origin'));
                mesh.scale.set(...vector(stl, 'scale', [1, 1, 1]));
                group.add(mesh);
            }));
        }
    }

    for (const joint of definition.querySelectorAll(':scope > joint')) {
        const parent = links.get(joint.querySelector('parent').getAttribute('link'));
        const child = links.get(joint.querySelector('child').getAttribute('link'));
        const origin = new THREE.Group();
        const rotation = new THREE.Group();
        applyOrigin(origin, joint.querySelector('origin'));
        parent.add(origin);
        origin.add(rotation);
        rotation.add(child);
        // 先施加 URDF 关节原点，再沿局部 axis 旋转，保持上下游连杆变换一致。
        const axis = new THREE.Vector3(...vector(joint.querySelector('axis'), 'xyz', [1, 0, 0])).normalize();
        joints.set(joint.getAttribute('name'), { rotation, axis });
    }
    await Promise.all(meshLoads);
    const ordered = JOINT_NAMES.map((name) => joints.get(name));
    if (ordered.some((joint) => !joint) || !meshLoads.length) throw new Error('模型缺少关节或机器人网格');
    return { robot, joints: ordered };
}

// 在 element 中初始化 Three.js 视图，加载完成后返回按位置更新模型和重置相机的接口。
export async function createRobotView(element) {
    const { robot, joints } = await loadRobot();
    const renderer = new THREE.WebGLRenderer({ antialias: true, alpha: true });
    renderer.setPixelRatio(Math.min(devicePixelRatio, 2));
    renderer.setClearColor(0x000000, 0);
    element.append(renderer.domElement);
    const scene = new THREE.Scene();
    scene.add(robot, new THREE.HemisphereLight(0xe6f0ff, 0x526174, 2.3));
    const key = new THREE.DirectionalLight(0xeaf4ff, 2.5);
    key.position.set(3, -4, 6);
    scene.add(key);
    const fill = new THREE.DirectionalLight(0x9cbdf7, 1.25);
    fill.position.set(-3, 4, 3);
    scene.add(fill);

    const bounds = new THREE.Box3().setFromObject(robot);
    const center = bounds.getCenter(new THREE.Vector3());
    const size = bounds.getSize(new THREE.Vector3()); // 模型在世界坐标系中的整体尺寸 [m]。
    const grid = new THREE.GridHelper(3.2, 26, 0x41536c, 0x263549);
    grid.rotation.x = Math.PI / 2;
    grid.position.z = bounds.min.z - 0.006;
    grid.material.transparent = true;
    grid.material.opacity = 0.42;
    grid.material.depthWrite = false;
    scene.add(grid);
    const camera = new THREE.PerspectiveCamera(38, 1, 0.02, 35);
    camera.up.set(0, 0, 1);
    const controls = new OrbitControls(camera, renderer.domElement);
    controls.enableDamping = true;
    controls.minDistance = size.length() * 0.32;
    controls.maxDistance = size.length() * 4;

    // 重置相机为机器人正面略偏侧的视角，宽窄屏按当前纵横比取景。
    function resetView() {
        const distance = size.length() * (camera.aspect < 1 ? 1.65 : 1.30);
        const direction = new THREE.Vector3(1, -0.62, 0.35).normalize();
        controls.target.copy(center);
        camera.position.copy(center).addScaledVector(direction, distance);
        controls.update();
    }

    // 将渲染尺寸和相机纵横比更新到视口的当前 CSS 尺寸。
    function resize() {
        camera.aspect = element.clientWidth / element.clientHeight;
        camera.updateProjectionMatrix();
        renderer.setSize(element.clientWidth, element.clientHeight);
    }
    resize();
    resetView();
    new ResizeObserver(resize).observe(element);

    // 每帧更新轨道控制并绘制场景，位姿更新由独立的遥测事件驱动。
    renderer.setAnimationLoop(() => {
        controls.update();
        renderer.render(scene, camera);
    });

    return {
        resetView,
        // 随 feedback 更新有效关节 [rad]。缺失或过期的关节保留最后一帧位姿，由页面标明状态。
        update(feedback) {
            feedback?.forEach((joint, index) => {
                if (joint.valid) {
                    const { rotation, axis } = joints[index];
                    rotation.quaternion.setFromAxisAngle(axis, joint.position);
                }
            });
        },
    };
}
