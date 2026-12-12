"""由 OmniBot 的 scene.urdf 生成双臂 HAL 试验场景，保留非驱动机构的零位。"""

import sys
from pathlib import Path
import xml.etree.ElementTree as ET


def pose(element):
    """URDF 的 rpy 是绕固定轴依次旋转，配合 MuJoCo 大写 XYZ 使用。"""
    origin = element.find("origin")
    if origin is None:
        return {}
    return {"pos": origin.get("xyz", "0 0 0"), "euler": origin.get("rpy", "0 0 0")}


def generate(source, output):
    robot = ET.parse(source).getroot()
    links = {link.get("name"): link for link in robot.findall("link")}
    scene = ET.Element("mujoco", model="OmniBot")
    ET.SubElement(scene, "compiler", angle="radian", eulerseq="XYZ",
                  meshdir=(source.parent / "meshes").as_posix())
    ET.SubElement(scene, "option", timestep="0.002")
    ET.SubElement(scene, "statistic", center="0 0 0.8", extent="2.2")
    visual = ET.SubElement(scene, "visual")
    ET.SubElement(visual, "global", azimuth="152", elevation="-14")
    ET.SubElement(visual, "headlight", ambient="0.38 0.38 0.38", diffuse="0.50 0.50 0.50")
    assets = ET.SubElement(scene, "asset")
    ET.SubElement(assets, "texture", name="sky", type="skybox", builtin="gradient",
                  rgb1="0.26 0.38 0.53", rgb2="0.055 0.085 0.14", width="256", height="1536")
    ET.SubElement(assets, "texture", name="grid", type="2d", builtin="checker",
                  rgb1="0.15 0.21 0.29", rgb2="0.19 0.26 0.35", width="256", height="256")
    ET.SubElement(assets, "material", name="floor", texture="grid", texrepeat="6 6",
                  texuniform="true", specular="0.1")
    world = ET.SubElement(scene, "worldbody")
    ET.SubElement(world, "light", pos="2 -2 4", dir="-0.4 0.4 -1", directional="true",
                  diffuse="0.5 0.5 0.5", specular="0.2 0.2 0.2")
    ET.SubElement(world, "geom", type="plane", size="5 5 0.05", material="floor")
    motors = ET.SubElement(scene, "actuator")
    driven = {f"{side}_arm_joint{i}" for side in ("left", "right") for i in range(1, 8)}
    locked = {"folder_joint1", "folder_joint2", "head_yaw_joint", "head_pitch_joint"}

    def add_children(parent, name):
        for joint in robot.findall("joint"):
            if joint.find("parent").get("link") != name:
                continue
            child = joint.find("child").get("link")
            link = links[child]
            body = ET.SubElement(parent, "body", name=child, **pose(joint))
            joint_name = joint.get("name")
            if joint_name in driven:
                limits = joint.find("limit")
                effort = limits.get("effort")
                # 沿用虚拟伺服的等效转子惯量与阻尼，质量和惯量另由连杆惯性给出。
                ET.SubElement(body, "joint", name=joint_name, type="hinge",
                              axis=joint.find("axis").get("xyz"), armature="0.1", damping="0.5",
                              range=f"{limits.get('lower')} {limits.get('upper')}")
                ET.SubElement(motors, "motor", name="motor_" + joint_name, joint=joint_name,
                              ctrlrange=f"-{effort} {effort}")
            elif joint.get("type") != "fixed" and joint_name not in locked:
                raise ValueError(f"未指定关节处理方式：{joint_name}")

            inertia = link.find("inertial")
            if inertia is not None:
                origin = pose(inertia)
                if any(float(n) for n in origin.get("euler", "0 0 0").split()):
                    raise ValueError(f"需先旋转惯性张量：{child}")
                tensor = inertia.find("inertia")
                components = " ".join(tensor.get(k) for k in ("ixx", "iyy", "izz", "ixy", "ixz", "iyz"))
                ET.SubElement(body, "inertial", pos=origin.get("pos", "0 0 0"),
                              mass=inertia.find("mass").get("value"), fullinertia=components)

            # 当前整机的显示和碰撞网格相同，用一个几何体避免重复接触。
            mesh = link.find("visual/geometry/mesh")
            if mesh is not None:
                if mesh.attrib != link.find("collision/geometry/mesh").attrib or (
                        pose(link.find("visual")) != pose(link.find("collision"))):
                    raise ValueError(f"需分别导入视觉与碰撞网格：{child}")
                filename = mesh.get("filename").removeprefix("package://omnibot_config/description/meshes/")
                ET.SubElement(assets, "mesh", name=child, file=filename, scale=mesh.get("scale", "1 1 1"))
                color = "0.72 0.78 0.85 1"
                if child.startswith("left_"):
                    color = "0.39 0.76 0.71 1"
                elif child.startswith("right_"):
                    color = "0.42 0.62 0.91 1"
                ET.SubElement(body, "geom", type="mesh", mesh=child, rgba=color, **pose(link.find("visual")))
            add_children(body, child)

    add_children(world, "base_link")
    if {motor.get("joint") for motor in motors} != driven:
        raise ValueError("整机模型缺少双臂关节")
    # 全零时肩部重力矩超过 URDF 给出的 5 N·m；仅设置仿真起姿，保留原始零位和行程。
    angles = ["0.85" if motor.get("joint").endswith("_joint2") else "0" for motor in motors]
    ET.SubElement(ET.SubElement(scene, "keyframe"), "key", name="arm_home", qpos=" ".join(angles))
    ET.indent(scene)
    ET.ElementTree(scene).write(output, encoding="utf-8", xml_declaration=True)


if __name__ == "__main__":
    generate(Path(sys.argv[1]).resolve(), Path(sys.argv[2]))
