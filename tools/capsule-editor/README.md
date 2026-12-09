# 碰撞几何工作台

在资源管理器双击本目录的 `open.cmd`，它会在 Edge 中打开完整的离线工作台。也可用 Edge 或 Chrome 打开仓库内的 `build/capsule-editor/index.html`。这个文件内含学校双臂 STL 和当前本体胶囊，运行时可离线使用。源码模板名为 `index.html.in`，由打包命令生成成品。

## 编辑流程

1. 在模型树选连杆。几何尺寸统一采用该连杆的局部坐标，单位是 mm。
2. 选 XY、XZ、YZ 或用「拾取模型面」建立草图参考。需要在平面内操作时点「正对草图」，可调偏移、栅格间距以及关节/端点吸附。
3. 选择胶囊、圆柱、球体或盒体，在视口放参考点并定尺寸。也可以点「按尺寸创建」，用右侧数值直接输入。
4. 用视口手柄编辑端点和半径／宽度。盒体高度及绕轴角度在属性栏输入。中键旋转，右键或 Ctrl+中键平移，滚轮缩放。
5. 使用关节预览检查形状随连杆运动的效果。选中胶囊时查看当前位姿下与相邻臂段胶囊的距离。

## 导入其他模型

点「导入模型」选择 STL、OBJ、GLB 或自包含 glTF。可以一次选多个文件。STL 和 OBJ 的坐标按导入时选择的 mm 或 m 解释，GLB 和 glTF 自动按米制转换。外部模型按静态部件载入并保留原来的装配姿态，每个部件都可以挂标记。SolidWorks 零件可先导出 STL 再载入。

右侧「导入 STL」用于在当前部件上增加建模参考。主模型与参考 STL 都可随项目 JSON 保存。打开 JSON 可继续编辑，关节预览角、视角和隔离是浏览状态。

## 导出最终标记

点「导出成品 GLB」会生成 `模型名-已标记.glb`。单个 GLB 内包含主模型和全部标记，每个标记保留名称、尺寸和挂载部件；网格的单位为米。可拿到其他 glTF 查看工具中查看，也可用本工作台再次导入并编辑标记。导出时按当前装配姿态生成，视口参考平面、手柄和外部建模参考 STL 属于编辑辅助。

## 学校双臂 MuJoCo 导出

将下载的 `school_envelopes.xml` 放到 `models/school`，让相对路径 `meshes/` 对上原有 STL。该文件保留场景的执行器和传感器，编辑形状作为连杆的显示组 4 几何，便于在 MuJoCo 中检查。若用仓库程序打开该文件，可运行：

```powershell
.\build-viewer\arm_demo.exe .\models\school\school_envelopes.xml
```

工作台项目与上述 MJCF 文件各有用途。保存 JSON 可继续在网页调整，MJCF 用来查看仿真场景。仓库自碰撞控制台仍从它的胶囊参数表读取运行时距离模型。

## 从源码重新打包

在本目录执行：

```powershell
npm ci
npm run build
```

打包时读取 `models/school/school.xml`、`models/school/scene.xml`、STL 资源和 `src/collision/school_capsule_profile.hpp`。输出为一个 HTML 文件。
