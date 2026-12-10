# ArmBot 双臂网页上位机

使用 [轮足机器人整机模型](../../models/omnibot_config/description/scene.urdf) 和配套 STL，由 ABCP 的 14 轴运动遥测更新双臂位姿。网页提供位置模式、使能、去使能、停止和单轴点动。使用 Node.js 22 或更新版本。

## 本地演示

在仓库根目录运行：

```powershell
cd tools/upper-web
pnpm install
node server.mjs
```

打开 [http://127.0.0.1:8765](http://127.0.0.1:8765)。演示模式会自动连接本机模拟板，TCP 管理、UDP 遥测和位置目标均使用 ABCP。等页面显示 14 个有效关节后，选择「位置模式」和「使能」，再按住关节旁的「−」或「+」。松手后网关停止续发目标，板端按协议处理目标过期。

## ABCP 实机连接

需要 RK3506 上运行 ABCP 服务，板端白名单允许网关主机，并向该主机发送 UDP 遥测。含运动控制的会话使用 MiniPc 角色，可通过附加 `--observer` 使用 JetsonObserver 角色，只查看反馈。

在 `tools/upper-web` 目录启动网关：

```powershell
$env:ABCP_HOST = '192.168.3.118'
$env:ABCP_PSK_HEX = Read-Host '输入板端预共享密钥的十六进制字符串' -MaskInput
node server.mjs --live
```

打开本地页面后点击「连接板卡」。可选环境变量 `ABCP_TCP_PORT`、`ABCP_MOTION_PORT` 和 `ABCP_TELEMETRY_PORT` 默认分别为 5700、5701、5702。遥测端口绑定在网关本机，防火墙须允许板卡向该端口发包。网页只监听本机回环地址，网页端口默认为 8765，可通过 `ABCP_WEB_PORT` 修改。

实机联调时需与板端核对以下约定：

- CRC32C 使用标准 Castagnoli 算法，HMAC-SHA256 覆盖包头与负载。共享密钥由两端配置。
- 14 轴顺序为左臂 J1～J7、右臂 J1～J7。板端 ABCP 使用电机角，零位与 URDF/MuJoCo 一致。网关在接收位置和速度、下发位置目标时统一反转左臂 J2、J4、J6 的符号，其余轴同向。模型、限位检查和网页显示均使用 URDF 关节方向，界面显示角度。
- 遥测接收板卡 IP 的单播，运动遥测的会话号可为 0 或当前会话号。底盘、折叠机构、头部和夹爪维持 URDF 初始位姿。
- 「有效关节」统计可用的遥测数据。关节超出 URDF 限位时，网页显示关节名、实测角和限位，并禁用位置模式、使能和点动。
- 点动以最新实测角初始化完整目标，使用 URDF 限位，所选关节目标斜率为 8°/s。浏览器松手、离开页面、续租过期、反馈过期或安全状态不允许时停止发目标。位置目标的协议有效期为 50 ms。
