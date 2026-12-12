# DOSO-SM-DOG (V67 / RK3588)

面向 **V67 十二自由度四足机器人（RK3588 + 12× RobStride 02 + 外置 HI91 IMU）** 的整机控制、一键部署、实机安全保护、标定记录、URDF 模型与闭环仿真仓库。

> `brainstem/` 基于上游 [`Kitjesen/brainstem`](https://github.com/Kitjesen/brainstem)（提交 `da997c6`）整合了 V67 实机适配、标定、支撑站立控制台与部署工具。

---

## 目录结构

```text
DOSO-SM-DOG/
├── brainstem/              # Rust 控制核心 + RK3588 部署脚本 + V67 站立控制台与文档
│   ├── deploy/             # 一键安装、CAN 映射、systemd 服务、标定与现场确认脚本
│   ├── docs/               # 实机部署、验收门槛与操作说明
│   ├── models/lope12/      # RK3588 策略包（policy.onnx / policy.yaml / golden.json）
│   └── tools/              # V67 控制台服务端、Windows 启动器、CAN 监视器与标定工具
├── smalldog_v67/           # V67 URDF、关节限位配置与 STL 网格资产
├── simulation/             # MuJoCo 闭环仿真与支撑起身验证脚本
├── calibration_records/    # 实机标定参考、RS02 核验与台架记录
├── hardware/               # 原理图 PDF、PCB Gerber、HI05 数据手册
└── assets/policies/        # 原始青蛙趴 / 缓慢站起策略压缩包
```

---

## 一、硬件与总线映射（部署前必核）

| 腿 | 板上丝印 | SPI 设备 | 电机 ID（髋 / 大腿 / 小腿） |
| --- | --- | --- | --- |
| 右前 FR | CAN6 | `spi1.1` | `1, 2, 3` |
| 左前 FL | CAN6 | `spi1.1` | `4, 5, 6` |
| 右后 RR | CAN2 | `spi4.0` | `1, 2, 3` |
| 左后 RL | CAN3 | `spi4.1` | `1, 2, 3` |

- **CAN1（`spi1.0`）已损坏并禁用**，启动脚本和 HAL 仅按 SPI 设备解析 `spi1.1 / spi4.0 / spi4.1` 三条有效总线（1 Mbit/s）。
- 12 台执行器均为 **RobStride 02**，小腿外传动比 **2:1**。
- 外置 **HI91 IMU** 通过 CP2102N USB 串口以 **115200** 波特率通信。

---

## 二、快速部署到 RK3588（V67 支撑站立控制台）

### 1. 前置准备（部署主机）

- Python 3.10+，安装 `paramiko`：`pip install paramiko`
- 配置到 RK3588（默认 `192.168.1.131`）的 SSH 免密登录，或在当前终端临时设置环境变量 `V67_SSH_PASSWORD`（**切勿写入代码或提交到仓库**）。
- 确保目标主机指纹已加入 `~/.ssh/known_hosts`（部署脚本强制校验 host key）。

### 2. 安装与校验板端服务

在仓库根目录执行：

```powershell
# 1) 安装 / 更新 doso-v67-control.service 及 CAN 监视协同组件（仅允许在未验收 IDLE 状态执行）
python brainstem/deploy/install-v67-control.py install

# 2) 只读检查板端服务、CAN 状态、IMU 与 12 轴遥测
python brainstem/deploy/install-v67-control.py check

# 3) 为当前 Windows 用户配对控制台（DPAPI 加密保存凭据并固定板端自签 TLS 证书）
python brainstem/deploy/install-v67-control.py pair
```

> 若仅需更新控制台前端页面而不重启控制服务，可运行 `python brainstem/deploy/install-v67-control.py page`。

### 3. 驱动核验与实机保护门槛

- 检查 12 台 RS02 运行模式、看门狗超时与主动上报：
  ```powershell
  python brainstem/deploy/check-rs02-setup.py inspect
  ```
- 首次实机动作前，务必按 [V67 网页起身的实机保护](brainstem/docs/v67-stand-commission.md) 完成台架支撑（14.5 cm）、独立物理急停与逐项验收；或在受保护台架确认就位后由现场负责人通过 `brainstem/deploy/authorize-v67-site-test.py` 登记当次开机确认（重启后自动失效）。

### 4. 启动操作员控制台（Windows）

- 双击运行 `brainstem/tools/v67_control/open_control.cmd`，自动拉起本地桥接并打开：
  - 操作控制台：`http://127.0.0.1:18145/control/`
  - 只读检测页：`http://192.168.1.131:8092/`
- 详细操作与安全边界见 [V67 站立控制台说明](brainstem/docs/v67-stand-operator.md)。

---

## 三、原生 Brainstem 编译与只读影子采集（可选）

若需在 RK3588（AArch64 Linux）上编译原生 Rust 服务（需安装 Rust 工具链、`protobuf-compiler`、`libprotobuf-dev`）：

```bash
cd brainstem
cargo build --release --locked -p doso-brainstem
```

配置文件示例位于 `brainstem/deploy/rk3588-lope12.env`（安装到 `/etc/doso/brainstem.env`，实测前保持 `THUNDER_ALLOW_MOTOR_ENABLE=false`）。完整流程及只读影子采集步骤见 [RK3588 上的 V67 缓慢站起](brainstem/docs/rk3588-lope12.md)。

---

## 四、离线自检与闭环仿真

- **驱动协议与安全保护离线单测**（无需 CAN/IMU 硬件）：
  ```powershell
  python -B brainstem/tools/v67_control/test_transport.py
  ```
- **MuJoCo 闭环仿真**（需自行安装 `mujoco`、`onnxruntime`、`opencv-python`、`imageio-ffmpeg`、`pyyaml`）：
  ```powershell
  python simulation/run.py --video
  ```

---

## 五、详细文档索引

- [RK3588 上的 V67 缓慢站起（策略、CAN 映射、原生编译与仿真）](brainstem/docs/rk3588-lope12.md)
- [V67 网页起身的实机保护与离线验收规范](brainstem/docs/v67-stand-commission.md)
- [V67 站立控制台操作与维护指南](brainstem/docs/v67-stand-operator.md)
- [V67 板端 RS02 电机通信与保护机制](brainstem/tools/v67_control/RS02_TRANSPORT.md)
- [硬件原理图与资料目录](hardware/)
