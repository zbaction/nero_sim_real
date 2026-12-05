# nero_sim_real

NERO 七轴机械臂的 **MuJoCo 仿真 + 实机控制** 代码。

## 目录结构

```
.
├── move_joint.py          # 实机：单/多关节控制脚本（融合版）
├── nero_mujoco/           # MuJoCo 仿真与实机联调
│   ├── view_nero.py       # 主入口：查看器 / 面板 / 跟随 / 驱动
│   ├── nero_control.py    # NERO 模型封装
│   ├── nero_feedback.py   # CAN 反馈读取
│   ├── nero_drive.py      # MuJoCo → 实机驱动
│   ├── nero_panel.py      # 桌面关节控制面板
│   ├── grasp_nero.py      # 抓取示例
│   ├── *.xml              # MuJoCo 场景
│   ├── meshes/            # 模型网格与贴图
│   └── requirements.txt
└── README.md
```

## 一、实机关节控制 `move_joint.py`

`move_joint.py` 是原 `move_joint.py`（单关节）与 `move_joints.py`（多关节）的融合版本。

### 环境

- Ubuntu 22.04（Jetson aarch64）/ ROS 2 Humble
- `agx_arm_ctrl` 驱动已启动（`agx_arm_ctrl_single_node`）
- Python 依赖：`rclpy`、`diagnostic_msgs`、`sensor_msgs`、`std_srvs`

### 用法

```bash
# 查看当前关节位置
python3 move_joint.py --list

# 单关节：相对移动 +5 度
python3 move_joint.py --joint joint6 --delta 5 --deg

# 单关节：绝对移动到 -0.4 rad
python3 move_joint.py --joint 3 --to -0.4

# 多关节：同步相对运动
python3 move_joint.py --delta joint1:5,joint3:-10 --deg

# 多关节：绝对目标
python3 move_joint.py --to 1:0.2,4:-0.5

# 多关节：逐轴顺序运动
python3 move_joint.py --delta joint5:3,joint6:-3 --deg --sequential

# 只看命令，不发布
python3 move_joint.py --delta joint1:5,joint2:5 --deg --dry-run

# 关节未使能时先使能再运动
python3 move_joint.py --joint joint1 --delta 5 --deg --enable
```

### 主要参数

| 参数 | 说明 |
|---|---|
| `--joint` | 单关节模式，`joint1..joint7` 或 `1..7` |
| `--delta` | 相对量：配合 `--joint` 用单个数；多关节用 `joint:value` 列表 |
| `--to` | 绝对目标：格式同 `--delta` |
| `--deg` | 输入按角度解释，默认弧度 |
| `--sequential` | 多关节逐个运动 |
| `--max-step` | 每轴单次最大步长（弧度，默认 0.5） |
| `--force` | 绕过 `--max-step` |
| `--tolerance` | 到位容差（弧度，默认 0.02） |
| `--timeout` | 等待反馈与运动超时（秒，默认 15） |
| `--dry-run` | 只打印命令，不发布 |
| `--enable` | 运动前调用 `/enable_agx_arm` 使能全部关节 |
| `--keep-gate-open` | 运动后保持 `/control_enable` 打开 |
| `--no-gate` | 不操作控制门（驱动需已打开） |
| `--yes` | 跳过交互确认 |

### 退出码

| 码 | 含义 |
|---|---|
| 0 | 成功到位（或 `--list` / `--dry-run` 正常结束） |
| 1 | 用户取消 |
| 2 | 等待关节反馈超时 |
| 3 | 步长超过 `--max-step` |
| 4 | 控制门打开失败 |
| 5 | 运动超时未到位 |
| 6 | 目标关节未使能 |

## 二、MuJoCo 仿真 `nero_mujoco`

### 安装

```bash
cd nero_mujoco
python3 -m venv .venv
.venv/bin/pip install -r requirements.txt
```

### 启动查看器 / 控制面板

```bash
# 桌面关节控制面板（连接真实 NERO，CAN 接口 can0）
DISPLAY=:0 .venv/bin/python view_nero.py --panel --can can0

# 纯仿真面板（不连接实机，用模拟反馈）
DISPLAY=:0 .venv/bin/python view_nero.py --panel-demo

# 普通查看器（显示预设姿态）
DISPLAY=:0 .venv/bin/python view_nero.py

# 跟随真实 NERO 的 CAN 反馈
DISPLAY=:0 .venv/bin/python view_nero.py --follow --can can0

# 从 MuJoCo 关节拖动驱动真实机械臂
DISPLAY=:0 .venv/bin/python view_nero.py --drive --can can0

# 关节运动自检
DISPLAY=:0 .venv/bin/python view_nero.py --demo

# 抓取示例（三个方块放入篮子）
DISPLAY=:0 .venv/bin/python view_nero.py --grasp
```

面板中的“点动速度”滑杆用于调节单轴点动、多轴联动和返回起点的执行速度，范围 1–20°/秒，默认 1°/秒；高速时单个控制周期的目标增量限制为 0.5°，以保证运动平滑。运动过程中滑杆会暂时禁用，避免中途改速。单次步长可选 1、2、5、10、20°。

### 场景文件

| 文件 | 用途 |
|---|---|
| `scene.xml` | 默认场景（含桌面与方块） |
| `nero_with_gripper.xml` | NERO 本体 + 夹爪模型 |
| `scene_blocks.xml` | 方块场景 |
| `grasp_scene.xml` | 抓取任务场景 |

模型网格位于 `nero_mujoco/meshes/`（`visual/` OBJ、`collision/` STL、`textures/` 贴图）。

## 环境说明

- 实机侧通过 SocketCAN（默认 `can0`，1 Mbps）与 NERO 通信。
- MuJoCo 侧使用 `mujoco==3.17.0`、`numpy==2.2.6`（Python 3.10）。
- 实机运行前请确认 CAN 接口已激活、驱动已启动、关节已使能。
