# nero_sim_real

NERO 七轴机械臂关节控制脚本（Jetson 上位机 + `agx_arm_ctrl` ROS 2 驱动）。

`move_joint.py` 是原 `move_joint.py`（单关节）与 `move_joints.py`（多关节）的融合版本，一套脚本同时支持单关节与多关节运动。

## 功能

- 单关节相对/绝对运动
- 多关节同步运动（单条 `JointState` 消息）
- 多关节顺序运动（`--sequential`，每轴到位后再动下一轴）
- 角度制/弧度制输入
- 关节限位自动夹紧与最大步长保护（`--max-step` / `--force`）
- 使能状态与 `arm_status` 预检查（`--enable` 可自动使能）
- `/control_enable` 控制门自动打开/关闭（`--keep-gate-open` / `--no-gate`）
- 只读列表（`--list`）与干跑（`--dry-run`）

## 环境

- Ubuntu 22.04 (Jetson aarch64) / ROS 2 Humble
- `agx_arm_ctrl` 驱动已启动（`agx_arm_ctrl_single_node`）
- Python 依赖：`rclpy`、`diagnostic_msgs`、`sensor_msgs`、`std_srvs`

## 用法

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

## 主要参数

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

## 退出码

| 码 | 含义 |
|---|---|
| 0 | 成功到位（或 `--list` / `--dry-run` 正常结束） |
| 1 | 用户取消 |
| 2 | 等待关节反馈超时 |
| 3 | 步长超过 `--max-step` |
| 4 | 控制门打开失败 |
| 5 | 运动超时未到位 |
| 6 | 目标关节未使能 |
