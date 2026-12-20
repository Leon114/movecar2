# 物流搬运仿真开发约定

- `assets/` 存放赛道与塔吊的 MJCF/XML 模型、STL 网格和贴图。`scripts/` 存放验收与辅助脚本。`outputs/` 存放渲染图和调试日志。
- `sim/` 运行 MuJoCo 物理仿真和虚拟 STM32 TCP 服务端。模拟控制器按 `common/` 中定义的协议收发消息。
- `brain/` 负责上位机视觉识别、塔吊逆解、任务状态机及 TCP 客户端。严禁在 `brain/` 中直接或间接导入 `mujoco`，也不得直接访问 `sim/` 模块或仿真状态。`brain/` 与 `sim/` 的通信必须完全通过 `common/` 定义的 Socket 协议。
- `common/` 保存共享协议和物理参数。协议须统一消息格式、单位、响应及错误语义。虚拟和真实 STM32 必须实现同一份协议并使用同一端口，服务端 IP 由配置提供，使上位机从仿真切换到真机时只需修改 IP。

## 场地资产

- 修改 `common/arena_config.yaml` 后用 `scripts/generate_arena.py` 重生成 MJCF 和贴图。世界原点位于围栏内净区域中心的地板顶面。从 `cam_top` 看，+X 向右、+Y 向上，+Z 垂直向上。
- 机器人和塔吊的主 MJCF 可在根元素下 `<include file="arena_elements.xml"/>`（主文件在 `assets/` 时）。参考 `arena_robot_spawn` 和 `arena_tower_mount` 两个 site 的位置放置模型，并参考 `arena_world.xml` 配置物理和渲染选项。
- `sim/arena_rules.py` 提供转盘控制和校赛判分。每次 `mj_step` 前调用 `TurntableController.update()`，在第一批离盘后的停顿窗口调用 `refresh_second_batch()`。新一轮调用控制器的 `reset()`。裁判计分使用物料底面中心和自身 +Z 轴。
