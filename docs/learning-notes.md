# grove-g1 学习记录

> 2026-11-12 部署与验证笔记。环境：Ubuntu 22.04 宿主机 + Docker 开发容器 `ros_dev_jazzy`（ROS 2 Jazzy，host 网络 + X11 + NVIDIA GPU）。
> 本文覆盖：系统架构、导航/记忆/感知/操作/对话大脑各子系统、三套演示的验证记录、完整启动命令、踩坑记录。

## 1. 项目是什么

`grove-g1` 是给 Unitree G1 人形机器人写的 ROS 2 Jazzy 全栈自主系统，仿真优先（sim-first）：先在 `unitree_mujoco` 里把行走策略、导航、操作、语义世界模型、对话 Agent 全部验证，再往真机迁移。源码在 `workspace/src/` 下共 19 个包。

### 分层架构（自下而上）

```
unitree_mujoco 仿真（G1 动力学 + 传感器模拟）
  └─ g1_controllers + g1_locomotion   学习行走策略，ros2_control 速度指令
  └─ g1_sensor_relay                  相机/雷达/物体位姿中继
  └─ fast_lio_humanoid + g1_state_estimation   LiDAR 惯性里程计 → TF
  └─ g1_navigation                    Nav2：AMCL 定位、costmap、keepout、路线图
  └─ g1_moveit_config + g1_manipulation + g1_hand_interface   MoveIt 双臂 + Dex3 手
  └─ g1_perception + canopy_perception（在 canopy/ 子模块）   检测器/分割器
  └─ canopy                           语义世界模型（房间分割 + 物体跟踪）= 记忆
  └─ g1_orchestration                 BehaviorTree.CPP 任务编排 + nervros_executor
  └─ nervros                          Rust 写的对话大脑（46 个工具，模型无关）
```

`docker-compose.yml`：`ros_dev_jazzy` 开发容器，`network_mode: host`（DDS 直通）、挂 `/tmp/.X11-unix`（GUI 转发）、`./data` → `/root/data`、GPU 直通。

## 2. 导航（g1_navigation + Nav2）

- **模式**：`mode:=mapping` 建图（SLAM）或 `mode:=localization` 定位（AMCL 加载已有地图）。导航演示用的存档地图。
- **组件**：`nav2_controller/planner/behaviors/bt_navigator/route_server/collision_monitor` + 三个 lifecycle manager（navigation/route/filters）。
- **keepout**：`keepout:=true` 加载禁入区掩码（`/keepout_filter_mask`），模拟禁行区域。
- **路线图**：`route_graph_<world>.geojson`，按世界提供拓扑路线。
- **验证记录**：导航演示发目标 `(2.5,-2.5)`，实测到达 `(2.26,-2.31)`，AMCL 定位正常。
- **RViz**：`g1_navigation.rviz`——地图、代价地图、全局路径、机器人 TF。

## 3. 记忆（canopy 语义世界模型）

canopy 是这个项目的"记忆层"，不是简单存地图：

- **世界存档**：`data/worlds/<name>/`——`map.yaml/pgm` 占用栅格、`world.yaml` 房间分割（R1 客厅/R3 卧室/R4 办公室/R7 书房…）、`objects.bin` 已识别物体（O27/O46/O244/mug_4…带描述和坐标）、`coverage.bin` 探索覆盖率、`semantic_map.png`。
- **在线构建**：`world_model.launch.py` 起 `canopy` 节点 + 双检测器（头/胸相机）+ `segmenter`。订阅 depth/color/instance_masks/odom/点云，把检测到的物体投影进世界坐标并跟踪（产生 `merged`/`moved` 事件——物体被挪动它知道）。
- **查询接口**：`/canopy/find_objects` 服务——按 id/label/名字模糊查，返回房间 + 坐标 + 置信度。验证：查 `dustbin` 返回 R1 `(0.40,5.72)` conf=1.0；实际跑出 3 个垃圾桶（R1/R4/R7）。
- **编辑**：`edit_world`/`world_edits`/`tag_place`/`forget_place`/`remember_finding`——agent 可以增删改世界模型（比如给地点起名、记住新发现）。
- **NervROS 侧记忆工具**：`memory`、`recall`、`find_objects`、`review_world`——对话大脑读写同一个世界模型。
- **RViz**：`world_model.rviz`——房间着色 + 物体标注。

## 4. 感知

- **相机**：`cameras:=head,chest`——`/camera/...`（头）和 `/chest_camera/...`（胸）两路 color/depth/camera_info。
- **检测器**：`detector:=mock` 用仿真 ground-truth 物体位姿做"完美检测"（`g1_sensor_relay/object_poses` → instance_masks）；真机换 SAM 3.1（`detector:=sam31`）。`phrases:='mug_4=red mug,tray_1=wooden tray'` 给 mock 物体起别名。
- **segmenter**：把检测掩码投成 3D 段供 canopy 建物体。
- **LiDAR**：`livox_ros_driver2` + `/livox/lidar` 点云（fast_lio 里程计 + canopy 建图都吃它）。
- **关键概念**：**检测器名字（mug_4）≠ 世界模型 ID（O27）**。世界模型不知道检测器叫法——`find_objects` 查 O 系列 ID；`PickObject.object_id` 必须写检测器名（校验器会打回："must be one of: mug_4"）。这是故意的：让 agent 分清"地图记忆"和"此刻看到的"。

## 5. 操作（MoveIt + executor）

- **双臂 + 手**：`moveit:=true manipulation:=true` 起 `move_group`；`activate_arm:=true` 延迟激活手臂控制器（`arm_trajectory_controller` + 左右 Dex3 手）。
- **技能**：PickObject / PlaceInto / GoToPlace / FindInView / MoveHand / ArmTo 等，由 `nervros_executor` 用 BehaviorTree.CPP 编排执行。
- **`arg_choices`**：演示预置参数填充——`PickObject.object_id=mug_4;phrase=red mug;PlaceInto.container_id=tray_1;phrase=wooden tray`，把"红杯子"翻译成 mock 检测器 ID。
- **校验器（plan check）**：`run_mission` 提交的计划先做参数校验，错一步全打回并给出修复说明（"`object_id` must be one of: mug_4; PickObject needs `arm`"），agent 有 4 次重试——自纠错闭环。
- **监视**：`nervros_watchdog` 跟 executor 一起跑，NervROS 失联时取消它发出的运动目标（`/nervros/open_goals`）。
- **RViz**：`g1_moveit.rviz`——MoveIt MotionPlanning 面板，看规划轨迹。

## 6. 对话大脑（nervros）

Rust workspace（`workspace/src/nervros/`）：`nervros-core`（模型/工具/策略）+ `nervros-cli`（终端 REPL）+ `nervros-gui`（app 界面）。r2r 做 ROS 2 绑定。

- **模型无关**：`models.toml` 声明 provider（本地 llama.cpp OpenAI API / Gemini / OpenRouter / Anthropic）+ 角色链（routine/plan/vision_check/watch/segment…按顺序 fallback）。**没 key 的 provider 自动跳过**——本次全程只用本地 `qwen3.5-9b`。
- **本地 LLM**：`local-llm.sh` 起 llama.cpp 容器跑 `unsloth/Qwen3.5-9B-GGUF`（Q4_K_M + mmproj-F16 视觉投影，32k ctx，q8_0 KV），`127.0.0.1:8081/v1`。模型先 `hf download` 到 `~/.cache/huggingface`。
- **46 个工具**：导航（goal/nav_status）、操作（run_mission/arm_status）、感知（look/scene/watch）、世界模型（find_objects/edit_world/tag_place）、ROS 直通（topic_sample/service_call/param_set/ros_graph/tf）、技能（teach_skill/skill）、调度（schedule/when）、诊断（health_check/why/log_tail）…
- **策略**：`autonomy="supervised"` + `start_armed=false`——未武装只能看和答；`/arm` 后每个危险动作弹 `? approve #N`，60 秒内 `/yes N` 放行，超时自动拒绝。策略规则还能按工具/参数 deny（比如禁直调 `/nervros_executor/*` 服务绕过计划检查）。
- **transport**：profile 写死 `udp`——容器/宿主机跨用户跑 DDS 时 FastDDS 共享内存静默失败，必须 `NERVROS_UDP_ONLY=1`（`ros-env.sh` 导出 `FASTDDS_BUILTIN_TRANSPORTS=UDPv4`）。
- **会话日志**：`~/.local/state/nervros/logs/session-*.ndjson`——全部工具调用和事件。

## 7. 演示验证记录（本机实测）

| 演示 | 命令 | 结果 |
|---|---|---|
| navigation | `scripts/demos/navigation-and-moveit.sh sim` | Nav2+AMCL 定位正常，到达目标 (2.26,-2.31) ≈ (2.5,-2.5) |
| world-model | `scripts/demos/world-model.sh mock` | 公寓仿真+BT 探索，canopy 记录餐桌/椅/碗/灶台/冰箱等，`find_objects(dustbin)` → R1 (0.40,5.72) |
| nervros chat | 见下节启动命令 | `find_objects` 问答 ✓、`/arm`+审批流 ✓、`run_mission` GoToPlace(R3) ✓、校验器自纠错 ✓。本地 Qwen 无 API key 全程可用 |

## 8. 完整启动命令（复现 nervros chat 演示）

```bash
cd /home/pc/grove-g1

# 0. 前提：开发容器在跑
sg docker -c "docker ps --format '{{.Names}}'"   # 应有 ros_dev_jazzy；没有则 ./scripts/manage.sh start + build

# 1. 存档世界（只需一次）：canopy 自带 apartment → nervros-apartment
sg docker -c "./scripts/manage.sh exec bash -c \
  'cp -r /root/workspace/src/canopy/canopy/doc/apartment /root/data/worlds/nervros-apartment'"

# 2. 模型（只需一次）：~7GB 下载到 HF 缓存
export https_proxy=http://127.0.0.1:7890 http_proxy=http://127.0.0.1:7890
~/.local/bin/uvx --from huggingface_hub hf download unsloth/Qwen3.5-9B-GGUF \
  Qwen3.5-9B-Q4_K_M.gguf mmproj-F16.gguf \
  --revision 3885219b6810b007914f3a7950a8d1b469d598a5

# 3. 仿真栈（容器内，三个后台 launch）
sg docker -c "./scripts/manage.sh exec bash -c 'ros2 launch g1_bringup bringup.launch.py \
  mode:=localization nav:=true keepout:=true world:=apartment \
  map:=/root/data/worlds/nervros-apartment/map.yaml headless:=true rviz:=false \
  cameras:=head,chest moveit:=true manipulation:=true perception:=true detector:=mock \
  activate_arm:=true activate_arm_delay_s:=8.0 \
  phrases:=\"mug_4=red mug,tray_1=wooden tray\"'" &

sg docker -c "./scripts/manage.sh exec bash -c 'ros2 launch g1_bringup world_model.launch.py \
  rviz:=false detector:=mock cameras:=head,chest segmenter:=true \
  world_dir:=/root/data/worlds/nervros-apartment'" &

# executor 会自己等 Nav2+手臂就绪（wait_for_nav2 && wait_for_arm）
sg docker -c "./scripts/manage.sh exec bash -c 'wait_for_nav2 && wait_for_arm && \
  ros2 launch g1_orchestration nervros_executor.launch.py hands_empty_on_attach:=true \
  learned_skills_dir:=/root/data/skills/g1 \
  arg_choices:=\"PickObject.object_id=mug_4;PickObject.phrase=red mug;\
PlaceInto.container_id=tray_1;PlaceInto.phrase=wooden tray;FindInView.phrase=mug|tray\"'" &

# 4. 本地 LLM（宿主机起容器，等 /health 返回 ok）
sg docker -c "workspace/src/nervros/scripts/local-llm.sh start"
curl -sf http://127.0.0.1:8081/health

# 5. 可视化窗口（chat 变体默认不开，手动补三个）
sg docker -c "./scripts/manage.sh exec bash -c 'rviz2 -d \
  /root/workspace/install/g1_navigation/share/g1_navigation/config/g1_navigation.rviz'" &
sg docker -c "./scripts/manage.sh exec bash -c 'rviz2 -d \
  /root/workspace/install/g1_bringup/share/g1_bringup/config/world_model.rviz'" &
sg docker -c "./scripts/manage.sh exec bash -c \
  'ros2 launch g1_moveit_config moveit_rviz.launch.py'" &

# 6. 聊天窗口（本项目已持久化：scripts/nervros-chat.sh）
x-terminal-emulator -e /home/pc/grove-g1/scripts/nervros-chat.sh
```

### 一键启动（本机封装：scripts/nervros-demo.sh）

```bash
sg docker -c "scripts/nervros-demo.sh"      # 栈+LLM+3个RViz窗+GUI（GUI 不可用自动回退 CLI）
sg docker -c "scripts/nervros-demo.sh cli"  # 同上但用终端聊天
sg docker -c "scripts/nervros-demo.sh stop" # 停栈+LLM
```

### GUI 变体（nervros-gui，替代终端聊天）

`cargo build -p nervros-gui` 在容器内可编（rerun/egui 纯 Rust，~700 crate 首编约 15–20 min）。
二进制 `/root/.cache/nervros/target/debug/nervros-gui`，带 Arm 按钮、审批弹窗、任务跟踪。
**容器缺 Vulkan ICD**：wgpu 报 `vkCreateInstance: Found no drivers`——compose 虽声明
`capabilities: [gpu,compute,utility,graphics]` 但 NVIDIA ICD 没挂进来；装
`mesa-vulkan-drivers`（提供 `lvp_icd.json` lavapipe 软件渲染）即可开窗。

### 中文化（本机定制，2 处）

- **机器人回复语言**：`config/nervros/apartment.md` 顶部加了
  `ALWAYS reply to the operator in Simplified Chinese`——GUI 和 CLI 共用同一 persona，
  改一处全部生效，新会话生效（老会话要重启）。
- **GUI 中文渲染**：egui 内置字体无 CJK 字形，不改就是方块。容器装 `fonts-noto-cjk`，
  `apps/nervros-gui/src/app.rs` 的 `Gui::start` 里 `add_font` 注册了
  `NotoSansCJK-Regular.ttc`（Sans SC=index 2、Sans Mono SC=index 7，Lowest 优先级兜底）。
  需 `cargo build -p nervros-gui` 重编生效。
- **未做**：GUI 按钮/标签等 UI 英文文案硬编码在源码各处（约百处字符串），全量汉化
  是大改且偏离上游，暂保留英文界面。

`scripts/nervros-chat.sh` 内部：`sg docker` 补 docker 组 → `manage.sh exec` 进容器 → 环境变量 `NERVROS_UDP_ONLY=1 NERVROS_EXTRA_IDL_PACKAGES=g1_msgs;canopy_msgs ROS_DOMAIN_ID=1` → `source scripts/ros-env.sh` → `cargo run -p nervros-cli -- --profile .../nervros.toml chat`。

### 停止

```bash
sg docker -c "./scripts/demos/nervros.sh stop"                    # 停 ROS 栈（含 RViz）
sg docker -c "workspace/src/nervros/scripts/local-llm.sh stop"    # 停 LLM 容器
```

### 聊天窗口常用命令

| 输入 | 作用 |
|---|---|
| `/arm` `/disarm` | 武装/解除（不武装只能聊不能动） |
| `/yes N` `/no N` | 批准/拒绝第 N 个动作（60 秒超时） |
| `/stop` | 急停当前动作 |
| `where is the dustbin?` | 世界模型查询 |
| `what do you see?` | 相机画面描述 |
| `go to the bedroom` | 导航任务（先计划→审批→执行） |
| `pick up the red mug` | 抓取任务链（object_id 用 mug_4） |
| `teach me a skill ...` | 教新技能存 `learned_skills_dir` |

## 9. 踩坑记录

- **`sg docker -c`**：本机用户加入了 docker 组但登录会话没刷新，`manage.sh`/`docker` 都要 `sg docker -c` 包装（不用重登录）。
- **`data/` 目录 root 所有**：容器以 root 写入挂载卷，宿主机直接 `cp` 没权限——在容器里复制，或 `sudo`。
- **`NERVROS_UDP_ONLY=1` 必须**：哪怕容器内跑 nervros 也一样——profile `transport="udp"` 启动时校验环境变量，没设直接报错退出。
- **审批要斜杠**：`yes 1` 被当聊天文本；必须 `/yes 1`，60 秒超时不答自动拒绝。
- **检测器名 vs 世界模型 ID**：`PickObject.object_id` 用 `mug_4`（检测器名），用 `O27` 会被校验器打回；`find_objects` 只查 O 系列。
- **后台 launch 的"已停止"**：bash 作业控制噪音，进程实际活着，用 `ps`/`ros2 node list` 验证别信 `[1]+ 已停止`。
- **nervros-cli 不吃 SIGTERM**：关窗/退出后残留孤儿进程，需 `kill -9`；重开前检查避免双实例同图。
- **模型角色 fallback**：无 key 的 provider 只打 WARN 不影响启动，`qwen3.5-9b-local` 在 routine/vision_check/summarise 链第二顺位兜底；`plan` 链首位是 Sonnet——两轮失败计划后才会用到，纯本地时由 Qwen 顶上。
- **Rust 工具链在容器里**：`/root/.cargo` + `/root/.rustup`（1.97.1），编译缓存在 `/root/.cache/nervros/target`（3.6GB）——容器删了就得重装重编（~8.5 分钟）。
- **r2r 代码生成吃构建期 ament 路径**：`IDL_PACKAGE_FILTER` 是白名单，但类型要从 ament 索引里的 `.idl` 生成——**编译任何 nervros crate 前必须先 `source /root/workspace/install/setup.bash`** 再 `source scripts/ros-env.sh`。少了它，自定义包（`g1_msgs`/`canopy_msgs`/`nervros_interfaces`）生成 40 行的 stub 注册表，运行时全报 `unknown interface type`、GUI 显示 Executor offline；且 r2r 按哈希缓存生成物，之后带对 env 也复用坏缓存。修复：`cargo clean -p r2r -p r2r_msg_gen -p r2r_actions -p r2r_common -p r2r_rcl -p r2r_macros`（清 1.6GB）+ 完整 env 重编（~2.5min）。`nervros-chat.sh`/`nervros-demo.sh` 均已补 `install/setup.bash`。

## 10. 关键路径速查

| 位置 | 内容 |
|---|---|
| `workspace/src/nervros/` | 对话大脑源码（Rust，r2r 绑 ROS2） |
| `workspace/src/g1_bringup/config/nervros/` | nervros.toml 策略 + models.toml 模型链 + persona/skills |
| `data/worlds/nervros-apartment/` | 存档世界（地图+房间+物体） |
| 容器 `/root/.cache/nervros/target/debug/nervros-cli` | 编译好的 CLI 二进制 |
| 容器 `/root/.local/state/nervros/logs/` | 会话日志 ndjson |
| `~/.cache/huggingface/` | Qwen3.5-9B GGUF + mmproj（~7GB） |
| `scripts/demos/nervros.sh` | 官方演示脚本（app/chat/explore/map/fetch/stop） |
| `docs/guides/` | 各演示官方文档 |
| `workspace/src/nervros/docs/` | nervros guide/models/profile/executor 文档 |
| `workspace/src/canopy/canopy/doc/` | canopy README + apartment 存档模板 |
