# Codex 任务：接口规范所需的实机只读核对

> 来源：`docs/interfaces/` 接口规范第一轮（盘点 `inventory.md`、大纲与待确认项 `outline-and-open-items.md`）。
> 编写日期：2026-12-10。基线：VAC@deployed/body-watch@5057fbe、RDP@safety/integration@7a64608、YOLO（logeee）@main@d7b4c04。
> 目的：规范写作时有 10 余处只能靠代码推断、无法确认“现场实际在跑什么”。本任务只负责把这些事实**查出来、如实记下来**，不负责改任何东西。

## 定位说明

- 这是一份**纯事实核对**任务，不是开发任务。结论要能被规范直接引用（机器、时间、命令、原始输出摘要）。
- 查不到、没权限、命令不适用时，写“**未核对 + 原因**”，不要猜，也不要为了凑齐表格而调整查法。
- 各项之间互不阻塞，可以分批做。优先级见每项标题：**P0** 先做，**P1** 其次，**P2** 有空再做。

## 严格范围边界

**只做**：
- 只读的文件、进程、git、配置、日志检查；
- 对视觉服务做**只读配置类**请求（`GET /health`、`GET /config/model_router`）；
- 把结果整理成本文末尾的“回填格式”。

**不做**（任何一条都需要重新取得现场授权，**本任务未授权**）：
- 不启动、停止、重启任何进程或服务（包括 `arm_task_node`、`g1_guardian`、`g1_motion_core`、18081 视觉服务、web 控制台）；
- 不发任何运动指令；不发布 `/arm_control/task_command`；不调用 18084 `/adjust`；不碰 `rt/lowcmd`；不改网络/DDS 参数；
- 不 `PATCH /config/model_router`；不上传、不删除、不修改**任何**文件（含日志轮转、标定文件、部署目录里的 git 状态）；
- 不在部署目录里执行 `git checkout / pull / fetch / reset / stash`；查看 git 状态时用 `git --no-optional-locks …`；
- 不调用会触发拍照与推理的 `GET /xyz`、`POST /pose`（见 C-07，需单独授权）。

**脱敏**：部署模板里有硬编码凭据默认值（见 `docs/handoff/CODEX_HANDOFF_20261014_160603.md`）。命令行、环境变量、unit 文件里出现的密码、token、私钥、SSH 口令一律替换为 `***`，不要写进回填文件，也不要提交。

---

## C-01（P0）每台 Box 上到底部署的是哪棵树、怎么启动的

关联待确认项：Q2。

1. 找到 `arm_task_node` 正在运行的进程：记录**完整命令行**（脱敏后）、启动时间（`ps -o lstart`）、工作目录（`/proc/<pid>/cwd`）、所用 python/venv。
2. 在部署目录里（只读）：`git --no-optional-locks rev-parse HEAD`、`git branch --show-current`、`git --no-optional-locks status --short | head`。若不是 git 目录，则记录版本文件/部署清单（manifest）。
3. 与基线比对：以下文件的 `sha256sum`，并与 `vision_arm_control_refactor@deployed/body-watch@5057fbe` 的同名文件对比（可在开发机上取基线哈希），给出“相同/不同”：
   `node/arm_task_node.py`、`planning/pick_config.py`、`planning/transforms.py`、`planning/pick_planner.py`、`hal/vision_driver.py`、`execution/motion_executor.py`、`skills/pick_task.py`、`deploy/start_arm_task_node_refactor.sh`。
4. 记录这台 Box 是**怎么被拉起**的：systemd unit、`deploy/start_arm_task_node_refactor.sh`、手工命令、还是别的脚本？把实际生效的那个文件的路径与内容（脱敏）贴出来。
5. 该脚本里传的 `--ik-kinematics-mode`、`--tcp-calibration-path`、`--handeye-result-path` 在**部署目录的** `build_arg_parser()` 里是否存在（`grep -n` 即可）；若不存在，启动日志里有没有 “unrecognized/unknown arguments” 之类的提示。

## C-02（P0）手眼标定：现场实际在用哪个文件、什么格式、什么变换来源

关联待确认项：Q6、Q7、Q8。

1. 运行中的节点 `--transform-source` 实际值（命令行里没有就记“未传 = 默认 `urdf`”，并核对**部署目录里**的默认值，基线是 `planning/pick_config.py` `DEFAULT_TRANSFORM_SOURCE = "urdf"`）。
2. 若实际是 `handeye`：记录它读的文件**绝对路径**——区分两处来源：全局常量 `HANDEYE_RESULT_PATH`（基线值 `/home/robot/vision_arm_control_refactor/calib/handeye/20261112_164528_right/handeye_result_left.json`）与启动参数里的路径（若有）。该文件是否存在、`sha256sum`、修改时间。
3. 该文件的**格式**：是顶层 `T_cam2base`（扁平）、顶层 `left.T_cam2base`、还是平台命名 JSON 的 `result.left.T_cam2base`？只记录**键结构**和 `base_link`/`tip_link`/`method`/样本数/残差字段，不需要贴全部矩阵；矩阵只贴 `t_cam2base_m`。
4. 启动日志里有没有手眼/变换来源的打印（搜 `transform`、`handeye`、`T_cam2base`），贴出对应行。
5. 现场实际**谁产出、谁拷贝**手眼文件：是 robot-dev-platform 的标定页面产出后手工拷到 Box 吗？拷到了哪个目录？有无历史版本并存？
6. 对 `calib/handeye/` 下的所有 `*.json`：列文件名、修改时间、格式分类（扁平 / 命名 JSON）。

## C-03（P1）末端与 TCP

关联待确认项：Q9。

1. 实际 `--tip-link`（基线默认 `right_dex1_tool_link`）；现场末端是吸盘还是 Dex1？
2. 现场有没有 TCP 标定文件（robot-dev-platform 的 `calib/tcp/{name}.json` 格式）；运行中的节点有没有读取它（以部署目录代码为准，不要只看启动脚本）。
3. IK 实际使用的 TCP 偏置：基线 `suction_tcp_offset_local = zeros`；部署目录里是否一致。

## C-04（P1）URDF：运行中的节点实际加载哪一份

关联待确认项：Q10。

1. 运行中的节点加载的 URDF 路径（参数或默认值）、`sha256sum`。
2. 与以下哈希前 8 位比对并给出“匹配哪一份”：`80d39893`（VAC 根目录 `g1_d.urdf`）、`a2b90963`（`models/g1_dex1_1/g1_d.urdf`）、`ca41e0e4`（VAC master）、`7a58cbe8`（robot-dev-platform `robots/g1d/g1_d.urdf`）。
3. 同一台 Box 上 robot-dev-platform 实例用的是哪份（若运行）。
4. **不要判断哪份“对”**——升降关节参数（`LZ_ot_Joint` z 0.5275 vs 0.4603；`LZ_mt/LZ_it` 上限 0.21 vs 0.2141）与实机哪份一致，由负责人回答。

## C-05（P0）后端、核心、守护进程的实际状态

关联待确认项：Q11。

1. `arm_task_node` 实际 `--arm-backend`（`dds|guardian|core`，基线默认 `dds`）。
2. 机器上是否存在 `g1_guardian`、`g1_motion_core` 进程；`/run/g1-motion/` 下有无 `core.sock`、`estop.sock`；`ss -ltn` 里有无 18090（guardian）、18081（视觉）、18084（底盘微调）、web 控制台端口。
3. 若有 guardian/core：记录其命令行里的 setpoint 有效期、心跳相关参数（基线：guardian 客户端默认 100 ms，`g1_contracts.StreamSetpoint` 默认 200 ms，心跳 50/250 ms）。**只记录实际值，不改。**
4. 同一台机器上是否同时有**多个** lowcmd 写者（`arm_task_node --arm-backend dds`、robot-dev-platform、guardian）。只列事实，这是安全不变式 3（一机一写者）的现场证据。

## C-06（P0）18081 视觉服务：跑的哪套代码、模型路由、内参

关联待确认项：Q21、Q15、Q12。对每台视觉机各做一次。

1. 服务进程的命令行、工作目录；工作目录的 git remote 是 `logeee/YOLO_YAN_COORDINATION` 还是 `adrain-luo/YOLO_YAN_COORDINATION`；`HEAD`、分支名；是否有未提交改动（`--no-optional-locks`）。基线 `logeee/…@main@d7b4c04`。
2. `GET /health`、`GET /config/model_router`（只读）：记录 `schema_version`、`revision`、`default_model`、`label_routes`、`models[].classes`（id→label）、`labels` 个数。
3. 服务实际读取的运行时配置（基线 `config/cigarette_pose_runtime.json`）：记录 `updated_at`、`intrinsics`/`intrinsics_right`/`stereo.baseline_mm`（基线 60.36；VAC 的 `calib/handeye/stereo_calibration.yaml` 为 59.76，**哪个才是现场在用的**）、`object_sizes` 的**键列表**（20 个数字类名是否都有尺寸；没有的会走默认尺寸）。
4. 响应字段所需的时间同步事实：服务所在机与 Box 上 `chronyc tracking`（或 `timedatectl show-timesync`/PTP 状态）的输出摘要。

## C-07（P2，**需单独现场授权后才能做**）18081 实际响应字段采样

关联待确认项：Q12、Q13。

`GET /xyz`、`POST /pose` 会触发取图与推理，会刷新“最新结果/调试图”缓存，因此不属于上面的“只读配置类”请求。若负责人授权：
1. 对同一目标取 ≥5 次，保存**完整响应 JSON**（脱敏后）；
2. 重点核对这些字段是否出现、取值是否合理：顶层 `timestamp`（部署线 `vision_driver` 读它）、`frame`、`capture_timestamp_unix_s`、`capture_frame_id`、`timestamp_source`、`capture_timing_verified`、`frame_received_timestamp_unix_s`、`stereo_plane.available`、`coordinate_contract`；
3. 未获授权时，改查：现场已有的日志/保存的结果（`vision_result` 回显、`RESULT_CACHE` 持久化、arm 任务状态里的 `vision_result`），从中归纳同样的字段。

## C-08（P1）PICK 的“控制 + VLA”方案：代码与启动方式在哪里

关联：2026-12-10 用户确认“此前做过控制 + VLA 的方案、文档未更新，期望 PICK 可切换方案”。VAC@deployed/body-watch 与 SFY@main 里 grep `vla` 都是 0 命中，所以代码不在这两处。

1. 在 Box、开发机的用户目录与已知路径（YOLO 文档里出现过 `~/unifolm-world-model-action/robot_client_unitree_g1_full_20260509/`）下**只读搜索**：文件名/内容含 `vla`、`VLA`、`language_instruction`，以及 docx §9 里那几个 VLA 参数名：`action_horizon`、`exe_steps`、`observation_horizon`、`chunk_pause`、`control_freq`、`robot_type`、`base_url`、`output_dir`。
2. 找到后记录：仓库/分支/提交、入口脚本、它如何接收任务（订阅哪个话题、字段是什么）、如何向机器人下发动作（直接写 `rt/lowcmd`？还是经 `arm_task_node`/ArmPort/租约？）、是否仍可运行（**只看，不运行**）。
3. 特别记录：它与 `arm_task_node` 是否曾同时作为 lowcmd 写者出现过（安全不变式 3）。

## C-09（P1）作业平台实际发来什么

关联待确认项：Q3、Q5（外部接口冻结字段）。

1. 在现场日志、web 控制台日志、节点标准输出里，找最近的 `/arm_control/task_command` 内容：实际出现过哪些字段、哪些 `phase`、哪些 `target_object` 取值（有没有数字类名？有没有 `vision{…}`、`params{…}`、`arm_side`？）。
2. 同样找 `/arm_control/task_status`：消费方（作业平台）读了哪些字段（若能从平台侧日志/代码看出）；`exec_status` 里实际出现过哪些值。
3. **不要**为此订阅话题或发布话题（`ros2 topic echo` 也不要）；只查已有日志。

## C-10（P2）时间同步与时钟

关联待确认项：Q12。记录 Box、视觉机、机器人本体上的 chrony/PTP 配置与当前偏差摘要，并说明现场是否使用统一时间源。

---

## 报告要求

- 每项给出：**机器（主机名或编号）｜日期时间｜命令｜原始输出摘要（脱敏）｜结论一行**。
- 结论只能是三类之一：**已核对（附证据）**、**与基线不同（附差异）**、**未核对（附原因）**。
- 不要写“推测”“应该是”；如果只能推测，就写“未核对”。
- 回填位置：`docs/interfaces/onbox-findings/YYYYMMDD_<机器>.md`（每台机器一份），并在文件头写明采集人、采集方式（只读）、所用基线提交。
- 任务完成的判据：C-01、C-02、C-05、C-06 这四个 P0 项每台机器都有“已核对/与基线不同/未核对（附原因）”之一，其余项尽力而为。
