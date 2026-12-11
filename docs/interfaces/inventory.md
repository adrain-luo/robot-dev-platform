# 接口规范 · 盘点（inventory）

> 状态：**草稿，待用户确认后再写正文**。本文只记录证据（文件、行号、仓库@分支），不做设计结论。
> 基线日期：2026-12-09；2026-12-10 并入 Codex 的现场只读核对（§12）。读取方式：只读 clone + git worktree；我自己没有 SSH 到 Box，现场事实**全部来自 Codex 回填文件**（`onbox-findings/`），并由我用仓库内容做了交叉验证（§12 逐条标明哪些是 Codex 报告、哪些是我验证）。
> **重要**：§1–§11 描述的是 `deployed/body-watch@5057fbe`（开发线/目标）；**现场 Box 实际运行的是 `base/deployed-d6a5522@fd7c511`（2026-12-04 的旧版，没有技能层、没有 `--arm-backend`）**，见 §12.2。凡写“Box 上实际…未核对”之处，以 §12 为准。
> 本轮没有启动任何机器人进程、没有碰硬件、没有改任何 `src/` `tests/`。我仅在本机跑过两类**离线**计算：手眼 JSON 加载器对两份 JSON 的读取、URDF 前向运动学差值（见 §9）。

## 0. 缩写与基线

| 缩写 | 仓库 | 本文使用的分支@提交 |
|---|---|---|
| VAC | `adrain-luo/vision_arm_control_refactor` | `deployed/body-watch@5057fbe`（2026-12-08，开发线/目标；**不是现场实际版本**）；**现场实际版本 `base/deployed-d6a5522@fd7c511`**（2026-12-04，见 §12.2）；对照 `deployed/avoidance-detour@0d10418`、`deployed/avoidance-gate@07dbea9`、`docs/claude-md@123dd6e`、`master@7502c9c` |
| RDP | `adrain-luo/robot-dev-platform` | `safety/integration@7a64608`（2026-12-04，契约 1.3）；`main@e1e6657`（2026-11-30，同事基线） |
| YOLO | `logeee/YOLO_YAN_COORDINATION` | `main@d7b4c04`（2026-11-16）；对照 `debug@c2c51ac`、`YOLO_Twoeyes@7dc107c` |
| SFY | `suction-free-yaw-ik-pick-place` | `main@a97801f`（2026-06-25）；仅用于 docx 与历史对照 |

**基线说明（需你确认，见待确认项 Q21）**：你列出的 `adrain-luo/YOLO_YAN_COORDINATION@main` 是 2026-07-08 的旧 fork（`13adf12`），没有 `docs/model-router-api.md`，也没有 `integrations/early_plan_timing/`。本文以上游 `logeee/YOLO_YAN_COORDINATION@main` 为准。`logeee/YOLO_Twoeyes` 作为独立仓库不可访问，但上游里有一个名为 `YOLO_Twoeyes` 的**分支**，我读的是这个分支。

**本轮未读的分支**（只记录存在）：VAC 的 `active-tool`、`cmd-monitor`、`core-loop`、`drift-watch`、`end-effector-switch`、`phase0-gaps`、`feat/*`、`base/deployed-d6a5522`；RDP 的 11 个分支里除 `main` 与 `safety/integration` 外只做了 grep（见 §2.3）；SFY 的 `codex/*`。

---

## 1. 外部手臂任务接口（范围 A）

### 1.1 文档契约（SFY docx `手臂控制模块任务接口 API 文档.docx`）

已用 pandoc 转成 `/home/claude/work/arm_api_docx_raw.md`（234 行），正文转录放到 `external-arm-task-api.md`。要点：

- 话题（ROS1 写法 `rostopic pub`）：`/arm_control/task_command` 入、`/arm_control/task_status` 出，类型 `std_msgs/String`，内容 JSON。
- 命令字段（§4 表）：`task_id`（必填）、`phase`（必填，`RESET|PICK|PLACE`）、`language_instruction`（PICK 必填，表中说明为「给 VLA 的自然语言任务指令」，括号里写“香烟名”）。
- phase 表：PICK =「调用 VLA 推理执行脚本」，PLACE =「调用固定放置动作」，RESET =「执行复位动作」。
- 状态字段（§4 表）：`task_id`、`phase`、`exec_status`(int)、`status_text`、`timestamp`(float, Unix)。**表中没有 `message`**，但 §7 回显示例里有 `"message":"pickup process started"`。
- `exec_status`：0 NOT_STARTED、1 RUNNING、2 DONE、3 FAILED、4 REJECTED。
- 示例：PICK 的 `language_instruction` 用 `"XiongMao"`；PLACE 用 `"place cigarette"`；RESET 为空。
- 约定（§9）：`task_id` 由作业平台生成并原样回显；`language_instruction` 仅承载 VLA 语义；首版不暴露 `robot_type/base_url/action_horizon/exe_steps/observation_horizon/output_dir/control_freq/chunk_pause`。
- 转 Markdown 时注意：§6 的 `rostopic pub` 示例里的反斜杠转义引号，pandoc 转换后丢失，需对照 docx 原始 XML 还原（我已用 XML 抽取核对过第一条：`"data: '{\"task_id\":\"task_0001\",\"phase\":\"PICK\",\"language_instruction\":\"XiongMao\"}'"`）。

### 1.2 SFY@main 的实现

- `scripts/arm_task_node.py`：读取 `language_instruction` L349；PICK 缺失时拒绝 L357（`TaskRequest(task_id, phase, language_instruction, params, raw)` L359）；**`yolo_label = request.language_instruction.strip()` L498 —— 即在 SFY@main 里这个字段本来就是 YOLO label，不是 VLA 自然语言指令**。`README_zh.md` L240「代码支持按 `language_instruction` 选择 YOLO label」、L652「根据 language_instruction 选择 YOLO label」。
- 对 VAC@deployed/body-watch 与 SFY@main 两棵树 grep `\bvla\b`：**0 命中**，即这两个仓库里都没有 VLA 执行代码；docx 里“PICK = 调用 VLA 推理执行脚本”在 SFY@main 也没有对应实现。
- `README.md` L79 有命令示例。

### 1.3 VAC@deployed/body-watch 的实现（`node/arm_task_node.py`，1075 行）

| 项 | 证据 |
|---|---|
| 话题 | L43-44（`/arm_control/task_command`、`/arm_control/task_status`）；状态发布 `String` depth 20 L288，命令订阅 depth 10 L289 |
| 支持的 phase | PICK 族 `{PICK, SUCTION_PICK, CIGARETTE_PICK}` L45；释放族 `{PLACE, RELEASE, PUT_DOWN}` L46；恢复族 `{RESET, RECOVER}` L47；急停族 `{E_STOP, ESTOP, PAUSE_CONTROL}` L48；`{RESUME_HOME}` L49 |
| 状态码 | 0–4 同 docx，L53-57 |
| 请求解析 | `parse_request` L414-484：读 `task_id`、`phase` 或 `task_type`、**`target_object`**、`params`（必须是 JSON 对象）、`arm_side`（缺省 RIGHT；`LEFT/RIGHT` 大小写不敏感；显式 null 与非字符串拒绝）、`target_height_m`（也可放 `params.target_height_m`，须有限数）、`vision{model_mode(auto|manual), yolo_model, expected_model_id}`（也接受同名平铺键）。PICK 缺 `target_object` 时：若 `params` 含 `DIRECT_TARGET_PARAM_KEYS`（如 `target_torso`/`mock_torso`）则把 `target_object` 记为 `"debug_direct_target"` 并跳过视觉，否则 `ValueError` → REJECTED/`INVALID_REQUEST` |
| `language_instruction` | **在 VAC@deployed/body-watch 和 VAC@base/deployed-d6a5522(fd7c511) 的 `*.py` 里 grep 都是零命中**（2026-12-10 复核）→ 现行节点会忽略这个字段；`strategy` 同理尚不存在（见 outline Q24） |
| 状态输出 | `json_status` L119-139：`task_id, phase, arm_side, exec_status, status_text, stage, error_code, error_message, message(=error_message), timestamp=time.time()`；按需附加 `vision_request`、`vision_result`、`foreign_lowcmd_writer`、`lowstate_stale` |
| 错误码（节点层） | `INVALID_REQUEST`（task_id 为 `"UNKNOWN"`）L362；`UNSUPPORTED_TASK` L370；`CONTROL_PAUSED` L378；`LOWSTATE_STALE` L389；`BUSY` L401/406；`CONTROL_FAILED` L536；`CANCELED` L682；`SUCTION_STATE_AMBIGUOUS` L690；`INTERNAL_ERROR` L701 |
| 技能层错误码（`TaskError(stage, code)`） | `PLAN_AXIS_LINE/AXIS_LINE_PLANNING_FAILED`、`EXECUTION/EXECUTION_FAILED`、`PREPARE_ADJUST/EXECUTION_FAILED`、`PREPARE_ADJUST/SUCTION_FAILED`、`READ_POSE/POSE_READ_FAILED`、`SOLVE_IK/IK_FAILED`、`POSE_ADJUST/ADJUST_FAILED`、`SUCTION_PREFLIGHT/SUCTION_HEALTH_FAILED`、`HEIGHT_ADJUST/HEIGHT_ADJUST_FAILED`（grep `TaskError(` 汇总，行号见各文件） |
| 执行器错误码（stage `COLLISION_CHECK`） | `COLLISION_PREDICTED` L67、`DETOUR_NOT_FOUND` L74、`PATH_BLOCKED_DURING_MOVE` L82、`BODY_WATCH_FAILED` L89、`COLLISION_CHECK_FAILED` L141（`execution/motion_executor.py`） |
| `report(stage)` 出现过的 stage 字符串 | `AXIS_LINE_DIAGNOSE_DONE, DRY_RUN_RELEASE, HEIGHT_ADJUST, HEIGHT_ADJUST_DONE, HEIGHT_ADJUST_SKIPPED, HEIGHT_ADJUST_WARN, POSE_ADJUST, POSE_ADJUST_DONE, POSE_ADJUST_SKIPPED, PREPARE_ADJUST, READ_POSE, READ_POSE_SKIPPED_DIRECT_TARGET, SOLVE_IK, SUCTION_PREFLIGHT, USE_DIRECT_TARGET, VALIDATE_POSE`（grep `report("…")`，不含动态拼接的 stage） |
| E-STOP 流程 | L521-526：保持 + 状态 DONE、stage `CONTROL_PAUSED`；`--arm-backend guardian/core` 时同时锁存 E-STOP |
| 自动恢复不清 E-STOP | `run_recover(auto=True)` → `_reacquire_guardian("recover", clear_estop=not auto)` L559-560、L611-616；`run_recover(reset_request, auto=True)` L733 |
| `STATUS_NOT_STARTED` | 只在 L53 定义，`publish_status` 的调用点只有 RUNNING（L520）/ DONE / FAILED / REJECTED（如 L362/370/526/531），没有任何地方发 0（grep）；REJECTED 的 stage 字面量是 `"REJECTED"` |

### 1.4 与 docx 的差异线索（不一致清单素材，只记录）

1. 通信栈：docx 示例用 `rostopic`（ROS1）；VAC 是 ROS2。
2. 命令字段：docx `language_instruction`；VAC `target_object`（SFY@main 是 `language_instruction`，但取值就是 YOLO label，见 §1.2）。**2026-12-10 用户确认：现用字段是 `target_object`，`language_instruction` 已省略。**
3. 状态字段：docx 表无 `message` 但示例有；VAC 额外输出 `stage, error_code, error_message, arm_side, …`。
4. docx 的 PICK 是 VLA 脚本；VAC 是 视觉 + IK（`skills/pick_task.py`）；SFY@main 也是视觉路线。**2026-12-10 用户确认：此前做过“控制 + VLA”的方案，文档没更新；期望 PICK 做成可切换的路径/方案。** 两棵树里都没有 VLA 代码（§1.2），VLA 方案的代码位置交 Codex 查（任务 C-09）。
5. `language_instruction` 取值混杂：示例里是名字（`XiongMao`/`Xizi_Liqun`）；YOLO 20 类模型的类名是数字串（见 §2.1）。
6. `NOT_STARTED(0)` 在 docx 里是流程第一步，VAC 不发。
7. phase 集合：VAC 比 docx 多 `RESUME_HOME/E_STOP/ESTOP/PAUSE_CONTROL/RELEASE/PUT_DOWN/SUCTION_PICK/CIGARETTE_PICK/RECOVER`。
8. `task_id` 非法时 VAC 回 `"UNKNOWN"`，docx 约定“原样回显”。

### 1.5 一致性测试基线候选

`tests/test_arm_side_interface.py`（VAC@deployed/body-watch，240 行，已读）：用 `sys.modules` **桩模块**（numpy、`execution.*`、`hal.*`、`skills.pick_task`、`planning.*` 等）在不装 rclpy/numpy 的情况下导入 `node.arm_task_node`，再用 `ArmTaskNode.__new__(ArmTaskNode)` 直接调 `parse_request`，并断言 `json_status(...)` 输出的 `arm_side`、`vision_request/vision_result`；覆盖 `arm_side` 取值/大小写/非法值、旧 JSON 兼容、`vision` 嵌套与平铺别名、`manual` 模式需 `yolo_model`、既有 phase 仍可解析。它的 PICK 示例命令是 `{"task_id":"task_0001","phase":"PICK","target_object":"XiongMao"}`。→ `conformance/` 草稿可直接沿用这套“桩 + `parse_request` + `json_status`”的做法，不需要 ROS2 环境。`web_console/` 的命令同样使用 `target_object`。

### 1.6 `target_height_m` 会驱动升降立柱（VAC@fd7c511，用户贴的 PICK 载荷里有这个字段）

- `parse_request` 读 `target_height_m`（顶层，或 `params.target_height_m`；必须有限数，L337-345）。`run_pick` 里 `_height_adjust_before_pose_adjust(request)` **无条件调用**（`node/arm_task_node.py` L556），它在 `target_height_m is None` 时跳过（L803-810），否则调用 `HeightDriver.adjust_from_pick_height`（L817）。现场启动命令里的 `--skip-base-adjust` 只影响其后的 base adjust（L557），**不跳过高度调整**。
- `hal/height_driver.py`：读 `http://127.0.0.1:28087/api/lift_height`（`DEFAULT_LIFT_HEIGHT_STATUS_URL` L25；要求 `offset_valid`，取 `hispeed_y_m`、`physical_height_m`、`lift_offset_m`）；`desired_physical_lift = target_height_m − robot_base_min_height_m`（默认 0.7，L71/L98）、`delta_lift = desired − physical_height_m`、`command_height = hispeed_y_m + delta_lift`（L100-104）；然后 **SSH 到 164（`DEFAULT_API_SSH_HOST`）运行 `cd /home/unitree/unitree_sdk2/build/bin && ./g1d_height_control <网卡> <command_height>`**（`_run_height_control` L216-227），要求输出含 `RESULT SUCCEEDED`；超时默认 30 s；取消/急停时 SSH 运行 `./g1d_simple_control <网卡> stop`（`stop` L194-213，`arm_task_node.py` L460 在 E-STOP 路径调用）。SSH 口令来自环境变量，仓库默认空。
- 观察：样例载荷 `target_height_m = 0.38`，按上面公式减去默认 0.7 得 −0.32 m 的期望升降量；是否被截断，**我从代码里读不出来**（Q35 余项）。
- **用户 2026-12-10 对 Q35 的答复【用户】**：`target_height_m` 是**桌面高度**；抓取或放置任务需要调整桌面高度时才传这个参数；**它是可选项，不是必填**。我对照 fd7c511 核对了“可选”：`target_height_m` 缺省时 `_height_adjust_before_pose_adjust` 直接返回，状态发 `stage="HEIGHT_ADJUST_SKIPPED"`、`error_message="no_target_height_m"`（L803-812；注意这是 `RUNNING` 状态里带 `error_message` 的**信息性**文字，消费方不能把它当失败）。**PICK 与 PLACE/RELEASE 都会读它**：`run_release` 同样先调用它（L865），区别是放置是非致命（`fatal=False`：失败只发 `HEIGHT_ADJUST_WARN` + `error_code` 后继续），抓取是致命（`TaskError("HEIGHT_ADJUST", …)`）。
- **我对照代码的一个疑点（不阻塞，留给 C3-05 的 journal 数据）**：代码把它换算为 `desired_physical_lift = target_height_m − robot_base_min_height_m(0.7)`；桌面高度 0.38 m 会得到 −0.32 m，是否有下位机截断、`physical_height_m` 到底是“升降相对最低位的行程”还是别的，代码里读不出来。另：`HeightDriver.target_offset_m`（默认 −0.7，`--height-target-offset-m`）被存下来（L70、L83）但 `adjust_from_pick_height` 没有用它（换算只用 `robot_base_min_height_m`，L98）。
- 对规范的影响：①外部接口的 `target_height_m` 带有“驱动升降”的副作用；②现场写执行器的路径不止 `arm_task_node → rt/lowcmd`：升降由 164 上的 SDK 二进制 `g1d_height_control` 直接发（不经 guardian）；③这与 Q10 的“本侧暂不涉及升降”前提不一致。

---

## 2. 感知（Localizer，范围 B + §6）

### 2.1 YOLO 18081（YOLO@main d7b4c04，冻结兼容层）

**接口面**：`GET /xyz`、`POST /pose`、`GET|PATCH /config/model_router`、`/latest/{left,right}_input.jpg` 等调试图、`/health`、`/api/diagnostics`（`scripts/cigarette_pose_yolo_server.py`，路由表约 L2637-2661、L4522）。

**响应结构（结果版本）**
- `VISION_RESULT_SCHEMA_VERSION = 2`（L127）。`_attach_result_contracts`（约 L2150-2172）给结果附加：`schema_version`、`model_routing`、`model_provenance`、`detection`、`coordinate_contract`、`image_artifacts`、`error_contract`。
- `coordinate_contract`（`_coordinate_contract` 约 L2103-2118）：`schema_version 1`、`frame_id`、`unit`（**`"mm"`**，L129）、`axis_convention`（`"x_right_y_down_z_forward"`，L130）、`calibration_id`（`sha256:` 内外参哈希）。
- `detection`（约 L2075-2100）：`schema_version 1`、`model_class_id`、`label`、`display_name`、`confidence`、`raw_detection_index`、`selected_candidate_index`。
- 顶层兼容字段（`_compact_pose` 约 L2308 起）：`ok, exit_code, center_xyz_mm, x_mm, y_mm, z_mm, center_above_xyz_mm, range_from_left_camera_mm, left, right, stereo, stereo_plane, left_depth_mm, optical_axis_depth_mm, selected_orientation, requested_yolo_label, selected_yolo_label, selected_yolo_class_id, selected_yolo_confidence, vertical_up_unit_xyz, top_plane_camera_to_vertical_deg, object_top_size_mm, object_box_size_mm, near_edge_midpoint_xyz_mm, box_head_point_xyz_mm, box_head_point_above_xyz_mm …`；`server{request_id, elapsed_ms}`。

**时间与帧**
- `pose_fields(timing)`（`scripts/vision_capture_timing.py` L38-48）：`frame = "left_camera_optical"`、`capture{…}`、`capture_timestamp_unix_s`、`capture_frame_id`、`timestamp_source`（默认 `"unavailable"`）、`frame_received_timestamp_unix_s`、`capture_timing_verified`（只有为 `True` 才为真）。
- `integrations/early_plan_timing/README.md`：时间戳为**到帧时间**（`teleimager.after_get_frame`），**不是曝光时间**；`capture_timing_verified` 目前为 false；时钟映射不确定度上限 20 ms。
- 服务端在 `cigarette_pose_yolo_server.py` 里没有顶层 `timestamp` 键（grep `"timestamp"`/`["timestamp"]` 无命中；`cigarette_pose_optical_api.py` 同样无命中）。**部署线 `vision_driver` 读的是 `result.get("timestamp")`（VAC L266）**，在 YOLO@main 的响应里我没有找到它的来源 → 实机上它可能恒为 `None`；这一点未在 Box 核对（Q12）。
- 部署线 `frame` 取 `result.get("frame", "camera_depth_optical_frame")`（VAC `hal/vision_driver.py` L265）；YOLO@main 会返回 `left_camera_optical`，两个字符串不同。

**`stereo_plane`（`cigarette_pose_optical_api.py::_stereo_plane_block` L326-409）**
`available, method="feature_epipolar_ransac", frame="left_camera_optical", coordinate_system, center_xyz_mm, x_mm, y_mm, z_mm, depth_mm, range_from_left_camera_mm, direction_unit_xyz, corner_xyz_mm, top_plane_normal_xyz, top_plane_camera_to_vertical_deg, long_axis_unit_xyz, num_features, num_matches, num_inliers, inlier_ratio, plane_rms_mm, epipolar_rms_px, inlier_depth_range_mm, baseline_mm`；失败时返回 `None`（缺图/缺四点/缺标定/纹理不足），文档称此时“调用方透明回退到其他方法”。另有 `vs_left_mono`、`vs_stereo_corner` 对比块（L2058-2077）。`docs/YOLO_18081_LATEST_METHOD.md` 同。
- 分支对照：`stereo_plane` 在 `main` 的 `cigarette_pose_optical_api.py` 9 处、服务端 2 处；`YOLO_Twoeyes` 9 / 1；`debug` 0 / 0（即 debug 分支没有 stereo_plane）。

**质量字段（文档建议的机器可判）**：`docs/cigarette_pose_optical_api.md` L958-982「判断结果是否可信」列出 `ok, quality.left_reprojection_ok, quality.right_consistency_ok, left_reprojection_error_px, depth_delta_mm, warnings, point_adjustments`；经验规则：优先信 `center_xyz_mm / range_from_left_camera_mm / left_depth_mm`。**`stereo_plane` 自己的质量字段**（`inlier_ratio, plane_rms_mm, epipolar_rms_px, num_inliers`）不在这个列表里。

**模型路由 `/config/model_router`**：`docs/model-router-api.md`，`schema_version 2`、`revision`、`default_model`、`label_routes`、`models[]{classes[{model_class_id,label}]}`、`labels[]`；冲突返回 409 `MODEL_ROUTER_CONFLICT`；机器 `192.168.40.56 / .57:18081`。

**模型与标签（直接解析 `.pt` 内的 pickle 字节码取类名，没有 import torch、没有反序列化）**

| 模型文件（YOLO@main/models） | 类数 | 类名（id→name） |
|---|---|---|
| `YanHe20class.pt` | 20 | 0:`31019915` 1:`43010159` 2:`48013265` 3:`33013189` 4:`42013109` 5:`33013181` 6:`42013086` 7:`42013085` 8:`34063141` 9:`34063140` 10:`34063147` 11:`42013097` 12:`42013096` 13:`34063142` 14:`42013075` 15:`34063136` 16:`34063135` 17:`48090225` 18:`48090217` 19:`48090201`（与 `docs/yolo_topface_detector_module.md` L39 一致） |
| `Liqun_Xiongmao_202605.pt` | 2 | 0:`Xizi_Liqun` 1:`XiongMao` |
| `cigarette_yolo11m.pt` | 6 | 0:`BaiYan` 1:`Xizi_Liqun` 2:`LiQunYangGuangZunZhongZhi` 3:`YangGuangLiQun` 4:`HuangShan` 5:`XiongMao` |

观察：**同一个标签在不同模型里 class id 不同**（`XiongMao` 在第二个模型是 1，在第三个是 5；`Xizi_Liqun` 是 0 vs 1）。所以 `model_class_id` 单独不能当跨模型的稳定标识，必须和 `model_id` 配对，或者以标签字符串为准。

**物体尺寸（影响 PnP 深度）**：`config/cigarette_pose_runtime.json` 的 `object_sizes`（单位 mm）含 `BaiYan, HuangShan, LiQunYangGuangZunZhongZhi, XiongMao(161×95×40), Xizi_Liqun(280×89×20), YangGuangLiQun …`；`_object_box_size_for_result`（server 约 L2176 起）当标签不在尺寸表里时用 `DEFAULT_OBJECT_SIZE_MM`。20 个数字类的尺寸表项我没有逐个确认（打印被截断）→ **数字类的 PnP 尺寸是否有配置：未核对**。
内参/立体：同文件 `intrinsics`、`intrinsics_right`、`stereo`（`baseline_mm 60.36`，`updated_at 2026-06-25`）；而 VAC 的 `calib/handeye/stereo_calibration.yaml` 基线 ≈59.76 mm。**两个基线数值不同**（运行时配置 vs 标定文件）。

### 2.2 VAC@deployed/body-watch 的消费端（`hal/vision_driver.py`）

- `OpticalPoseResult` L28-37、`VisionRequest` L40-46（含 `model_mode, yolo_model, expected_model_id`）。
- 重试 5 次 L90；`select_optical_pose_xyz` L328-365：按标签规则取字段，否则依次回退 `center_xyz_mm`、`box_head_point_above_xyz_mm`、`center_above_xyz_mm`（L346），再 `x_mm/y_mm/z_mm`（L350）、`center_xyz_m`（L353）、`x/y/z`（L356）；mm→m 在 L255。
- `validate_expected_model_id` L176-191；mock 实现 L377-387。
- **不读 `stereo_plane`**：对 body-watch 全树 grep `stereo_plane` 零命中。
- `planning/pick_config.py`：标签规则只有 `XiongMao`/`Xizi_Liqun` → `center_xyz_mm`（L72-81）；18081 URL L38；`BASE_FRAME=torso_link` L12、`CAMERA_LINK=d435_link` L13、`TIP_LINK=right_dex1_tool_link` L15。
- Localizer 缝：`skills/pick_task.py` `PickPorts.read_pose: Callable[[str, Optional[tuple], Dict], Any]` L59-66；`_read_pose` L238-257；`vision_summary` L294-314（`model_id/model_path/selected_label/selected_class_id`）。节点里 `read_pose` 接到 `VisionDriver.read_pose(VisionRequest)`（约 L761）。

### 2.3 RDP 的 stereo_grid（`DetectLocalize`）

文件：`src/robot_platform/perception/detect_localize.py`（RDP@safety/integration，569 行；main 同名）。

- 有状态类 `DetectLocalize` L208-569（字段 L212-228）；常量 `GRID_N=10, PLANE_MAX_MM=20, MISS_MAX_FRAC=0.2, RANSAC_ITERS=300, RANSAC_INLIER_MM=8, GRID_REJECT_MM=10`。
- `acquire_points` L271-381：需要已激活的手眼结果（否则报错“先调用一组手眼结果”）；GET `/pose`（超时 25 s）取 `point_adjustments.left_yolo/right_yolo.points_px` 的 4 点；**随后分别** GET `/latest/left_input.jpg`、`/latest/right_input.jpg`（各 12 s）——**两张图和四点之间没有共享 frame id 或采集时间戳**；SGBM 经 `he._matcher_for(he._calib_yaml(cfg))`；右网格用单应映射到左；**手眼 T 在内部应用（L342-346），输出在 `torso_link` 系**。
- `calibrate` L395-507：RANSAC 平面（丢弃 >20 mm）、投影、转 torso、`_grid_reject`、面中心；元数据 `plane_rms_mm, plane_max_mm, plane_kept*, plane_dropped*, center_fit{n_obs, grid_center_ij, fit_rms_mm, fit_max_mm, span_rows, span_cols}`。
- `extract_center` L509-569：输出 `center_m`（torso 系，米）。
- 6.2a 结论（在 RDP 全部 11 个分支 grep `acquire_points|extract_center|DetectLocalize|api/detect`）：调用方只有 `web/routes.py::_detect`（safety/integration L244-252：`/api/detect/points|calibrate|center|clear`）、`web/app.py`（构造 L97）、`web/api/points.py` L51、`web/api/state.py` L339、前端 `11-detect.js` L58/100/106/111 与 `12-workflow.js` L256/261/267。`/api/detect/grab` 属于 `calib/handeye/service.py` L117。`tasks/` 与 `perception_worker` 不引用。→ **没有后端的一次性入口**。
- 流程由前端串：`12-workflow.js::wfDgStepDetect`（约 L248-295）依次 points→calibrate→center；操作员级保护 `WF_DG_LIFT_TOL_MM = 3`（L21、L275）：检测期间升降移动 >3 mm 则中心作废。
- `body.query` 可透传 `/pose` 的可选参数（`debug_port.py` `_pose_url_with_params` L173-190、`_parse_pose_extra` L135、`_debug_base` L124、`_DEBUG_HOSTS` L18）。
- 仅 G1D：`perception/cloud_api.py` L99。`cloud_api.py` L301-313 `_left_cam_to_torso`：读 `cfg["active_result"]` → `doc["result"]["left"]["T_cam2base"]`（嵌套、全局 active 状态）。

- **“纯视觉”对应的函数（用户 2026-12-10 指“同事那里计算视觉点坐标的算法”；我的判断，Q34）**：`DetectLocalize` 这条流水线，函数名与行号（RDP@safety/integration `src/robot_platform/perception/detect_localize.py`）：`acquire_points` L271（YOLO 四点 → 网格 → SGBM 深度）→ `calibrate` L395（RANSAC 平面、转 torso）→ `extract_center` L509（输出 `center_m`）；辅助 `_quad_grid_px` L29、`_homography_right_to_left` L66、`_robust_plane` L83、`_grid_reject` L121、`_center_from_grid_inliers` L149、`_sample_grid` L383；视差来自 `perception/stereo_match.py::StereoMatcher.match` L70。输入的“视觉点”是 18081 `/pose` 返回的 `point_adjustments.left_yolo/right_yolo.points_px`。**没有后端一次性入口**（调用方只有 `web/routes.py::_detect` 与前端）；两张图与四点之间无共享 frame id/时间戳；操作员级 3 mm 抬升保护在前端。

- **质量信号盘点（2026-12-10，Q34；RDP@safety/integration `detect_localize.py` 全文读过）**：
  - **已有的硬失败**（抛 `RuntimeError`，`out["ok"]=False`）：没有手眼；`/pose` 没有有效 JSON 或没有左/右目四点掩膜（L297-306）；任一目网格缺深度点超过 `MISS_MAX_FRAC = 0.2`（11×11 = 121 点，最多容许 24 个，L336-341）；有效点 < 3 或找不到平面（`_robust_plane` L92、L107）；贴平面后内点不足；内点 < 3 / 行或列跨度 < 2 / 网格拟合秩 < 9（`_center_from_grid_inliers` L169-185）。
  - **软指标（已在 `meta` 里输出）**：`confidence`（YOLO）、`missing_left/right`、`plane_rms_mm`、`plane_max_mm`、`ransac_inliers`、`plane_kept*`（总点数 2×121 = 242）、`plane_dropped*`（`plane_off_plane` 离平面 > 20 mm、`plane_off_grid` 偏离网格 > 10 mm）、`center_fit{n_obs, fit_rms_mm, fit_max_mm, span_rows, span_cols}`。
  - **没有质量闸门**：只要上面的硬失败没触发，`extract_center` 就给出 `center_m`，不看任何软指标。
  - **算法会“自我修饰”残差**：`_grid_reject`（L121-141）反复剔掉残差最大的点，直到 `fit_max_mm ≤ 10`，**或只剩 6 个点为止**；`_center_from_grid_inliers` 只要求 ≥ 3 个观测、≥ 2 行、≥ 2 列就外推到格心 (5,5)。所以拟合残差几乎总是“好看”的（`fit_max_mm ≤ 10` 近乎由构造保证），真正的风险信号是**丢了多少点、还剩多少、行列跨度多大**。

---

## 3. IK

| 项 | VAC@deployed/body-watch | RDP@safety/integration |
|---|---|---|
| 位置 | `planning/ik_planner.py`、`ik_5d_suction_solver.py`、`ik_5d_suction_slsqp_optimizer.py`、`urdf_robot_model.py` | `tasks/luo_ik.py`（233 行）、`tasks/ik_worker.py`、`tasks/spatial_points.py` |
| 约束 | 5D：目标位置 + 接近轴（默认 `[0,0,-1]`），SLSQP 软容差 | **6D 全位姿硬约束**，`POS_TOL_MM=1.0`、`ORI_TOL_DEG=1.0`（L31-32）；可选 `free_axis` |
| 默认容差 | `build_default_solver` L54-70：`max_iter 240, pos_tol 0.003 m, axis_tol_deg 5.0, dq_max 0.05`；`solve_ik_for_targets` L409 SLSQP 默认 `pos_tol 0.01 m, axis_tol_deg 30, min_limit_margin 0.15, max_total_delta 2.2, maxiter 300, ftol 1e-6` | `LIMIT_MARGIN 0.05, W_DELTA 1, W_CENTER 0.3, LUO_BUDGET_S 1.5`（L36） |
| 入口签名 | `solve(q_init, target_position_base, target_axis_base=[0,0,-1])`（`ik_5d_suction_solver.py` L287）；`solve_ik_for_targets` 返回 dict `q_pregrasp, q_grasp, q_lift, …` | `solve_tcp_pose_ik_luo(model, q0, tcp_m, target_m, R_target, *, extra_seeds, n_random=8, n_ok_stop=2, time_budget_s, free_axis) -> (q, pos_err_mm, ori_err_deg)`（L50-71） |
| 结果 | dict：`success, q_solution, pos_error(m), axis_error_deg, iterations, failure_reason`；失败时 SLSQP 版再加 `optimizer_success, safe_candidate, max_abs_delta_q, norm_delta_q, min_joint_limit_margin, cost, cost_terms` | 元组，误差单位 **mm / deg**；无容差内解时返回最优残差，由调用方判断（L228-233） |
| TCP | `suction_tcp_offset_local = zeros`（`ik_5d_suction_slsqp_optimizer.py` L37、L76）→ TCP = `right_dex1_tool_link` 原点；末端轴本地 `[1,0,0]`、接近轴 `[0,0,-1]`；body-watch 代码里**没有读取 TCP 文件的路径**（部署脚本传了 `--tcp-calibration-path`，见 §6.2） | `tcp_m` 在 **tip_link = `right_wrist_yaw_link`** 系下（`spatial_points.py::_tcp_pose_jac` L387-400：`pos = t_fk + R_fk @ tcp`） |
| 模式分派 | `PickPlanner._plan_worker`（`pick_planner.py` L113，变换分支 L120-137） | `solve_pose_ik_by_mode(mode, …)`：`single` / `robust` / `luo`（`spatial_points.py` L342-372） |
| 运行方式 | 规划线程 `plan_async` | `ik_worker.py` 起子进程，`RESULT_TIMEOUT_S=30`；回退进程内会饿死 100 Hz 环（2026-11-11 实测），环境变量 `RDP_IK_INPROCESS=1` |
| 机器人模型 | `URDFRobotModel(urdf_path, base_link, tip_link)`（`urdf_robot_model.py` L102，fk L219，jacobian L223，joint_limits L183） | `robots/g1d/robot.json` + `urdf_fk.py` |

`robots/g1d/robot.json`：`base_link torso_link`；`arms.right.tip_link = right_wrist_yaw_link`，`motor_indices 22-28`，`home_q [0.2,-0.25,0,0.9,0,-0.1,0]`；相机 `d435_link`（备注为名义安装，手眼标定后由标定得出 3D；下俯约 47.6°）。

---

## 4. 轨迹

- 技能层统一入口：`ArmPort.move(waypoints, durations, *, start_q=None, cancel, detour=False)`（VAC `skills/ports.py` L21-26）。
- 时间律：`planning/motion_profile.py`（smoothstep）；`duration_with_speed_limit` **只限平均关节速度，没有加速度限**；`segment_samples`、`detour_segments` L63-85。
- `planning/axis_line_trajectory.py::plan_axis_line_to_joint_goal` L109 → `AxisLineTrajectoryPlan(success, trajectory, diagnostics)`；默认 `cartesian_step 0.005 m, max_joint_step 0.08 rad, pos_tol 0.003, line_tol 0.005, axis_angle_tol_deg 15`。
- `planning/planning_budget.py`：`PlanningBudget, GuardedModel, TCPModel`。
- 采样 200 Hz（`--command-rate-hz 200`），`--max-joint-speed 0.4`（节点默认，L932；core 路径租约带自己的限速 D3，现场 1.0 见 `core_arm_driver.py` 文档串）。
- 平台侧限值：guardian 配置 `max_velocity_rad_s 1.0`、`max_acceleration_rad_s2 10.0`（RDP `g1_guardian/configs/g1d.json` L191-192）；`LeaseRequest.max_speed_rad_s` 钳制 0.02–1.0（`g1_contracts/motion.py` L124-144）；`StreamSetpoint`、`GoalRequest(path, timeout_ms, allow_detour, check, external, externals)`（L156-217）。
- 执行器（VAC）：`execution/motion_executor.py` 保持不变式文档串 L7-12、路径检查说明 L13-25；`PATH_CHECK_HOLD_SLICE_S=0.05` L60；`_MoveWatch` L93-134；绕行处理约 L447-491。`execution/arm_port.py::ExecutorArmPort` L14-47；`execution/lease_executor.py::LeaseMotionExecutor`（core 后端：hold = 给核发 goal，不开线程）。

---

## 5. 避障（两套实现）

### 5.1 VAC@deployed/body-watch（外部依赖 `g1_kinematics`）

- `planning/avoidance_check.py`：`AvoidancePathCheck` L63-111（`__call__(path) -> None | reason`、`detour`、`watch`）、`BodyWatch` L114-144、`WATCH_PERIOD_S = 0.04` L30、`_NO_ROUTE_CODES` L32、`NoDetour` L35。
- 依赖外部仓库 `adrain-luo/g1-kinematics`（AvoidancePlanner：盒子 + 机身凸包，OMPL RRT-Connect；“adopted 2026-12-04”）——不在最初列的四个仓库内；**2026-12-10 已按 Q16 补读，见 §5.3**。
- 障碍输入 `planning/workspace_obstacles.py`：JSON `schema_version 1`，`frame`（如 `AGV_link`），`boxes[{name, center_m, size_m, frame?}]`；注释写明“owner decided 2026-12-07: fixed boxes, not perception output”（L3-5）。
- 开关：仅在 `--workspace-obstacles` 给出时启用路径检查（`arm_task_node.py` L259、L973-982）；执行器在启用后失败走 `COLLISION_CHECK_FAILED` 等错误码（§1.3）。
- 语义（`docs/技能层_设计.md` 步骤 C，VAC@deployed/body-watch）：障碍物用工作空间里固定的方块（负责人 2026-12-07 定）；**默认关**（给了 `--workspace-obstacles` 才开）；开了以后：**过渡动作被挡就绕行**（负责人 2026-12-08 定），**其他动作被挡就拒绝**。
- **body-watch 里没有 `planning/path_gate.py`**（只有 `tests/test_path_gate.py`）。

### 5.2 RDP@safety/integration

- `collision/guard.py::CollisionGuard` L68：`configure(enabled, margin_m[clip 0..0.1], detour, backend, planner, external)` L203-246；`check_move(arm, q_from, q_to, others, external=True)` L362-431（关闭时返回 `{"checked": False}`；抛 `CollisionBlocked`；选了外部源但无数据 → **阻断，绝不当作“无障碍”**）；`plan_move(arm, q_from, q_to, others, limits, budget_s=4.0, external)` L433-476 → `{"path": [..., goal] | None, "reason", "ms"}`。
- `collision/planner.py`（RRT-Connect + shortcut / OMPL）、`model.py`、`coal_model.py`、`tool_geom.py`、`geometry.py`、`setup.py`；每连杆胶囊 `robots/g1d/collision.json`（`tools/fit_collision.py` 生成，2026-11-17）。
- 障碍表示：`torso_link` 系体素占据栅格，米；来源 `SRC_LIDAR=1`、`SRC_CAMERA=2`（`perception/obstacles.py` L1-6），`obstacle_engine.py`、`obstacle_api.py`、`lidar*.py`、`perception_worker.py`（子进程）。
- 不是安全功能：RDP@safety/integration `CLAUDE.md` L19 明写“碰撞检查不是安全功能（不稳定、客户现场关闭）；安全功能是位置、速度、加速度限”；`GoalRequest.check` 与 `external` 字段在契约里（`external` 取 `True/False/"touch"`）。

### 5.3 `adrain-luo/g1-kinematics`（只读盘点，2026-12-10，Q16 已按推荐执行；浅克隆，只看了下面列的分支）

- **分支**：`main`@f504ebe（2026-12-04，只有 README、`.gitattributes`、`.gitignore`，**没有代码**）；代码在特性分支：`feat/avoidance`@b3a3954（12-04）、`feat/tool-overlay`@e51f0c1（12-04）、`feat/passive-feedback`@0c084b3（12-08）、`feat/drift-allowances`@0aedb62（12-09；文件清单是前几个的超集，多 `avoidance/drift.py`）。下面除特别注明外，行号来自 `g1-kinematics@feat/drift-allowances`。
- **VAC 怎么用它**：`planning/avoidance_check.py` L43-60 `import_g1_kinematics(path)` 导入 `g1_kinematics.avoidance.AvoidancePlanner, Box`；路径来自 `--g1-kinematics-path` 或 `$G1_KINEMATICS_PATH`（`node/arm_task_node.py` L984-989）。**部署树没有固定分支或提交**，所以“现场用的是哪个分支/提交”需要现场核对（待 Codex，见第三轮 C3-03）。
- **包的边界**（README）：纯计算，不连 DDS、不发指令、不读网络；依赖 numpy、pinocchio、coal、ompl 和标准库；`tests/test_import_boundary.py` 守导入边界；当前只有一个子包 `g1_kinematics.avoidance`（`__version__ = "0.1.0"`）。
- **对外接口**（`avoidance/planner.py`）：`AvoidancePlanner(model_manifest, *, tool, passive_positions, budget_s, …)` L117；`check_state(q, obstacles) -> None | str` L284；`check_path(path, obstacles) -> None | str` L292；`plan(start, goal, obstacles) -> Route` L306；被动关节：`from_feedback` L195、`passive_from_feedback` L185、`with_passive` L156、`passive_drift` L171；主动关节：`active_from_feedback` L204、`active_drift` L228；`drift_report` L239。`Box` L83、`Route` L95（`waypoints` 只读，含起点和终点；方法标签 `direct` 或 `ompl_rrt_connect_ca`）；`PlanningError = MotionPlanningError` L40，`code ∈ {INVALID_START, INVALID_GOAL, NO_ROUTE, PATH_INVALID, TIMEOUT, BACKEND_UNAVAILABLE}`；`drift.py`：`DriftAllowances` L38、`load_drift_allowances` L64、`tube_deviation` L104。
- **语义**：输入不对（被动关节缺/多/非有限值、末端名不在清单、障碍物尺寸不对或挂在随右臂动的坐标系上）抛 `ValueError`；**超时按失败处理，不当“不碰”**；`budget_s` 由调用方给，没有默认值；一个实例**不能多线程共用**；`feedback_mapping.physically_verified` 不为 `true` 就拒绝从读数换算被动关节。保证：两个检查点之间离任何东西不近于“余量阈值 − η”。
- **红线参数**：η = 0.5 mm（`conservative.CA_BETWEEN_SAMPLES_M`），负责人定，`tests/test_eta.py` 锁定，改它要负责人确认；余量阈值、各实体不确定量、被动关节容差在模型 profile 里，包内不改。
- **机器人模型数据不在包里**：URDF、网格、全身碰撞 profile 从调用方给的清单读，按 profile 里的 SHA-256 逐个核对，对不上就拒绝加载；profile 自己写着 `MODEL_READY_SUPERVISED_COMMISSIONING_PENDING`，相机支架和线缆外形没有核实；README 说以后归 `g1_robot_model` 包管。
- **换末端**：清单里的 `tools` 是一张按名字索引的表（`_load_tool` L45-53，每项带 `full_body_profile`），现有 `gripper` 与 `bent_suction`；`tools/make_tool_overlay.py` 从平台的末端模型 JSON 派生新模型（见 §6.4）。这是“末端可选、按配置切换”在仓库里已经存在的先例。
- **README 自述的基准结果（我没有复现）**：lab-12364-box 实测，22 个绕行用例全找到、中位 1.04 s，0.5 mrad 细步长复核 0 条会碰；新末端重放 61 个 Box 用例，23 个绕行全找到、中位 1.47 s，5 个用例起点或终点在新末端下本身就碰（3 个碰立柱、2 个碰方块）。

---

## 6. 标定产物、TCP、URDF

### 6.1 手眼（eye-to-hand，`T_cam2base`：相机→`torso_link`）

| 文件 | 内容 | 能否被 VAC loader 读 |
|---|---|---|
| `VAC/calib/handeye/20261112_164528_right/handeye_result_left.json`（扁平） | `eye=left, base_link=torso_link, tip_link=right_wrist_yaw_link`，method `park`，23 样本，`t_cam2base_m [0.0555, 0.0316, 0.4372]`，残差平移均值 3.03 mm / 最大 7.26 mm，旋转均值 0.56° / 最大 1.07°；`intrinsics_yaml` 指向 robot-dev-platform 路径 → 平台产出 | **能**（顶层 `T_cam2base`） |
| `VAC/calib/handeye/20261112_164528_right/双目侧身20261112.json`（平台命名 JSON） | `result.left.T_cam2base` | **不能**：`KeyError`（实跑加载器验证，数值与扁平文件一致） |
| `VAC/calib/handeye/20261112_164528_right/stereo_calibration.yaml` | 640×480，基线 ≈59.76 mm | — |

- 加载器 `planning/transforms.py`：`_select_handeye_payload` L86-98 只接受顶层 `T_cam2base` 或顶层 `left.T_cam2base`；`load_handeye_transform` L101-135 要求 `base_link == target_frame`、旋转正交到 1e-4；`optical_to_d435_link` L16-19（`[x,y,z]_opt → [z,−x,−y]`）、`load_urdf_transform` L52。
- **路径硬编码**：`pick_config.HANDEYE_RESULT_PATH = /home/robot/vision_arm_control_refactor/calib/handeye/20261112_164528_right/handeye_result_left.json`（L17-19）；`pick_planner.py` L89 通过全局变量使用。
- 默认变换来源：`DEFAULT_TRANSFORM_SOURCE = "urdf"`（`pick_config.py` L16），CLI `--transform-source` 选项 `urdf|handeye`，**默认 `urdf`**（`arm_task_node.py` L894-898）。
- RDP：`calib/handeye/README.md`：eye-to-hand，输出 `T_cam2base`（相机→`torso_link`），末端链 = wrist_yaw（无工具链接），“不要拷旧项目右手 `right_dex1_tool_link` 的 `T_cam2base` 数值”；结果存实例目录 `calib/handeye/{name}.json`（`results.py`）；`cloud_api.py` 读嵌套 `result.left.T_cam2base`。

### 6.2 TCP 与启动脚本

- RDP `calib/tcp.py`：保存文档 L277-287 `{name, saved_at, arm, tip_link, base_link:"torso_link", note, n, samples, result}`，`result.tcp_m/tcp_mm/fixed_point_m`（L208-210）；存于实例目录 `calib/tcp/{name}.json`。`tcp_m` 在 `right_wrist_yaw_link` 系。
- VAC 实际末端：`--tip-link right_dex1_tool_link`（`arm_task_node.py` L904）；平台的 TCP 是吸盘 TCP（STL 名义）。两者不是同一个点。
- `VAC/deploy/start_arm_task_node_refactor.sh` L11-19 传 `--ik-kinematics-mode`、`--tcp-calibration-path`、`--handeye-result-path`（路径 `/home/robot/yx/calib/result/hand_eye/handeye_result_left.json`）→ **`build_arg_parser()` 不认识这三个参数**（用 `parse_known_args` 的 unknown 列表验证）。`docs/consolidation/phase1_20261014/MERGE_DECISIONS.md` L64 提到“从 G/R2 保留 `--handeye-result-path`，R1 用全局路径”。→ 现场并没有调用这个脚本（systemd 直接 `ExecStart` 命令行，见 §12.1），所以这三个参数在现场不起作用。
- body-watch 的 argparse 里**没有 `--motion-core`**（只有 `--arm-backend dds|guardian|core`，默认 `dds`，L937-944）。你的 §2 里提到的 `--motion-core inprocess` 是 RDP 侧（`CLAUDE.md`）。

### 6.3 URDF

| 副本 | sha256（前 8） | 说明 |
|---|---|---|
| VAC `body-watch` 根目录 `g1_d.urdf` | `80d39893` | 924 行，LF；与 SFY@main 字节一致 |
| VAC `body-watch` `models/g1_dex1_1/g1_d.urdf` | `a2b90963` | 含手指关节，**没有 `right_dex1_tool_link`** |
| VAC `master` | `ca41e0e4` | 语义同 body-watch 根目录 |
| RDP `robots/g1d/g1_d.urdf`（main 与 safety/integration 相同） | `7a58cbe8` | 932 行，CRLF |

语义对比（根目录 vs RDP）：RDP 多一个 `mid360_link/mid360_joint`；升降参数不同（`LZ_ot_Joint` z `0.5275` vs `0.4603`；`LZ_mt/LZ_it` 上限 `0.21` vs `0.2141`）。**以 `torso_link` 为根的右臂链（7 关节的名字、限位、FK）和 `torso_link`↔`d435_link` 变换完全一致（差 0.0）。** 所以“两份 URDF 内容一致”只对这条臂 + 相机链成立。

### 6.4 末端：吸盘（用户 2026-12-10 答复 Q32）与三套互不一致的定义

- **物理末端是吸盘**；长期要求：末端**可选、可通过软件配置快速更换**（Q32）。
- **定义 1，部署线 IK/TCP（VAC@fd7c511）**：`--tip-link right_dex1_tool_link`；`ik_5d_suction_slsqp_optimizer.py` L37 `suction_tcp_offset_local = zeros(3)`，L22 `tool_axis_local=[1,0,0]`（求解器本身叫 5D suction solver）；任务空间的补偿用 `planning/pick_config.py` 里的偏置（`TargetOffsets` L59-67、`PREGRASP_OFFSET`/`LIFT_OFFSET`/`FINAL_TARGET_X_OFFSET`/`STARTUP_TARGET_Z_OFFSET`/`BASE_TARGET_Z_OFFSET` L100-104）。**推断【I】**：吸盘作用点与 Dex1 工具链接原点之间的差异，现在是靠这些任务空间偏置吸收的，而不是靠 TCP；我没有证据证明，见 Q33。
- **执行接口**：吸盘真空走本地 HTTP `127.0.0.1:18080/api/v1/command|status`（`planning/pick_config.py` L39-40）；`SuctionVerificationError` 来自 `execution.motion_executor`（`node/arm_task_node.py` L22）。
- **定义 2，避障碰撞模型（g1-kinematics，tool=`bent_suction`）**：去掉 `right_dex1_*` 三个连杆，在 `right_wrist_yaw_link` 上接 `right_tool_link`，安装 41 mm、rpy（−90°, 0, 90°）；包络 = 平台 `tool_segments` 的 24 段 STL 凸包 + 手补吸盘方块（75 × 75 × 35 mm）共 25 段；比旧夹爪往下多伸 10 cm 以上；安装位置与包络来自平台模型、没有实测核对，写在 profile 的 `unverified_geometry`（README）。
- **定义 3，平台（RDP）**：TCP 是 `(right_wrist_yaw_link, tcp_m)`。末端模型文件在 RDP@main `instances/bwt-g1d1/calib/tool_models/弯折下探吸盘.json`（`saved_at 2026-11-27`，`mount.xyz_mm [41,0,0]`、`rpy_deg [-90,0,90]`、`axis "-Z"`，质量 0.2493 kg；`boxes[0]` 名“吸盘”，`tcp` 字段值为“吸盘中心落点”，`center_mm [43.26, 139.5, -168.947]`——JSON 没有注明坐标系，我没有展开解读）。同一实例下还有多份载荷文件：`calib/payloads/右手打印吸盘20261112.json`、`右手弯折下沉白手.json`、`白爪内弯20261112.json`、`G1D右手1线.json` 等，说明平台已经按“末端 = 一份可命名的配置”在管理多种末端。
- **三者不是同一个点**：IK 目标点（Dex1 工具链接原点 + 任务空间偏置）、避障包络（`right_wrist_yaw_link` + 41 mm 安装）、平台 TCP（`right_wrist_yaw_link` + `tcp_m`）。→ 不一致清单 I-11、待确认项 Q33。
- **用户 2026-12-10 对 Q33 的答复【用户】**：①“系统的 URDF 末端就是接触点”（部署线把 URDF 的 `right_dex1_tool_link` 当 IK 的末端点，不另加 TCP 偏置）；②同事平台是**手动标注末端偏移**（平台 TCP `tcp_m` 是人工标注）；③重力补偿同事侧有做（平台有按末端命名的载荷文件，见上），用户自己验证过，**还没放进系统**。
- **用户随后确认的事实【用户】**：**现场装的是平台的 `弯折下探吸盘` 模型；吸盘中心比 URDF 里那个点（`right_dex1_tool_link`）低约 0.11 m。** 这与上面第①条字面上不一致：我按后一条（具体、可量化）写，把第①条理解为“部署线把 URDF 点当作 IK 的末端点”，而**不是**“URDF 点就是吸盘中心”。若这个理解不对，请指出（Q33）。
- **用户 2026-12-10 对 Q33 余项的答复【用户】**：这 0.11 m 是**人工在外部补偿**的（人工操作，软件里没有）；不用过度担心，因为用平台标记末端时都会带上这个偏移。→ 规范据此写：部署线 profile 的 `tcp_m = 0` 必须附注“吸盘中心与 `right_dex1_tool_link` 的差由人工在外部补偿，软件不补偿”；统一 IK 以后改用 `(tool_link, tcp_m)` 时，吸盘 profile 的 `tcp_m` 才是软件里的权威来源，不能拿部署线的零偏置当吸盘中心。
- **我的粗算与它吻合**：VAC URDF（`g1_d.urdf`，与 Box 同哈希前缀 `ca41e0e4`）里 `right_wrist_yaw_link → right_dex1_tool_link` 由三个固定关节串成：(0.0415, 0, 0)、(0.155, 0, 0)、(0.03677, 0, −0.03677) 并带 45° 俯仰，合成后工具点在腕系 ≈ (0.233, 0, −0.037) m（距腕 0.236 m）；平台模型的 `吸盘中心落点` 按 `mount` 粗略套进腕系 ≈ (0.210, 0.043, −0.140) m，两点相差约 0.11 m（腕系分量 ≈ (−0.023, +0.043, −0.103) m，以向下为主）。用户确认了“约 0.11 m、更低”这个量级；工具模型 JSON 的坐标系约定我仍没有读 `calib/tcp.py`/`tool_geom` 确认，所以**方向分量只作参考**。
- **0.11 m 在部署线里由谁补偿？目前没有找到**（fd7c511）：IK 的 `suction_tcp_offset_local = (0,0,0)`；`planning/pick_config.py` 里 `FINAL_TARGET_X_OFFSET = 0.0`、`BASE_TARGET_Z_OFFSET = 0.0`、两个标签（`XiongMao`、`Xizi_Liqun`）的 `offset_mm` 都是零，`PREGRASP_OFFSET = 0.05`、`LIFT_OFFSET = 0.08`、`STARTUP_TARGET_Z_OFFSET = 0.17`，没有一个接近 0.11 m；`target_height_m` 不是末端偏置（它驱动升降，见 §1.6）。现场启动命令带 `--use-axis-line-startup2-to-grasp --axis-line-cartesian-step 0.01 --axis-line-max-joint-step 0.3 --axis-line-pos-tol 0.02`（沿接近轴 1 cm 步进，容差 2 cm），18081 的 `/xyz` 点本身如何定义（是否已含偏移）也还没核对。→ 待你说明，规范先如实写“补偿方式未知”。
---

## 7. 技能层 ArmPort（只记录，不重设计）

`skills/ports.py` Protocol L13-48：`joint_names`、`read_q` L18、`move(waypoints, durations, *, start_q=None, cancel, detour=False)` L21-26、`hold(q, seconds, *, cancel)` L28、`rest(q, reason)` L31、`take_over(reason)` L34、`enter_hold(reason) -> ndarray` L37、`safe_hold(reason)`（永不抛异常）L40、`check_cancel(cancel)` L43、**`home(*, cancel, on_stage, reason)` L46**（比你列的清单多一个）；`SuctionPort` L51。

使用点：`skills/pick.py`（`take_over("new_pick")`、`move` ×6、`hold`、`rest`、`safe_hold("pick_aborted")`）、`skills/place.py`（`safe_hold`、`check_cancel`、`home`）、`skills/pick_task.py` L212。`skills/errors.py::TaskError(stage, error_code, msg)` L6-10；`skills/options.py::MotionExecutionOptions` L28-46。

设计文档 `docs/技能层_设计.md`（161 行）：技能只经端口办事，不碰 DDS/hal；换实现时技能不改；**任何退出路径都留下保持**；不新增写入者、不改时间律与任何限速/增益/超时；技能不得导入 `hal`、`node`、`execution`、`rclpy`、`unitree_sdk2py`、`paramiko`（`tests/test_skills_import_rules.py` 用 AST 检查）。文档里 `ArmPort.move` 的签名还没有 `detour`，代码里已有（L21-26）——文档落后于代码。

实现：`execution/arm_port.py::ExecutorArmPort`（DDS 后端，`move → _execute_trajectory(..., allow_detour=detour)` L25-26）、`execution/lease_executor.py::LeaseMotionExecutor`（core）；驱动：`hal/core_arm_driver.py`（`VALID_FOR_MS = 100`，L43；D3/D4/D5 说明在文档串）、`hal/guardian_arm_driver.py`、`hal/base_adjust_driver.py`（18084 `/adjust`、`adjust_right_entry(label…)`、validate L161-210）。

---

## 8. 运控核心 / guardian / 租约（契约 1.3，只记录汇合点）

- `src/g1_contracts/motion.py`：`CONTRACT_VERSION="1.3"` L33-34；`Resource` L37-43；`Verdict` L46；`Reason` L52-65；`SafetyState` L68-74；`Stamp(t_ns, host, uncertainty_ns)` L111-120；`LeaseRequest` L124-144；`StreamSetpoint` L156-175（**`valid_for_ms` 默认 200**；`derived_from: Stamp`）；`GoalRequest` L179-217；`Ack` L228；`MotionState` L240。
- `wire.py`：`HEARTBEAT_PERIOD_MS=50`、`HEARTBEAT_TIMEOUT_MS=250`（L72-73）；`message()` 加 `v/type/seq`（L95-101）；解码遇到别的版本就拒绝（L121-122）。
- `docs/阶段2a_运控核心进程.md`：**尚未上机**；socket `/run/g1-motion/core.sock`（+`estop.sock`）；D3 租约限速（1.2）、D4 腰锁 200/4、D6 直连后端无 WatchdogSec；2b = 把 VAC 改成 `--arm-backend core`。
- **setpoint 有效期出现 100 与 200 两个数**：guardian UDP 客户端默认 `valid_for_ms=100`（`g1_guardian/client.py` L139、`hw/backends/guardian.py` L35 `SETPOINT_VALID_MS=100`、guardian README L51；配置下限/上限 10/1000 ms，`configs/g1d.json` L202-203）；`g1_contracts.StreamSetpoint` 默认 **200**（`motion.py` L165、`wire.py` L270、`g1_motion_client/client.py` L111、`control/motion_core.py` L780）；VAC `core_arm_driver.py` 显式传 100（D5）。你的约束里 100 ms 是用户决定，所以只记录、不改（Q11）。
- RDP `CLAUDE.md`（49 行）安全不变式 1–6；VAC `docs/claude-md` 分支 `CLAUDE.md`（26 行）三条不变式（掉臂、E-STOP 不被自动恢复清除、单写者）。

---

## 9. 我自己跑过 / 算过的东西（均为离线、只读）

1. **手眼加载器**：用 VAC `load_handeye_transform` 读两份 JSON：扁平 OK；命名 JSON `KeyError`。
2. **URDF 名义 vs 手眼**（`T_torso_optical`）：原点差 `[−0.0021, 0.0141, 0.0074] m`（范数 0.016 m），旋转差 1.57°；在光轴深度 0.4/0.5/0.6 m 处位置差 ≈ 0.0226/0.0244/0.0269 m → 复现你说的“~2.5 cm”。
3. **URDF 哈希与语义差**（§6.3）。
4. **`build_arg_parser()` 的 unknown 参数**（§6.2）。
5. **`.pt` 类名**：解析 pickle 字节码取 `names`，未执行任何反序列化（§2.1）。

---

## 10. 尚未核对 / 本轮没读

- Box 上实际运行的代码树、实际启动参数、`transform-source` 实际取值、`HANDEYE_RESULT_PATH` 指向的文件是否存在 —— **未在 Box 核对**。
- ~~`adrain-luo/g1-kinematics`~~（2026-12-10 已读，见 §5.3；只读了 `main` 与 4 个特性分支的 README、公开接口与文件清单，没有逐行审算法）；VAC `deployed/avoidance-gate` / `avoidance-worker` 与 `deployed/body-watch` 的完整 diff（只确认 body-watch 历史链：5057fbe ← 0d10418 detour ← 454eb74 ← 07dbea9 ← b1b0dc6 ← 67bc5cc ← cb2cd69 core route ← 16481fc motion_profile）。
- `docs/architecture-review.md`（628 行，`docs/claude-md` 分支）。（`docs/技能层_设计.md` 与 `tests/test_arm_side_interface.py` 已于 2026-12-10 读完。）
- YOLO `docs/cigarette_pose_optical_api.md`（1306 行）只读了标题与“可信度”节；`YOLO_Twoeyes` 与 `debug` 分支只做了 `stereo_plane` 计数与目录对照。
- 20 个数字类各自的物理尺寸配置。
- RDP 其余 9 个分支只 grep 了 Localizer 调用点。

---

## 11. 团队惯例（Codex 任务单）

- VAC@deployed/body-watch 的 `docs/` 下已有 4 份 `codex_*.md`（如 `codex_支线任务_IK_Cpp化速度验证spike.md`）：中文，结构为「定位说明 / 严格范围边界（只做·不做）/ 步骤 1…n / 报告要求」，并强调“如实报告，不要为了让结论好看而改测试方式”。
- `docs/handoff/CODEX_HANDOFF_20261014_160603.md`：记录过一次对现场机的**只读**检查，并写明“真实运动、服务重启、部署、网络/DDS 调参都必须重新取得现场授权”；部署模板里有硬编码凭据默认值 → 回传结果时必须脱敏。
- 本轮的 Codex 任务单沿用这套格式，见 `codex-requests/`。

---

## 12. 现场核对（Codex，2026-12-10）与我的交叉验证

来源：`onbox-findings/20261210_robot-192.168.40.47.md`（Box）、`onbox-findings/20261210_unitree-192.168.123.164.md`（本体侧机器），分支 `draft/interface-spec-onbox-findings@58af12d`。采集方式：SSH 只读；未启动/停止进程、未订阅/发布话题、未调 `/xyz` `/pose`。**标记：【C】= Codex 报告；【V】= 我用仓库内容验证；【I】= 我的推断。**

### 12.1 拓扑与进程【C】

| 机器 | 角色 | 事实 |
|---|---|---|
| `robot@192.168.40.47`（Box） | 运行 `arm_task_node` | systemd 服务 `vision-arm-control-refactor.service`；PID 8409，启动于 2026-12-08 11:31:46；工作目录 `/home/robot/vision_arm_control_refactor`；`/usr/bin/python3.10 (deleted)`（解释器文件在启动后被替换过）；Box 上 18090 被 `scripts/arm_web_console.py` 占用，18081、18084 无监听；无 guardian、无 core、无 robot-dev-platform 进程；`/run/g1-motion/` 不存在 |
| `unitree@192.168.123.164`（本体侧） | 视觉等服务 | 18081 视觉服务（PID 942，`cigarette-pose-yolo.service`）；18084 `g1d_pose_adjust_service.py`；18085 可视化；**18086 `g1d_remote_control_server.py --execute-enabled`**（收到执行请求后可起 SDK 子进程，采集时没有该子进程）；18090 无监听（robot-dev-platform 的 guardian 默认地址是 `192.168.123.164:18090`，即 guardian 尚未部署） |

实际生效的启动命令（systemd，含 drop-in 覆盖；无凭据）：

```text
python3 scripts/arm_task_node.py --urdf ./g1_d.urdf --transform-source handeye --real-run --network-interface enp86s0 --hold-seconds 3 --post-lift-hold-seconds 2 --post-release-hold-seconds 1 --move-duration 0.8 --lift-duration 0.8 --startup-waypoint-duration 0.8 --max-joint-speed 1.0 --use-axis-line-startup2-to-grasp --axis-line-cartesian-step 0.01 --axis-line-max-joint-step 0.3 --axis-line-pos-tol 0.02 --skip-base-adjust
```

另有环境变量 `LOWCMD_DIAGNOSTICS_*`（`/var/tmp/vision_arm_lowcmd_runtime`，20 ms 自动抓取、保持误差 0.05 rad）。`--skip-base-adjust` → 现场不调用 18084 底盘微调。没有 `--tip-link`（默认 `right_dex1_tool_link`）、没有 `--workspace-obstacles`（避障路径检查在现场不存在）。

### 12.2 现场实际版本 = `base/deployed-d6a5522@fd7c511`，不是 `deployed/body-watch`【C + V】

- Codex：部署目录没有 `.git`，没有版本文件；`skills/pick_task.py` 不存在；解析器没有 `--arm-backend`；Codex 无法访问 GitHub，所以没有做基线比对。
- 我的验证：用 Codex 报告的 7 个文件哈希对 VAC 各分支/提交比对（脚本逐提交计算 SHA-256）：
  - `planning/transforms.py`、`planning/pick_planner.py`：所有分支相同；
  - `planning/pick_config.py`、`hal/vision_driver.py`：与 `base/deployed-d6a5522@fd7c511` 及 `deployed/*` 各提交**完全相同**，与 `master` 不同；
  - `execution/motion_executor.py`：在我检查的 27 个提交里**只与 fd7c511 完全相同**，与 `deployed/body-watch` 及其祖先不同；
  - `node/arm_task_node.py`：Codex 报的哈希多了 1 个字符（65 位），去掉一位后**与 fd7c511 完全相同**；与 body-watch 不同；
  - `deploy/start_arm_task_node_refactor.sh`：与任何分支都不同（现场没用它，见 §12.1）。
  - 结论：**现场 = fd7c511（提交说明 “Sync to the refactor deployed on the Boxes (suction-free d6a5522)”，2026-12-04）**，7 个文件里 6 个逐字节一致。仅比较了这 7 个文件，其余文件未比（→ 第二轮任务要全目录清单）。
- `deployed/body-watch@5057fbe` 相对 fd7c511：46 个文件，+6993/−810（`skills/` 8 个文件、`hal/` 6 个、`tests/` 19 个、`planning/` 3、`execution/` 3、`deploy/` 2、`node/` 1）。即**技能层（ArmPort）、core/guardian 后端、避障路径检查、`--arm-backend`、`--workspace-obstacles`、`foreign_lowcmd_writer`、`LOWSTATE_STALE` 都是 body-watch 才有，现场没有**。
- 现场版本的外部接口（我读 fd7c511 的 `node/arm_task_node.py`【V】）：话题、`SUPPORTED_*` 集合、状态码 0–4 与 body-watch 相同；`parse_request` 读 `task_id`、`phase`/`task_type`、`target_object`、`params`、`arm_side`、`vision`；`json_status` 输出 `task_id, phase, arm_side, exec_status, status_text, stage, error_code, error_message, message, timestamp` + 可选 `vision_request/vision_result`；**没有** `foreign_lowcmd_writer`、`lowstate_stale`、错误码 `LOWSTATE_STALE`；节点启动会发一条 `task_id="NODE", phase="RESET", exec_status=2, stage="IDLE"` 的状态（与 Codex 在 journal 里看到的一致）。`scripts/arm_task_node.py` 只是 22 行的兼容入口，转调 `node.arm_task_node.main`。
- 影响：规范里“现状”应分两列：**现场（fd7c511）** 与 **目标（body-watch）**；§1 的外部接口在两者上一致，body-watch 只多加性字段。

### 12.3 手眼标定【C + V】

- 现场 `--transform-source handeye`（命令行显式传入；解析器默认仍是 `urdf`）。启动日志打印 `transform_source = handeye`、路径与 `T_cam2base`。
- 读取路径：命令行没有 `--handeye-result-path`、解析器也没有该参数，所以用全局常量 `HANDEYE_RESULT_PATH = /home/robot/vision_arm_control_refactor/calib/handeye/20261112_164528_right/handeye_result_left.json`。该文件存在、1784 字节、mtime 2026-11-19 18:26:54、SHA-256 前 16 位 `797d555d62f16fbe`。
- 【V】这个哈希与 `fd7c511` 及 `deployed/body-watch` 里**入库的同名文件完全相同**（入库路径就是 `calib/handeye/20261112_164528_right/handeye_result_left.json`）。即现场用的就是仓库里的这份扁平文件（平移 `[0.0555, 0.0316, 0.4372]` m，23 样本，残差均值 3.03 mm / 最大 7.26 mm，旋转均值 0.56° / 最大 1.07°）。
- 同目录还有平台命名 JSON `双目侧身20261112.json`（`result.left.T_cam2base`，数值相同，**VAC 加载器读不了、现场没有用**）和 `stereo_calibration.yaml`。
- 未核对：这些文件由谁产出、谁拷贝（Codex 只读证据看不出）。
- 对 Q6/Q7/Q8 的含义：现场不依赖默认值（显式传了 `handeye`）；硬编码路径恰好指向存在的扁平文件，所以“格式不兼容”和“路径硬编码”在现场目前**没有造成故障**，只是换文件格式或位置就会故障。

### 12.4 TCP、URDF【C + V】

- 末端：软件上 `tip_link = right_dex1_tool_link`（解析器默认）；现场没有 TCP 标定文件；代码没有读 TCP 文件的路径；IK 的 `suction_tcp_offset_local = zeros`。现场同时有 ES80Z 真空接口；**物理末端装配（吸盘还是 Dex1）Codex 无法从文件确认，未核对**。
- URDF：`./g1_d.urdf` 的 SHA-256 前 8 位 `ca41e0e4` = VAC `master` 的 URDF（§6.3 已验证它与 body-watch 根目录 URDF 语义相同）。所以现场用的臂 + 相机链与 body-watch 一致；与 robot-dev-platform 的差异仍然只在升降参数与 `mid360`（哪份与实机一致仍是 Q10）。

### 12.5 后端与写者【C】

- 现场没有 `--arm-backend`：`arm_task_node` **直接用 `hal/arm_driver.py` 创建 `ChannelPublisher("rt/lowcmd")` 并写入**（DDS 直写路径）。没有 guardian、没有 core、没有 `/run/g1-motion/`。→ D5 的 100/200 ms 之争**在现场尚未生效**（那条路径还没部署）。
- 进程表里只有一个 lowcmd 写者（PID 8409）。Codex 按约束没有订阅 DDS，所以“没有不可见的其他 publisher”没有被证明。
- 风险事实：本体侧 18086 的 `g1d_remote_control_server.py --execute-enabled` 在收到请求时可启动 SDK 子进程（Codex 未调用、只读代码）；若该子进程会写 `rt/lowcmd`/`rt/arm_sdk`，它是第二个潜在写者路径（安全不变式 2）。**用途与是否会写机械臂：未核对**（第二轮 C2-04）。 **〔2026-12-10 第二轮已核对：该子进程是 `g1d_simple_control`，只用 `client.Move`，没有这两个主题；用户也确认是底盘遥控。见 §12.12 ④。〕**
- 另：Box 的 18090 是 web console；robot-dev-platform 的 guardian 默认目标是 `192.168.123.164:18090`（另一台机器），端口本身不冲突。

### 12.6 18081 视觉服务【C + V】

- 进程：PID 942，`/home/unitree/YOLO_YAN_COORDINATION`，`python scripts/cigarette_pose_yolo_server.py --bind 0.0.0.0 --port 18081 --yolo-device cuda:0 --yolo-model models/YanHe20class.pt`，`Restart=always`，Python 3.8，GPU。
- 版本：origin `logeee/YOLO_YAN_COORDINATION`，分支 `main`。Codex 报告的 HEAD 多了 1 个字符（41 位）；【V】我在上游历史里只找到一个“删去一位后存在”的提交：`77c349cde904279b8e6b10c1490ee43680c91f3d` = “Fix early plan frame timing provenance”，**2026-10-20**，比我盘点的 `d7b4c04`（2026-11-16）早 3 个提交（`9d63101` 11-13 自动模型路由、`ba70691` 11-16 路由文档、`d7b4c04`）。
- **工作树不干净**：`config/cigarette_pose_runtime.json`、`scripts/cigarette_pose_yolo_server.py`、`scripts/g1d_pose_adjust_service.py` 有本地修改，另有多个未跟踪模型与 server 备份。现场的 `/config/model_router` 能用（schema 2），而它所基于的上游提交早于“自动模型路由”提交 → 现场服务是**上游旧提交 + 本地改动**，不能等同于任何上游版本。
- 现场模型路由（`GET /config/model_router`）：`schema_version 2`；`default_model = models/yanhe20261030gongchangceshi.pt`（29 类：前 20 类同 `YanHe20class.pt`，另 `20:37023038, 21:34063131, 22:34063138, 23:42013100, 24:48090220, 25:42013010, 26:37010133, 27:34063148, 28:420130107`）；`label_routes = {"31019915": 该默认模型}`；`label_count 39`；`models` 共 6 个：`YanHe20class.pt`(20)、`yanhe20261030gongchangceshi.pt`(29)、`Liqun_Xiongmao_202605.pt`(2)、`SHYH(1).pt`(5：`0:zhonghua 1:kuanzhai 2:XiongMao 3:liqun 4:hetianxia`)、`cigarette_yolo11m.pt`(6)、`wenzhou261013.pt`(20，同 `YanHe20class.pt`)。启动参数写的是 `YanHe20class.pt`，运行时默认却是 29 类的 `yanhe20261030gongchangceshi.pt`（路由改过）。→ 印证 D3：同一标签 `XiongMao` 在现场路由里就有 3 个不同的 class id（`Liqun_Xiongmao_202605.pt` 是 1、`cigarette_yolo11m.pt` 是 5、`SHYH(1).pt` 是 2），必须以名称 + `model_id` 为准。
- 运行时配置：`updated_at 2026-11-19T14:39:07`；左内参 `fx 271.241, fy 271.223, cx 323.971, cy 249.899`；右内参 `fx 273.225, fy 273.401, cx 329.462, cy 278.647`；**`stereo.baseline_mm = 59.87`**（`/health` 的 `stereo_effective.baseline_mm` 同为 59.87）——既不是上游配置的 60.36，也不是 VAC YAML 的 59.76，三个数并存。
- `object_sizes` 只有 10 个旧标签；**20 个数字类名都没有显式尺寸**，`/health` 的 effective defaults 给它们补了默认尺寸（Q15 的疑问已证实）。
- 响应字段（`timestamp`、`capture_*`、`stereo_plane`）**未采样**（C-07 未授权），现场服务又带本地改动，所以这些字段现场是否存在仍然未知（第二轮 C2-03 用静态 grep 查）。

### 12.7 时间同步【C】

两台机器都是 systemd-timesyncd（无 chrony/PTP 证据；Box 上没有 `chronyc`），都显示已同步，但服务器不同（Box `ntp.ubuntu.com`、Jitter 24.8 ms；本体侧 `cn.pool.ntp.org`、Jitter 49.5 ms）。YOLO 的 `early_plan_timing` 文档把时钟映射不确定度上限定为 20 ms；timesyncd 报告的 NTP jitter 并不等于时钟误差，但量级已超过这个上限，**不能据此声明相机与臂之间的时间配准精度**（Q12）。

### 12.8 VLA 方案【C】

- 位置：`/home/unitree/unifolm-world-model-action/robot_client_unitree_g1_full_20260509/scripts/robot_client_vla.py`（另有 `robot_client_vla_gripper_boost.py`、`robot_client_vla_right_only.py`），在本体侧机器；外层仓库 origin `unitreerobotics/unifolm-world-model-action`，整个子目录是**未跟踪**的，无法绑定到提交（Codex 报的 HEAD 也多了 1 个字符）。
- 形态：命令行脚本，**不订阅 `/arm_control/task_command`**；`language_instruction` 是 CLI 参数；向 `base_url`（默认 `http://127.0.0.1:8777`）的 `/act` 发推理请求；默认 `robot_type=g1_dex1, action_horizon=25, exe_steps=16, observation_horizon=2, control_freq=15.0, chunk_pause=0.0, output_dir=./results`。
- 动作出口：`env.step(action)` → `G1_29_ArmController` 创建 `ChannelPublisher("rt/lowcmd")` 并 `Write`。**它若运行，自己就是 lowcmd 写者，不经过 `arm_task_node`/ArmPort/租约。** 采集时没有运行；历史上是否与 `arm_task_node` 同时运行过、当前副本是否可运行：未核对。
- 【I】docx §9 里列的“首版不暴露的参数”（`robot_type/base_url/action_horizon/exe_steps/observation_horizon/output_dir/control_freq/chunk_pause`）与这个脚本的 CLI 参数一一对应，说明 docx 里“PICK = 调用 VLA 脚本”指的就是旧版 `arm_task_node` 拉起这个脚本——这是推断，不是 Codex 的证据。
- 对 Q24 的含义：把 VLA 做成可切换方案时，**它必须改成经 ArmPort/租约出手臂（或与 `vision_ik` 在进程级互斥）**，否则会违反“一机一写者”。

### 12.9 作业平台载荷【C】

现有 journal 只有三次节点启动产生的 `NODE/RESET/IDLE` 状态；没有任何作业平台请求样本，也没有消费方读取哪些状态字段的证据。**未核对**。

**用户 2026-12-10 贴出的实际发布内容【用户】**（PICK，一条；PLACE、RESET 与统计仍待 Codex 第三轮 C3-01）：

```
{
  "task_id": "task_0001",
  "phase": "PICK",
  "target_object": "XiongMao"
  "target_height_m": 0.38
}
```

- 只有 4 个键：`task_id`、`phase`、`target_object`、`target_height_m`；**没有** `language_instruction`、`arm_side`（→ 缺省 RIGHT）、`vision`、`params`。与现行节点读取的字段一致（`parse_request` fd7c511 L308-370）。
- 粘贴件里 `"XiongMao"` 后缺一个逗号；我按粘贴笔误处理（照字面发出去的话，节点会按 `json.loads` 失败处理：`on_task_request` L262-269 → 状态 `REJECTED`、`error_code=INVALID_REQUEST`、`task_id="UNKNOWN"`）。conformance 夹具用补了逗号的版本。
- **机器人侧排查（用户转述；三条我都对照 fd7c511 代码核对过，一致）**：①只发 `language_instruction`（PICK）：缺 `target_object` → 请求被拒（对应代码 L332-336：`ValueError` → `INVALID_REQUEST`）；②`PLACE/RELEASE`：被接受，`language_instruction` 被忽略；③两个字段都给：只用 `target_object`，`language_instruction` 无作用（两棵部署树 grep `language_instruction` 均 0 命中）。
- **一个边角**：PICK 缺 `target_object` 但带 `params.target_torso` 或 `params.mock_torso` 时**会被接受**（`target_object` 自动变成 `debug_direct_target`，L332-334）；所以“只发语言字段就一定被拒”不适用于带这两个调试参数的请求。

### 12.10 Codex 回填里的转录错误（用到哪个，哪个要重核）

回填文件里有 5 个十六进制值比应有长度多 1 个字符（SHA-256 应为 64 位、git 提交应为 40 位）：Box 的 `node/arm_task_node.py` 哈希（65 位）、YOLO HEAD（41 位）、unifolm HEAD（41 位）、`/config/model_router` 的 `revision`（65 位）、`cigarette_pose_runtime.json` 的 SHA-256（65 位）。我已用仓库内容还原了前两个（见 §12.2、§12.6）；其余三个、以及所有 64 位但**没有**被我交叉验证的值，在 Codex 重发之前**不要当作精确标识使用**（可当作“存在差异”的线索）。64 位且已被我验证匹配的：`pick_config.py`、`transforms.py`、`pick_planner.py`、`vision_driver.py`、`motion_executor.py`、手眼文件。

### 12.11 这轮仍然未核对的事实

**〔第二轮后更新：现场部署目录与 fd7c511 是否一致、18086 会不会写机械臂、18081 响应字段的静态存在性，均已在 §12.12 回答；其余仍未核对项见 §12.12 ⑧。〕**
物理末端（吸盘/Dex1）；手眼文件的产出与拷贝者；现场部署目录的其余文件与 fd7c511 是否一致；18081 实际响应字段（需 C-07 授权或静态核对）；18086 服务会不会写机械臂；作业平台实际载荷；历史上 VLA 与 `arm_task_node` 是否同时运行过。

### 12.12 Codex 第二轮回填（2026-12-10 15:28–16:24）与我的交叉验证

回填文件：`onbox-findings/20261210_robot-192.168.40.47-round2.md`、`…_unitree-192.168.123.164-round2.md`、`…47.manifest.tsv`、`…164-c2-03.patch`（已扫描，无口令/token）。标记同前：【C】Codex 报告、【V】我验证。

**① Box 部署目录 = fd7c511 的内容【C + V】**（C2-01，881 个文件）。我把清单逐个与 `fd7c511`（366 个文件）比对：
- 125 个字节完全相同；226 个只是**换行符不同**（Box 上是 CRLF，仓库里是 LF；把仓库内容转成 CRLF 后哈希逐个相同）——其中包括 `g1_d.urdf`（Box 哈希 `ca41e0e4…`，即运行时 URDF = fd7c511 根目录 `g1_d.urdf` 的 CRLF 版，几何相同）、`ik_5d_suction_solver.py`、`urdf_robot_model.py`；
- 另有 5 个（含 **`hal/arm_driver.py`**、SDK `channel.py`、3 个 `legacy/*`）与 2026-11-23 基线快照 `031a203` 里的字节版本相同；`diff --ignore-cr-at-eol` 对 fd7c511 版本为空，即内容相同、只有换行符不同；
- **7 个文件我无法用换行符差异解释**：`README.md`、`README_zh.md`、`scripts/move_right_arm_to_q_verify.py`、`deploy/start_arm_task_node_refactor.sh`（比仓库小 23 字节）、`deploy/vision-arm-task-node-refactor.service`（小 23 字节）、`models/g1_dex1_1/g1_d.urdf`、`web_console/config.py`（大 4 字节，且 `backups/date-time-retention-20261119-171237/` 里有 web_console 的备份，说明 11-19 改过）。哈希给不出内容，只能说“现场有本地改动或混合换行”。**对运行路径的影响：启动脚本和 `deploy/*.service` 现场不用（见 §12.1）；`web_console/config.py` 属于 18090 的控制台，不在本轮接口范围内。**
- Box 独有 518 个文件：`.web-console-deps/` 494 个（控制台的第三方依赖，2026-07-28）、`backups/` 22 个（`lowcmd_diag_20260907…`、`date-time-retention-20261119…`、两份旧 systemd 单元）、`log.txt`、1 个 zip。仓库独有只有 3 个（`.gitignore` 和两张媒体图）。
- 结论：**Box 的运行代码就是 fd7c511（只差换行符），没有隐藏的第二套代码**。与 `deployed/body-watch@5057fbe` 比对：相同 120、不同 243、Box 独有 518、仓库独有 42（body-watch 比 fd7c511 多 46 个文件）；这 243 个我没有逐个分类，不下结论。

**② 十六进制值复核【V】**（C2-02）：9 个 Box 值的 64 位格式全部正确，其中 **7 个与 fd7c511 逐字节一致**（`arm_task_node.py = eebfc1e4…`、`pick_config.py`、`transforms.py`、`pick_planner.py`、`vision_driver.py`、`motion_executor.py`，加手眼 `797d555d…`）；启动脚本 `401ff8c2…` 与 fd7c511 的 `0ad05c66…` 不同（现场不用它）。164 上：YOLO HEAD `77c349cde904279b8e6b10c1490ee43680c91f3d`（40 位，与我之前还原的一致）、unifolm HEAD `3e198de68de55f93f24b3ad623dd499390aaee45`（40 位）、运行配置 SHA `7297645c…`（64 位）。**仍有两个值是错的**：`SHYH(1).pt` 的哈希（Codex 写的是 65 个字符，自称 64）和 `/config/model_router` 的 `revision`（hex 部分 65 个字符，自称总长 71）。后者在两轮转录里各多一个字符且位置不同，两轮各删一个字符能得到同一个 64 位候选 `a46daf1c2368b0fe0962f9a91048678399c3b432441b23ceeeade81b28499a39`【推断】，需要 Codex 用比较命令确认（第三轮 C3-07）。**教训：Codex 的“字符数”不是从命令得到的，不能当校验用。**

**③ 18081 现场静态核对【C】**（C2-03）：HEAD `77c349c`（2026-10-20）；工作树有 3 个修改文件（`+919/−84`）：`config/cigarette_pose_runtime.json`（2026-11-19 14:39）、`scripts/cigarette_pose_yolo_server.py`（2026-11-16 21:32）、`scripts/g1d_pose_adjust_service.py`（2026-11-06 17:30）；7 个未跟踪文件（3 个模型、4 个 server 备份）。
- **现场 `cigarette_pose_yolo_server.py` 里有**（行号）：`capture_timestamp_unix_s` 2370、`capture_frame_id` 2371、`timestamp_source` 2372、`capture_timing_verified` 2373、`stereo_plane` 2323/2481、`coordinate_contract` 2105/2169/2359/2482、`VISION_RESULT_SCHEMA_VERSION` 127/2165、`model_router`（27 处）。**没有**：顶层 `"timestamp"`、`frame_received_timestamp_unix_s`、`feature_epipolar_ransac`（后者在 `cigarette_pose_optical_api.py` L379）。`scripts/vision_capture_timing.py` 存在，`integrations/early_plan_timing/` 存在，`docs/model-router-api.md` **不存在**。
- → 静态上，**现场响应里应当有 `capture_*` 四个字段和 `stereo_plane`，没有顶层 `timestamp`**。部署线 `hal/vision_driver.py` 读的顶层 `timestamp`（见 §2.2）在现场响应里没有来源——这与我之前对上游 `main` 的判断一致，现在对现场代码也成立。**这是静态证据，运行时是否真的填充、值是什么，仍需 C-07 授权采样或实际日志。**
- 运行配置的本地改动（补丁里可见）：标定内参与立体外参在 2026-11-19 重标（`fx 271.24`、`baseline_mm 59.87`、`R/T` 全换）；`object_sizes` 里 `XiongMao` 由 161×95×40 mm 改为 **165×100×77 mm**，`Xizi_Liqun` 的高改为 77 mm，并给各物体加了 `cigarette_id`、`name`。（`BaiYan/HuangShan/LiQun…` 仍是 20 mm 高。）

**④ 18086 远程控制服务【C】**（C2-04，只读代码，未调用）：unit `g1d-remote-control.service`（enabled、active），`0.0.0.0:18086`（PID 958，`python3`），环境 `REMOTE_CONTROL_EXECUTE_ENABLED=1`、接口 `eth0`；HTTP：GET `/health`，POST `/api/command`、`/api/stop`；**静态代码没找到鉴权，CORS 为 `*`**。执行请求时运行 `/home/unitree/unitree_sdk2/build/bin/g1d_simple_control <iface> <action> <speed> <duration>`，停止是同一个二进制加 `<iface> stop`。服务代码里没有 `ChannelPublisher`、`rt/lowcmd`、`rt/arm_sdk`；`g1d_simple_control.cpp` 只用 `client.Move`（L50、129–135），没有这两个主题。Box 的 `scripts/`、`web_console/`、systemd 里没有任何地方调用 18086。→ 与用户说法一致（底盘移动遥控、不操纵机械臂）。**一个观察**：节点的升降急停 `HeightDriver.stop` 也是 SSH 运行 `g1d_simple_control <iface> stop`（§1.6），而这个二进制只用了 `client.Move`；它能不能停住升降我无法从这里判断，留给 C3-05 看 `g1d_height_control` 的源码。

**⑤ 作业平台载荷【C】**（C2-05）：`~/.ros/log`、`/var/tmp/vision_arm_lowcmd_runtime/`（只列元数据）、`vision-arm-web-console.service` 的 journal 都没有 PICK/PLACE/RESET 载荷；静态确认 `scripts/arm_web_console.py:26`（默认话题 `/arm_control/task_command`）、`web_console/ros_bridge.py:49`（创建 ROS `String` publisher）、`web_console/config.py:116`。**新线索**：历史日志里有 rosbridge 客户端尝试发布 **`/g1d_body_control/task_command`** 和 `/arm_control/task_command` 的记录，以及 **`g1d_arm_command_http_relay` 监听 18088** 的记录——很可能作业平台走的是“HTTP → 18088 relay → ROS 话题”，relay 的日志才是“发布记录”（→ 第三轮 C3-06）。

**⑥ 时间同步【C】**（C2-06）：Box：timesyncd，服务器 `ntp.ubuntu.com`，Stratum 2，offset −20.935 ms、delay 172.123 ms、jitter 32.033 ms，无 chrony/linuxptp 包。164：timesyncd，服务器 `cn.pool.ntp.org`（配置 `ntp.aliyun.com ntp.tencent.com cn.pool.ntp.org`），Stratum 2，offset +27.646 ms、delay 195.751 ms、jitter 15.348 ms；**chrony 3.5 已安装但未启用**，无 PTP。→ 两台机器各自对着公网服务器、延迟 170–200 ms；两个 offset 是相对各自服务器的单次快照，两个 offset 符号相反；若两个服务器彼此一致，两机之间的时间差点估计约 |−20.9 − 27.6| ≈ 48.6 ms（各自 jitter 15–32 ms，另有不确定度），**超过 inventory §2 里记的“时钟映射不确定度上限 20 ms”**。这是 `time-sync.md` 要用的实测依据（只作量级参考，一次快照不能当规格）。

**⑦ VLA 副本【C】**（C2-07）：`robot_client_vla.py` 16004 B（`d0b9b506…`）、`robot_client_vla_gripper_boost.py` 17890 B（`61f0cdcd…`），均 mtime 2026-05-09；`robot_client_vla_right_only.py` 不在指定目录（在另一个 `unitree_deploy/scripts/` 路径下）；没有 VLA/robot_client 的 systemd 单元，8777 没有人在听。→ VLA 现场不是常驻服务。

**⑧ 仍然未核对（转第三轮）**：作业平台载荷样本（C3-01、C3-06）、`g1-kinematics` 现场状态（C3-03）、18080 吸盘服务（C3-04）、升降路径（C3-05）、两个哈希（C3-07）、`/home/robot` 其他副本与多台 Box（C3-02）。

### 12.13 Codex 第三轮回填（2026-12-10 18:58–19:13）与我的交叉验证

回填文件：`onbox-findings/20261210_robot-192.168.40.47-round3.md`、`…_unitree-192.168.123.164-round3.md`（已扫描，无口令/token；`***` 只出现在抬头的脱敏说明里）。C3-01～C3-07 都有回复。标记同前：【C】Codex 报告、【V】我验证、【I】我的推断。

**① 作业平台的发布记录（C3-01）【C + V】**：在 Box 本地 SQLite `/home/robot/.local/share/vision_arm_control/arm_web_console.sqlite3`（8,138,752 B，只用 `mode=ro` + `SELECT` 读；没有拷贝）。表 `operations`（239 条，2026-07-28 10:49 → 2026-11-27 10:39，我核对了 epoch 换算）和 `status_events`（250 条，2026-11-26 13:57 → 2026-12-08 11:31）。
- 统计：phase `E_STOP=73、PICK=62、PLACE=12、RESET=88、RESUME_HOME=4`；`target_object` 非空 43 条，取值 `31019915=31、33013181=2、33013189=3、XiongMao=7`；`language_instruction / language_prompt / strategy / strategies / vision` 全是 0 条；`params` 239 条（每条都有）；`arm_side` 16 条；**`target_height_m` 只有 1 条**，`0.9`，是 2026-11-06 操作员网页发的 PICK（`arm_pick_31019915_…`），不是平台发的。
- **平台发的原文**（`actor=ROS/HTTP relay`、`client_ip=ros2`、`delivery_status=EXECUTED`；`task_id` 形如 `platform_<UUID>`）：
  - PICK（2026-11-27 10:39:10）：`{"task_id":"platform_882be714-…","phase":"PICK","target_object":"","params":{}}`，状态回包 `exec_status 2 / DONE / stage DONE`，带 `vision_result{model_id, model_path, selected_label "31019915", selected_class_id 0}`；
  - RESET（10:39:43）：同样形状，`target_object:""`，回包 `DONE`、`stage IDLE`。
  - 操作员网页发的 PLACE（2026-11-26 14:27，`actor=operator`、`client_ip=192.168.40.46`、`delivery_status=PUBLISHED`）：`{"task_id":"arm_place_…","phase":"PLACE","target_object":"","params":{}}`，回包 `DONE`。
  - 状态回包的真实字段：`task_id, phase, arm_side, exec_status, status_text, stage, error_code, error_message, message, timestamp`，PICK 完成时多一个 `vision_result{…}`。
- **与你贴的载荷有三处不同**：①记录里没有 `target_height_m`；②平台 PICK 的 `target_object` 是**空串**；③多了 `"params":{}`。你贴的 `task_0001 / XiongMao / 0.38` 在 Codex 给出的统计里没有出现（它没有逐条列 task_id，我不下“库里没有”的结论）。
- **与代码矛盾，已列为疑点【V】**：fd7c511 的 `parse_request`（`node/arm_task_node.py` L332-336）对 PICK 且 `target_object` 为空且没有 `params.target_torso/mock_torso` 的请求直接抛 `ValueError`，应得 `REJECTED/INVALID_REQUEST`；但这条记录的回包是 `DONE`，还带 `selected_label`。节点文件 mtime 是 2026-11-26 11:01，早于这条记录，所以不能用“当时跑的是旧代码”轻易解释（进程可能更早启动，没有核对）。→ 第四轮 C4-02/C4-03。**在查清之前，规范里“PICK 的 `target_object` 是否必填”不写死。**
- 小注：库文件 mtime（11-26 14:12）早于最新记录（11-27 10:39），可能是 WAL 模式下主文件没更新【I，未核对】。库里 `operations` 在 11-27 之后没有新记录，而 `status_events` 到 12-08，所以这份审计不一定覆盖最近两周。

**② “现状”补证（C3-02）【C + V】**：运行进程 PID 8409，cwd `/home/robot/vision_arm_control_refactor`，命令行同 §12.1（没有 `--arm-backend`、`--workspace-obstacles`、任何 `--lift-height-*` / `--height-*`）。部署目录**没有 `.git`**，没有 `VERSION/COMMIT/MANIFEST` 类文件，只有 `docs/release_notes_20260902.md`。→ 现场“现状” = `base/deployed-d6a5522@fd7c511`（靠清单比对，不靠元数据），与 `deployed/body-watch@5057fbe` 不同。
- `/home/robot/` 下还有：`vision_arm_control`（约 519 MB，是 Git 仓库，HEAD `e9942e1c…`、`main`，`third_party/YOLO_YAN_COORDINATION` 有修改）、多份 `vision_arm_control_coupled_ik_*`、`yx`（377 MB）、`backup_pre_arm_side_20261113`、`backups`、`embodied-model-platform-g1d-20260915`（5.6 GB）、`embodied-platform-recovery`、`groot_g1d`、`robot_control_origin`。**另有一份 RDP 克隆 `/home/robot/abyss/project/robot-dev-platform`，分支 `feat/cmd-monitor`，HEAD `f44a3bd1f3c9…`**。我查了：`origin` 上没有叫 `feat/cmd-monitor` 的分支，这个提交在我本地也没有，所以**可能是只存在于 Box 上的未推送提交**【I】。它是不是在运行，Codex 没查。
- `~/.ssh/config` 只有别名 `github-yx`、`macos-yx`（127.0.0.1）、`ali`（一个公网地址）；`/etc/hosts` 没有别的 Box。→ 没有“另一台 Box”的线索。

**③ g1-kinematics（C3-03）【C】**：Box 和 164 都没有 `g1_kinematics*` 目录；`pip list` 没有 `g1_kinematics`、pinocchio、coal；164 有 `ros-foxy-ompl 1.5.0`；没有 `G1_KINEMATICS_PATH`、`G1_SNAPSHOT_DIR`、障碍物环境变量；启动命令没有 `--workspace-obstacles`。→ 现场没有部署避障，与 fd7c511 没有避障层一致。

**④ 吸盘真空链路（C3-04）【C + V】**：我读了 `hal/suction_driver.py`：节点**通过 SSH 到 164（`DEFAULT_API_SSH_HOST`）运行 `curl -sS -X POST http://127.0.0.1:18080/api/v1/command`**，请求体 `{"command":"suck"|"release"|"init","wait":true,"wait_timeout":…}`（L97-116），状态读 `/api/v1/status`，健康读 health URL。所以“本机 18080”是 **164 的 18080**：`suction-api-proxy.service` → `/home/unitree/es80z_api_proxy/suction_api_proxy.py`（15,445 B，mtime 2026-09-09）监听 **`0.0.0.0:18080`**（PID 1198，用户 `unitree`），是把非 UI 请求转发到上游的 HTTP 反向代理（上游地址 Codex 脱敏了）；**静态代码没找到鉴权**；UI 里有 `init/suck/release/stop/set_params`；没有 `rt/lowcmd`、`rt/arm_sdk`、`ChannelPublisher`。仓库里另一份 `services/es80z_api_proxy/server.py`（4,378 B）**不是在跑的那份**。Box 自己的 18080 是另一个服务（Java，`digitaltwins-payload-service` 7.6.0-SNAPSHOT，用户 `robot`，未读内部），Box 的 18089 是 `es80z-api.service`（ES80Z Modbus）；按我对代码的读法节点不走 Box 的 18080。

**⑤ 升降路径（C3-05）【C + V + I】**：
- **Box 和 164 都没有 28087 监听**（我之前以为的端口）。164 的 `g1d-lift-height.service`（enabled，PID 956）运行 `/home/unitree/G1D_SLAM/scripts/g1d_lift_height_service.py`，提供 `/api/lift_height`，**代码默认端口是 28089**。
- `g1d_height_control`（3,861,576 B，sha256 `a4636324…18a`）和 `g1d_simple_control`（3,675,672 B，sha256 `363e9d81…85cf`）都在 164 的 `unitree_sdk2/build/bin`，源码在 `example/g1/g1d/`；前者命中 `rt/hispeed_state`、`target_height_m`、`HeightAdjust`、`ChannelSubscriber`；后者用 `client.Move` 和 **`client.HeightAdjust`**，没有 `rt/lowcmd`、`rt/arm_sdk`、`ChannelPublisher`。→ 之前我担心的“`g1d_simple_control … stop` 只停底盘、不停升降”，**现在知道它同时有 `HeightAdjust` 客户端调用，能不能停住升降还要看那一段源码**（第四轮）。
- Box 和 164 的 journal（14 天）都没有 `[height_driver]` / `height_adjust` 日志 → 近两周没有一次带 `target_height_m` 的任务真正走到升降；也没有真实的 `target_calc` 数据（我想用它回答“0.38 − 0.7 为什么是负数”的疑点，**没有拿到**）。
- **【I，我的推断，没有运行验证】在现场这套启动参数下，PICK 带 `target_height_m` 会失败**：启动命令没有 `--lift-height-status-url`，所以默认读 Box 本机的 `http://127.0.0.1:28087/api/lift_height`；那里没有监听 → `read_lift_height_status` 抛 `HeightAdjustError`（`hal/height_driver.py` L166 起，错误文字 “Cannot read robot lift height status from …”）→ PICK 里这一步是致命的（`arm_task_node.py` L839 `raise TaskError("HEIGHT_ADJUST", …)`）→ 任务 `FAILED`。PLACE 因为是非致命，只发警告继续。要不要这样，需要你确认（见大纲 Q37）。

**⑥ 作业平台入口 18088（C3-06）【C】**：Box 上 PID 3535（用户 `robot`）运行 `/home/robot/arm_command_relay.py --host 0.0.0.0 --port 18088 --topic /arm_control/task_command`，类名 `g1d_arm_command_http_relay`，创建 `std_msgs/msg/String` publisher；`GET /`、`/health`、`/api/health` 返回健康信息，**`POST /api/arm_task`（或 `/arm_task`）读 JSON，没有 `command` 字段时用 `task_id`、`phase`、`target_object` 三项组装命令，然后向 `/arm_control/task_command` 重复发布**；源码里**没有鉴权分支，也没有请求体日志或轮转**。journal 统计 `GET=31065、POST=0`（只有健康检查，没有请求载荷）。164 没有 18088；164 上 `/g1d_body_control/task_command` 的订阅者是 `services/g1d_body_control/node.py`（行 569-570）和 `/home/unitree/g1d_body_control/g1d_body_control_node.py`（行 568-569），状态话题 `/g1d_body_control/task_status`，类型 `std_msgs/msg/String` JSON；没有请求日志。
- 我的推断【I，未读 relay 源码】：①C3-01 里平台那几条的形状（只有 `task_id/phase/target_object/params`）与“relay 缺 `command` 时用三项组装”吻合，**也就是说：平台经 relay 发来的 `target_height_m`、`arm_side`、`vision` 等字段，除非平台直接给整段 `command`，否则会被 relay 丢掉**；②relay “重复发布”意味着节点会收到同一 `task_id` 的多条相同消息；我读了 fd7c511 的 `on_task_request`（L262-300）：**没有按 `task_id` 去重**，第一条开始执行后，后到的重复消息会得到 `REJECTED / BUSY`（L296-298），状态话题上同一个 `task_id` 就会同时出现 `RUNNING…` 和 `REJECTED/BUSY`。重复几次、间隔多久不知道（C4-01）；**平台是否被这条 `BUSY` 迷惑，现场没有证据**。→ 第四轮 C4-01。
- **安全提示**：这是接口里最重要的入口，它绑定在所有网卡上、没有鉴权，同一网络里的任何主机都能用 `POST /api/arm_task` 让手臂执行 PICK 或发 E_STOP 之类（取决于 `phase`）。

**⑦ 两个哈希复核（C3-07）【C + V】**：Codex 这次用 `fold -w 8` 分组和 `wc -c`，我拼回去核对：`/config/model_router` 的 `revision` = `sha256:a46daf1c2368b0fe0962f9a91048678399c3b432441b23ceeeade81b28499a39`（64 位，与我推出的候选值**完全相等**，命令也报“相等”）；`models/SHYH(1).pt` 的 SHA-256 = `3f1826a1f4aef909131e87ea11b49c5179a9924234dec2208c99f07d0441bd0e`（64 位；第二轮转录里多了一个 `b`）。F16 关闭。

**⑧ 仍未核对**：平台 PICK 的 `target_object` 为空为什么还能成功（C4-02/C4-03）；relay 的字段透传和去重（C4-01）；升降服务/二进制的数值口径与停止行为（C4-04）；Box 上 RDP 克隆是否在跑。

