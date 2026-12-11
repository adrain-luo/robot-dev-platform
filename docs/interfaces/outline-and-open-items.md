# 接口规范 · 文档大纲 + 待确认项（第四版，已并入 2026-12-10 两批答复）

> 状态：**草稿（第四版：已并入 Codex 第一轮现场核对，以及用户 2026-12-10 对 Q1/Q10/Q11/Q14/Q16/Q22/Q25–Q32 的第二批答复，见 §0.2）**。证据见 `inventory.md`（§12 是现场核对）；任务单与提示词见 `codex-requests/`；Codex 回填见 `onbox-findings/`。
> 基线：见 inventory §0；所有结论带「仓库@分支」。**现场 Box 实际运行 `base/deployed-d6a5522@fd7c511`，不是 `deployed/body-watch`**（inventory §12.2）。
> 不动的东西：心跳 50 ms / 250 ms、setpoint 有效期 100 ms、E-STOP/PAUSE、一机一写者、碰撞检查不是安全功能、默认 `--arm-backend dds` / `--motion-core inprocess`。本轮仍然只写文档，不写代码。

## 0. 2026-12-10 你的答复，已按这样落实

| # | 你说的 | 我怎么落实 |
|---|---|---|
| D1 | 现用字段是 `target_object`，`language_instruction` 已省略；docx 没更新 | 外部接口规范**以部署线为准**（`target_object`）。docx 照常转录成 Markdown，但页首标“已过期，仅作历史参考”，不一致清单里记为“字段重命名”（语义同为 YOLO label：SFY@main 的 `arm_task_node.py` L498 就是 `yolo_label = request.language_instruction`）。Q3 关闭 |
| D2 | 此前做过“控制 + VLA”方案；期望 PICK 能做成**可切换路径/方案** | 规范里为 PICK 增加“策略（strategy）”的位置，现状只有 `vision_ik` 一种（VAC 与 SFY 两棵树 grep `vla` 都是 0 命中，**VLA 代码不在这两处**）。VLA 代码在哪里 → Codex 任务 C-08。切换器的具体形态 → 新增 Q24（你来定） |
| D3 | class id 不同没关系；视觉侧有动态路由，按实际名称自动配置，测试页面也配了 | 同意，Q15 基本关闭：规范里**标签 = 路由配置给出的名称字符串，`model_id` 同带，`model_class_id` 只作调试字段**，不写 id 对照表，也不在规范里硬编码标签集合。唯一的提醒见 Q15 |
| D4 | 手眼文件格式、路径可请 Codex 单独查实际使用 | 已写成 Codex 任务 C-01/C-02（只读）。结论回来前，规范里相关处标「未在 Box 核对」 |
| D5 | 不确定的整理出来、需求传 Git、Codex 实机排查 | 本文 §2 把待确认项分成三类（你来定 / 交 Codex / 我继续纸面推进）；Codex 任务单在 `codex-requests/`。**推送到哪个仓库/分支见 Q25** |
| D6 | Q24 批注：PICK 可以“通过是否输入可选 language 语言指令来区分”，或者我来提议 | 采纳为**默认判别方式**：只给 `language_instruction`（没有 `target_object`）→ VLA，其余 → `vision_ik`。另外补两条护栏（显式 `strategy` 可覆盖；两个字段都给时保持现行行为），原因见 Q24。Q24 改为“待你确认最终规则”，不再是开放题 |

### 0.1 Codex 第一轮现场核对的结果（2026-12-10）

| # | 现场事实（出处 inventory §12） | 对规范/待确认项的影响 |
|---|---|---|
| F1 | **现场运行 `base/deployed-d6a5522@fd7c511`（12-04 旧版）**：无技能层、无 `--arm-backend`、无避障路径检查；`deployed/body-watch`（12-08）比它多 46 个文件 | 规范“现状”分两列：**现场(fd7c511) / 目标(body-watch)**；新增 Q27 |
| F2 | 外部接口在两个版本上一致（`target_object`、`arm_side`、状态字段、phase 集合、错误码）；body-watch 只多加性字段 `foreign_lowcmd_writer`、`lowstate_stale`、`LOWSTATE_STALE` | `external-arm-task-api.md` 的 v1 以交集为准，多出的标“body-watch 起”；conformance 草稿两版都能跑 |
| F3 | 现场 `--transform-source handeye`（显式传），读全局常量路径的**扁平** JSON，与仓库入库文件逐字节相同；平台命名 JSON 在同目录但没被用 | Q6/Q7/Q8 的事实已齐：现场没有故障，只是脆弱；canonical 格式仍是设计选择 |
| F4 | 现场 URDF = VAC master 的（`ca41e0e4`），与 body-watch 根目录语义相同 | Q10 剩下的只是“RDP 的升降/mid360 差异哪份与实机一致” |
| F5 | 现场是 DDS 直写 `rt/lowcmd`，没有 guardian/core；本体侧 18086 的远程控制服务能起 SDK 子进程（用途未知） | D5 的 100/200 ms 在现场尚未生效（Q11 降优先级）；新增 Q28 |
| F6 | 18081 现场 = 上游 `77c349c`（2026-10-20）+ 本地改动；模型路由现场可用，默认 29 类模型；基线 59.87 mm（三个数并存）；数字类无显式尺寸 | Q15 余项已证实；Q21/Q12 需要静态核对 → 第二轮；新增 Q29 |
| F7 | VLA 代码在本体侧机器，是自带 CLI、直接写 `rt/lowcmd` 的独立脚本 | Q24：VLA 要变成“可切换方案”，必须改走 ArmPort/租约或与 `vision_ik` 进程级互斥 |
| F8 | 时间同步是 timesyncd（两台服务器不同，jitter 24.8/49.5 ms），无 chrony/PTP | Q12：规范不得声明配准精度；新增 Q30 |
| F9 | Codex 回填里 5 个十六进制值多了 1 个字符（我已还原 2 个） | 第二轮 C2-02 让 Codex 重发 |
| F10 | 作业平台载荷样本没有（日志里只有启动状态） | 新增 Q31：你直接贴一条真实 JSON 即可 |

### 0.1b Codex 第二轮现场核对的结果（2026-12-10 15:28–16:24；详见 inventory §12.12）

| # | 现场事实 | 对规范/待确认项的影响 |
|---|---|---|
| F11 | **Box 的运行代码就是 fd7c511，只差换行符**：881 个文件里 125 个字节相同、226 个只是 CRLF（仓库为 LF）、5 个是同内容的混合换行版本（含写 `rt/lowcmd` 的 `hal/arm_driver.py`）、**7 个有本地差异**（`README.md`、`README_zh.md`、`scripts/move_right_arm_to_q_verify.py`、`deploy/start_arm_task_node_refactor.sh`、`deploy/vision-arm-task-node-refactor.service`、`models/g1_dex1_1/g1_d.urdf`、`web_console/config.py`；都不在 `arm_task_node` 的运行路径上，`web_console/config.py` 属控制台）；没有隐藏的第二套代码 | Q2、Q27 关闭：“现场”列按 fd7c511 写；`models/g1_dex1_1/g1_d.urdf` 不是运行时 URDF（运行时是根目录 `g1_d.urdf` = `ca41e0e4`） |
| F12 | 18081 现场静态代码：有 `capture_timestamp_unix_s/capture_frame_id/timestamp_source/capture_timing_verified`、`stereo_plane`、`coordinate_contract`；**没有顶层 `"timestamp"`**；本地改动含 2026-11-19 重标定（基线 59.87 mm）和 `XiongMao` 尺寸 165×100×77 mm | Q12：`perception.md` 的“现场”列可写这些字段（静态证据，运行时未采样）；部署线 `vision_driver` 读的顶层 `timestamp` 在现场没有来源，需要记为不一致 |
| F13 | 18086：`0.0.0.0` 监听、`REMOTE_CONTROL_EXECUTE_ENABLED=1`、**静态代码没找到鉴权**、CORS `*`；执行 `g1d_simple_control`（只用 `client.Move`，无 `rt/lowcmd`/`rt/arm_sdk`） | Q28 的结论成立（不写机械臂）；另引出 Q36（不在接口范围，只是安全提示） |
| F14 | 时间同步实测：Box −20.9 ms（延迟 172 ms，jitter 32 ms）、本体侧 +27.6 ms（延迟 196 ms，jitter 15 ms）；各自对公网服务器；两机点估计相差约 48.6 ms；本体侧装了 chrony 但未启用 | Q30：`time-sync.md` 的实测依据；超过之前记的 20 ms 时钟映射上限 |
| F15 | 作业平台载荷仍无样本；新线索：`g1d_arm_command_http_relay` 监听 **18088**，历史日志里有 rosbridge 客户端发布 `/g1d_body_control/task_command` 与 `/arm_control/task_command` | Q31：PLACE/RESET 样本改由 C3-06 去查 relay 日志 |
| F16 | 两个十六进制值仍抄错（`/config/model_router` 的 `revision`、`SHYH(1).pt` 的 SHA-256 都是 65 个字符）；Codex 自报的字符数不可信 | 新增 C3-07：用比较命令而不是人工转录 |

### 0.1c Codex 第三轮现场核对的结果（2026-12-10 18:58–19:13；详见 inventory §12.13）

| # | 现场事实 | 对规范/待确认项的影响 |
|---|---|---|
| F17 | 作业平台发布记录在 Box 本地 SQLite（239 条 `operations`）。**平台实际发的 PICK/RESET：`{"task_id":"platform_<UUID>","phase":"PICK","target_object":"","params":{}}`**，`target_object` 是空串，没有 `target_height_m`；回包 `DONE`。库里 `language_*`、`strategy` 全是 0 条；`target_height_m` 只有 1 条（操作员网页发的 0.9，11-06） | Q31 样本入账；Q24 的前提再次确认；与你贴的载荷有三处不同，且与 fd7c511 的 `parse_request` 矛盾 → Q37 |
| F18 | 现场运行树 = `fd7c511`（靠清单比对）；部署目录没有 `.git`、没有版本文件；Box 上另有一份 RDP 克隆（`feat/cmd-monitor`，HEAD `f44a3bd`，`origin` 上没有这个分支和提交，可能只在 Box 本地）；没有别的 Box 的线索 | Q27 关闭；Box 上的未推送提交提示你留意 |
| F19 | 现场没有 `g1_kinematics`、pinocchio、coal，没有 `--workspace-obstacles` | Q16：避障现场未部署；`avoidance.md` 的“现场”列写“未部署” |
| F20 | 吸盘真空命令的真实路径：节点 → SSH 到 164 → `curl 127.0.0.1:18080/api/v1/command`（164 的 `suction_api_proxy.py`，`0.0.0.0:18080`，静态没找到鉴权）；Box 自己的 18080 是另一个 Java 服务，节点不走它 | Q32/Q33：`end_effector profile` 的 IO 接口按这条写；并入 Q36 的“无鉴权入口”清单 |
| F21 | **升降状态服务在 164 的 28089，不在默认的 28087**；Box 和 164 都没有 28087 监听；启动命令没有 `--lift-height-status-url`；近 14 天没有任何 `[height_driver]` 日志 | Q35：我推断在这套参数下 PICK 带 `target_height_m` 会 `HEIGHT_ADJUST` 失败（未运行验证）；0.38 − 0.7 的疑点没有拿到数据 → C4-04 |
| F22 | **18088 作业平台入口（`arm_command_relay.py`，`0.0.0.0:18088`）：无鉴权、无请求日志**；`POST /api/arm_task`，缺 `command` 时只用 `task_id/phase/target_object` 组装（所以 `target_height_m` 等字段会被丢），然后**重复发布**；journal 只有健康检查 `GET`（31065 次），没有 `POST` | 并入 Q36（升级为手臂入口）；Q38（重复消息）；relay 源码待读 → C4-01 |
| F23 | 节点对同一 `task_id` 的重复消息不去重：后到的得到 `REJECTED / BUSY` | Q38 |
| F24 | 两个十六进制值已核对：`revision = sha256:a46daf1c…499a39`（64 位，相等），`SHYH(1).pt = 3f1826a1…441bd0e`（64 位） | F16 关闭 |

### 0.2 你的第二批答复（2026-12-10）与落实

| Q | 你说的 | 我怎么落实 |
|---|---|---|
| Q25 | 已经解决；Codex 问题清单已上传；文档位置我定 | 文档仍放 `robot-dev-platform` 分支 `draft/interface-spec` 的 `docs/interfaces/`；Codex 回填走 `draft/interface-spec-onbox-findings`。关闭 |
| Q1 | 按推荐，但最好不要放同事 `main`；`main` 留着实时同步最新代码 | 规范文档**不进 `main`**，我也不向 `main` 推任何东西；留在草稿分支，你审完合到你的 `safety/integration`（或你另指的分支）；契约版本文档写 1.3。（实际依赖：`g1-kinematics` 的换末端工具读 `main` 上的 `instances/bwt-g1d1/calib/tool_models/`，`main` 保持同步确实有用。）关闭 |
| Q10 | 升降实际范围待测试，本侧功能暂不涉及升降 | 规范声明接口只依赖“torso 为根的右臂 + 相机链”（四份 URDF 一致）；升降关节参数差异记“已知不一致，待实测，不影响本轮”；canonical URDF 放哪等升降要用时再定。关闭 |
| Q11 | 按推荐 | 文档统一按 D5 = 100 ms；`StreamSetpoint.valid_for_ms` 默认 200 记为不一致；不动 `g1_contracts`。关闭 |
| Q14 | 纯视觉优先；除非超时/计算失效之类无正常输出，一律默认纯视觉数据；纯视觉无正常数据才用 PnP | 采纳，最终规则见 Q14 详述；“纯视觉”= 同事的视觉点坐标算法（Q34） |
| Q16 | 按推荐 | 已读 `g1-kinematics`（inventory §5.3）：`main` 只有 README，代码在特性分支；`avoidance.md` 按 `AvoidancePlanner` 真实接口写。关闭；新增 C3-03 查现场用的是哪个分支 |
| Q22 | 之后再讨论；倾向：运行时监控 + 人离机停控制，不要书面授权条目 | 推迟；倾向与我的提醒已记在 Q22 详述；`test-plan.md` 的上机授权章节先留占位 |
| Q24 | 用语言指令是否输入来区分，可换类似字段名；两个都给 = VLA；共同遵守项同意；机器人侧排查：旧名现在可放心用；并贴了实际 PICK 载荷（无语言字段）；**后续确认：字段名 `language_prompt` 和 `strategies` 能力声明都可以** | 规则 v2 定稿（Q24 详述）：新字段 `language_prompt` 非空 = VLA（含两个都给），旧名 `language_instruction` 永远忽略，状态回显 `strategy` + `strategies` 能力声明。**关闭** |
| Q26 | `stereo_grid` 是测试功能，演示调试级 | 采纳为“接入方式”的描述；但随 Q34，它的**算法**是纯视觉首选，所以 Q13 的后端封装恢复为必做 |
| Q27 | 规范“现状”请 Codex 查 | 第二轮 C2-01 + 第三轮 C3-02；默认双列（现场/目标），“现场”一列只写 Codex 核对过的 |
| Q28 | 18086 是底盘移动，遥控器的另一种形态，不操纵机械臂 | 采纳，标【用户】；规范写“现场写机械臂的进程只有 `arm_task_node`”；C2-04 降为 P2 的静态复核 |
| Q29 | 用 GitHub 端内容作为最新 | 采纳：YOLO 基线 = `logeee/YOLO_YAN_COORDINATION@main`（12-10 复查仍是 `d7b4c04`）；一般原则：**代码内容以 GitHub 为最新，现场只记录“已部署的是哪一版”**。关闭 |
| Q30 | 都可以，这部分 Claude 负责 | 新增 `time-sync.md`：要求、推荐方案、验收测量方法，并作为 `capture_stamp.verified=true` 的前提；只写文档，不动现场机器 |
| Q31 | 请 Codex 给；平台完全按说明发；发布记录可查；并贴了一条 PICK | PICK 样本已入账（inventory §12.9）；PLACE、RESET 与统计仍由第三轮 C3-01 查 |
| Q32 | 末端是吸盘；长期做成可选、可软件快改配置的末端 | 规范新增“末端配置（end_effector profile）”；同时发现三套末端定义不一致（I-11），引出 Q33 |
| Q33 | URDF 末端就是接触点；同事平台手动标注末端偏移；重力补偿同事侧有做，你验证过、未放进系统；现场装的是 `弯折下探吸盘`，吸盘中心比 URDF 点低约 0.11 m；**这 0.11 m 是人工在外部补偿的，不用过度担心，平台标记末端时都会带** | 规范按“URDF 点 = 部署线 IK 末端点，吸盘中心在其下约 0.11 m；软件不补偿，由人工外部补偿”写；部署线 profile 的 `tcp_m = 0` 必须附这条注。**关闭** |
| Q34 | “纯视觉”是同事那里计算视觉点坐标的算法，函数名我查；**后续：质量低怎么判？过低在算法侧不输出也行；算出来但不可靠要不要输出？让我拿主意** | provider = `DetectLocalize`（inventory §2.3）。质量方案见 Q34 详述：三档 `good / degraded / unreliable`；`unreliable` 算法侧不输出坐标（视为无正常输出 → PnP → 仍不行则本次失败不动）；`degraded` 照常用并带质量。按推荐，不回复即按此写 |
| Q35 | （我读 `target_height_m` 的用法时发现）**你答：它是桌面高度；抓取或放置需要调整桌面高度时才传；可选，不是必填** | 我对照代码核对了“可选”（缺省则跳过，状态 `HEIGHT_ADJUST_SKIPPED`）；PICK 与 PLACE/RELEASE 都读它。规范：可选、米、桌面高度；升降副作用与写者如实标注。余一个不阻塞的疑点：代码换算 `target − 0.7`，0.38 得 −0.32 m，等 C3-05 的 journal 数据 |

## 1. 文档大纲

所有文档放 robot-dev-platform 本地草稿分支 `draft/interface-spec`（基于 safety/integration@7a64608）`docs/interfaces/` 下。每篇结构固定：**现状盘点 → 统一接口 → 现有实现如何适配 → 待确认项**；每个接口都有字段表、单位与坐标系、时序/超时/错误码、版本与兼容策略、最小示例。

| 文件 | 内容 | 主要证据 | 依赖的待办 |
|---|---|---|---|
| `README.md` | 目的与范围；Mermaid 模块图（见 §1.2）；约定（SI 单位、四元数 xyzw、`frame_id` + 相机采集时间戳）；版本策略；索引；治理 | inventory §0、§8 | Q1、Q20 |
| `external-arm-task-api.md` | ① docx 转录（页首标“已过期”，保留原文与示例，转义引号对照 XML 还原）；② **现行接口**：以 VAC@deployed/body-watch 为准的字段表、状态机、错误码集合；③ 不一致清单（§1.1）；④ **PICK 策略切换位**（D2）；⑤ 一致性测试规范 | inventory §1 | Q5、Q24 |
| `conformance/` | 对 `parse_request` 与 `json_status` 的一致性测试**草稿**（pytest，不接 CI）；沿用 `tests/test_arm_side_interface.py` 的“桩模块 + `ArmTaskNode.__new__` + `parse_request`/`json_status`”做法，不需要 ROS2；固定向量 JSON | inventory §1.5 | — |
| `perception.md` | §6 全部：三 provider 现状；统一 `Localizer.locate()` 请求/结果字段表；一次性无状态封装与需封装的内部状态；仲裁器（纯视觉优先、PnP 兜底，触发类别 + 配置键名）；结果必含项（provider、fallback 标志+原因、质量字段、`frame_id`、采集时间戳及来源、单位、标签+`model_id`）；**行为变化声明**与上机验证项；18081 冻结兼容层 + 并行新接口版本号；ROS2 自定义消息草案（由 g1_contracts stdlib 类型映射，代码块） | inventory §2 | Q12、Q13、Q14、Q15、Q21 |
| `ik.md` | 输入（目标位姿、`frame_id`、TCP、起始 q、约束）→ 输出（q、残差、可达性、失败码、耗时）；5D/6D 约束模式；两实现映射 | inventory §3 | Q9、Q18 |
| `trajectory.md` | “路点 + 时间 + 速度/加速度限”，对齐 `ArmPort.move(waypoints, durations, *, start_q, cancel, detour)` | inventory §4、§7 | Q19 |
| `avoidance.md` | 两套实现盘点；统一障碍表示、碰撞查询、绕行规划、开关/降级语义；**明确不是安全功能** | inventory §5 | Q16、Q17 |
| `calibration.md` | 手眼 canonical 格式；`HANDEYE_RESULT_PATH` 参数化；TCP 参考系；**末端配置（end_effector profile：id、类型、安装连杆、工具连杆、`tcp_m`、接近轴、碰撞模型引用、执行接口；吸盘为现场现状，可按配置切换，Q32/Q33）**；URDF 单一来源（升降暂不涉及，Q10）；与手眼差 ~2.5 cm 时以谁为准 | inventory §6 | Q6–Q10（含 Codex C-01～C-04） |
| `skills-arm-port.md` | 现有 `ArmPort`（含 `home`、`joint_names`）、调用点、异常语义、技能导入边界；PICK 策略注册位置（只写位置，不重设计 ArmPort） | inventory §7 | Q24 |
| `robot-model.md` | 关节名/限位/base_link/tip_link/相机链/碰撞几何；两套 `robot.json`/URDF 的关系 | inventory §3、§6.3 | Q10 |
| `time-sync.md` | **新增（Q30，Claude 负责）**：统一时间基准的要求（相机帧、`lowstate`、guardian 各自用哪个时钟）；推荐方案（本地对时源 + chrony，网卡支持再上 PTP）；验收测量方法（只读、可离线）；与 `capture_stamp{source, uncertainty_s, verified}` 的关系；明确“写文档，不动现场机器” | inventory §12.7、§2（时间戳） | Q12、Q30 |
| `adapters.md` | 现有实现 → 统一接口的适配清单，含 mm→m、stereo_grid 回相机系（T⁻¹）、5D/6D、手眼格式互转 | 各篇“如何适配” | — |
| `test-plan.md` | §7：给实习生的长期功能/系统测试计划（逐 provider 功能测试；感知→手眼→IK→轨迹→ArmPort 系统测试；离线回放与上机分开，上机授权与保护方式待 Q22 讨论（硬条件不变：手臂有机械支撑、有人能断电）；指标、记录格式、频率、通过/失败判据、谁在何时做；离线可做 vs 必须上机） | inventory §9 | Q22 |
| `codex-requests/` | Codex 只读实机核对任务单（已写）；回填目录 `onbox-findings/` | — | — |
| `inventory.md` | 原始证据（已完成并更新） | — | — |

### 1.1 不一致清单（初稿；正文里编号并附证据）

| # | docx（SFY docx，已过期） | VAC@deployed/body-watch | 备注 |
|---|---|---|---|
| I-1 | `rostopic pub`（ROS1） | ROS2 | 通信栈 |
| I-2 | `language_instruction` | `target_object`（`parse_request` L414-484） | **字段重命名**，两者语义都是 YOLO label（SFY@main L498）；用户 2026-12-10 确认 |
| I-3 | PICK = 调用 VLA 脚本 | 视觉 + IK（`skills/pick_task.py`） | 用户确认：VLA 方案曾做过、文档未更新；两棵树无 VLA 代码；→ Q24、C-08 |
| I-4 | §4 状态表无 `message`，§7 示例有 | 输出 `message(=error_message)` | Q5 |
| I-5 | 状态只有 5 个字段 | 另有 `stage, error_code, error_message, arm_side, vision_*, foreign_lowcmd_writer, lowstate_stale` | Q5 |
| I-6 | `NOT_STARTED(0)` 是流程第一步 | 全树不发 0（仅 L53 定义；发的是 RUNNING/DONE/FAILED/REJECTED） | Q5 |
| I-7 | `task_id` 原样回显 | 非法请求回 `"UNKNOWN"`（L362） | Q5 |
| I-8 | phase = `RESET/PICK/PLACE` | 另有 `RELEASE/PUT_DOWN/SUCTION_PICK/CIGARETTE_PICK/RECOVER/E_STOP/ESTOP/PAUSE_CONTROL/RESUME_HOME` | Q5 |
| I-9 | `language_instruction` 取值：名字、`"place cigarette"` | `target_object` 取值 = 视觉路由配置给出的名称；`params.target_torso/mock_torso` 可绕过视觉（记为 `debug_direct_target`） | 已由 D3 解决：取值域由路由配置定义，规范不枚举 |
| I-10 | 只有 `RESET/PICK/PLACE`、无 `arm_side` | `arm_side`（缺省 RIGHT，接受 LEFT/RIGHT） | 新发现（`tests/test_arm_side_interface.py`），并入 Q5 |
| I-11 | 末端：IK/TCP = `right_dex1_tool_link` 零偏置 | 避障碰撞模型 = `bent_suction`（`right_wrist_yaw_link` + 41 mm）；平台 TCP = `(right_wrist_yaw_link, tcp_m)`；现场物理末端 = 吸盘 | **三套定义不是同一个点**（inventory §6.4）；用户 2026-12-10 确认物理末端是吸盘 → Q33 |

### 1.2 Mermaid 模块图（README 用）

```mermaid
flowchart LR
  P[作业平台] -->|task_command / task_status| N[arm_task_node]
  N --> ST{PICK 策略}
  ST -->|vision_ik 现有| S[skills · ArmPort]
  ST -.->|vla 预留| S
  N --> L[Localizer 统一接口]
  L --> A{仲裁}
  A -->|优先| SF[stereo_feature<br/>YOLO 18081 stereo_plane]
  A -->|优先| SG[stereo_grid<br/>DetectLocalize 适配]
  A -->|兜底| PN[pnp_mono<br/>18081 center_xyz_mm]
  L --> HE[手眼 T_cam2base]
  HE --> IK[IK]
  IK --> TJ[轨迹]
  TJ --> AV[避障检查/绕行<br/>非安全功能]
  AV --> S
  S --> LS[租约 / 运控核心]
  LS --> G[guardian: 唯一 lowcmd 写者]
  G --> R[(G1/G1D)]
```

## 2. 待确认项（三类）

**状态一览**（编号沿用第一版，方便对照）

| Q | 主题 | 归类 | 说明 |
|---|---|---|---|
| Q1 | 治理 | **已答复**（§0.2）：按推荐，规范不进同事 `main` | `main` 留作实时同步最新代码 |
| Q2 | Box 实际跑什么 | **已核对，关闭**（F1、F3、F11） | 全目录清单已比对：= fd7c511 + 换行符 + 7 个本地差异文件 |
| Q3 | 外部命令字段 | **已定**（D1） | — |
| Q4 | PICK 语义 | **改写为 Q24** | — |
| Q5 | 状态额外字段等 | 你定（不回复=按推荐） | |
| Q6 | 手眼 canonical 格式 | 事实已齐（F3）；设计你定（不回复=按推荐） | |
| Q7 | 手眼 vs URDF 名义、默认值 | 事实已齐（F3：现场显式用 handeye）；默认值是否改仍你定 | 现场不受默认值影响 |
| Q8 | `HANDEYE_RESULT_PATH` | 事实已齐（F3） | 参数化推荐不变 |
| Q9 | TCP 参考系 | 事实已齐（现场无 TCP 文件、偏置为零）；不回复=按推荐 | 物理末端仍待你回答（Q32） |
| Q10 | URDF 单一来源 | **已答复**（§0.2）：升降待实测，本侧暂不涉及 | 接口只依赖 torso 为根的右臂 + 相机链 |
| Q11 | setpoint 100 vs 200 ms | **已答复**：按推荐 | 文档统一 100 ms（D5），200 记为不一致 |
| Q12 | 采集时间戳 | 部分已核对（F6、F8、F12、F14）；字段存在性已静态核对；运行时是否填充未采样；不回复=按推荐 | |
| Q13 | stereo_grid 适配 | **恢复为必做**（随 Q34：纯视觉首选 provider 没有后端一次性入口）；方案不回复=按推荐 | 见 Q13 详述 |
| Q14 | 仲裁阈值 | **已答复**（§0.2）：纯视觉优先，无正常输出才用 PnP | 纯视觉 = `DetectLocalize`（Q34）；质量三档：`unreliable` 算无正常输出（→ PnP），`degraded` 照常用（Q34 方案，按推荐） |
| Q15 | 标签词表 | **已定**（D3）；余项已证实（F6：数字类无显式尺寸） | 进“已知限制” |
| Q16 | 是否读 g1-kinematics | **已答复，已读**（inventory §5.3）；现场核对完（F19） | 代码在特性分支；现场未部署，避障“现场”列写“未部署” |
| Q17 | 避障开/关/降级 | 不回复=按（修订后的）推荐 | |
| Q18 | IK 约束模式 | 不回复=按推荐 | |
| Q19 | 加速度限 | 不回复=按推荐 | |
| Q20 | 版本策略 | 不回复=按推荐 | |
| Q21 | YOLO 权威仓库 | 事实已齐（F6：现场=上游旧提交+本地改动）；归 Q29 | |
| Q22 | 测试计划授权与归档 | **推迟**（你说之后再讨论）；倾向已记录 | 见 Q22 详述 |
| Q23 | 未读范围 | **部分完成** | `技能层_设计.md`、`test_arm_side_interface.py` 已读；`architecture-review.md`（628 行）不读，除非你要；g1-kinematics 见 Q16 |
| Q24 | **PICK 策略切换器的形态** | **已答复，已关闭**：规则 v2 定稿，字段名 `language_prompt` 和 `strategies` 能力声明已确认 | 现行代码都不识别，规范标“待实现” |
| Q25 | **需求传 Git：推到哪里** | **已解决** | 文档位置：`draft/interface-spec` 的 `docs/interfaces/` |
| Q26 | **stereo_grid 现场是否用于生产抓取** | **已答复，随 Q34 修订**：接入是调试级，算法是纯视觉首选 | Q13 恢复为必做 |
| Q27 | **规范“现状”用哪个版本** | **已答复，已核对，关闭**（F11、F18）：现场 = fd7c511 | 默认双列（现场/目标） |
| Q28 | **18086 远程控制服务会不会写机械臂** | **已答复，已静态复核**（F13）：底盘移动遥控，不写机械臂 | 无鉴权 + `0.0.0.0` → Q36（提示） |
| Q29 | **YOLO 规范基线** | **已答复**：以 GitHub 端为最新 | 上游 `main`，12-10 复查仍是 `d7b4c04` |
| Q30 | **时间同步** | **已答复**：都可以，由我负责；实测数据已到（F14） | 新增 `time-sync.md`，只写文档 |
| Q31 | **作业平台实际发的 JSON 样例** | **已核对，关闭**（F17）：平台 PICK/RESET 原文已取得；与你贴的有出入 → Q37 | Q24 规则的前提已确认 |
| Q32 | **现场物理末端** | **已答复**：吸盘；长期可选、软件快改配置 | 引出 Q33 |
| Q33 | **吸盘的“作用点”现在由什么定义** | **已答复，已关闭**【用户】：0.11 m 由人工在外部补偿；平台标记末端会带 | 部署线 `tcp_m = 0` 加注 |
| Q34 | **“纯视觉”指哪个 provider；质量低怎么判、不可靠要不要输出** | provider 已答复；质量由我拿主意：三档方案，按推荐（见详述） | 改了我之前“质量低照常用”的理解 |
| Q35 | **`target_height_m` 驱动升降立柱** | **已答复**【用户】：桌面高度，可选；PICK/PLACE 都读 | 余：`target − 0.7` 的换算疑点 → C3-05 数据；升降不并入本轮接口 |
| Q36 | **现场有三个无鉴权、绑定 `0.0.0.0` 的入口**：18086 底盘遥控、**18088 作业平台入口（手臂）**、164 的 18080 吸盘代理 | **提示**（升级；18088 与手臂接口直接相关） | 默认：规范只记录事实，不改现场 |
| Q37 | **平台发的 PICK `target_object` 为空串，节点代码却应拒绝**（新增） | **待查**（C4-02、C4-03）；规范里“`target_object` 是否必填”暂不写死 | 默认：写“部署线 fd7c511 要求非空；现场记录里平台发空串且 DONE，原因未明” |
| Q38 | **同一 `task_id` 的重复消息怎么处理**（新增） | **待你定**；默认按推荐 | 影响状态流是否出现 `REJECTED/BUSY` |

### 2.A 需要你来定

**Q24 PICK 策略（路径/方案）切换器怎么设计？**（新增，来自 D2）
- **状态（2026-12-10）：已答复，已关闭**——字段名 `language_prompt` 和 `strategies` 能力声明你都确认可以，规则 v2 按下面写定。
- 问题（原文）：期望 PICK 能在“视觉 + IK”与“VLA”等方案间切换。切换位放在哪、叫什么、默认什么、未实现时怎么回？
- 你的答复：①用可选语言指令是否输入来区分；为防护可以换一个类似的其他字段名；②两个字段都给 = VLA；③“所有策略共同遵守”那一条同意；④机器人侧已排查，旧名 `language_instruction` 现在可以放心用（单发 PICK 被拒、PLACE/RELEASE 接受但忽略、两个都给只用 `target_object`）。你贴的实际发布内容只有 `task_id`、`phase`、`target_object`、`target_height_m`（inventory §12.9）。
- 我对照 fd7c511 的代码核对了第④条的三种情况，都对（唯一的边角：带 `params.target_torso/mock_torso` 的 PICK 即使没有 `target_object` 也会被接受）。
- 我的评估：
  1. 旧名“现在”确实安全，但这只对**现在的节点**成立。规范一旦把它升级成 VLA 的触发条件，凡是还在发旧语义载荷的就会误触发：docx 示例和 SFY@main 都把它当 YOLO label（`"language_instruction":"XiongMao"`）。换名没有成本（现场没有人在发它），所以推荐换名，旧名保留为“已弃用、永远忽略”。你若坚持沿用旧名，规范也能写，代价是上述误触发风险。
  2. “两个都给 = VLA”我同意，比我之前的“两个都给仍走视觉”更自然（VLA 可以把 `target_object` 当上下文）。代价是：**还没实现 VLA 的节点（现场 fd7c511、body-watch）不认识新字段**——只给新字段的 PICK 会被拒（安全失败），但两个都给会悄悄走视觉：请求的是 A，执行的是 B。所以规则 5 要加能力声明。
- 规则 v2（取代我之前的 8 条；“所有策略共同遵守”保留）：
  1. 请求新增可选字符串 **`language_prompt`**（名字是我的提议：pi05 的语言输入就叫 prompt，又和旧名区分；你已确认）。去掉首尾空白后非空 → 策略 `vla`；缺省或为空 → `vision_ik`（= 现状，行为不变）；
  2. 两个字段都给（`target_object` + `language_prompt`）→ `vla`，`target_object` 作为附加上下文交给 VLA（用不用由 VLA 实现定）；只给 `language_prompt` 的 PICK 也走 `vla`（此时不要求 `target_object`）；
  3. 旧名 `language_instruction`：已弃用的保留名，**任何节点都不把它当触发条件**，继续被忽略；
  4. 只有 PICK 系 phase（`PICK`、`SUCTION_PICK`、`CIGARETTE_PICK`）看 `language_prompt`；`PLACE`/`RELEASE`/`RESET` 等一律忽略它，与旧名今天的行为一致；
  5. 状态里加性可选回显实际生效的 `strategy`（`vision_ik`｜`vla`）和本节点支持的策略列表 `strategies`；**平台只有在状态里看到 `strategies` 含 `vla` 之后才发 VLA 请求**（旧节点既不回显也不报错，不能靠“发出去再看”）；
  6. 新节点上请求 `vla` 但没实现或没启用 → `REJECTED` + `UNSUPPORTED_STRATEGY`（与现有 `UNSUPPORTED_TASK` 同风格），**不得悄悄退回 `vision_ik`**；
  7. 请求侧不设 `strategy` 字段（撤回我之前的规则 1）；以后要加第三种策略，再以加性字段引入；
  8. 所有策略共同遵守（你已同意）：只经 `ArmPort`/租约下发；任何退出路径都留下保持；不绕过速度/加速度/位置限；E-STOP/PAUSE 不能被策略覆盖；VLA 不能继续自己直写 `rt/lowcmd`（F7：要么改走 ArmPort/租约，要么与 `vision_ik` 进程级互斥，留到 VLA 接入时再定，规范只写这条约束）；
  9. 本轮只写接口，不写 VLA 实现；**现行代码还不识别 `language_prompt`、`strategy`、`strategies`**，规则 v2 是目标接口，规范里对现场（fd7c511）和 body-watch 都标“待实现”；切换点放节点分发层（`skills/pick_task.py` 之上），不改 `ArmPort`。
- 两个小确认（字段名 `language_prompt`、状态里加 `strategies` 能力声明）：你已确认可以。

**Q25 “需求传 Git”：Codex 任务单和这套文档推到哪里？**（新增）
- **状态（2026-12-10）：已解决**。Codex 任务单已上传；文档位置我定：`robot-dev-platform` 的 `draft/interface-spec` 分支、`docs/interfaces/`（不变）。下面的原推荐留作记录。
- 问题：你们现有的 Codex 任务单放在 VAC 的 `docs/codex_*.md`；规范文档按原任务放在 robot-dev-platform 本地草稿分支。原任务要求“不 push、不开 PR”，你这次说“需求传 Git”，我没有直接推。
- 影响：Codex 读不到本地分支；推到 VAC 还是 RDP 决定谁来评审与合并。
- 你的推荐：**把本轮三份文档推到 robot-dev-platform 的新分支 `draft/interface-spec`（只推这个分支、不开 PR、不动 main 和 safety/integration）**；Codex 任务单另外按你们惯例复制一份到 VAC 的 `docs/`（推到 VAC 的新分支，不动 `deployed/*`）。推送需要你点头，见本文末尾。

**Q26 `stereo_grid` 现场是否已用于生产抓取？**（新增）
- **状态（2026-12-10）：已答复，随 Q34 修订**——`stereo_grid`（`DetectLocalize`）现在的**接入方式**是演示/调试级（只有前端串起 points→calibrate→center，没有后端一次性入口）。但你在 Q34 里指出“纯视觉”就是同事的视觉点坐标算法，也就是这条流水线；所以它的**算法**是仲裁链里的首选 provider，需要补一个无状态的后端封装（Q13 恢复为必做，不再是低优先级）。`perception.md` 的成熟度说明写成“算法为首选、接入为调试级、封装待做”。
- 问题：平台 `DetectLocalize` 只有前端能触发（points→calibrate→center），我不确定它现在是调试/演示用，还是已经喂给真实抓取。
- 影响：它的“成熟度说明”怎么写；是否需要优先做一次性无状态封装；仲裁里它排在 `stereo_feature` 前还是后。
- 你的推荐：规范里先按“**演示/调试级，未进生产闭环**”描述；你确认后改。

**Q27 规范的“现状”写哪个版本？**（新增，来自 F1）
- **状态（2026-12-10）：已答复，已核对**——Codex 第二轮 C2-01 的全目录清单我已与 `fd7c511` 逐个比对：Box 的运行代码 = fd7c511（只差换行符，另有 7 个非运行路径文件有本地差异，见 F11）。默认仍按双列；“现场”一列写 fd7c511。余：`/home/robot/` 下其他副本、多台 Box 的线索 → 第三轮 C3-02。
- 问题：你给的基线说 `deployed/body-watch` 是实际运行系统；现场实测运行的是 `base/deployed-d6a5522@fd7c511`（12-04），body-watch 是还没部署的新一版（技能层、`--arm-backend`、避障路径检查等）。
- 影响：每个模块文档的“现状盘点”写哪一版；`conformance/` 的期望值；“行为变化声明”里哪些是“上线 body-watch 带来的变化”。
- 你的推荐：**双列**——现场（fd7c511）与目标（body-watch）；契约取两者交集，body-watch 多出来的加性字段标“body-watch 起”；把“body-watch 上线到 Box”单独列为一个行为变化项，由你另行决定时间。

**Q28 本体侧 18086 `g1d_remote_control_server.py --execute-enabled` 是什么？**（新增，来自 F5）
- **状态（2026-12-10）：已答复，已静态复核**【用户 + C】——18086 是底盘移动，遥控器的另一种形态，不操纵机械臂；Codex C2-04 读代码：执行 `g1d_simple_control`（只用 `client.Move`），服务和该程序里都没有 `rt/lowcmd`/`rt/arm_sdk`。规范写“现场写机械臂的进程只有 `arm_task_node`；18086 为底盘遥控，不写机械臂”。同一次核对发现它的网络暴露情况，见 Q36。
- 问题：它收到执行请求后会起 SDK 子进程。这个子进程会不会写 `rt/lowcmd` 或 `rt/arm_sdk`？谁在用它？
- 影响：这是安全不变式 2（一机一写者）的现场证据；如果它能写机械臂，“现场只有 `arm_task_node` 一个写者”就不成立。
- 你的推荐：请你说明用途（或让 Codex 第二轮 C2-04 静态读代码给出结论）；规范里先写“现场写者：`arm_task_node`；潜在写者：18086 服务（待确认）”。

**Q36 现场有三个无鉴权、绑定 `0.0.0.0` 的入口（提示）**（新增，来自 F13、F20、F22）
- **状态（2026-12-10）：提示，不需要你立刻答复**；第三轮后升级：其中一个（18088）直接是**手臂任务入口**。
- 事实【C，静态读代码，没有调用过】：
  1. **18088**（Box，`arm_command_relay.py`）：`POST /api/arm_task` → 发布到 `/arm_control/task_command`；没有鉴权、没有请求日志。同一网络里的任何主机都能让手臂收到 PICK、E_STOP 等任务（取决于 `phase`）。
  2. **18086**（Box，`g1d-remote-control.service`）：底盘移动遥控，`REMOTE_CONTROL_EXECUTE_ENABLED=1`，CORS `*`，没有鉴权。
  3. **18080**（164，`suction_api_proxy.py`）：吸盘真空代理（`suck/release/init/stop/set_params`），没有鉴权。
- 问题：同一网络里的任何主机（或任何网页）都能让手臂/底盘/吸盘动起来，这是你们要的吗？
- 影响：不改变手臂接口的字段，但外部接口文档必须如实写“v1 没有鉴权，部署靠网络隔离”；`test-plan.md` 里也要有“上机时网络隔离”这一条现场条件。
- 你的推荐：规范只记录事实、不改现场；你若想收紧（绑定内网地址、加令牌、让 relay 对 `phase` 做白名单），另立运维任务，不并入本轮。

**Q37 平台发的 PICK `target_object` 为空串，fd7c511 却应该拒绝**（新增，来自 F17）
- **状态（2026-12-10）：待查**。
- 事实：Box 审计库里最近一条平台 PICK（2026-11-27 10:39）是 `{"task_id":"platform_…","phase":"PICK","target_object":"","params":{}}`，回包 `DONE` 并带 `vision_result.selected_label "31019915"`。fd7c511 的 `parse_request`（L332-336）对这种请求会抛 `ValueError` → `REJECTED/INVALID_REQUEST`。节点文件 mtime 是 11-26 11:01，早于这条记录，所以“当时是旧代码”不能直接成立（进程启动时间没核对）。
- 我想过的可能：①当时跑的代码和现在不同；②审计库存的 payload 是网页控制台复述后的形状，不是节点收到的原文；③relay 往 payload 里补了东西，而审计库没记；④我读漏了某条分支。我不下结论。
- 影响：`external-arm-task-api.md` 里 `target_object` 是否必填、空串的含义（“视觉挑哪个算哪个”？）。
- 你的推荐：规范暂记“部署线 fd7c511 要求 PICK 的 `target_object` 非空；现场记录里平台发空串且成功，原因未明”；C4-02/C4-03 查清再定。你若直接知道平台为什么发空串，告诉我一句就行。

**Q38 同一 `task_id` 的重复消息怎么处理**（新增，来自 F22、F23）
- **状态（2026-12-10）：待你定；不回复就按推荐写**。
- 事实：18088 relay 会把同一条命令“重复发布”（次数和间隔未知，C4-01）；fd7c511 对 `task_id` 不去重，第一条开始执行后，后到的重复消息得到 `REJECTED / BUSY`，所以同一个 `task_id` 的状态流里会混进一条 `REJECTED/BUSY`。
- 影响：状态消费方（平台）看到同一任务既 `RUNNING` 又 `REJECTED`；一致性测试要不要覆盖。
- 你的推荐：规范（目标行为）写成“同一 `task_id` 且该任务仍在执行或刚结束 → 忽略重复消息，不另发状态；消费方也要容忍重复”；部署线现状标“未实现，会回 `BUSY`”，不在本轮改代码。

**Q29 YOLO 规范基线用哪个？**（新增，来自 F6）
- **状态（2026-12-10）：已答复**——用 GitHub 端内容作为最新。YOLO 基线 = `logeee/YOLO_YAN_COORDINATION@main`（12-10 复查仍是 `d7b4c04`）；现场差异（C2-03）另标。一般原则：代码内容以 GitHub 为最新，现场只记录“已部署的是哪一版”。
- 问题：现场 18081 = 上游 `77c349c`（10-20）+ 本地改动；上游 `main` 已到 `d7b4c04`（11-16，含自动模型路由、契约加固）。现场能用 `/config/model_router`，说明本地改动里有路由，但具体与上游不一致的地方未知。
- 影响：18081 字段表（尤其时间戳、`stereo_plane`、`coordinate_contract`）以哪个为准。
- 你的推荐：规范写“**目标 = 上游 `d7b4c04`**，现场差异以 C2-03 的静态核对结果标注”；你若打算把现场同步到上游，再另立任务。

**Q30 时间同步是否另立任务？**（新增，来自 F8）
- **状态（2026-12-10）：已答复**——都可以，这部分由我负责。我写 `time-sync.md`（要求、推荐方案、验收测量方法），并把它作为 `capture_stamp.verified=true` 的前提；只写文档，不动现场机器（改 chrony/PTP 属部署动作，另行授权）。
- 问题：两台机器是 timesyncd、服务器不同、报告 jitter 24.8/49.5 ms，没有 chrony/PTP。
- 影响：规范里“采集时间戳 + 不确定度”的声明只能如实写“未验证”；手眼+运动期间的配准精度没有保证。
- 你的推荐：本轮只记录；你的偏好是 chrony/PTP，建议之后单独立一个“统一时间源”任务，并把它作为 `capture_stamp.verified=true` 的前提。

**Q31 作业平台实际发的 JSON 样例**（新增，来自 F10）
- **状态（2026-12-10）：已核对，关闭**——第三轮 C3-01 取到了平台 PICK/RESET 的原文和回包（F17、inventory §12.13 ①），**形状与下面你贴的有出入（Q37）**。原先：你贴了一条实际发布的 PICK（`task_id`、`phase`、`target_object`、`target_height_m`，无语言字段，见 inventory §12.9），所以 Q24 规则 v2 的前提已经确认：现行平台不发 `language_instruction`（用新字段 `language_prompt` 触发 VLA 不会与现有载荷冲突）。PLACE、RESET、其他 phase 的样本与整体统计仍请 Codex 查（C3-01，已在任务单里标注“PICK 已有样本”）。你贴的样本里 `"XiongMao"` 后缺一个逗号，我按粘贴笔误处理。
- 问题：现场日志里没有任何作业平台请求。
- 影响：外部接口的“现行取值域”（`target_object` 的实际值、有没有 `vision`/`params`/`arm_side`）只能按代码写。
- 你的推荐：你直接贴 PICK、PLACE、RESET 各一条真实命令和对应的状态回包即可；不需要现场操作。

**Q32 现场物理末端是吸盘还是 Dex1？**（新增）
- **状态（2026-12-10）：已答复**——末端是吸盘；长期做成可选、可软件快改配置的末端。规范新增“末端配置”（见 §1 的 `calibration.md`/`robot-model.md`），并引出 Q33。
- 问题：软件默认 `right_dex1_tool_link`、IK 的 TCP 偏置为零，同时现场有 ES80Z 真空接口。
- 影响：`calibration.md` 的 TCP 小节、`ik.md` 的 TCP 约定。
- 你的推荐：请你直接回答；规范按你的回答写。

**Q33 吸盘的“作用点”现在由什么定义？**（新增，来自 Q32 的答复和对 g1-kinematics 的补读）
- **状态（2026-12-10）：已答复，已关闭**【用户】——（余项已答，见本条最后一段）①部署线把 URDF 的 `right_dex1_tool_link` 当 IK 的末端点；②同事平台的末端偏移是手动标注的；③重力补偿同事侧有做，你验证过、还没放进系统；④**现场装的是平台的 `弯折下探吸盘`，吸盘中心比 URDF 里那个点低约 0.11 m**。
- 我的理解：你前面说的“URDF 末端就是接触点”，是指部署线把 URDF 点当作 IK 的末端点；它并不等于吸盘中心（第④条）。若我理解错了，请指出。
- 规范据此写：部署线 `tip_link = right_dex1_tool_link`、`tcp_m = 0`；物理接触点（吸盘中心）在其下方约 0.11 m（用户确认）；平台 TCP = `(right_wrist_yaw_link, tcp_m)`，`tcp_m` 人工标注；避障模型 `bent_suction` 已按新末端建；重力补偿（载荷文件）属平台能力，部署线尚未接入。末端配置必须显式写 `(tool_link, tcp_m, approach_axis)`，带可选 `payload_ref` 和碰撞模型引用；三套定义各自在适配层声明、不互换。
- **余项已答复【用户】**：这 0.11 m 是**人工在外部补偿**的（人工操作，软件里没有）；不用过度担心，用平台标记末端时都会带上。规范据此：部署线 profile 的 `tcp_m = 0` 附注“吸盘中心与 `right_dex1_tool_link` 的差由人工在外部补偿，软件不补偿”；以后统一 IK 改用 `(tool_link, tcp_m)` 时，吸盘 profile 的 `tcp_m` 才是软件里的权威来源，不能拿部署线的零偏置当吸盘中心。

**Q34 “纯视觉”指哪个 provider？**（新增）
- **状态（2026-12-10）：已答复**（provider）；质量判定按我的方案、不回复即按此写（见下面最后一条）——你说是同事那里计算视觉点坐标的算法，让我查函数名。我的判断：`robot-dev-platform` 的 `DetectLocalize`（`perception/detect_localize.py`）：`acquire_points` L271 → `calibrate` L395 → `extract_center` L509（辅助函数 `_robust_plane` L83、`_grid_reject` L121、`_center_from_grid_inliers` L149；视差来自 `stereo_match.py::StereoMatcher.match` L70）。输入的“视觉点”是 18081 `/pose` 返回的 `point_adjustments.left_yolo/right_yolo.points_px`。完整清单见 inventory §2.3。**如果你指的是别的（例如 18081 自带的 `stereo_plane`），告诉我一个名字，我改。**
- 随之而来的三点：①它是 Q14 的默认 provider，所以 Q13 的无状态后端封装恢复为必做（`Q26` 状态已改）；②它没有共享 frame id 和采集时间戳，仲裁器要把 `capture_stamp.source` 记为 `none`，质量字段由封装给出；③操作员级 3 mm 抬升保护在前端，封装里要变成前后稳定性检查。
- **质量怎么判、不可靠要不要输出（你让我拿主意；2026-12-10 我读完 `detect_localize.py` 后的方案）**
  - 我怎么理解“质量”：不是“准不准”（线上没有真值），而是**数据对这个结果支撑得够不够**——自洽证据。现有信号和我读到的两点（详见 inventory §2.3「质量信号盘点」）：①**硬失败已有**（没手眼、没四点掩膜、某只眼缺深度 > 20%、点数 < 3、找不到平面、网格拟合秩不足……都会 `ok=false`），这些本来就是“无正常输出”；②**“算出来了但不可靠”现在没有闸门，而且算法会自我修饰残差**：`_grid_reject` 逐个剔点直到 `fit_max ≤ 10 mm` 或只剩 6 个点，格心外推只要 ≥ 3 个观测、≥ 2 行 ≥ 2 列。所以残差几乎总是“好看”，**真正的危险信号是丢了多少点、还剩多少、行列跨度多大**。
  - 方案：
    1. 质量三档，由算法侧（provider）给出：`good` / `degraded` / `unreliable`。规范只定义语义和字段名（`quality.level`、`quality.reason`、关键指标），**阈值是 provider 配置、规范不写数值**。判据（任一项过线即降档，一律用**比例**，因为 `grid_n` 可变）：覆盖（保留点占 2·(n+1)² 的比例、每只眼缺深度比例、被丢弃比例、行/列跨度）、残差（平面 rms/max、网格拟合 rms；注意 `fit_max` 受构造限制，不单独当判据）、检测置信度（YOLO）；以后加稳定性（两次取点的中心差，即 Q13 的前后一致性检查）。
    2. **`unreliable` → 算法侧不输出目标坐标**：返回 `valid=false`、`reason=LOW_QUALITY`，指标放在 `diagnostics`（便于调试，但**不放在目标字段里**，免得被误用）。仲裁器看来就是 Q14 的 `no_valid_output` → 改用 PnP；PnP 自己也按同样三档判，也 `unreliable` 或失败 → 本次抓取失败（`LOCALIZATION_FAILED`），**不动**，等重试。
    3. **`degraded` → 照常输出并使用**，`quality.level` 和关键指标如实带到状态里（可观测，不拦截）。
    4. 阈值怎么定：`test-plan.md` 里一个采集项——在典型距离（0.4–0.6 m）采一批正常样本，再故意制造变差场景（遮挡、反光、倾斜、远近），看各指标分布；`unreliable` 设在“最差的好样本”之外留裕量。数值由你上机后定。
  - 为什么**不**“算出来不可靠也输出、让下游自己判”：①下游的速度/加速度/位置限保证的是手臂“怎么动”，管不了目标“对不对”；目标错了就是一次吸错位置的动作；②拒绝的代价只是重试一次，输出错的代价是碰撞或吸错；③“输出但打标”要求每个消费者都记得查标记，漏查就是静默错误；不输出是 fail-closed，规范也更简单。这与你说的“过低直接在算法侧不输出也行”一致。
  - 与之前的差异：我之前的理解是“质量低照常用”；现在拆成 `degraded`（用）和 `unreliable`（不用）。Q14 规则 4 已同步改。
  - 按推荐执行；你有异议再改。唯一的取舍是 `unreliable` 之后“先试 PnP”（符合你 Q14 的“无正常数据 → PnP”）还是“直接失败”；我按前者写。

**Q35 `target_height_m` 现场会驱动升降立柱，这和“本侧暂不涉及升降”怎么对？**（新增，读 `target_height_m` 的用法时发现）
- 事实（inventory §1.6，fd7c511）：你贴的 PICK 带 `target_height_m: 0.38`。节点收到后读 `http://127.0.0.1:28087/api/lift_height`，算出升降指令高度（`robot_base_min_height_m` 默认 0.7），再 **SSH 到 164 运行 `g1d_height_control <网卡> <指令高度>`**（unitree_sdk2 二进制）动升降；取消/急停时 SSH 运行 `g1d_simple_control <网卡> stop`。现场启动命令的 `--skip-base-adjust` **不跳过**这一步。
- 为什么要问：①安全不变式 2 说的是执行器“只有一个写者”，升降是另一条由 SDK 二进制直接发 DDS、不经 guardian 的路径；②你在 Q10 里说“本侧暂不涉及升降”，但外部接口的这个字段现场确实在驱动它；③样例 0.38 减去默认 0.7 得 −0.32 m，我从代码里读不出这个字段的物理含义（物体高度？升降目标？）和是否被截断。
- 影响：`external-arm-task-api.md` 里 `target_height_m` 的单位、语义和副作用；写者清单要如实写成两个（`arm_task_node` → 手臂；`g1d_height_control` → 升降）；急停语义（急停会调用 `stop`）。
- **状态（2026-12-10）：已答复**【用户】——`target_height_m` 是**桌面高度**；抓取或放置任务需要调整桌面高度时才传这个参数；**可选，不是必填**。
- 我对照 fd7c511 核对：缺省时跳过（状态 `stage=HEIGHT_ADJUST_SKIPPED`，`error_message="no_target_height_m"`，这是 `RUNNING` 里的信息性文字，不是失败）；**PICK 与 PLACE/RELEASE 都读它**（抓取失败致命、放置非致命）。
- 规范这样写：`target_height_m`：可选，有限实数，米，桌面高度（用户）；PICK 与 PLACE/RELEASE 都可带；缺省 = 不调整；收到后部署线可能先动升降立柱再动手臂（副作用与写者如实标注：升降由 164 上的 SDK 二进制直接发，不经 guardian）；换算和范围检查属升降一侧，不属于手臂接口。一致性测试里加“缺省 → `HEIGHT_ADJUST_SKIPPED`”。
- 我留一个**不阻塞**的疑点：代码换算 `desired = target_height_m − robot_base_min_height_m(0.7)`，桌面高度 0.38 m 会得到 −0.32 m，我读不出下位机会不会截断、`physical_height_m` 是什么口径。C3-05 要的 journal 行没有（近 14 天没有一次带 `target_height_m` 的任务走到升降）→ 改查源码（C4-04）。
- **第三轮后的新事实（F21、F22）**：①升降状态服务在 164 的 **28089**，不是代码默认的 28087，Box 上也没有 `--lift-height-status-url`；②平台经 18088 relay 发来的命令，relay 只用 `task_id/phase/target_object` 三项组装，`target_height_m` 会被丢（relay 源码待读，C4-01）。我的推断：**现在这套现场配置下，`target_height_m` 要么到不了节点（被 relay 丢），要么到了也会让 PICK 因读不到升降状态而失败**（我没有运行验证）。
- 影响：规范照“可选、桌面高度”写；但“现场是否真的在用这个字段驱动升降”需要你确认。你的推荐：规范写目标行为，现场状态标“未生效/未验证”；要不要让它在现场生效（改 relay 透传、改升降状态地址）是第二轮的**行为变化**，不在本轮。

**Q1 治理：评审与合并走哪条线？**
- **状态（2026-12-10）：已答复**——按推荐，但**不要放在同事 `main`**，`main` 留着及时/实时同步最新代码。落实：规范不进 `main`，我也不向 `main` 推任何东西；留在 `draft/interface-spec`，你审完合到 `safety/integration`（或你另指的分支）；契约版本文档写 1.3。
- 问题：放同事的 `main` 走 PR，还是先留在你的 `safety/integration`（g1_contracts、guardian、motion core 只在这条线上）？
- 影响：谁评审、`g1_contracts` 的 ROS2 消息映射第二轮往哪合、文档里契约版本写 1.3 还是 1.4。
- 你的推荐：先留草稿分支，你审完合到 `safety/integration`；契约 1.3 上机稳定后，再整理成面向 `main` 的 PR。

**Q10 URDF：哪份与实机一致？**（Codex C-04 只查“现场加载哪份”）
- **状态（2026-12-10）：已答复**（但见 Q35：外部 PICK 的 `target_height_m` 现场会驱动升降）——升降实际范围待测试，本侧功能暂不涉及升降。规范声明接口只依赖“torso 为根的右臂 + 相机链”；升降关节参数差异记“已知不一致，待实测，不影响本轮”；canonical URDF 放哪等升降要用时再定。
- 问题：4 份副本不完全一致；RDP 多 `mid360_link`，升降关节参数不同（`LZ_ot_Joint` z 0.5275 vs 0.4603；`LZ_mt/LZ_it` 上限 0.21 vs 0.2141）；`models/g1_dex1_1/g1_d.urdf` 没有 `right_dex1_tool_link`。
- 影响：谁是真实几何；目前只能说“torso 为根的右臂 + 相机链四份一致”。
- 你的推荐：规范声明“本轮接口只依赖 torso 为根的臂 + 相机链”；请你回答升降哪份与实机一致，再定 canonical 放 `robot-dev-platform/robots/g1d/`。

**Q11 setpoint 有效期：100 还是 200 ms？**（Codex C-05 查现场实际值）
- **状态（2026-12-10）：已答复**——按推荐。文档一律按 D5 = 100 ms，200 记为不一致；不动 `g1_contracts` 默认值。
- 问题：guardian 与 VAC core 驱动是 100（D5）；`g1_contracts.StreamSetpoint.valid_for_ms` 默认 200。
- 影响：直接用契约默认值的调用方比 D5 多容忍一倍的数据年龄。
- 你的推荐：文档一律按 D5 = 100 ms，把 200 记为不一致；是否把 `g1_contracts` 默认改为 100 由你决定。

**Q16 是否把 `adrain-luo/g1-kinematics` 纳入只读盘点？**
- **状态（2026-12-10）：已答复，已读**（inventory §5.3）。`main` 只有 README；代码在 `feat/avoidance`、`feat/tool-overlay`、`feat/passive-feedback`、`feat/drift-allowances`（后者 12-09，是超集）。现场/部署用哪个分支 → C3-03。
- 问题：部署线避障规划器本体在这个仓库，不在你列的四个里，我没读。
- 影响：`avoidance.md` 的统一碰撞查询/绕行规划接口需要它的真实 API，否则只能按 `AvoidancePathCheck` 外壳写。
- 你的推荐：纳入，只读；你确认后我先补读再写 `avoidance.md`，其他文档不受影响。

**Q22 测试计划：上机授权与归档**
- **状态（2026-12-10）：推迟**——你说之后再讨论。你的倾向先记在这里：
  - 像同事平台那样做**运行时保护**：检测到有别人在发时，禁止开始发送/停止发送；
  - 如果担心的是发送过程中别人同时开始发，技术上防不住，只能人工监控；
  - 不需要“书面授权条目”；**主动监控，人离机就停止控制**。
- 我的三条提醒（讨论时再定，现在不写进任何正文）：
  1. 在 G1D 上“停发”不能是停止发送帧——安全不变式 1（`rt/lowcmd` 一停机械臂就掉）。规范里要写成“停止下发新目标并保持（减速保持）；要释放就走 release ramp”，不是停帧。
  2. “人离机停控制”可以做成操作员在位信号（死人开关/心跳）丢失 → 触发 hold；不需要、也不会改 50/250 ms 的心跳（D5）。
  3. CLAUDE.md 的“上机必须手臂有机械支撑、有人能断电”是现场条件，不是授权流程，`test-plan.md` 里我会保留它。现成的检测来源：body-watch 已有 `foreign_lowcmd_writer` 与 `LOWSTATE_STALE`，RDP 有命令话题监视（CLAUDE.md 安全不变式 2 提到的 command-topic monitor）。
- 问题：上机测试怎么授权（谁批、什么形式）、记录放哪、实习生能做的离线范围。
- 影响：`test-plan.md` 的流程章节。
- 你的推荐：离线回放默认可做；任何上机项必须有你的书面授权条目（日期、项目、范围），并满足 CLAUDE.md 的“手臂机械支撑 + 有人能断电”；记录用 JSON Lines + 回放包放在实例目录，路径你定。

**Q14 仲裁触发阈值**
- **状态（2026-12-10）：已答复**——纯视觉优先，除非超时/计算失效之类无正常输出，一律默认纯视觉数据；纯视觉无正常数据才用 PnP。最终规则：
  1. 默认永远用“纯视觉”的结果；**不**因为“两路结果相差大”或“PnP 看起来更准”而切换；
  2. 只有纯视觉**没有正常输出**才改用 PnP。触发类别（配置键名，规范不写数值）：`provider_unavailable`（连不上/进程不在）、`timeout`、`compute_failure`（报错/异常）、`no_valid_output`（返回了但没有可用目标，如 `valid=false`、空结果）；超时的数值是配置项（如 `vision.timeout_s`），由你上机采集后定；
  3. 切到 PnP 时结果必须带 `provider="pnp_mono"`、`fallback_from`、`fallback_reason`，下游看得出这是兜底结果；PnP 也失败 → 本次定位失败，不再尝试别的 provider；
  4. 质量分三档（Q34）：`degraded` → 照常使用纯视觉，质量字段如实带出；`unreliable` → 算法侧不输出坐标，等同 `no_valid_output`（reason `LOW_QUALITY`），按规则 2 改用 PnP；PnP 也 `unreliable` 或失败 → 本次失败（规则 3）。（修订：此前我写的是“质量偏低照常使用”）；
  5. “纯视觉”指同事的视觉点坐标算法，即 `DetectLocalize`（stereo_grid，Q34）；18081 自带的 `stereo_feature`（`stereo_plane`）不在这条链里，除非你另说。
- 问题：纯视觉优先、PnP 兜底的触发条件（provider 不可用/超时/质量字段不过/差异过大）阈值怎么定。
- 影响：影响上机行为。
- 你的推荐：规范只定义触发**类别**与**配置键名**，不写数值；由 `test-plan.md` 里的上机项采集分布后你来定。

### 2.B 交给 Codex 实机只读核对（任务单已写）

| 任务 | 对应 Q | 要查的事实 | 优先级 |
|---|---|---|---|
| C-01 | Q2、Q8 | 每台 Box 部署的是哪棵树、哪个提交、怎么启动、启动脚本里那 3 个“解析器不认识的参数”实际有没有效 | P0 |
| C-02 | Q6、Q7、Q8 | 实际 `--transform-source`、实际读取的手眼文件路径与格式、文件是否存在、谁产出谁拷贝 | P0 |
| C-05 | Q2、Q11 | 实际 `--arm-backend`、guardian/core 是否在跑、有无多写者、setpoint 有效期实际值 | P0 |
| C-06 | Q12、Q15、Q21 | 18081 跑的是哪个仓库/提交、`/config/model_router` 现状、运行时内参与基线（60.36 vs 59.76 mm）、数字类物体尺寸是否齐、时间同步 | P0 |
| C-03 | Q9 | 实际 tip_link、有无 TCP 文件、IK 的 TCP 偏置 | P1 |
| C-04 | Q10 | 节点实际加载的 URDF 哈希（只报“匹配哪份”，不判对错） | P1 |
| C-08 | D2/Q24 | “控制 + VLA”方案的代码与启动方式在哪里 | P1 |
| C-09 | Q3、Q5 | 作业平台实际发来的字段与取值（只查已有日志，不订阅话题） | P1 |
| C-07 | Q12、Q13 | 18081 `/xyz`、`/pose` 实际响应字段采样（**需单独授权**） | P2 |
| C-10 | Q12 | chrony/PTP 配置与偏差 | P2 |

**第二轮任务（Codex 已回填 2026-12-10；结果见 §0.1b 和 inventory §12.12）**：`codex-requests/codex_任务_第二轮补充只读核对.md`，提示词在 `给Codex的提示词_第二轮.md`。

| 任务 | 对应 | 要查的事实 | 优先级 | 结果 |
|---|---|---|---|---|
| C2-01 | Q2、Q27 | Box 部署目录**全部文件**的 sha256 清单（我来与 fd7c511 / body-watch 比全目录） | P0 | 已核对：881 文件，见 F11 |
| C2-02 | F9 | 重发 5 个被抄错的十六进制值（附字符数） | P0 | 部分：7 个 Box 值与 fd7c511 吻合；两个哈希仍错 → C3-07 |
| C2-03 | Q12、Q29 | 164 上 18081 现场代码的静态核对：本地改动 diff、响应字段相关字符串的 grep、目录是否存在 | P0 | 已核对（静态）：见 F12 |
| C2-04 | Q28 | 18086 远程控制服务：监听、鉴权、启动什么、是否写 `rt/lowcmd`、谁调用（只读代码）；用户已确认是底盘遥控，这里只做静态复核 | P2 | 已核对：见 F13、Q36 |
| C2-05 | Q31 | 再找几个日志位置，并静态确认“谁在发 `/arm_control/task_command`” | P1 | **未核对**：无样本；新线索 18088 relay → C3-06 |
| C2-06 | Q30 | 两台机器时间同步配置 | P2 | 已核对：见 F14 |
| C2-07 | Q24 | VLA 现场副本的指纹与是否有人在听 8777 | P2 | 部分：缺 `right_only` 文件；无 VLA 服务、8777 无监听 |

**第三轮任务（Codex 已回填 2026-12-10 19:43；结果见 §0.1c 和 inventory §12.13）**：`codex-requests/codex_任务_第三轮补充只读核对.md`，提示词在 `给Codex的提示词_第三轮.md`。

| 任务 | 对应 | 要查的事实 | 优先级 | 结果 |
|---|---|---|---|---|
| C3-01 | Q31 | 作业平台“发布记录”在哪、PICK/PLACE/RESET 各一条脱敏**原文**与对应状态回包；`target_object`/`language_instruction`/`strategy` 是否出现及次数 | P0 | 已核对：见 F17（与你贴的有出入 → Q37） |
| C3-02 | Q27 | 部署元数据、`/home/robot/` 下其他副本、多台 Box 的线索（只读，不登录别的机器） | P0 | 已核对：见 F18 |
| C3-03 | Q16 | 现场有没有 `g1_kinematics`、用的哪个分支/提交、`G1_KINEMATICS_PATH`、避障开关是否未开 | P1 | 已核对：见 F19（现场未部署） |
| C3-04 | Q32/Q33 | 18080 吸盘真空服务：谁在听、监听地址、鉴权、命令名、会不会写 `rt/lowcmd` | P1 | 已核对：见 F20 |
| C3-05 | Q35 | 升降路径的现场只读事实：谁在提供 28087 升降状态、`g1d_height_control` / `g1d_simple_control` 是否存在（只看文件事实，不执行）、journal 里 `[height_driver]` 日志行（同时是真实 PICK 样本的来源） | P1 | 部分：28087 无监听、服务在 28089；无日志样本；源码数值口径未读 → C4-04 |
| C3-06 | Q31 | 作业平台实际走哪条路进来：`g1d_arm_command_http_relay`（18088）与 `/g1d_body_control/task_command` 的谁在用、有没有请求日志（只读，不调用 18088；日志里只取 `task_id/phase/target_object/target_height_m` 和状态回包） | P1 | 部分：18088 relay 入口、无鉴权、无日志；源码细节未读 → C4-01 |
| C3-07 | F16 | 用比较命令（不是人工转录）复核两个值：`/config/model_router` 的 `revision` 是否等于 `sha256:a46daf1c2368b0fe0962f9a91048678399c3b432441b23ceeeade81b28499a39`；`models/SHYH(1).pt` 的 SHA-256（按 8 位一组分行输出，并附 `wc -c`）。只要回答“相等/不相等”和命令输出 | P2 | 已核对：见 F24 |

**第四轮任务（已写，等你交 Codex；都很小，只读）**：`codex-requests/codex_任务_第四轮补充只读核对.md`，提示词在 `给Codex的提示词_第四轮.md`。

| 任务 | 对应 | 要查的事实 | 优先级 |
|---|---|---|---|
| C4-01 | Q36、Q38、Q35 | `arm_command_relay.py` 的源码核对：POST 处理与“组装命令”函数的原文（哪些字段透传、`command` 字段是否整段透传）、“重复发布”的次数与间隔、监听/启动方式、文件指纹；以及 `ps` 里它的启动时间 | P0 |
| C4-02 | Q37 | 审计库的结构与完整行：`operations`/`status_events` 的建表语句；那三条平台记录（PICK/RESET + 一条别的 phase）的**全部列**；同一 `task_id` 的状态事件序列；`actor`/`client_ip`/`delivery_status` 的取值与计数；库里最后一条 `platform_` 记录的时间 | P0 |
| C4-03 | Q37 | 当时跑的是哪份代码：节点进程（PID 8409）的启动时间、`vision-arm-control-refactor.service` 的 `ActiveEnterTimestamp`、`journalctl` 里最早能看到的日期；Box 上 `arm_task_node.py` 的 mtime（已有）；11-27 前后 service 是否重启过（只读 `journalctl -u … --since`） | P1 |
| C4-04 | Q35 | 164 上两份源码的数值口径：`g1d_height_control.cpp` 里 `target_height_m` 的单位、是否限幅（上下限值）、`HeightAdjust` 调用；`g1d_simple_control.cpp` 的 `stop` 分支到底调用了什么（是否停升降）；`g1d_lift_height_service.py` 的返回字段（`hispeed_y_m / physical_height_m / lift_offset_m / offset_valid` 怎么算）、监听地址 | P1 |

### 2.C 我继续纸面推进（不需要你回复）

- 已完成：读完 `docs/技能层_设计.md`、`tests/test_arm_side_interface.py`，并入 inventory（避障语义“过渡动作被挡就绕行、其他动作被挡就拒绝”也因此入账）。
- 下一步（你确认开始写正文后）：`external-arm-task-api.md` + `conformance/` 草稿 → `calibration.md`/`robot-model.md`（Codex 结果回来前标「未在 Box 核对」）→ `perception.md` → 其余。

### 2.D 其余待确认项（建议直接按推荐；有异议再改）

**Q5 状态里的额外字段、`NOT_STARTED`、`UNKNOWN`、多出来的 phase、`arm_side`**
- 问题：见 I-4～I-8、I-10。
- 影响：消费方是否必须忽略未知字段；`stage`/`error_code` 能不能当稳定契约。
- 你的推荐：登记为“v1 加性可选字段，消费方必须忽略未知字段”；`message` 补进字段表（可选）；`error_code`、`stage` 取值集合单独成表并标“可能增加”；`NOT_STARTED` 保留但标“部署线不发”；`arm_side` 缺省 RIGHT 写明。

**Q6 手眼 canonical 格式**（Codex C-02 先查现场实际）
- 问题：扁平 `T_cam2base`（及顶层 `left.T_cam2base`）vs 平台命名 JSON `result.left.T_cam2base`；VAC 读不了后者（实跑 `KeyError`），`cloud_api.py` 读后者。
- 影响：平台标定产物能否直接给部署线用。
- 你的推荐：canonical = 平台命名 JSON（带样本、残差、来源），规范要求读取方向后向兼容扁平文件；第二轮在 VAC 加载器里加 `result.<eye>.T_cam2base` 读取（本轮不改）。

**Q7 手眼实测 vs URDF 名义；`--transform-source` 默认值**
- 问题：两者在 0.4–0.6 m 处差约 2.3–2.7 cm（我复现了）；默认是 `urdf`。
- 影响：把默认改成 `handeye` 会改变实机行为。
- 你的推荐：规范写“有有效手眼标定时以手眼为准；URDF 名义仅作无标定的降级，且必须在状态里告警”；默认值是否改动放进 6.6“行为变化声明”和上机验证项，不在本轮改。

**Q9 TCP 参考系**
- 问题：平台 `tcp_m` 在 `right_wrist_yaw_link` 系；部署线 TCP = `right_dex1_tool_link` 原点（零偏置），body-watch 没有读 TCP 文件的代码；平台吸盘 TCP 用 STL 名义值。
- 影响：同一个 6D 目标，两条线的“末端点”不是同一个点，直接互换会差一个工具长度。
- 你的推荐：规范里 TCP 必须显式写成 `(tip_link, tcp_m)` 二元组，禁止隐含；两条线各自声明、不互换；转换在适配层。

**Q12 采集时间戳：来源与精度怎么声明**（Codex C-06/C-07/C-10 查现场）
- 问题：YOLO@main 提供 `capture_timestamp_unix_s/capture_frame_id/timestamp_source/capture_timing_verified`，但时间是到帧时间、`capture_timing_verified` 为 false、时钟映射不确定度上限 20 ms；部署线读的顶层 `timestamp` 在 YOLO@main 响应里找不到来源；`stereo_grid` 没有时间戳。
- 影响：手眼 + 机械臂运动期间的时间配准精度；仲裁器能否据此降级。
- 你的推荐：统一结果带 `capture_stamp{t_unix_s, source ∈ {exposure, receipt, none}, uncertainty_s, verified}`；规范要求 provider 如实标注；`source=none` 的结果允许使用，但仲裁器记一次降级原因。

**Q13 `stereo_grid` 适配方式**（与 Q26 联动）
- **状态（2026-12-10）：恢复为必做**——Q34 确认“纯视觉”就是 `DetectLocalize` 这条流水线，而 Q14 让它成为默认 provider，所以统一 Localizer 里它必须有无状态的后端一次性入口。下面的适配方案不变。这是适配层的工作，不在本轮（本轮只写文档）。
- 问题：①输出已含手眼（torso 系）；②取图与四点分开 HTTP、无共享帧号；③无后端一次性入口；④靠操作员 3 mm 抬升容差。
- 影响：统一 Localizer 要求“相机系输出 + 手眼独立一步 + 无状态”。
- 你的推荐：不改平台代码；适配层做 ①对平台输出应用 T⁻¹ 还原相机系、②单次请求内连续取两次并做一致性检查、③把前端 points→calibrate→center 序列封成无状态函数、④把 3 mm 容差内化为“前后稳定性检查”并作为质量字段输出。

**Q15 标签词表（余项）**
- 问题：D3 已定“名称由动态路由配置、规范不枚举”。仍有两处需知：①部署线 `pick_config.py` 的“每标签取哪个字段”规则表只写了 `XiongMao`/`Xizi_Liqun`，其他标签（含 20 个数字类）走回退顺序；②YOLO 的 PnP 尺寸表对没配置的类用默认尺寸，数字类是否都配了我没确认（Codex C-06）。
- 影响：新增标签时 `pnp_mono` 的深度可能不准，但接口形状不受影响。
- 你的推荐：规范只写“标签是不透明字符串 + `model_id`”；上面两点放进 `perception.md` 的“已知限制”，不进接口契约。

**Q17 避障开/关/降级语义**（因 `技能层_设计.md` 步骤 C 而修订）
- 问题：VAC 仅在 `--workspace-obstacles` 给出时检查，开启后“**过渡动作被挡 → 绕行；其他动作被挡 → 拒绝**”（2026-12-08 定）；RDP `configure(enabled, margin_m, detour, …)`，启用后外部源无数据则阻断。
- 影响：统一接口里“被挡时怎么办”的表达。
- 你的推荐：规范两态 `off`（不检查、不报错）/ `on`（失败即阻断，fail-closed，不得当作“无障碍”），加一项按动作类别的策略 `on_blocked ∈ {detour, reject}`（VAC：过渡动作 `detour`，其余 `reject`）；全文标注“不是安全功能，安全限由位置/速度/加速度限保证”。

**Q18 IK 约束模式与单位**
- 问题：VAC 是 5D（位置 + 接近轴，软容差，m/deg，dict）；RDP luo 是 6D 硬约束（1 mm/1°，mm/deg，元组）。
- 影响：统一接口里约束怎么表达、容差默认值谁的。
- 你的推荐：接口用 `constraint{position_tol_m, orientation{mode: full6d|axis_only|free, tol_rad}}`；VAC 映射为 `axis_only`（接近轴默认 `[0,0,-1]`），RDP luo 映射为 `full6d`；容差默认值由各实现声明；规范内全部用 m/rad，mm/deg 只在适配器里出现。

**Q19 轨迹限值：加速度限**
- 问题：部署线 `duration_with_speed_limit` 只限平均关节速度，没有加速度限；guardian 配置有 `max_velocity_rad_s 1.0 / max_acceleration_rad_s2 10.0`。
- 影响：统一接口要求“速度/加速度限”，部署线不满足。
- 你的推荐：接口里两项限值都必填；VAC 适配层声明“加速度限暂由 guardian 兜底”；是否在 VAC 里加加速度限是第二轮的**行为变化**，不在本轮。

**Q20 版本策略与 ROS2 消息落点**
- 问题：新接口（感知/IK/轨迹）的 `iface_version` 与 `g1_contracts.CONTRACT_VERSION=1.3` 的关系。
- 影响：消息放哪个包、升版规则。
- 你的推荐：新接口各自独立语义化版本（`perception.v1` 等），宽进严出、加字段不升主版本；第二轮并入 `g1_contracts` 时一次性升到 1.4；18081 的 `/xyz`、`/pose`、`/config/model_router` 冻结，新接口并行提供，不改旧路径。

**Q21 YOLO 权威仓库**（Codex C-06 查现场实际跑哪个）
- 问题：你列的 `adrain-luo/YOLO_YAN_COORDINATION@main` 是 2026-07-08 旧 fork；上游 `logeee/YOLO_YAN_COORDINATION@main`（2026-11-16）才有 model-router、`early_plan_timing`、`stereo_plane`。
- 影响：18081 字段、`stereo_plane`、时间戳字段的证据来源。
- 你的推荐：以上游 `logeee/...@main` 为准；Codex 查到现场实际跑的仓库/提交后以现场为准写“现状”。

## 3. 写正文的顺序与自检

顺序：`external-arm-task-api.md`（+ conformance 草稿）→ `calibration.md` + `robot-model.md` → `perception.md` → `time-sync.md` → `ik.md` → `trajectory.md` → `avoidance.md` → `skills-arm-port.md` → `adapters.md` → `test-plan.md` → `README.md` → 一页总结。

每篇完成后自检：每个字段有单位和坐标系；所有结论带 仓库@分支；不与上述“不动的东西”冲突；凡需要改行为的点只写进“行为变化声明/上机验证项”，不写成已决定；凡依赖现场事实的描述标「未在 Box 核对」直到 Codex 回填。
