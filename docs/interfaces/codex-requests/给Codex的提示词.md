# 给 Codex 的提示词（整段复制即可）

> 使用方式：把下面「提示词正文」整段贴给 Codex。任务单是同目录的《codex_任务_接口规范实机只读核对.md》，提示词只负责指路、重申边界、约定回填方式。
> 任务单的权威位置：`adrain-luo/robot-dev-platform` 分支 `draft/interface-spec` 的 `docs/interfaces/codex-requests/`。同一份副本放在 `adrain-luo/vision_arm_control_refactor` 的分支 `docs/codex-interface-spec-onbox-check` 的 `docs/` 下（沿用你们 `docs/codex_*.md` 的惯例）。两份内容相同，**以 robot-dev-platform 那份为准**。

---

## 提示词正文

你要做一次**纯只读的现场事实核对**，不是开发任务。

**背景**：我们在写 G1/G1D 机械臂系统的模块接口规范（感知、IK、轨迹、避障、标定产物等）。规范写作时有十几处只能靠读代码推断“现场实际在跑什么”，需要你到机器上把事实查出来。结论会被规范直接引用，所以**如实**比**完整**重要。

**先读这两个文件**（都在 `adrain-luo/robot-dev-platform` 的 `draft/interface-spec` 分支，`docs/interfaces/` 下）：
1. `codex-requests/codex_任务_接口规范实机只读核对.md` —— 任务单，里面有 C-01～C-10 十项，每项写明了查什么、记什么；
2. `inventory.md` —— 我已经读过代码得到的证据（只需要查阅，用来对照基线，不用通读）。

**基线提交**（用来比对“现场与基线是否相同”）：
- `adrain-luo/vision_arm_control_refactor` 分支 `deployed/body-watch`，提交 `5057fbe`；
- `adrain-luo/robot-dev-platform` 分支 `safety/integration`，提交 `7a64608`；
- `logeee/YOLO_YAN_COORDINATION` 分支 `main`，提交 `d7b4c04`。

**优先级**：先做 P0——C-01（部署的是哪棵树、怎么启动）、C-02（手眼标定实际在用哪个文件与格式、`--transform-source` 实际取值）、C-05（`--arm-backend`、guardian/core 是否在跑、有没有多个 lowcmd 写者）、C-06（18081 视觉服务跑的哪套代码、模型路由、内参）。每台机器各做一次。其余项尽力而为。

**硬边界（任何一条都不得越过，本任务没有现场授权）**：
- 只读：不启动、停止、重启任何进程或服务；不发任何运动指令；不发布 `/arm_control/task_command`；不调用 18084 `/adjust`；不碰 `rt/lowcmd`；不改网络/DDS 参数；
- 不修改、不上传、不删除机器上的任何文件（含日志、标定文件、部署目录的 git 状态）；在部署目录里查看 git 时一律用 `git --no-optional-locks …`，不要 `checkout / pull / fetch / reset / stash`；
- 对 18081 只做 `GET /health` 和 `GET /config/model_router`；**不要**调用 `GET /xyz`、`POST /pose`（会拍照推理、刷新缓存，需要我另行授权，见任务单 C-07）；不要 `PATCH /config/model_router`；
- 不要订阅或发布 ROS 话题（包括 `ros2 topic echo`）；作业平台发来什么，只从已有日志里查；
- 命令行、环境变量、unit 文件里的密码、token、私钥、SSH 口令一律写成 `***`，不得写入任何回填文件或提交。部署模板里有硬编码凭据默认值，要特别留意。

**怎么回报**：
- 每台机器一份回填文件：`docs/interfaces/onbox-findings/YYYYMMDD_<机器编号>.md`，文件头写明：采集人、采集时间、方式（只读）、所用基线提交；
- 每项写：**机器｜时间｜命令｜原始输出摘要（已脱敏）｜结论一行**；
- 结论只能是三种之一：**已核对（附证据）**、**与基线不同（附差异）**、**未核对（附原因）**；不能确认就写“未核对”，不要写“应该是”“推测”；
- 查不到、没权限、命令不适用，照实写原因，不要换一种查法去凑齐表格；
- 提交方式：在 `robot-dev-platform` 里从 `draft/interface-spec` 切一个新分支 `draft/interface-spec-onbox-findings`，只提交 `docs/interfaces/onbox-findings/` 下的文件；**只推这一个分支**，不要开 PR，不要动 `main`、`safety/integration`、`deployed/*`。如果你没有推送权限，就把回填文件内容完整贴回给我；
- 做完或遇到需要授权的事（例如要不要做 C-07 的 `/xyz` 采样）立刻停下来问我，不要自己判断。

**完成判据**：C-01、C-02、C-05、C-06 四项在每台机器上都有“已核对 / 与基线不同 / 未核对（附原因）”之一的结论。

---

## 给你（负责人）的几句话

- 需要你提前准备的：告诉 Codex **有哪几台机器**（Box、视觉机、机器人本体）、各自怎么登录（只给 Codex 它本来就有的通道，不要把凭据写进提示词）。
- 需要你另外授权才会做的：C-07（`/xyz`、`/pose` 采样）。不授权，Codex 会改从已有日志归纳同样的字段。
- Codex 回填后，我会把结果并入 `inventory.md` 的“现场核对”一节，并据此更新 Q2、Q6～Q12、Q15、Q21，然后再写 `calibration.md`、`perception.md` 等正文里依赖现场事实的部分。
