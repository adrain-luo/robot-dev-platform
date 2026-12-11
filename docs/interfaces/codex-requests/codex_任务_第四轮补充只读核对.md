# Codex 任务（第四轮）：18088 relay 源码、审计库结构与完整记录、当时运行的代码、升降数值口径

> 来源：第三轮回填（`onbox-findings/20261210_*-round3.md`）读完后的四件小事。详情见 `outline-and-open-items.md` 的 §0.1c（F17–F24）和 Q35、Q36、Q37、Q38。
> 编写日期：2026-12-11。前三轮任务单的全部边界仍然有效（见 `codex_任务_接口规范实机只读核对.md`「严格范围边界」）；**本轮没有新增任何授权**，只多一条只读细则（见下）。
> 本轮都很小：C4-01、C4-02 是 P0，C4-03、C4-04 是 P1。

## 严格范围边界（与前三轮相同，重申；加一条细则）

**只做**：只读的文件、进程、git、配置、日志检查；`GET /health`、`GET /config/model_router`。
**不做**：启动/停止/重启任何进程；发运动指令；发布或**订阅**ROS 话题；调用 18084 / 18086 / **18088**；请求 18080 / 28087 / 28089；执行 `g1d_height_control` / `g1d_simple_control`；碰 `rt/lowcmd`；改网络/DDS 参数；修改、上传、删除任何文件；在部署目录执行 `git checkout / pull / fetch / reset / stash`；调用 `GET /xyz`、`POST /pose`（仍未授权）；`PATCH /config/model_router`。部署目录里查 git 一律 `git --no-optional-locks`。
**脱敏**：口令、token、私钥、SSH 口令、凭据默认值一律写成 `***`，不得写入回填文件或提交。
**本轮细则（SQLite）**：审计库仍然只用只读方式打开（和第三轮一样的 `mode=ro` URI）并且只做 `SELECT`。**打开之前先 `ls` 看库旁边有没有 `-wal`、`-shm` 文件**：如果有 `-wal` 而没有 `-shm`，只读打开可能会创建 `-shm`——这种情况停下来问我，不要打开。不要拷贝、不要导出整库；不要执行 `PRAGMA` 里会写入的语句（`journal_mode=…`、`wal_checkpoint` 等）。

---

## C4-01（P0）`arm_command_relay.py` 的源码核对（Q36、Q38、Q35）

背景：第三轮确认 Box 上 PID 3535 运行 `/home/robot/arm_command_relay.py --host 0.0.0.0 --port 18088 --topic /arm_control/task_command`，`POST /api/arm_task` 在缺 `command` 时用 `task_id/phase/target_object` 组装命令并“重复发布”。我需要知道**到底哪些字段会被透传、哪些会被丢**，以及重复发布的次数和间隔。**不要调用 18088。**

1. 文件指纹：大小、mtime、sha256（`sha256sum` 的原始输出，**按 8 个字符一组分行**再给一次，别人工转录）；是不是 git 仓库里的文件（不是就写“不是”）。
2. 只读摘出以下**函数/代码块的原文**（不要整文件；每块不超过 80 行；超过就写行号范围并分段）：
   - POST 处理（`/api/arm_task`、`/arm_task`）的整段：怎么读 body、对非法 JSON 怎么回、返回什么；
   - “缺少 `command` 时组装命令”的那段：组装出来的 JSON 里**有哪些键**（`task_id`、`phase`、`target_object`、`params`、还有没有别的）、取值怎么来、缺省值是什么；**请求体里别的键（例如 `target_height_m`、`arm_side`、`vision`、`params`）会不会被带进去**；
   - 请求体里**有 `command` 时**怎么处理：整段原样发布，还是还会改动；
   - “重复发布”的循环：次数、间隔、是否在后台线程里、发布期间收到下一个 POST 怎么办。
3. 返回给平台的 HTTP 响应原文结构（成功、参数缺失、发布失败各一种）。
4. 是怎么被启动的：`ps -o pid,lstart,etime,cmd -p 3535` 的输出（启动时间），以及它的父进程/unit（systemd、`nohup`、crontab、tmux 都算，写清楚是哪种，找不到就写“不明”）。不要读它的环境变量值；需要时只记键名。
5. 日志：它把访问日志写到哪里（journal？stdout 重定向的文件？）。第三轮说 journal 里 `GET=31065、POST=0`——请给出 journal 里最早和最近一条的日期，让我知道这个 0 覆盖多长时间。

## C4-02（P0）审计库的结构与完整记录（Q37）

背景：库里最近一条平台 PICK 是 `{"task_id":"platform_882be714-…","phase":"PICK","target_object":"","params":{}}`，回包 `DONE`；而 fd7c511 的代码应该拒绝空 `target_object` 的 PICK。我需要看库本身怎么记这些东西。库路径 `/home/robot/.local/share/vision_arm_control/arm_web_console.sqlite3`，按上面的细则只读打开。

1. 两张表的建表语句：`SELECT sql FROM sqlite_master WHERE type IN ('table','index')`（原文）。
2. `operations` 里 `actor`、`client_ip`、`delivery_status` 各自的取值和条数（`GROUP BY`）。
3. 把第三轮列的两条平台记录（`platform_882be714-…` 的 PICK 和 `platform_b83bb644-…` 的 RESET）的**每一列原值**列出来（脱敏后）；再取 **`actor='ROS/HTTP relay'` 的最早一条和最近一条** 的每一列。
4. 上述 `task_id` 在 `status_events` 里的**全部事件**，按时间排序：时间、`stage`、`status`、`error_code`、`error_message`（原值）。我要看这条 PICK 中间有没有出现 `REJECTED` / `INVALID_REQUEST` 之类的事件。
5. `operations` 里 `actor='ROS/HTTP relay'` 的记录，`phase='PICK'` 的有多少条、其中 `target_object` 为空串的多少条、非空的多少条；它们各自最近一条的时间。
6. **有没有任何一条 `task_id` 是 `task_0001` 的记录**（用户贴的样例）？有就给原文；没有就写“没有”。
7. `operations` 最后一条记录的时间和 `status_events` 最后一条的时间（我想知道这份审计停在哪天）。

## C4-03（P1）当时跑的是哪份代码（Q37）

目的：判断 2026-11-27 10:39 那条 PICK 处理时节点跑的是不是现在的 fd7c511。

1. `systemctl show vision-arm-control-refactor.service -p ActiveEnterTimestamp -p ExecMainStartTimestamp -p NRestarts -p ExecMainPID`（原样）；`ps -o pid,lstart,etime,cmd -p 8409` 的输出。
2. `journalctl -u vision-arm-control-refactor.service` 里**最早**一条的日期，以及 2026-11-26 到 2026-11-28 之间有没有 `Started` / `Stopped` / `Stopping` 行（只摘这三类行，原文，不要整段日志）。如果 journal 没有那么早，就写“journal 只到 X 日”。
3. 部署目录里 `node/arm_task_node.py` 和 `planning/pick_config.py` 的 mtime（第二轮清单里已有，复述即可）；以及 `__pycache__` 下它们对应 `.pyc` 的 mtime（只读 `stat`，不要执行或反编译）。
4. `/home/robot/vision_arm_control_refactor/` 里有没有 `*.bak*`、`*.orig`、`*.rej` 之类的文件（`find`，只列路径、大小、mtime），特别是 `node/` 和 `planning/` 下。

## C4-04（P1）升降数值口径（Q35）

背景：节点按 `desired = target_height_m − 0.7` 换算升降目标，桌面高度 0.38 m 会得到 −0.32 m；近 14 天没有日志可对数。请改读 164 上的源码（**只读，不执行二进制，不请求 28089**）。

1. `/home/unitree/unitree_sdk2/example/g1/g1d/g1d_height_control.cpp`：摘出 **解析命令行参数**、**对 `target_height_m` 的限幅/校验**（如果有上下限，给出数值和所在行）、**调用 `HeightAdjust` 的那几行**，以及程序成功/失败时输出 `RESULT SUCCEEDED` / `RESULT FAILED` 的条件。每块不超过 60 行，带行号。
2. `g1d_simple_control.cpp`：摘出 **`stop` 分支**的原文（它调用了 `Move`、`HeightAdjust`，还是别的）。
3. `/home/unitree/G1D_SLAM/scripts/g1d_lift_height_service.py`：摘出 `/api/lift_height` 返回的 **JSON 字段**和每个字段的**计算方式**（`hispeed_y_m`、`physical_height_m`、`lift_offset_m`、`offset_valid` 各从哪里来、单位是什么），监听的 host（`0.0.0.0` 还是 `127.0.0.1`）和默认端口所在行。不要请求这个服务。
4. 164 或 Box 上有没有把 28087 转到 28089 的东西：`systemctl list-units`/`list-unit-files` 里名字含 `socat`、`tunnel`、`forward`、`lift` 的 unit，以及 `ps` 里含 `socat` 或 `ssh -L` 的进程（只列命令行，口令一律 `***`）。

---

## 回报要求

与前三轮相同：每项给出 **机器｜时间｜命令｜原始输出摘要（已脱敏）｜结论一行**；结论只能是 **已核对（附证据）**、**与基线不同（附差异）**、**未核对（附原因）**；不能确认就写“未核对”。新文件写到 `docs/interfaces/onbox-findings/`，提交到**同一个分支** `draft/interface-spec-onbox-findings`（只推这个分支，不开 PR，不动其他分支）。**哈希和长字符串不要人工转录**：用命令输出分组后原样贴。

**完成判据**：C4-01、C4-02 都有结论。需要授权的事先问，不要自行判断。
