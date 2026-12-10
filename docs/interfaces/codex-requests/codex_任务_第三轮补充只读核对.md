# Codex 任务（第三轮）：作业平台载荷样本、“现状”版本补证、避障包、吸盘服务与升降路径

> 来源：用户 2026-12-10 对待确认项的第二批答复（`outline-and-open-items.md` §0.2）。其中 Q27（规范“现状”写哪一版，请你查）和 Q31（作业平台实际发的 JSON，请你给，发布记录可查）是交给你的；C3-03、C3-04 是我读完 `g1-kinematics` 之后新增的两件小事。
> 编写日期：2026-12-10。第一轮任务单与全部边界仍然有效（见 `codex_任务_接口规范实机只读核对.md`「严格范围边界」），第二轮的边界也一样；本轮没有新增任何授权，只多两条只读细则（见下）。
> 2026-12-10 晚补充：第二轮已回填，C3-06、C3-07 是我读完第二轮结果后新增的两件小事（作业平台入口线索、两个哈希复核）。
> 如果第二轮还没做完：先把第二轮的 P0（C2-01、C2-02、C2-03）做完，再做本轮的 C3-01、C3-02；其余按任务单顺序。

## 严格范围边界（与前两轮相同，重申；加两条细则）

**只做**：只读的文件、进程、git、配置、日志检查；`GET /health`、`GET /config/model_router`。
**不做**：启动/停止/重启任何进程；发运动指令；发布或**订阅**ROS 话题；调用 18084 / **18086** / **18088**；碰 `rt/lowcmd`；改网络/DDS 参数；修改、上传、删除任何文件；在部署目录执行 `git checkout / pull / fetch / reset / stash`；调用 `GET /xyz`、`POST /pose`（仍未授权）；`PATCH /config/model_router`。部署目录里查 git 一律 `git --no-optional-locks`。
**脱敏**：口令、token、私钥、SSH 口令、凭据默认值一律写成 `***`，不得写入回填文件或提交。
**本轮两条细则**：
1. **数据库只读打开**：如果“发布记录”是 sqlite 之类的数据库，只能用只读方式打开（例如 `sqlite3 -readonly`）并且只做 `SELECT`；不能保证只读就停下来问我。不要拷贝、不要导出整库。
2. **不导入 Python 模块来“试试装没装”**：检查包是否安装用 `pip list` / `pip show` / `dpkg -l` 或看文件，**不要** `python3 -c "import ..."`。读 `/proc/<pid>/environ` 时只摘出键名在 `G1_` 开头或名为 `*_PATH` 的变量，其余一律不记录。

---

## C3-01（P0）作业平台实际发来的命令样本（Q31）

> **更新（2026-12-10，用户已贴出一条 PICK）**：用户贴了一条实际发布的 PICK，只有 `task_id`、`phase`、`target_object`、`target_height_m` 四个键（示例：`task_0001` / `PICK` / `XiongMao` / `0.38`）。所以下面第 3 步里 **PICK 请改为“核对是否与这条一致，并报告不一致的记录”**，把力气放在 **PLACE、RESET 以及其他 phase 的真实样本**和第 4 步的统计上。其余不变。

背景：用户说作业平台“完全按说明发”，并且“发布记录可查”。第一轮在日志里没找到任何作业平台请求，所以请找到这个“发布记录”到底存在哪里。

1. **找位置**（先只列名字、大小、mtime，不开文件）：Box 与 164 上，名字或路径里带 `publish`、`release`、`record`、`history`、`task_log`、`task_command`、`command_log`、`jobs` 的文件、目录、sqlite / jsonl / csv；`arm_web_console.py`（18090）读写的数据目录；`journalctl -u vision-arm-control-refactor`（只读，限最近 7 天，按 `target_object|language_instruction|"phase"|task_id|\[height_driver\]|height_adjust` 过滤；`[height_driver]` 那几行打印真实的 `target_height_m`，等于有人实际发过 PICK 的证据）；第二轮 C2-05 已经列过的日志位置不用重做，把它的结论引用过来即可。
2. **如果记录不在这两台机器上**（例如在作业平台自己的服务器上）：直接写“不在本机，需要用户提供访问或导出”，说明大概在哪里（根据 web console 的配置/代码能看出来的话），**不要**去要凭据，也不要去连别的机器。
3. **找到了就给样本**，脱敏后给**原文**（保持 JSON 原样，不要重排、不要翻译、不要“修正”）：
   - 最近一条 `PICK`、一条 `PLACE`、一条 `RESET`（以及有没有 `RECOVER`、`E_STOP`、`RESUME_HOME` 等其他 phase，各给一条）；
   - 每条旁边附：它的时间、来源（哪个文件/哪个记录）、对应的状态回包原文（`/arm_control/task_status` 的 JSON，如果记录里有）。
4. **统计**（对你能看到的全部记录，不是只看最近的）：记录总数与时间范围；出现过的 `phase` 取值及个数；`target_object` 与 `language_instruction` 各自**是否出现过**、出现过多少次、有哪些不同取值（脱敏后）；`strategy`、`vision`、`params`、`arm_side` 是否出现过；有没有同时带 `target_object` 和 `language_instruction` 的记录。
5. 找不到的就写“未核对（原因）”。**不要为了找样本去订阅话题或调用任何接口。**

> 这一项很重要的原因：如果平台实际发的是旧文档里的 `language_instruction`（没有 `target_object`），那现场节点（只认 `target_object`）根本不会工作；反过来如果两个字段都有，我们在接口里怎么区分 PICK 的“视觉 + IK”与“VLA”就要据此定。请如实给原文，不要替我们判断。

## C3-02（P0）“现状”版本补证（Q27）

目的：规范里“现场”一列的内容全部来自你的现场核对。第二轮 C2-01 给全目录清单；这里补另外三件事。

1. **部署元数据**：Box 上部署目录与上一级目录里，有没有记录“这份代码从哪来”的文件（名字含 `VERSION`、`DEPLOYED`、`BUILD`、`COMMIT`、`SYNC`、`MANIFEST`、`.git` 的元数据文件）。只列名字、大小、mtime；小于 4 KB 的文本文件给内容（脱敏）。
2. **别的副本**：`/home/robot/` 一级目录下**所有**目录的名字、大小（`du -sh`）、mtime；对其中是 git 仓库的，`git --no-optional-locks -C <dir> rev-parse HEAD` 和 `branch --show-current`（若有）。重点看有没有第二份 `vision_arm_control*`、有没有 `yx/` 目录（第一轮里启动脚本引用过 `/home/robot/yx/calib/result/hand_eye/`），有没有备份/旧版本目录。
3. **多台 Box 的线索**：我在仓库里看到提交说明写的是“Sync to the refactor deployed on the Boxes”（复数）。请只读检查：Box 上的部署说明、`deploy/` 下的文件、`~/.ssh/config` 与 `/etc/hosts` 里的**主机别名与地址**（只给别名和 IP，不给用户名、密钥路径之外的任何东西，口令、私钥内容一律不碰）。目的是知道“现场有几台、各叫什么”，**不要登录任何其他机器**。

## C3-03（P1）`g1-kinematics` 与避障在现场的实际状态

背景：我读完了 `adrain-luo/g1-kinematics`。部署树里它由 `--g1-kinematics-path` 或 `$G1_KINEMATICS_PATH` 指定，而且**不固定分支和提交**；现场启动命令里没有 `--workspace-obstacles`。

1. Box 与 164：有没有 `g1_kinematics` 目录或安装（`pip list | grep -i -E 'kinemat|pinocchio|coal|ompl'`；`find /home /opt -maxdepth 5 -type d -name 'g1_kinematics*' 2>/dev/null`；不要导入）。有就给路径、`git --no-optional-locks -C <repo> rev-parse HEAD` 与 `branch --show-current`、`status --short`。
2. 服务单元里有没有 `G1_KINEMATICS_PATH`、`G1_SNAPSHOT_DIR`（`systemctl show vision-arm-control-refactor -p Environment`，以及 `/proc/<pid>/environ` 里键名以 `G1_` 开头的变量，只给键名与值，值是路径就给路径）。
3. 现场启动命令里是否真的没有 `--workspace-obstacles`、`--arm-backend`（第一轮已经给过实际命令，这里只要一行确认）。
4. 有没有 `g1_commissioning.json` 或 `robot_models/` 目录、`production_snapshot` 目录（只列路径与 mtime）。

## C3-04（P1）吸盘真空服务（18080）

背景：部署线的吸盘动作走本地 HTTP `127.0.0.1:18080/api/v1/command|status`（VAC `planning/pick_config.py` L39-40）。用户确认现场末端是吸盘。

1. Box 与 164：`ss -ltnp | grep -E ':18080\b'`（谁在听、哪个进程、哪个用户）；对应的 systemd unit 名、`ExecStart`、`WorkingDirectory`、`Environment`（脱敏）；那份代码是不是 git 仓库（`rev-parse HEAD`、`status --short`）。
2. 它的监听地址是 `127.0.0.1` 还是 `0.0.0.0`；有没有鉴权（只读代码判断，不要请求它）。
3. 代码里 `/api/v1/command` 接受哪些命令名（给文件与行号；不要调用）。
4. 它会不会写 `rt/lowcmd` 或 `rt/arm_sdk`（`grep -n 'lowcmd\|arm_sdk\|ChannelPublisher'`，给文件与行号；有没有都要写）。


## C3-05（P1）升降路径的现场只读事实（Q35）

背景：PICK 带 `target_height_m` 时，节点会读 `http://127.0.0.1:28087/api/lift_height`，再 SSH 到 164 运行 `/home/unitree/unitree_sdk2/build/bin/g1d_height_control <网卡> <高度>`；取消/急停时运行 `g1d_simple_control <网卡> stop`（VAC `hal/height_driver.py`）。**本项不执行、不调用其中任何一个，也不请求 28087。**

1. 164（Box 上也看一眼）：`ss -ltnp | grep -E ':28087\b'`（谁在听、哪个进程与用户）；对应的 systemd unit 名、`ExecStart`、`WorkingDirectory`（脱敏）；那份代码是不是 git 仓库（`rev-parse HEAD`、`status --short`）。
2. 164 的 `/home/unitree/unitree_sdk2/build/bin/`：`g1d_height_control`、`g1d_simple_control` 是否存在——只看文件信息（字节数、mtime、sha256、`ls -l`），**不要执行，也不要加 `--help`**。同一棵目录里有没有它们的源码（`find /home/unitree/unitree_sdk2 -maxdepth 4 \( -name 'g1d_height_control*' -o -name 'g1d_simple_control*' \)`）；有源码就 `grep -n 'rt/lowcmd\|rt/arm_sdk\|ChannelPublisher\|lift\|height'`，给文件与行号。
3. Box 的 journal（限最近 14 天）：含 `[height_driver]`、`[arm_task_node_refactor][height_adjust` 的行（脱敏，给原文；超过 20 行就给总数加最早/最近各 5 行）。这些行打印真实的 `target_height_m`、`current_physical_height_m`、`command_height_m`。
4. 现场启动命令里有没有 `--height-*`、`--robot-base-min-height-m`、`--lift-height-status-url`（第一轮给过命令，一行确认即可）。

---

## C3-06（P1）作业平台实际走哪条路进来（Q31，第二轮 C2-05 遗留）

背景：第二轮没有找到任何作业平台载荷样本，但在 Box 的历史日志里看到 `g1d_arm_command_http_relay` 监听 **18088**，以及 rosbridge 客户端发布 `/g1d_body_control/task_command` 与 `/arm_control/task_command` 的记录。我怀疑作业平台是“HTTP → 18088 relay → ROS 话题”，那 relay 的日志才是“发布记录”。**本项不调用 18088，不发布、不订阅任何 ROS 话题。**

1. Box 和 164 各查一次：`ss -ltnp | grep -E ':18088\b'`（谁在听：进程、用户、PID、启动命令行，脱敏）；对应的 systemd unit 名、`ExecStart`、`WorkingDirectory`、环境变量里的**键名**（值一律不记）；`g1d_arm_command_http_relay` 的脚本路径，是不是 git 仓库（`rev-parse HEAD`、`status --short`）。
2. 静态读 relay 的源码（只读 `grep -n`）：它接受哪些 HTTP 路径与方法；把请求转成哪个 ROS 话题、什么消息类型；是否做字段改写（比如补 `task_id`）；是否有鉴权；是否写请求日志、日志路径与轮转方式。给文件与行号。
3. 如果有请求日志（或 journal）：只用 `grep -c` 统计 `"phase"` 各取值（PICK / PLACE / RELEASE / RESET / E_STOP …）的条数，以及最早、最近一条的时间；然后各取**最近 1 条** PICK、PLACE、RESET 的**原文**（脱敏；只摘 `task_id`、`phase`、`target_object`、`target_height_m`、`arm_side`、`params` 这些字段所在行，其余一律不记录），并附同一 `task_id` 的状态回包。找不到日志，就写“relay 不记请求”或“日志在别处：路径”，这也算有结论。
4. `/g1d_body_control/task_command` 是谁在用：在 Box 和 164 的代码里 `grep -rn` 一下（排除 `.web-console-deps/`、`models/`、`__pycache__/`），给文件与行号；不要订阅这个话题。

---

## C3-07（P2）两个哈希的复核（F16）

背景：第二轮里 `/config/model_router` 的 `revision` 和 `models/SHYH(1).pt` 的 SHA-256 两个值，字符数都是 65（正确的 SHA-256 是 64 个十六进制字符）；你写的“字符数”看起来是人工数的，和值本身对不上。**这两个值请不要再人工转录。**

1. `revision`：只读 `GET /config/model_router`（已授权），把 `revision` 去掉前缀 `sha256:` 之后的部分，用命令按 8 个字符一组分行输出（例如 `... | fold -w 8`），并用 `... | tr -d '\n' | wc -c` 给出字符数；再用 `[ "$v" = "a46daf1c2368b0fe0962f9a91048678399c3b432441b23ceeeade81b28499a39" ] && echo 相等 || echo 不相等` 做比较（候选值是我从你两轮转录里推断的，可能不对，以命令结果为准）。
2. `SHYH(1).pt`：`sha256sum 'models/SHYH(1).pt' | cut -c1-64` 的输出，同样按 8 个字符一组分行，并给 `wc -c`。
3. 回报里贴命令的**原始输出**（分组后的），不要重新排版成一行。

---

## 回报要求

与前两轮相同：每项给出 **机器｜时间｜命令｜原始输出摘要（已脱敏）｜结论一行**；结论只能是 **已核对（附证据）**、**与基线不同（附差异）**、**未核对（附原因）**；不能确认就写“未核对”。新文件写到 `docs/interfaces/onbox-findings/`，提交到**同一个分支** `draft/interface-spec-onbox-findings`（不要新开分支、不要开 PR、不要动其他分支）。

**完成判据**：C3-01、C3-02 都有结论（C3-01 找不到记录时，写清楚“记录不在本机”或“本机没有”也算有结论）。需要授权的事先问，不要自行判断。
