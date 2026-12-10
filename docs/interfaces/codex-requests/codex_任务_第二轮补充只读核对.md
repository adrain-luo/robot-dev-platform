# Codex 任务（第二轮）：补充只读核对

> 来源：第一轮回填 `onbox-findings/20261210_robot-192.168.40.47.md`、`20261210_unitree-192.168.123.164.md` 及我的交叉验证（`inventory.md` §12）。
> 编写日期：2026-12-10。第一轮任务单与全部边界仍然有效（见 `codex_任务_接口规范实机只读核对.md`「严格范围边界」）；本轮没有新增任何授权。
> 第一轮做得很好：只读边界守住了，三类结论分得清楚，“未核对”也如实写了。本轮只补 6 件事。

## 先说第一轮的几个新发现（你不用重做，只需要知道背景）

1. Box 实际运行的是 `adrain-luo/vision_arm_control_refactor` 的 **`base/deployed-d6a5522@fd7c511`**（2026-12-04），不是 `deployed/body-watch`。我用你给的 7 个文件哈希对仓库逐提交比对得出，其中 6 个逐字节一致。
2. 你回填里有 **5 个十六进制值多了 1 个字符**（SHA-256 应为 64 位，git 提交应为 40 位）。我已能还原其中 2 个，其余 3 个要请你重发（C2-02）。
3. 现场 18081 是上游 `77c349c`（2026-10-20）加本地改动，所以上游文档里的字段在现场是否存在需要静态核对（C2-03）。
4. 本体侧 18086 远程控制服务可能是第二个写机械臂的路径（C2-04）。

## 严格范围边界（与第一轮相同，重申）

**只做**：只读的文件、进程、git、配置、日志检查；`GET /health`、`GET /config/model_router`。
**不做**：启动/停止/重启任何进程；发运动指令；发布或**订阅**ROS 话题；调用 18084 / **18086**；碰 `rt/lowcmd`；改网络/DDS 参数；修改、上传、删除任何文件；在部署目录执行 `git checkout / pull / fetch / reset / stash`；调用 `GET /xyz`、`POST /pose`（仍未授权）；`PATCH /config/model_router`。部署目录里查 git 一律 `git --no-optional-locks`。
**脱敏**：口令、token、私钥、SSH 口令、凭据默认值一律写成 `***`，不得写入回填文件或提交。

---

## C2-01（P0）Box 部署目录的全目录文件清单

目的：第一轮只比了 7 个文件；要确认 `/home/robot/vision_arm_control_refactor` 的**所有文件**是否都等于 `fd7c511`，以及有哪些现场独有的文件。

1. 对该目录下所有普通文件输出一行：`相对路径<TAB>字节数<TAB>mtime(ISO)<TAB>sha256`。排除：`__pycache__/`、`*.pyc`、`*.log`、`results/` 与其他运行产物目录。对图片/视频/数据包类文件（`*.png *.jpg *.jpeg *.mp4 *.bag *.npz`）**只统计个数与总字节数，不逐个哈希**（按目录汇总一行）。
2. 另列出：被排除的目录名及其文件数；符号链接及其目标。
3. 产物写成 `docs/interfaces/onbox-findings/20261210_robot-192.168.40.47.manifest.tsv`。我来与 `fd7c511`、`deployed/body-watch` 做全目录比对。

## C2-02（P0）重发被抄错的 5 个值

请**直接从命令的原始输出复制**，并在值后面附上字符数（例如 `printf %s "$v" | wc -c`），不要手敲。需要重发：

| 值 | 机器 | 命令 |
|---|---|---|
| `node/arm_task_node.py` 的 SHA-256（你写成了 65 位） | Box | `sha256sum node/arm_task_node.py` |
| YOLO 仓库 HEAD（你写成了 41 位） | 164 | `git --no-optional-locks -C /home/unitree/YOLO_YAN_COORDINATION rev-parse HEAD` |
| unifolm 仓库 HEAD（41 位） | 164 | `git --no-optional-locks -C /home/unitree/unifolm-world-model-action rev-parse HEAD` |
| `/config/model_router` 的 `revision`（65 位） | 164 | `curl -sS --max-time 5 http://127.0.0.1:18081/config/model_router` 取 `revision` 字段原文 |
| `config/cigarette_pose_runtime.json` 的 SHA-256（65 位） | 164 | `sha256sum config/cigarette_pose_runtime.json` |

另外请把第一轮里**其他所有**十六进制值（模型文件哈希等）也各附字符数，方便我筛查。

## C2-03（P0，无需授权）164 上 18081 现场服务的静态核对

目的：现场服务是“上游旧提交 + 本地改动”，不能确定它的响应里有没有 `timestamp`、`capture_*`、`stereo_plane` 等字段。不调接口，只读代码。

在 `/home/unitree/YOLO_YAN_COORDINATION`：
1. `git --no-optional-locks log -1 --format='%H%n%ad%n%s' --date=iso`；`git --no-optional-locks status --short`（完整，不要 `head`）；`git --no-optional-locks diff --stat`。
2. 三个被修改文件的 SHA-256 与字节数：`config/cigarette_pose_runtime.json`、`scripts/cigarette_pose_yolo_server.py`、`scripts/g1d_pose_adjust_service.py`；未跟踪文件只列文件名、大小、mtime。
3. 把这三个文件的 `git --no-optional-locks diff` 保存成补丁文件放到 `onbox-findings/`（先扫一遍，把形如 `password|passwd|token|secret|private` 的值替换成 `***`；单个补丁超过 500 KB 就只放 `--stat` 并说明）。
4. 对现场的 `scripts/cigarette_pose_yolo_server.py`、`scripts/cigarette_pose_optical_api.py`、`scripts/vision_capture_timing.py`（若存在）逐个 `grep -n -c` 与 `grep -n`（只给行号和所在行，不要整段贴代码）以下字符串：`"timestamp"`、`capture_timestamp_unix_s`、`capture_frame_id`、`timestamp_source`、`capture_timing_verified`、`frame_received_timestamp_unix_s`、`stereo_plane`、`feature_epipolar_ransac`、`coordinate_contract`、`VISION_RESULT_SCHEMA_VERSION`、`model_router`。
5. 这些路径是否存在：`integrations/early_plan_timing/`、`docs/model-router-api.md`、`scripts/vision_capture_timing.py`、`tests/`。

## C2-04（P1）本体侧 18086 `g1d_remote_control_server.py` 的静态核对

目的：确认它会不会成为第二个写机械臂的路径（安全不变式 2：一机一写者）。**不调用、不启动、不发请求。**

1. 它的路径、启动方式（systemd unit？`enabled` 与否？命令行？）、监听地址（`0.0.0.0` 还是仅本机）、是否有任何鉴权。
2. 它提供哪些 HTTP 路径；收到“执行”请求后启动的**具体命令行**（哪个脚本、什么参数）。
3. 被它启动的脚本，是否创建 `ChannelPublisher("rt/lowcmd")` 或 `rt/arm_sdk` 的 publisher 并 `Write`（给出文件名与行号）。
4. 谁会调用它：在 164 与 Box 的脚本、systemd unit、web console 代码里 `grep -rn 18086`，给出命中文件与行号。
5. 以上只给事实，不要判断“这样安全不安全”。

## C2-05（P1）作业平台载荷：再找几个日志位置，并确认谁在发命令

不订阅、不发布话题。

1. 在 Box 上只读检查：`~/.ros/log/`（`robot` 用户）、`/var/tmp/vision_arm_lowcmd_runtime/`、`arm_web_console.py` 的日志位置（它在 18090 上跑）、`journalctl` 里 web console 对应的 unit（若有），搜索 `target_object`、`task_command`、`phase`。有命中就给**脱敏后的几条原文**（最近的 PICK、PLACE、RESET 各一条即可）。
2. 静态确认：`scripts/arm_web_console.py` 与 `web_console/` 里有没有向 `/arm_control/task_command` 发布消息的代码（给文件与行号）。也就是说：现场发命令的是 web console，还是另有作业平台进程。

## C2-06（P2）时间同步配置

两台机器各自：`/etc/systemd/timesyncd.conf` 与 `/etc/systemd/timesyncd.conf.d/*` 的内容（`NTP=`、`FallbackNTP=`、`PollIntervalMinSec/MaxSec`）、`timedatectl timesync-status` 的完整输出、`dpkg -l | grep -E 'chrony|linuxptp|ntp'`、`systemctl is-active chrony chronyd ptp4l phc2sys`（不存在就写不存在）。

## C2-07（P2）VLA 现场副本的指纹

在 164 的 `/home/unitree/unifolm-world-model-action/robot_client_unitree_g1_full_20260509/scripts/` 下：`robot_client_vla.py`、`robot_client_vla_gripper_boost.py`、`robot_client_vla_right_only.py` 的字节数、mtime、sha256（附字符数）；`systemctl list-unit-files | grep -i -E 'vla|robot_client'`；`ss -ltn | grep 8777`（`base_url` 默认端口，有没有人在听）。只给事实。

---

## 回报要求

与第一轮相同：每项给出 **机器｜时间｜命令｜原始输出摘要（已脱敏）｜结论一行**；结论只能是 **已核对（附证据）**、**与基线不同（附差异）**、**未核对（附原因）**；不能确认就写“未核对”。新文件写到 `docs/interfaces/onbox-findings/`，提交到**同一个分支** `draft/interface-spec-onbox-findings`（不要新开分支、不要开 PR、不要动其他分支）。

**完成判据**：C2-01、C2-02、C2-03 三个 P0 项都有结论。需要授权的事（比如是否可以做 C-07 的 `/xyz` 采样）仍然先问，不要自行判断。
