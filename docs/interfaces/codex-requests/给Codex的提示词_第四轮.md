# 给 Codex 的提示词（第四轮，整段复制即可）

> 任务单：同目录《codex_任务_第四轮补充只读核对.md》。权威位置：`adrain-luo/robot-dev-platform` 分支 `draft/interface-spec`。

---

## 提示词正文

第三轮我已经读完，谢谢。本轮是四件很小的**纯只读事实核对**，起因是第三轮发现的几件事：Box 上 18088 的作业平台入口 relay 没有鉴权、只用三项组装命令；平台发的 PICK `target_object` 是空串却显示成功；升降状态服务在 164 的 28089 而不是默认的 28087。

**先读**（`adrain-luo/robot-dev-platform` 分支 `draft/interface-spec`，`docs/interfaces/` 下）：
1. `codex-requests/codex_任务_第四轮补充只读核对.md` —— 本轮任务单（C4-01～C4-04）；
2. `outline-and-open-items.md` 的 §0.1c（第三轮结果）和 Q36、Q37、Q38、Q35 —— 看一眼就知道为什么要查这些。

**优先级**：先做 P0——C4-01（`arm_command_relay.py` 的源码：哪些字段透传、哪些被丢、重复发布几次；**不要调用 18088**）和 C4-02（审计库的建表语句、那几条平台记录的**全部列**和它们的状态事件序列）。再做 P1——C4-03（节点进程和服务的启动时间，判断当时跑的是哪份代码）和 C4-04（164 上升降源码的数值口径、`stop` 分支、`/api/lift_height` 字段；**不执行二进制、不请求 28089**）。

**边界与前三轮完全相同，本轮没有新增任何授权**：只读；不启动/停止/重启任何进程；不发运动指令；不发布也不订阅 ROS 话题；不调用 18084、18086、18088；不请求 18080、28087、28089；不执行 `g1d_height_control` / `g1d_simple_control`；不碰 `rt/lowcmd`；不改网络/DDS 参数；不修改、上传、删除任何文件；部署目录里的 git 一律 `git --no-optional-locks`，不要 `checkout/pull/fetch/reset/stash`；18081 只做 `GET /health`、`GET /config/model_router`；口令、token、私钥、SSH 口令、凭据默认值一律写成 `***`。**SQLite 多一条细则**：只读打开审计库之前先 `ls` 看旁边有没有 `-wal`、`-shm`；有 `-wal` 而没有 `-shm` 就停下来问我，不要打开。

**怎么回报**：和前几轮一样——每项 **机器｜时间｜命令｜原始输出摘要（已脱敏）｜结论一行**，结论只能是“已核对（附证据）/ 与基线不同（附差异）/ 未核对（附原因）”；函数和 SQL 结果请给**原文**，不要重排、不要翻译、不要“修正”；**哈希和长字符串不要人工转录**，用命令输出（分组后）原样贴。新文件写到 `docs/interfaces/onbox-findings/`，提交到**同一个分支** `draft/interface-spec-onbox-findings`，只推这个分支，不开 PR，不动其他分支。完成判据：C4-01、C4-02 都有结论。需要授权的事立刻停下来问我。
