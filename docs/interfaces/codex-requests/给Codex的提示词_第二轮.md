# 给 Codex 的提示词（第二轮，整段复制即可）

> 任务单：同目录《codex_任务_第二轮补充只读核对.md》。权威位置：`adrain-luo/robot-dev-platform` 分支 `draft/interface-spec`（第二轮任务单和你第一轮的回填都在这个分支上）。

---

## 提示词正文

第一轮的现场只读核对我看过了，边界守得很好，谢谢。现在有一份第二轮的补充任务，同样是**纯只读的事实核对**。

**先读**（`adrain-luo/robot-dev-platform` 分支 `draft/interface-spec`，`docs/interfaces/` 下）：
1. `codex-requests/codex_任务_第二轮补充只读核对.md` —— 本轮任务单（C2-01～C2-07）；
2. `inventory.md` 的 §12 —— 我对你第一轮回填做的交叉验证，里面有三条与你有关的结论：现场运行的是 `vision_arm_control_refactor` 的 `base/deployed-d6a5522@fd7c511`；你回填里有 5 个十六进制值多了 1 个字符；18081 现场是上游旧提交加本地改动。

**优先级**：先做 P0——C2-01（Box 部署目录全文件清单）、C2-02（重发被抄错的 5 个值，请直接复制原始输出并附字符数）、C2-03（164 上 18081 的静态核对，**不调接口**）。再做 C2-04（18086 服务静态读代码，**不调用**）、C2-05、C2-06、C2-07。

**边界与第一轮完全相同，本轮没有新增任何授权**：只读；不启动/停止/重启任何进程；不发运动指令；不发布也不订阅 ROS 话题；不调用 18084 和 18086；不碰 `rt/lowcmd`；不改网络/DDS 参数；不修改、上传、删除任何文件；部署目录里的 git 一律 `git --no-optional-locks`，不要 `checkout/pull/fetch/reset/stash`；18081 只做 `GET /health`、`GET /config/model_router`，**不要**调 `GET /xyz`、`POST /pose`；口令、token、私钥、SSH 口令、凭据默认值一律写成 `***`。

**怎么回报**：和第一轮一样——每项 **机器｜时间｜命令｜原始输出摘要（已脱敏）｜结论一行**，结论只能是“已核对（附证据）/ 与基线不同（附差异）/ 未核对（附原因）”；能确认的才写，不能确认就写“未核对”。新文件写到 `docs/interfaces/onbox-findings/`，提交到**同一个分支** `draft/interface-spec-onbox-findings`，只推这个分支，不开 PR，不动其他分支。完成判据：C2-01、C2-02、C2-03 三个 P0 项都有结论。需要授权的事立刻停下来问我。
