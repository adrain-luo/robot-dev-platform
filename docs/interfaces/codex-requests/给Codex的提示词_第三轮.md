# 给 Codex 的提示词（第三轮，整段复制即可）

> 任务单：同目录《codex_任务_第三轮补充只读核对.md》。权威位置：`adrain-luo/robot-dev-platform` 分支 `draft/interface-spec`。

---

## 提示词正文

第二轮如果还没做完，请先把第二轮的 P0（C2-01、C2-02、C2-03）做完。然后做第三轮，同样是**纯只读的事实核对**。

**先读**（`adrain-luo/robot-dev-platform` 分支 `draft/interface-spec`，`docs/interfaces/` 下）：
1. `codex-requests/codex_任务_第三轮补充只读核对.md` —— 本轮任务单（C3-01～C3-05）；
2. `outline-and-open-items.md` 的 §0.2 —— 用户对待确认项的第二批答复，里面有两件是交给你的：Q27（规范“现状”写哪一版）和 Q31（作业平台实际发的 JSON，用户说“发布记录可查”）。

**优先级**：先做 P0——C3-01（找到“发布记录”并给脱敏后的**原文**样本，PICK、PLACE、RESET 各一条，加统计）、C3-02（“现状”版本补证）。再做 C3-03（`g1-kinematics` 在现场的状态）、C3-04（18080 吸盘真空服务，**只读代码，不请求它**）、C3-05（升降路径：`g1d_height_control` 只看文件信息，**不要执行**，也**不要请求 28087**）。

**边界与前两轮完全相同，本轮没有新增任何授权**：只读；不启动/停止/重启任何进程；不发运动指令；不发布也不订阅 ROS 话题；不调用 18084 和 18086；不碰 `rt/lowcmd`；不改网络/DDS 参数；不修改、上传、删除任何文件；部署目录里的 git 一律 `git --no-optional-locks`，不要 `checkout/pull/fetch/reset/stash`；18081 只做 `GET /health`、`GET /config/model_router`，**不要**调 `GET /xyz`、`POST /pose`；口令、token、私钥、SSH 口令、凭据默认值一律写成 `***`。本轮多两条细则：数据库（如果有）只能只读打开并只做 `SELECT`，拿不准就停下来问；检查包装没装不要 `import`，用 `pip list` / `dpkg -l` / 看文件。**不要登录任何其他机器，也不要去要凭据。**

**怎么回报**：和前两轮一样——每项 **机器｜时间｜命令｜原始输出摘要（已脱敏）｜结论一行**，结论只能是“已核对（附证据）/ 与基线不同（附差异）/ 未核对（附原因）”；样本请给**原文**，不要重排、不要翻译、不要“修正”。新文件写到 `docs/interfaces/onbox-findings/`，提交到**同一个分支** `draft/interface-spec-onbox-findings`，只推这个分支，不开 PR，不动其他分支。完成判据：C3-01、C3-02 都有结论。需要授权的事立刻停下来问我。
