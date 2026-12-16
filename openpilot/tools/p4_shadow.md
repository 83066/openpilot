# P4 影子回放

在仓库根目录运行。第一步需要能读取 rlog 的 openpilot Python 环境。第二步仅依赖 Python 标准库。p4.jsonl.gz 为同一行程的 ch-*.jsonl 合并后 gzip 压缩文件。输入必须来自同一路程和同一次 C4 启动。

```sh
python3 -m openpilot.tools.p4_shadow_replay --extract /data/media/0/realdata 000000cd--575b8eaba5 | gzip > op.gz
python3 -m openpilot.tools.p4_shadow_replay p4.jsonl.gz op.gz result.jsonl.gz
```

输出每行含 C4 接收时间和影子结果。按 logMonoTime 或接收时间查找过去的有效样本。age_ms 表示相对接收时刻的年龄，不含未知网络延迟。实时记录器只能使用已收到的订阅样本，完整离线日志回放的覆盖率可能更高。

- space 用前后各六个探头检查 1 米内近物，rear_only_ms 只统计连续观测时间。未关联同一障碍物，也未验证后探头左右编号。
- direction 只检查车道线和道路边界的第一个采样点。no_near_conflict 无法证明整车扫过区域安全。lane_delta_m 为原厂虚拟宽度减 OP 线间距。0.5 米是统计分组阈值。
- first_delta_m 为原厂与 OP 第一目标的距离差。second 不确认目标身份。op_near_first 表示 OP 两个目标距离差不超过 1 米。
- road_type 依据地图匹配和原始道路级别。change 依次记录 0x247、0x399、0x24A、OP 变道状态和转向灯。change_check 比较原厂和 OP 是否正在变道。两个系统可独立工作，分歧不等于故障。
- p4_brake 是独立事件。requests 记录实际进入仲裁的角探头或中间探头候选，selected 区分中选、其他候选优先或混控覆盖，plan_a 是限幅后规划值。用 model_ns 对应 longitudinalPlan.modelMonoTime，用 front_frames 关联测距。实际车辆输出仍需查 carOutput 和 carState。旧行程无法补回这类事件。

新数据均用于诊断。没有为影子结果接入控制输出，也没有改变现有 P4 制动和横向判断。

## 驾驶特征回放

新记录器只订阅 CAN 0 上 0x118 的 DI_accelPedalPos 来提取踏板，按 DBC 每格 0.4 个百分点换算。百分比超过 100 或无效帧不给出百分比。JSONL 附带最近 100 ms 内的样本和原始时间，完整频率仍在 rlog。同一批次取最后值，batch_change 表示批内有变化。每次读取最多处理 16 条 CAN 消息。

使用 p4_shadow_replay 的 --extract 导出同一行程的 op.gz，随后执行以下命令。旧行程可另加 --pedal pedal.tsv.gz，输入每行为 CAN 消息的 logMonoTime、空格和原始字节。

```sh
python3 -m openpilot.tools.p4_profile_replay p4.gz op.gz
```

- confirmations 按连续不同 CAN 帧、同一探头统计近距窗口，索引从 0 开始。near 列出相邻探头、跳变和车尾近物。after_front 要求最近 3 秒持续有效，前面出现过近物，而现在仅后方有近物。两者可能是不同物体。
- direction_gate 仅记影子结论。hold 表示不支持新增偏移，review 仍需人工验证路径，均不改变规划。
- profile 在每次记录器启动时重新统计。仅纳入手动、无转向灯、有近车道前车的样本。跟车分受控出入口道路和普通道路，另以 60 km/h 分速度档。个人时距参考使用相对速度低于 1 m/s 且实际加速度绝对值低于 0.5 m/s² 的稳定样本。样本数不是独立事件数。
- 跟车起步后前两秒分成四个半秒窗口。完整起步积累两次后才显示历史加速度中位数。遇制动、近障或前车距离明显缩小时停止采样。该值不替代控制约束。
- 收油标签为约 0.5 秒内开度下降至少 4 个百分点。先计算同路况、车速、时距、接近状态的历史频率，再加入踏板变化、初始开度和模型减速意图分组。只在结果已发生后更新统计。回放 Brier 分数越低越好，样本有重叠，需要新行程独立验证。
- 0x5D9 仅处理新 mux 4 报文。三次连续观测且第一目标与 OP 相差不超过 3 米时统计第二目标距离变化率。second_check 对每组给出下一秒前车估计速度下降至少 1 m/s 的次数和可评估总数。目标没有稳定 ID，不能推断为同一车道前前车。

本模块没有控制输出。所有统计均用于离线分析，不能以触发次数判断真实误刹。
