# analysis

从运行记录做的离线分析。运行记录（`logs/`）不随仓库发布，脚本里写的记录编号只是当时用的例子，换成自己的记录编号或 csv 路径即可（写 `fake/` 开头的是假手臂 / 拟合模型的记录）。指标定义见 [docs/metrics.md](../docs/metrics.md)。

| 目录 | 脚本 | 做什么 |
| --- | --- | --- |
| `metrics/` | `moves.py` | 按“一下动作”评分：停顿占比、中途又停、速度合格、峰速比 |
| `stick_slip/` | `extract_hops.py` → `fit_hops.py` → `report_hops.py` | 抽“停住—冲开”事件，开环重放拟合一卡一冲模型，留出事件检验（结果进 `sim/plant/`） |
| | `stall_map.py` / `stall_cross.py` | 按角度的卡点图；每次经过某个角度停没停 |
| | `spot_pass.py` | 卡点多推（`spots`）的评分 |
| | `bursts.py` | 振荡段统计 |
| | `cmp_sweep.py` | 匀速扫描：模型记录和真机记录的分段评分并排 |
| `stall_detect/` | `lowspeed_baseline.py` | 低速基线：伺服滞后、跟随比、停顿、脱卡、一跳 |
| | `a2_elbow_events.py` | 右手肘起步事件表 |
| | `criteria_replay.py` | 几种判卡判据在整段记录上回放，看触发时关节在干什么 |
