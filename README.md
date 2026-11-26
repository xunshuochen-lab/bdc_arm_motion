# 有刷空心杯电机五自由度手臂：固件不改，靠上位机补偿和轨迹规划把动作做顺

坐姿人形机器人的两条手臂。每条手臂 5 个关节，都是有刷空心杯电机加减速箱，关节输出端装磁编码器。每个关节一块单片机跑 800 Hz 的位置—速度串级环，**固件冻结不改**。所有改进都在上位机：每 5 ms 给每个关节发参考位置、参考速度和一个 PWM 前馈。前馈里有从运行记录辨识出来的摩擦、按整条手臂姿态算的重力、按负载调度的阻尼和起步补偿。

本仓库是上位机这一侧：实时控制程序、补偿模型、辨识工具、固件逐位复刻和关节模型仿真、轨迹规划与编排生成、动作数据（关节角）转实机编排、评价指标。固件源码不在仓库里，[docs/firmware_interface.md](docs/firmware_interface.md) 写了它的环路结构，以及上位机要和它对上的所有细节。

前后做了四条手臂：第一条把五个关节逐个调通；第二条（右手）和第四条（左手）装在机器人身上一起跑编排和随机动作；第三条中途烧坏，由第四条替换。

---

## 亮点

- **补偿结构由固件的整数细节推出来**：速度环积分 `(e·ki) >> 20` 向下取整，正误差小于 2²⁰/ki 时一直不积分、负方向每拍至少减 1；死区里连积分一起清零。所以重力和摩擦只能靠前馈，运动中最好每帧清掉积分（固件留了一个哨兵值可以借用）。
- **重力按整条手臂的姿态算**：肘、肩俯仰、大臂的重力矩都用链式运动学的“方向系数 × 一个辨识出来的幅值”。肘的重力随肩滚转、外展、大臂旋转变化很大（侧平举时几乎为 0），单关节 sin 模型一到多关节就错。
- **减速箱抬、放分开**：往重力反方向走和顺着走用两套摩擦；随负载的那部分摩擦，抬起时是放下时的 3.7 倍。
- **阻尼按重力负载调度**：大阻尼只在重力把齿轮间隙压住时稳定。实测“每分钟来回振荡次数”随负载从 14 次降到 0，按这个关系调度以后振荡消失、改善保留。
- **不用电流传感器的辨识**：用回包里的速度环误差和积分按固件整数算法逐帧复原电机实际拿到的 PWM；往返扫描取中值得重力、取半差得摩擦。
- **固件逐位复刻 + 拟合的“一卡一冲”关节模型**：上位机程序一行不改就能接到模型上跑，新参数先在模型里试。
- **轨迹和编排生成**：升余弦加速度曲线与多关节同步、单调三次插值（PCHIP）的连贯动作和随机动作、每 0.05 s 查一次外壳间距和负载规则、动捕关节角转实机编排（方向零点换算、万向锁跳变修正、关键帧、限速限加速度跟随、关节互锁）、双臂镜像和编码器非线性映射、整段变速。
- **评价指标针对“顺不顺”**：速度合格占比、按一下动作评分、振荡段检测、按角度的卡点图。由此发现两只肘都卡在固定角度，和速度、姿态无关。

---

## 系统

```mermaid
flowchart LR
  subgraph PC["上位机（Windows / Linux，Python）"]
    SHOW["编排 / 连续轨迹<br/>shows/*.json"] --> AT["arm_test.py<br/>200 Hz 主循环"]
    CFG["config/armN/<br/>joints.csv + host_ff.json"] --> AT
    AT --> LOG["记录 logs/*.csv + json"]
  end
  AT <-->|"USB CAN FD 分析仪<br/>或 Linux SocketCAN"| BUS(("CAN FD<br/>1M / 4M BRS"))
  BUS -->|"0x301 广播 64 字节<br/>10 关节 × (P_ref, V_ff, PWM_ff)"| MCU["每关节一块 STM32C092<br/>800 Hz 位置—速度串级"]
  MCU -->|"每关节回包：角度、测速、<br/>速度环误差、积分"| BUS
  MCU --> HB["H 桥 8 kHz"] --> M["有刷电机 + 减速箱"] --> ENC["关节端 15 位磁编码器"] --> MCU
```

| 项目 | 内容 |
| --- | --- |
| 关节（每条手臂） | 肩滚转（前后摆）、肩俯仰（外展）、大臂旋转、肘、小臂旋转 |
| 执行器 | 有刷空心杯电机 + 减速箱，部分齿轮为 3D 打印；H 桥，PWM 8 kHz，±5999 |
| 位置传感器 | 关节输出端 KTH71 磁编码器，单圈 15 位；肩滚转编码器和关节之间 36:17 |
| 控制器 | 每关节一块 STM32C092（肘和大臂共用一块，一块板两路电机） |
| 总线 | CAN FD，仲裁段 1 Mbit/s、数据段 4 Mbit/s；一拍（一帧命令 + 10 个回包）约 0.8 ms，两条手臂 200 Hz 占总线约 16% |
| 上位机 | Python，经 USB CAN FD 分析仪或 Linux SocketCAN，200 Hz |

---

## 固件环路（800 Hz，冻结）

```mermaid
flowchart LR
  ENC["编码器 15 位"] --> POS["多圈累加<br/>（相对上电后第一帧命令）"]
  ENC --> PLL["Q15 锁相环测速<br/>滞后 14～20 ms"]
  PREF["P_ref"] --> E1(("位置误差"))
  POS --> E1
  E1 --> DZ["死区：|误差| < 100 且 |速度| < 100<br/>→ 误差置 0、清积分"]
  DZ --> KP["× KP >> 15（+ KD 项）"]
  KP --> S1(("+"))
  VFF["V_ff（10000 = 清积分哨兵）"] --> S1
  S1 --> L1["限 ±1200"] --> E2(("速度误差"))
  PLL --> E2
  E2 --> PI["速度 PI（int64）<br/>P = e·kp >> 20<br/>I += e·ki >> 20，限幅"]
  PI --> S2(("+"))
  PWMFF["PWM_ff"] --> S2
  S2 --> SAT["限 ±5999"] --> HB["H 桥"]
```

协议字节、单位换算、会话零点、定点细节、CAN FD 位时序见 [docs/firmware_interface.md](docs/firmware_interface.md)。

---

## 上位机每一拍做什么

```mermaid
flowchart TD
  RX["收齐 10 个回包<br/>（150 ms 没收到 → 中止）"] --> ST["状态：多圈角度、最小二乘速度、<br/>复原的电机 PWM、卡住 / 超速判断"]
  ST --> REF["参考：Move / Together / Timeline / TrajLine<br/>给出每个关节的 θ_ref、v_ref"]
  REF --> FF["PWM_ff = 摩擦 × 渐变 + 速度项 + 重力（整臂姿态）<br/>+ 阻尼 + 起步补偿 + 超速刹车 + 位置项，限幅"]
  FF --> SAFE{"跟踪误差 / 超速 /<br/>振荡 / 限位"}
  SAFE -->|正常| TX["编码 0x301：P_ref、V_ff（或清积分哨兵）、PWM_ff"]
  SAFE -->|触发| ABORT["中止刹车：P_ref 跟实测、清积分，<br/>全部静止 0.2 s 后定住"]
  TX --> LOGW["写记录（每帧全部回包 + 发出的命令）"]
```

补偿各项的公式、参数和适用条件见 [docs/compensation.md](docs/compensation.md)。

---

## 从记录到模型到真机

```mermaid
flowchart LR
  HW["真机运行记录"] --> REC["复原电机 PWM<br/>（回包误差、积分 + PWM_ff）"]
  REC --> GF["往返扫描：中值 → 重力<br/>半差 → 摩擦、位置摩擦表"]
  REC --> HOP["抽“停住—冲开”事件<br/>拟合一卡一冲关节模型"]
  GF --> JSON["host_ff.json"]
  HOP --> PLANT["sim/plant/*.json"]
  FW["固件逐位复刻 fwsim.py"] --> FA["fitted_arm.py：模型接到假手臂位置"]
  PLANT --> FA
  JSON --> FA
  FA -->|"同一个 arm_test.py，<br/>批量跑扫描和随机动作"| CHK{"模型里有改善？"}
  CHK -->|是| HW2["上真机，同时段跑一条默认设置做对照"]
  HW2 --> HW
```

辨识方法见 [docs/identification.md](docs/identification.md)，仿真见 [docs/simulation.md](docs/simulation.md)。

---

## 编排怎么来

```mermaid
flowchart TD
  A1["随机编排<br/>show_random.py"] --> STEP["分步编排（每步从停到停）"]
  A2["关键帧手势<br/>sim_shows.py"] --> STEP
  A3["连贯表演关键帧<br/>flow_shows.py（PCHIP + 关节先后跟随）"] --> FOL
  A4["胸前随机动作<br/>chest_random.py（PCHIP + 间距、负载检查）"] --> CSV
  A5["动捕 / 重定向得到的关节角 CSV"] --> CSV["关节角 CSV<br/>（URDF 关节名，相对机械零点）"]
  CSV --> C2S["csv_to_show.py：方向零点换算、夹限位、<br/>万向锁跳变修正"]
  C2S -->|分步| RDP["Ramer–Douglas–Peucker 关键帧<br/>同向合并、速度下限"] --> STEP
  C2S -->|"--traj"| FOL["限速、限加速度跟随<br/>（+ 肩滚转 / 肩俯仰互锁）"] --> TRAJ["连续轨迹"]
  STEP --> CHK["实机规则 + MuJoCo 外壳间距 ≥ 15 mm<br/>（show_sim.py）"]
  TRAJ --> CHK
  CHK --> MAP["双臂合成、镜像、第二只肩俯仰非线性映射<br/>show_merge.py / to_hw.py"]
  MAP --> SPD["整段变速：彩排 0.8 倍<br/>show_speed.py / traj_scale.py"]
  SPD --> PRE["arm_test.py 跑前逐帧检查<br/>（限位余量、峰速 ≤ 0.8 × 上限）"]
  PRE --> RUN["真机"]
```

运动曲线、同步、编排格式、各生成器和动作数据转换的细节见 [docs/trajectory.md](docs/trajectory.md)。

---

## 动作数据（关节角）→ 实机编排：我们做了什么处理

`motions/` 里有三段动作数据（看手表、跳舞、吃苹果），已经是机器人模型的关节角（相对机械零点，单位度），由另一套重定向流程（人体动作 → 机器人关节角）生成，重定向代码在另一个仓库。本仓库做的是后半段：用 `sim/csv_to_show.py` 把这些关节角换算成两条实机手臂能跑的编排。处理包括：

1. **方向和零点映射**：实机角 = 符号 × CSV，右手 → 第二只手臂、左手 → 第四只。这套约定是从数据本身核对出来的：肩旋转的最大值正好停在“模型限位 − 零位偏置”，肘停在模型上限，说明角度相对机械零点；按这个约定画出来的姿势和动作本意一致。
2. **侧平举时的万向锁跳变修正**：手臂侧平举接近水平时，模型的两个肩关节几乎同轴，重定向在两个等价解之间一帧跳 100° 以上（两者之和不变）。工具在每段接近水平的区间里去掉跳变，再用余弦把差值慢慢补回，两者之和保持原样。
3. **夹限位、收幅度**：超出实机范围的帧夹到边上；按坐姿不贴腿、大臂负载上限收动作幅度；够不到或会碰的范围用 `--limit` 收紧（例如舞蹈的侧平举 110～115° 收到 75°）。
4. **出编排**：按 Ramer–Douglas–Peucker 取关键帧出分步编排；或者限速、限加速度一阶跟随，出连续轨迹（原动作比关节快的地方落后一点再追上，不停下）。
5. **左手肩滚转和肩俯仰互锁**：左手肩俯仰只在肩滚转 ±30° 以内动，两个关节一起跟随；最后逐点复查实机规则。
6. **输出仿真版和实机版**：实机版把右手肩俯仰换成编码器读数（非线性标定）。

结果：看表动作和舞蹈都在实机上正常跑完，舞蹈用连续轨迹，各关节跟踪误差均方根 1～4°。每段的命令、改了什么、实机结果见 [motions/README.md](motions/README.md)，算法细节见 [docs/trajectory.md](docs/trajectory.md#5-动作数据关节角转实机编排)。

---

## 结果

第一条手臂，五个关节逐个调完：

| 关节 | 行程 | 推荐速度 | 最大跟踪误差 |
| --- | --- | --- | --- |
| 肩滚转 | ±85° | 85～140°/s | 约 1～3° |
| 肩俯仰 | ±35° | 60～100°/s | 3.4～6.1°（齿轮磨损段） |
| 肘 | 10～80° | 80～100°/s | 1.1～2.8° |
| 大臂 | ±60° | 40～120°/s | 1.3～2.8° |
| 小臂 | ±45° | 20～150°/s | 0.9～2.1° |

两条手臂装在机器人身上：分步编排、镜像动作、连贯表演（`flow_all`，约 50 s，原速）、动捕舞蹈转出来的连续轨迹、胸前大幅度随机动作都能正常跑完。连贯表演原速一遍：肩滚转跟踪误差均方根约 1°，肩俯仰 2.4～2.7°，肘 2.9°。肘的补偿最后一版对比和关键发现见 [docs/findings.md](docs/findings.md)。

---

## 目录

```
win/                 上位机程序（目录名沿用，Windows 和 Linux 都能跑）
  arm_test.py        实时控制：回零、单关节扫描 / 阶跃、多关节、编排、连续轨迹；补偿、安全、记录都在里面
  arm_protocol.py    CAN FD 协议、关节表、单位换算
  arm_tool.py        总线工具（监听、单关节读写）；hcanbus.py（USB 分析仪动态库封装）、socketcan_bus.py（Linux）
  analyze_run.py / analyze_multi.py   单次记录画图和分段指标、多关节和连续轨迹指标
  gravity_profile.py / fric_fit.py / compare_ff.py / encoder_check.py   辨识和检查
  show_random.py / show_merge.py / show_speed.py / show_preview.py / show_ua_limit.py / run_flow.py   编排
sim/
  fwsim.py           固件逐位复刻（PI、死区、哨兵、Q15 锁相环）+ 简单对象，增益离线搜索
  strategies.py / compare_strategies.py / replay_step.py   前馈策略对比、阶跃重放
  joint_plant.py     一卡一冲关节模型；plant/ 拟合参数
  fitted_arm.py      把固件复刻 + 关节模型接到 arm_test.py 的假手臂位置；batch_fitted.py 批量跑（batches/ 示例）
  show_sim.py        MuJoCo 回放编排、外壳间距检查、出视频（需要自己的 URDF）
  csv_to_show.py     关节角 CSV → 实机编排（分步或连续轨迹）
  chest_random.py / flow_shows.py / sim_shows.py / elbow_sweep.py   编排生成
  to_hw.py / traj_scale.py   仿真角度 → 实机读数、连续轨迹变速
model/urdf_arm.py    从 URDF 读手臂运动学链（推重力系数用）
analysis/            从记录做的分析：一卡一冲事件和拟合、卡点图、按一下动作评分、卡住判据重放（见 analysis/README.md）
config/              每条手臂的关节表和补偿参数（joints.csv、host_ff.json；第二只另有 pitch_map.json）
motions/             动作数据示例（机器人关节角 CSV：看手表、跳舞、吃苹果）和转换说明
shows/               生成好的编排示例（shows/sim 是仿真用真实角度，shows/sim/hw 是实机用）
docs/                说明文档
```

---

## 快速开始

需要 Python 3.10+，`pip install -r requirements.txt`。

**不接硬件，假手臂试跑**（记录写到 `logs/arm24/fake/`；程序要求两次输入 `yes` 确认）：

```powershell
cd win
python arm_test.py show --arm 24 --fake --script ../shows/sim/hw/flow_hello_traj_map.json --home-max-deg 95 --home-speed 40 --home-accel 200 --home-hold 0.3 --return-joint "a2_forearm=10/20" --return-to-start --dwell 0.5 --max-deg 110 --max-speed 350 --track-max-deg 15 --track-max-joint "a2_shoulder_pitch=16,a4_shoulder_pitch=13"
```

假手臂异常结束后，下次加 `--after-power-cycle`（真机上它表示“已经断电重启过”）。

**拟合模型试跑**（右手肘换成固件复刻 + 一卡一冲模型，其余参数同上）：

```powershell
cd win
python ../sim/fitted_arm.py show --arm 24 --script ../shows/sim/hw/sweep_chest_traj_map.json --home-max-deg 95 --home-speed 40 --home-accel 200 --home-hold 0.3 --return-joint "a2_forearm=10/20" --return-to-start --dwell 0.5 --max-deg 110 --max-speed 350 --track-max-deg 15 --track-max-joint "a2_shoulder_pitch=16,a4_shoulder_pitch=13"
```

**关节角 CSV 转编排**（格式和每段的参数见 [motions/README.md](motions/README.md)）：

```powershell
cd sim
python csv_to_show.py ../motions/dancing_routine_V002_002__A413_real.csv --traj --fps 60 --fit --ua-load 0.75 --fit-window 0.5 --limit "shoulder_pitch=15:75,a4_upper_arm=-35:80,a2_upper_arm=-5:80" --cap "a2_elbow=200/90" --smooth 0.15 --name dance_v002_60
```

**姿态仿真**需要一个 URDF（本仓库不带机器人模型）：设环境变量 `ARM_URDF` 指向模型，关节名和连杆名按 [docs/simulation.md](docs/simulation.md#4-姿态仿真show_simpy) 对上。

**真机**：去掉 `--fake`，USB 分析仪要把厂家的 `HCanbus.dll` 放到 `win/`（不随仓库发布）；Linux 加 `--iface can0`。上电前手臂放在零位附近；异常中止后必须断电重启，再加 `--after-power-cycle`。

---

## 不在仓库里的

- 关节控制板固件源码（只在文档里写环路结构和接口）。
- USB CAN FD 分析仪的厂家动态库。
- 机器人本体的 URDF / 网格、仿真视频、运行记录、电机规格数据。
- 人体动作到机器人关节角的重定向和逆运动学（另一个仓库）；这里只带它输出的三段关节角作为示例。

## 依赖

numpy、scipy、matplotlib；姿态仿真另需 mujoco、imageio（含 ffmpeg 插件）、pillow。

## 版权

© 2026 本仓库作者，保留所有权利。本仓库仅作作品展示，没有附带开源许可证；未经作者书面许可，不得复制、修改、分发或用于其它项目。
