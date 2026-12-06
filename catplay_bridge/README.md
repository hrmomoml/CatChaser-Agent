# AnySkin → RPO：task-008 响应与中断

当前默认采用五区域单按、双按随机；已替代 task-002 的长按规则和 task-003 的缺源码状态。部署命令见 [DEPLOY.md](DEPLOY.md)。

|传感器|单按动作|
|---|---|
|1,2,5,9|2|
|3,4,8,12|3|
|13,14,17,18|4|
|15,16,19,20|7|
|6,7,10,11|8|

默认 `--profile default`：有效按压至少 0.08 秒；第一次释放后等待 `--double-window 0.45` 秒。同一区域第二次有效按压**释放**落在窗口内（含边界），仅发一次随机 5/6/9。窗口按两次释放时间差计算。跨区域则前一次作为单按，后一次重新等待。窗口过期第一按发单按，第二按另算。持续按住不会随机触发；default 模式持续超过 2 秒会取消这次手势、清除待定单按并以当前帧重建基线，0.08 秒后重新可触发。该机制解除残磁卡死，不把超时当作一次按压。两次之间至少留 0.08 秒。三连按为双按加待定单按。采样帧率影响时间分辨率。

`--profile touchlead` 保留源码兼容映射：1/2/5→2，3/4/8→3，9/13/14→4，12/15/16→7，6/7/10/11→8，按下立即发；17/18/19 按住 2 秒分别发 5/6/9，一次直到释放；20 不分配。

原源码 serial_bridge.py/hall_to_robot.py 没有双按手势实现（double 字样仅在动作幅度测试中）；0.45 秒是本项目的可调设计选择。所有动作资产与源码包逐文件一致，清单见 source_manifest.json。原包和修改前副本仅在 .local 中保留，不提交 ZIP、环境或模型。

检测采用源码参数阈值 180、释放 max(81, peak×0.45)、空闲漂移 0.004；保留全局最强测点锁定及按住冻结基线，避免耦合重复触发、长按被漂移吸收。不支持多指独立输入。touchlead 释放冷却 0.35 秒，default 为 0.08 秒。实际磁膜阈值仍需标定。

## 通信与 UI

TCP client/server 保留，默认端口 8766，逐帧序号/ACK，连接断开或 3 秒无心跳中断动作。PC 客户端支持 --profile / --double-window，有线启动失败仅尝试显式 --wifi-host。服务器需 Linux，必须明确 --mock 或 --enable-hardware；mock 仍需要真实 ROS mock 节点，此路径未验证。

新增 udp_server 支持原触摸 UI 的 run/stop/status/ping、整数或 2.py 动作、cmd_id 去重 300 秒。串行处理，无忙时队列；同 cmd_id 不同内容报错。异常回复 error 并退出服务；stop 等待进程退出，超时强杀明确报错，绝不假报 stopped。正常 stopped 仅表示进程退出，不证明机器人控制权释放。

原 UI 的 robot_target.json 设置 host=192.168.127.10、port=5005，可连接新服务；UI 仍使用其原 touchlead 手势与串口自动重连，它的“已发送”不证明执行成功。没有修改或验证整个浏览器 UI。默认双按请用本项目 udp_client 或 TCP client，不要与原 UI 同时占用 COM4。

udp_client 先有线 ping/ACK，失败仅回退显式 --wifi-host；运行中不跨网络重发。每个 run 等待 ACK；串口无完整帧超过 1 秒退出并请求 stop。原始 CSV 用 --raw-log 指定新文件，保留原始 60 通道并逐帧刷新，不覆盖已有日志。UDP 无断连检测，PC 被强杀/断电时动作自然完成；要求断链自动中断时用 TCP。不要同时运行两套服务。端口无认证，仅可信局域网，限制防火墙来源。

## 本机验证

```powershell
catplay_bridge/.local/venv/Scripts/python -m unittest discover -s catplay_bridge -p 'test_*.py' -v
catplay_bridge/.local/venv/Scripts/python -m catplay_bridge.simulate --actions-dir catplay_bridge/.local/actions --model catplay_bridge/.local/rpo_description/mjcf/rpo.xml --output catplay_bridge/simulation_report.json
python .agent-bridge/bridge.py audit --strict
```

新机使用 python -m venv 创建环境，pip install -r catplay_bridge/requirements.txt。原动作包用 python -m catplay_bridge.prepare ZIP路径 准备，拒绝覆盖。模型为 Roboparty/rpo_description @ 8e0f8f78903dc147a5c094c0fdc14b4a78f1b667。

MuJoCo 使用完整网格/惯量、重力、固定基座和 PD 控制，实际执行 mj_step；由两套检测配置生成全部 8 动作，通过原 runner 的纯轨迹函数和 NPZ 重建 20ms 指令，验证限位、0.5rad/s、回初始姿态、实际运动、误差<0.2rad 与无数值警告。无 ROS 模块替身，未模拟实时 ROS 调度、平衡、碰撞安全和 CAN。

UDP 测试用真实 loopback 和子进程验证调度/去重/错误传播，测试用短脚本不是机器人动作，不冒充 ROS 验证。真实串口、X5 网络、ROS/电机及 Linux 停止信号仍未实机验证。最新结果见 simulation_report.json 与 SIM_TEST_LOG.md。

## 实时串口 → MuJoCo 窗口（task-006）

先关闭占用 COM4 的网页/采集程序，无触摸时启动。在项目目录的可见 PowerShell 中运行：

```powershell
catplay_bridge/.local/venv/Scripts/python -m catplay_bridge.live_mujoco --port COM4 --profile default --double-window 0.45
```

默认使用 .local/actions 与 .local/rpo_description/mjcf/rpo.xml，可用 --actions-dir / --model 指定绝对路径。115200，打开后等待 1.5 秒清缓冲，首个有效帧建立基线；每帧沿用 core.parse_frame 与 Detector。--profile touchlead 可切换原映射。启动真实 mujoco.viewer.launch_passive，固定基座，20ms 指令周期和原仿真的 PD+重力补偿；动作轨迹复用 simulate.runner_functions/commands。默认新事件立即 preempt：从最后发送的关节指令以 0.5rad/s 接到新动作首帧，旧动作不再继续，不排队；--reject-busy 可显式恢复忙时拒绝。动作结束回默认姿态；无网络、ROS、真机电机输出。

首次 1 秒没有有效帧、连续断流超过 1 秒、非法数据、模型缺项、时钟倒退或调度落后超过 0.5 秒直接报错退出。窗口关闭或 Ctrl+C 停止并释放串口。轨迹加载或图形渲染过慢也会显式报错，不默默降低速度。

无需 COM4 或 GUI 的真实物理验证：

```powershell
catplay_bridge/.local/venv/Scripts/python -m catplay_bridge.live_mujoco --headless-stream-test --output catplay_bridge/live_stream_report.json
```

该模式用 4000 个合成 60 通道帧分片喂入相同 LiveLoop，单按启动动作2、忙时拒绝一次、双按启动随机5/6/9，并实际执行 mj_step、验证运动及回位，同时检查非法帧/断流/时钟异常。它没有模拟串口硬件或图形窗口；真实 COM4 和 GUI 交互尚未验证。

## Windows 采集 → WSL MuJoCo（task-007）

在 WSL 项目目录，使用已安装 requirements.txt 中依赖的 **Linux Python 环境**，不要调用 Windows .local/venv。模型和动作目录可通过 --model / --actions-dir 显式指定。需要可用的图形显示环境：

```bash
python -m catplay_bridge.live_mujoco --udp-bind 0.0.0.0 --udp-port 5005
```

WSL 端无需 COM4，也不会导入或打开串口。保持默认姿态等待 UDP。Windows 在项目目录可见 PowerShell 中启动（替换为实际可达 WSL 地址；只有当前网络模式已支持 localhost 时才填 127.0.0.1）：

```powershell
catplay_bridge/.local/venv/Scripts/python -m catplay_bridge.udp_client --port COM4 --host <WSL_IP> --udp-port 5005 --profile default --double-window 0.45 --raw-log catplay_bridge/.local/wsl-session-001.csv
```

CSV 必须为新文件。传感器映射/双按配置在 Windows udp_client 设置；WSL 接收的是动作命令，不重新识别手势。直连串口模式仍用 --port COM4（Linux 则实际 /dev/...）；--port 与 --udp-port 互斥，--udp-bind 必须搭配 --udp-port。默认不指定输入仍为 COM4。

协议复用 udp_server.Dispatcher/serve_one（network.py 当前实现 TCP）：JSON run/stop/status/ping + cmd_id，300秒去重，同ID不同内容报错，MuJoCo 默认平滑抢占、不排队（--reject-busy 才返回 busy）。stop 返回 stopping，将当前命令按 0.5rad/s 回到默认位置；随后新 status 请求看到 idle。重复 stop 的相同ID仍返回首次缓存ACK，需用新ID查询当前状态。停止状态不涉及真实机器人。

UDP 可长时间没有命令，保持空闲姿态；不存在串口断流超时，也不伪造串口帧。网络丢失无法推断为 stop，已开始动作会正常结束；关闭窗口终止仿真。错误包回复 error 并导致主循环失败退出。仅在可信网络开放 UDP 5005，避免与机器人 UDP 服务端同地址端口冲突。

验证：test_live_udp.py 使用实际 localhost UDP、cmd_id 去重和真实 mj_step，检查动作产生位移、忙时拒绝、stop回位、状态查询、错误包。全量 unittest 17 项与严格 audit 通过。未运行 WSL 跨系统网络、WSLg/图形窗口或真实 COM4；这些仍需现场验证。


## task-008 实时反馈与中断

client / udp_client / live_mujoco 默认 --threshold 180、--double-window 0.45，仍可覆盖。默认模式持续超过 2 秒会打印 rebaseline 并取消当前按压，以免残磁令 active 永久占用；touchlead 的固定2秒规则不启用此取消。原始磁膜回弹也会产生磁场变化，仍需实际标定阈值，本次没有重测实体传感器。

live_mujoco 串口和 UDP 两条路径默认可抢占；衔接首点等于最后指令，逐步变化不超过 0.01rad/20ms。测试在动作7运行中用动作3抢占，真实物理跟踪并回位。原 headless-stream-test 显式使用 preempt=False 保留忙时拒绝回归，test_preempt.py 单独验证默认抢占。旧动作未完成不会计入 completed。

Windows udp_client 与串口 viewer 打印 touch（编号/幅度）、release、rebaseline、trigger 及 started/preempted 回执；UDP viewer 打印接收动作与衔接秒数。单按仍需等待0.45秒判断双按，不是零延迟。

真机 TCP server / udp_server 添加 **--preempt** 才启用进程中断；未传时保留忙时拒绝。先对旧进程组发 SIGINT，最多等待8秒；停止异常或超时不会启动新动作。客户端动作/停止 ACK 等待10秒覆盖此窗口。真机路径不是 MuJoCo 的轨迹拼接，衔接由原 runner 从实时状态启动，Linux/ROS实机中断仍未验证，不宣称具备仿真同等平滑度。等待旧进程退出期间串口采集可能积累缓冲，不保证该路径与仿真同等低延迟。

当前 19 项测试、全部8动作 simulate.py 和严格 audit 通过；本轮没有启动 COM4/GUI/真机。

## task009 Web UI（部分完成）
默认 --web-port 8765，--no-web 关闭。本机浏览器访问 http://127.0.0.1:8765。两个程序同机运行需用不同 web-port。网页点击测点会排队执行真实动作；配置修改在下一主循环生效。HTTP绑定loopback，不开放跨域操作。SSE使用短快照并500ms重连。
目前网页点击统计、配置、信号栏、SVG猫和接口可用；WSL UDP端尚未接收原始幅度，真实传感器互动统计/完整机器人状态同步仍待完善。浏览器视觉及移动端渲染未检查，不能将此版视为完整验收。

## task010：遥测与统计已补齐

取代上节 task009 的未完成状态。/status 与 /events 现在包含20路 amps、1起始 active 测点、action/phase/preemptions/completed、count、zones及最近记录。统计口径为生成/测试的动作交互（双按算一次），忙时拒绝也记作一次尝试；原始按下边沿不另计。UDP重复cmd_id不重复计数。计数为当前进程会话，不持久化。

Windows udp_client 每约0.2秒通过status携带幅度/活动测点/参数并读取真实机器人状态；WSL UDP viewer接收这些幅度而非伪造零值。网页与传感器触发均记录区域，动作结束显示idle/action=null。WSL网页修改配置通过版本号在下一次status回复同步回PC检测器；PC网页配置直接应用本机检测器。页面显示完成/抢占次数、当前测点高亮及信号条。客户端须与接收端一起更新。

直接串口 viewer 的网页显示本机检测和物理状态；UDP viewer 的网页显示远端传感器与本机物理状态。不同网页计数各自包括它实际处理的交互，不是全局跨进程累计。先启动接收端再启动PC客户端。默认HTTP仍只绑定127.0.0.1，两个网页需不同--web-port；--no-web只关闭网页，不关闭遥测交换。网络失联按现有超时报错退出，界面不保证持续可用。

20项真实测试和strict audit通过。浏览器视觉验收按task010由Antigravity/用户执行，本次未进行真实COM4或跨WSL测试。


## task011：手柄仲裁与自动编排

TCP/UDP server 新增 `--mode hybrid|auto`，默认 hybrid。hybrid 必须收到新鲜 `/joy`，摇杆居中才接收触摸动作；摇杆活动、RB 按下或 Joy 超过 0.5 秒未更新时请求停止当前动作。设置 joy_node 的 autorepeat_rate（例如 20 Hz），并在现场确认轴/按钮映射。默认 `--stick-axes 0 1 3 4`、`--rb-button 5`、死区 0.15；LT/RT 转向不在默认轴保护范围，不可把此门控当全手柄控制权仲裁。

auto 不要求手柄：收到动作后 `/cmd_vel` 前进（负数后退）→零速等待→启动手臂。参数 `--walk-speed 0.08 --walk-seconds 2 --settle-seconds 1`；代码限制速度绝对值≤0.15 m/s、时长≤5秒，仍需现场核定。20Hz定时发布；停止、异常和退出尝试发布零 Twist 并停止动作进程。Python进程被强杀、ROS链路失效不能保证送达，底层需有自己的控制超时。

`--mock` 使用真实 ROS topic `/catplay_mock/cmd_vel`，只有 `--enable-hardware` 才向 `/cmd_vel` 发布；mock仍依赖真实ROS。没有在本机替换ROS为模拟模块。编排忙时返回 busy；避免重复触摸重新开始行走。已有 --preempt 参数不会越过编排的 busy 门控。

RB 与官方 BeyondMimic“选择动作序列”功能冲突，部署前必须在实际推理节点解除冲突，不能同时开启两套RB含义。现有队长 runner 收到 SIGINT 后将 KeyboardInterrupt 作为失败并 exit1；服务会明确报告 release NOT confirmed，不把退出码1冒充释放成功。RB先发布零速并发送中断，进程清理最多等待8秒。ROS/X5/实机释放链路尚未验证。

下蹲结论、已生成数据和环境说明见 [CROUCH_TRAINING_CN.md](CROUCH_TRAINING_CN.md)。现有 cmd_vel 无高度命令，10个上肢目标不能实现下蹲；本地推理源码为空，不能保证已有权重支持该动作。
