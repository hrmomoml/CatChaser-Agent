# RDK X5 部署 / 更新

PowerShell 在项目目录执行。替换实际 SSH 用户；脚本创建新版本目录，已存在即失败，避免覆盖现场文件。不传 ZIP、venv、模型；动作与配置原样传输。

```powershell
$target = 'sunrise@192.168.127.10'
$release = 'catplay-task005-20261205'
ssh $target "mkdir -p ~/projects && mkdir ~/projects/$release"
if ($LASTEXITCODE -ne 0) { throw 'Release directory creation failed' }
scp -r catplay_bridge/*.py "${target}:projects/$release/"
if ($LASTEXITCODE -ne 0) { throw 'Python upload failed' }
ssh $target "mkdir ~/projects/$release/catplay_bridge && mv ~/projects/$release/*.py ~/projects/$release/catplay_bridge/"
if ($LASTEXITCODE -ne 0) { throw 'Package layout failed' }
scp -r catplay_bridge/.local/actions "${target}:projects/$release/rpo_terminal_actions"
if ($LASTEXITCODE -ne 0) { throw 'Action upload failed' }
```

X5 可见终端：按动作包说明应用 SDK 补丁/Interrupt 策略，核对零位与支撑。系统 Python 必须能加载 ROS rclpy/numpy/yaml，不传 Windows 环境。加载实际 SDK install/setup.bash 后：

```bash
source /opt/ros/humble/setup.bash
cd ~/projects/catplay-task005-20261205
python3 -m catplay_bridge.udp_server --bind 192.168.127.10 --actions-dir "$PWD/rpo_terminal_actions" --enable-hardware
```

同时监听有线和 Wi-Fi 时明确改 `--bind 0.0.0.0`，防火墙限制可信 PC 的 UDP 5005。PC 新建一个 CSV 文件路径：

```powershell
catplay_bridge/.local/venv/Scripts/python -m catplay_bridge.udp_client --port COM4 --host 192.168.127.10 --profile default --double-window 0.45 --raw-log catplay_bridge/.local/session-005.csv
```

可加 `--wifi-host 实际无线地址`，仅启动探测回退。复用旧触摸 UI 时关掉本项目串口客户端，将其 robot_target.json 的 host/port 设置到上述服务，UI 保持原 touchlead 规则；严格客户端可用 `--profile touchlead`。原 UI 没有本项目默认双按逻辑。TCP 方案仍按 README 启动，任选一种服务。

回退：停止新服务，重新进入旧版本目录再启动；不要在两个版本同时启动接收端。以上步骤未在实际 X5 上执行；MuJoCo 固定基座轨迹通过不等于 ROS/真机安全验证。

启用真机新动作中断旧动作：给 server 或 udp_server 显式加 --preempt；最多等待旧进程8秒退出，失败不执行新动作。MuJoCo 默认平滑抢占无需此参数，可用 --reject-busy 关闭。


## task011 模式参数

默认命令现在是 hybrid，需要 `/joy` 持续发布（建议20Hz）。核对 `--stick-axes` 和 `--rb-button`；解除官方 BeyondMimic 的 RB 选动作绑定冲突。旧 --preempt 不绕过编排busy保护；摇杆触发的停止会终止手臂且发布零速。

无手柄自动模式，在已经校准、腾出运行空间并确认底层速度控制超时后，于可见终端启动：

```bash
python3 -m catplay_bridge.udp_server --bind 192.168.127.10 --actions-dir "$PWD/rpo_terminal_actions" --enable-hardware --mode auto --walk-speed 0.08 --walk-seconds 2 --settle-seconds 1
```

不要同时运行TCP与UDP两个速度发布者；需按官方推理配置启用 cmd_vel 输入。先使用独立ROS测试域与 `--mock --mode auto` 检查 `/catplay_mock/cmd_vel`，再进行现场集成。本文命令未在X5执行；纯状态机测试不证明ROS消息或电机已经收到。

队长 runner 在中断退出时可能返回1；桥接器报告释放未确认并停止处理，不自动启动替代动作。现场需要核验策略对上肢控制权的接管；不能忽略此错误。
