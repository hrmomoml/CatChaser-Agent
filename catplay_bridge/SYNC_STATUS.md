# task-003 同步核对（尚未完成切换）

完整哈希清单见 package_sync_report.json。队长 ZIP SHA256 为 7331d0ea1a685c0e8542cf22635ae6f9d63e1c964856d2f2419b34736d1c069e，与 task-002 原包字节一致；逐成员验证全部相同，包含补丁、说明、配置和动作数据。触摸包机器人端原有 28 文件全部一致，仅新增 hall_action_server.py。无需替换动作轨迹。

触摸包 SHA256 e769f4d8b9abde7147a701f5a1c9a71c7d4a34d98bc6a6f702f55e7a0f10c4c0。其部署说明规定新映射：1/2/5→2，3/4/8→3，9/13/14→4，12/15/16→7，6/7/10/11→8；短按按下即发。17→5、18→6、19→9，按满 2 秒发一次；20 不分配。网络为 UDP 5005，有 run/stop/status/ping 和 cmd_id 去重。

这与现有 core.py 的 task-002 规则、TCP 8766 不兼容。不要把触摸包 EXE 直接连到现有 server.py，也不要两个采集程序同时占用 COM4。

阻塞：免安装 ZIP 不含 serial_bridge.py/hall_to_robot.py；文档指向的 D:/mag_touch_cat 两个源文件本机也不存在。无法核实实际 EXE 的基线跟随、阈值、长按计时及报文构造是否与说明一致。请提供对应版本源码。新增 hall_action_server.py 含吞异常和停止失败仍返回 stopped 的路径，不能原样当作满足本任务 fail-fast 标准的实现发布。此次保留现有代码，未切换检测器或网络协议。

## 可先部署已验证的 task-002 TCP 版本

以下只是显式传输步骤，不启动动作，不代表已部署；新建版本目录避免覆盖机器人现场改动。PowerShell 仓库根目录执行，先把目标地址改为实际 X5：

```powershell
$target = 'sunrise@192.168.127.10'
$release = 'catplay-task002-20261205'
ssh $target "mkdir -p ~/projects/$release/catplay_bridge ~/projects/$release/rpo_terminal_actions"
if ($LASTEXITCODE -ne 0) { throw 'SSH mkdir failed' }
scp catplay_bridge/core.py catplay_bridge/network.py catplay_bridge/server.py "${target}:projects/$release/catplay_bridge/"
if ($LASTEXITCODE -ne 0) { throw 'Bridge upload failed' }
scp -r catplay_bridge/.local/actions/. "${target}:projects/$release/rpo_terminal_actions/"
if ($LASTEXITCODE -ne 0) { throw 'Actions upload failed' }
```

上述动作目录包含原始许可证/配置/NPZ，排除 Windows venv、模型与 ZIP。若同名 release 已使用，先改为新的名字，不覆盖。加载 ROS/SDK 后按 README 的 TCP 服务启动流程运行；新版 UDP 切换待源码核对与实现完成后另行发布。

## 已被 task-004/005 接替
匹配源码已收到，UDP 兼容端与双配置已实现；当前使用说明见 README.md、DEPLOY.md。上文阻塞是 task-003 历史记录。
