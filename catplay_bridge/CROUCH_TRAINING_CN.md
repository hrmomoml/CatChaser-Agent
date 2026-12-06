# RPO 浅蹲数据与训练环境

当前 task012 已生成 **12 条合成运动学参考轨迹**，位于 `.local/crouch_v2/`：2、4、6、8、10、12 厘米，每档含 2 秒和 3 秒下降/起身节奏。每条先站立 1 秒、下降、保持 1 秒、起身、站立 1 秒；50 Hz，总计 4,812 帧。v1 的6条历史数据保留。文件名 `rpo_crouch_02cm_3s.npz` 等；同名 CSV 用于检查和重新转换。

这是用官方 RPO 模型做逆运动学生成的起始训练素材，不是官方发布的下蹲数据，也不是人体动捕数据。幅度为本次仿真准备选值，不代表官方或实机允许值。脚部固定变换、关节限位、速度、首尾连续性检查通过；v2还通过真实MuJoCo逐帧脚底平面接触、自穿透和质心支撑检查。**未验证动态接触力、力矩、自由基座动态平衡、训练收敛或真机执行**。不能直接把 CSV 当电机指令播放。

## 来源与可复现性

- [官方训练仓库，固定版本](https://github.com/Roboparty/roboparty_train/tree/1d7fa2fbbd806d6fd38f808f647e5709a097808a)：当前主线支持 RPO 和 RP1，但本数据仅用于 **23 关节 RPO**。
- RoboLab 固定 `5be222242215741734b6ba50c2460ec0c78d68d1`；RPO 资产固定 `8e0f8f78903dc147a5c094c0fdc14b4a78f1b667`。
- 直接调用该版本 `robolab/scripts/tools/hhtools/convert_motion.py` 的真实转换函数，使用训练所用 URDF 做前向运动学。CSV/NPZ 包含名字；NPZ 四元数顺序 **xyzw**，不可按部署 MJCF 的关节下标生搬。
- 质量与哈希：本地 `crouch_v2/manifest.json` 和 `validation_report.json`；包索引见 `crouch_package_report.json`。`crouch_dataset_report.json` 是v1历史报告。来源源码、模型、数据都在忽略目录内，不进入普通 Git。

重新生成（输出目录必须不存在）：

```powershell
catplay_bridge/.local/venv/Scripts/python -m catplay_bridge.prepare_crouch --train-repo catplay_bridge/.local/roboparty_train --output catplay_bridge/.local/crouch_v3
```

本机生成依赖：Python 3.11、numpy 2.4.6、scipy 1.17.1、mujoco 4.1.0。此环境只做数据生成；不与训练环境混用。

## 推荐训练环境

按上述固定仓库 README/pyproject/uv.lock 建环境，不能混用网站旧教程的 Isaac Lab 2.3 / Python 3.11。

| 项目 | 对应版本/选择 |
| --- | --- |
| 系统 | Ubuntu 22.04 x86_64，优先独立 Linux GPU 环境 |
| Python | 3.12 |
| Isaac Lab | 3.0.0 GA |
| 默认物理后端 | MJWarp / Newton 1.6.1 |
| 可选 PhysX 后端 | Isaac Sim 6.2，独立环境 |
| RSL-RL | 仓库内 5.5.1 fork |
| PyTorch / CUDA wheels | 仓库锁定 torch 2.11.0 / CUDA 12.8 依赖栈 |

本机实测 RTX 3060 Laptop、6,144 MiB VRAM、驱动 610.88。已完成数据生成，没有安装/运行 Isaac Lab。建议在显存更大的训练机运行；5080 机器需要先确认实际系统、驱动、显存和项目路径，尚未连接或配置。不要直接照抄官方 4096 并行环境数；先 64 环境验证加载和显存，再按实测扩展。这是起跑建议，不是已测容量或耗时承诺。

Linux 可见终端，先准备新目录并按官方 Isaac Lab 指南满足系统/驱动依赖：

```bash
git clone https://github.com/Roboparty/roboparty_train.git roboparty_train_crouch
cd roboparty_train_crouch
git checkout --detach 1d7fa2fbbd806d6fd38f808f647e5709a097808a
git submodule update --init --recursive
git clone --branch v3.0.0 --recursive https://github.com/isaac-sim/IsaacLab.git ../IsaacLab-3.0.0
uv sync --locked
source .venv/bin/activate
isaaclab list_envs --keyword RP
```

应在真实输出中确认 `RPO-BeyondMimic`，不是 `RP1-BeyondMimic`。上述安装和训练命令尚未在本机执行。

## 第一轮训练

1. 将 `crouch_v2` 目录连同 manifest 传到训练机，并校验 SHA256。先选 `rpo_crouch_02cm_3s.npz`：浅幅、慢节奏，方便检查。
2. 在训练工作副本中修改 `robolab/robolab/tasks/manager_based/beyondmimic/rpo_beyondmimic_env_cfg.py`，把 `self.commands.motion.motion_file` 从默认 `yundong1.npz` 指向这条 NPZ 的**实际绝对路径**。保留其余机器人、关节、观察和代理配置；记录这一个差异。
3. 启动官方任务：

```bash
python robolab/scripts/rsl_rl/train.py --task=RPO-BeyondMimic --viz=none --logger=tensorboard --num_envs=64
```

4. 确认真实加载路径、GPU 显存、脚接触和奖励变化，再增加并行数。训练后使用同一配置和实际 checkpoint 回放：

```bash
python robolab/scripts/rsl_rl/play.py --task=RPO-BeyondMimic --num_envs=1 --checkpoint=/actual/path/model.pt --viz=newton_gl
```

12 条都是同一 IK 生成族，不能声称具有真实数据泛化性。官方此任务一次加载一个 motion_file；其他幅度应作为独立任务/实验，不能把目录名直接作为 motion_file。后续评价至少记录保持站立率、脚滑、根部姿态/高度误差、关节限位与力矩、扰动下恢复；训练完成再做自由基座 MuJoCo Sim2Sim 和部署适配。现有固定基座手臂演示不算下蹲平衡验证。

## 是否能直接让当前 Interrupt 策略下蹲

本地 `docs/configuration_CN.md` 的 `cmd_vel` 是 vx/vy/yaw 三项，`interrupt` 是模式开关；没有下蹲高度命令。队长动作包只取 `default_position[13:]` 控制 10 个上肢关节。本地 `src/inference` 为空，当前实际权重未提供，故不能证明该实机策略隐藏支持下蹲。检查官方训练源码也没有得到本项目可以直接使用的高度控制接口。

本次选择 **BeyondMimic 独立下蹲技能训练**，不是给已有 Interrupt ONNX 加一列高度。新权重的观察/动作接口、运动参考和模式切换必须匹配部署推理实现；不能直接替换现有 Interrupt 策略。若目标是“任意时刻蹲到指定高度并继续走”，需要新增高度命令及奖励、重训策略和同步部署接口，这比训练一条固定下蹲技能范围更大。


## task012 完整5080包

本机归档：`.local/crouch_dataset_5080_20261206.zip`，保留在Git外。包含12组CSV/NPZ、版本/哈希manifest、逐帧验证报告、数据生成与校验脚本、5080快速开始说明、`training_config.json` 和配置工具。解压后的入口是 `README_5080_CN.md`；项目内同版说明见 [crouch_training/README_5080_CN.md](crouch_training/README_5080_CN.md)。

几何修正：纯竖直骨盆下降在约8.5cm触及踝俯仰-0.6rad限位。失败输出保留于 `.local/crouch_v2_vertical_failed/`，没有放松限位或跳过失败。v2显式让骨盆后移下降量的一半，12cm下蹲时后移6cm，首尾回原位；生成和校验均重新执行。

逐帧检查使用官方训练URDF、自由基座、真实 `mujoco.mj_forward`，增加地面plane；双脚碰撞接触margin为0.1mm，脚底mesh最低1mm层构成支撑多边形，COM采用模型质量加权 `subtree_com`，要求投影到边界至少5mm。NPZ必须是官方10个字段，23关节/24身体、float32数组、50Hz与xyzw元数据。关节速度同时满足URDF限制和本数据2rad/s上限；两脚接触、水平、固定位置，排除超过0.1mm的模型自穿透。

自动测试还覆盖损坏字段/形状、重复关节名、非单位四元数、NaN、错误速度、悬空、COM越界、包文件损坏和路径越界。**通过这些检查不等于已经训练出稳定控制器**。默认起跑配置仍选择2cm慢速，深蹲样本用于后续受控实验。
