# RPO 下蹲训练包：5080 起跑说明

本包含 12 条 **合成** BeyondMimic 参考轨迹：2、4、6、8、10、12cm，每档2/3秒下降、1秒底部保持、2/3秒起身，首尾各1秒站立，50Hz。骨盆后移量为下降量的一半（最高6cm），保持双脚位置和水平姿态；这是本次模型运动学方案，非官方真机幅度建议。

`data/validation_report.json` 记录所有帧的真实 MuJoCo mj_forward 检查：精确NPZ结构/类型/名字/四元数，关节限位和速度，脚底离地/穿地、双脚平面接触、脚滑/倾斜、模型自穿透、质心投影与支撑多边形。地面碰撞margin=0.1mm，支撑多边形取脚网格最低1mm层，要求COM到边缘至少5mm。它们是**静态几何检查**，没有前向动态平衡验证、接触力/力矩资格验证、训练收敛或真机验证。

## 1. 解压与完整性校验

解压到新的项目子目录，不要覆盖已有项目。归档包含一个顶层 `crouch_dataset_5080/` 文件夹。在此目录执行：

```bash
python -m catplay_bridge.crouch_training.verify_package
```

必须输出 PASS；不能忽略损坏文件。NPZ与CSV及所有脚本都有SHA256记录。`data/manifest.json` 额外记录数据与官方源码版本。哈希用于传输完整性，不是作者签名。

## 2. 训练机环境

优先使用5080的 Ubuntu 22.04 x86_64 环境。先核对实际GPU、显存、驱动与项目路径；已知远程Windows报告D:/AI/ARM_DEV，但本次没有连接、安装或在其上验证。不要把Windows路径当Linux路径使用。所有训练由使用者在可见终端启动。

固定官方 roboparty_train 版本1d7fa2f...：Python3.12、IsaacLab3.0.0 GA、默认MJWarp/Newton1.6.1、RSL-RL5.5.1。仓库uv.lock固定CUDA12.8/PyTorch2.11依赖栈。遵循该版本官方README及IsaacLab3.0系统/驱动要求；不要混用旧版网站教程的IsaacLab2.3。

在训练机新项目目录下执行（先安装 uv 并按官方指南满足系统依赖）：

```bash
git clone https://github.com/Roboparty/roboparty_train.git roboparty_train_crouch
cd roboparty_train_crouch
git checkout --detach 1d7fa2fbbd806d6fd38f808f647e5709a097808a
git submodule update --init --recursive
git clone --branch v3.0.0 --recursive https://github.com/isaac-sim/IsaacLab.git ../IsaacLab-3.0.0
uv sync --locked
source .venv/bin/activate
nvidia-smi
isaaclab list_envs --keyword RP
```

真实列表中应有 `RPO-BeyondMimic`；本包不是RP1模型。先保持64环境观察显存，不保证某一固定并行数能在所有5080环境下成功。安装/训练命令未在本机或5080上执行。

## 3. 应用配置并启动

保持训练venv激活，回到解压后的 `crouch_dataset_5080` 目录。将下列路径改为刚才训练仓库的实际绝对路径：

```bash
python -m catplay_bridge.crouch_training.configure_training --train-repo /actual/projects/roboparty_train_crouch
```

此工具校验包与源码版本，仅改官方RPO配置的 `self.commands.motion.motion_file`；默认02cm慢速轨迹，原文件以`.task012-original`保留。若配置已修改/备份已存在就报错，不重复覆盖。可用 `--clip rpo_crouch_04cm_3s.npz` 选择另一条；每个实验从新的干净训练配置开始。

回到训练仓库，在可见终端启动：

```bash
python robolab/scripts/rsl_rl/train.py --task=RPO-BeyondMimic --viz=none --logger=tensorboard --num_envs=64
```

确认日志中的实际motion路径、机器人、奖励及GPU占用；训练后回放实际生成的checkpoint：

```bash
python robolab/scripts/rsl_rl/play.py --task=RPO-BeyondMimic --num_envs=1 --checkpoint=/actual/path/model.pt --viz=newton_gl
```

本包保持官方代理/奖励设置，未提供已验证的收敛超参数。官方该任务一次读取一条motion_file，**不能把目录作为输入**。12条轨迹可分开训练/评估；多动作统一策略需要另做任务设计。2秒/3秒数据来自同一生成族，不能用随机拆帧宣称具有独立测试集。建议按整条轨迹和扰动条件比较平衡、脚滑、COM/高度跟踪及关节/力矩。

## 4. 重做全部数据验证（独立数据环境）

本包哈希检查用标准库即可。完整MuJoCo复核使用与生成机一致的**独立**Python3.11环境，避免覆盖训练venv中官方锁定的MuJoCo版本：

```bash
python3.11 -m venv .venv-data
.venv-data/bin/python -m pip install -r requirements-validation.txt
.venv-data/bin/python -m catplay_bridge.crouch_validation --dataset data --train-repo /actual/projects/clean_roboparty_train --report validation_on_5080.json
```

验证仓库要求固定版本且无修改，不能使用已经修改motion_file的训练副本；保留单独干净源码副本。生成器同样可用，输出目录必须不存在：

```bash
.venv-data/bin/python -m catplay_bridge.prepare_crouch --train-repo /actual/projects/clean_roboparty_train --output regenerated_data
```

训练后需要自由基座Sim2Sim、部署观察/动作/关节映射核对和受控现场验证。现有Interrupt策略没有高度输入，本技能不是可直接替换的Interrupt权重；固定基座手臂演示也不验证下蹲平衡。

官方来源：https://github.com/Roboparty/roboparty_train/tree/1d7fa2fbbd806d6fd38f808f647e5709a097808a
