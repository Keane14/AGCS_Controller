# Controller 平台 📡🚗🚁

本项目由 **中山大学钟任新教授团队** 开发和维护，旨在提供无人机（UAV）和无人车（UGV）系统的控制平台。当前版本已实现对 **UAV（无人机）** 的控制，**UGV（无人车）** 控制功能正在开发中。

## 项目结构 🗂️

```
📦 project_root/
 ┣ 📂 .idea/                     # 项目特定的设置（IDE配置）
 ┣ 📂 Tools/                     # 项目相关工具脚本
 ┣ 📂 VehicleAgent/              # 车载代理模块，负责与车机系统的通信
 ┣ 📜 run_controller.sh          # 启动控制器脚本
 ┣ 📜 runcmd                     # 运行指定命令的命令行脚本
 ┗ 📜 uav_main.py                # UAV控制主程序
```

## 进度表 ⏳

| 功能         | 状态        | 说明                      |
| ------------ | ----------- | ------------------------- |
| UAV 控制     | ✅ 已实现   | 支持无人机控制及日志记录   |
| UGV 控制     | ⏳ 开发中   | 预计下个版本将提供支持     |

## 如何运行项目 🚀

### 1. 安装 Python 📦

在运行任何脚本之前，请确保您的系统已经安装了 Python。如果尚未安装，可以运行以下命令安装：

- **Ubuntu/Debian 系统**：

    ```bash
    sudo apt update
    sudo apt install python3
    ```

- **CentOS/Fedora 系统**：

    ```bash
    sudo yum install python3
    ```

- **macOS 系统**：

    ```bash
    brew install python3
    ```

### 2. 本地运行 UAV 控制 🚁

使用以下命令启动 **UAV 控制器**。该脚本会执行 UAV 的控制操作，并将日志文件保存在 `Logs` 目录下，日志文件名将包含时间戳。

```bash
nohup ~/Controller/run_uav_controller.sh > ~/Controller/Logs/uav_$(date +"%Y%m%d%H%M").log 2>&1 &
```

- **🚁 无人机控制**：该脚本用于本地运行无人机的控制系统。
- **`nohup`**：允许脚本在后台运行，即使关闭终端也不会中断。
- **`~/Controller/run_uav_controller.sh`**：UAV 控制任务脚本路径。
- **`~/Controller/Logs/uav_$(date +"%Y%m%d%H%M").log`**：日志文件将保存到 `Logs` 目录下，并以当前时间戳命名。

## 注意事项 ⚠️

- **UAV 控制**：已实现，支持本地运行并记录日志。
- **UGV 控制**：功能尚未完成，预计在未来的版本中支持。

---

该平台由 **中山大学钟任新教授团队** 开发和维护，旨在为无人机和无人车系统提供高效的控制支持。目前平台已支持无人机的控制，未来将增加无人车的控制功能。
```
