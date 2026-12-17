# SV020 V3.4.0

[下载源码包](../archives/SV020-v3.4.0-source.zip) 并解压，进入解压目录。源码包附合成示例和数值观测，不含 Windows 运行时。仓库 app 目录便于浏览代码，完整示例位于压缩包内。使用配有 pip 的兼容 Python 环境运行以下命令。

    python -m pip install -r requirements.txt
    python app/studio.py

- [多高度操作说明](SV020_V3.4.0_多高度拍摄与重建.txt) 中的安装步骤适用于本地完整包。纯视觉入口在工作台，单层无需过渡棋盘图。[界面](app/multi_ui.py) 与 [算法](app/multi_core.py) 负责导入和空间融合。
- 激光复算可从「宽松模式 → 三维重建」加载[历史候选参数](presets/laser_candidate.json)。已移除本地路径，仅限同设备原机位。按实际照片修改[角度映射示例](presets/angles_36_example.json)的文件名和转角。
- [采集说明](app/采集说明.md) 与[电机说明](电机与拍照.txt) 适用于采集模块。firmware/User 仅含用户源码，编译需要配套的 Keil 工程、芯片库和启动文件。
- evaluation 中的二维轮廓检查和基于旧轮廓模型的仿真均不能证明实际三维精度。详见[交接摘要](../HANDOFF.md)。
