# Mini Motion Control Engineering（迷你运动控制工程）

**从零开始、零依赖的 C 语言实现**，涵盖工业运动控制的核心算法。每个模块对应 MIT、Stanford、Berkeley、CMU 等顶尖大学的课程，将教科书公式和现场总线规范转化为可运行的 C 代码，实现理论与实践的桥接。

## 子模块总览

| 子模块 | 主题 | 参考课程 |
|-----------|--------|-------------|
| [mini-electronic-cam-gearing-camming](mini-electronic-cam-gearing-camming/) | 电子凸轮表、电子齿轮比、前馈+PID 补偿、凸轮/齿轮跟随的速度观测器 | MIT 2.171, Berkeley ME233 |
| [mini-linear-rotary-motor-selection](mini-linear-rotary-motor-selection/) | 运动曲线生成、电机选型算法、转速-扭矩匹配、惯量匹配、热建模、选型工作流 | MIT 2.004, MIT 6.131 |
| [mini-motion-bus-ethernet-sercos-ethercat](mini-motion-bus-ethernet-sercos-ethercat/) | EtherCAT CoE（CiA 402 驱动行规）、分布式时钟（DC）、ESC 寄存器、SERCOS III 通信阶段（CP0–CP4）、实时以太网诊断 | MIT 6.302, CMU 24-677, RWTH Aachen ICS |
| [mini-motion-coordinated-multi-axis](mini-motion-coordinated-multi-axis/) | 多轴协调控制、直线/圆弧/样条路径插补、正逆向运动学、前瞻规划、路径平滑、轨迹生成 | Berkeley ME233, CMU 24-677, RWTH Aachen ICS |
| [mini-motion-profile-trapezoidal-scurve](mini-motion-profile-trapezoidal-scurve/) | 梯形速度曲线、S 形（加加速度限制）曲线、多项式/样条曲线混合、运动约束条件、实时在线轨迹执行 | MIT 2.171, Stanford ENGR205, CMU 24-677, Georgia Tech ECE 6550 |
| [mini-motion-safety-safe-torque-off-sto](mini-motion-safety-safe-torque-off-sto/) | 安全转矩关断（STO）核心、SIL/PL 安全完整性等级、双通道架构、诊断覆盖率、响应时间测量、IEC 61800-5-2 / ISO 13849 标准 | IEC 61800-5-2, ISO 13849 |
| [mini-servo-drive-closed-loop-control](mini-servo-drive-closed-loop-control/) | 级联电流/速度/位置控制回路、无传感器 FOC 的滑模观测器、伺服驱动器架构、控制回路离散化 | MIT 2.171, Berkeley ME233 |
| [mini-stepper-motor-microstepping](mini-stepper-motor-microstepping/) | PWM 电流斩波控制、微步进电流波形生成、堵转检测、谐振诊断、SPI/脉冲方向 驱动接口 | MIT 2.171, Berkeley EE C128, Purdue ME 575 |

## 设计理念

- **零外部依赖** — 纯 C（C99/C11），仅使用 `libc` 和 `libm`
- **模块自包含** — 每个目录自带 `Makefile`、`include/`、`src/`、`examples/`、`tests/`
- **理论到代码的映射** — 头文件包含 `@brief` 文档和大学课程对齐说明
- **工业级算法** — 现场总线协议、功能安全、闭环伺服控制、实时运动曲线生成

## 构建方式

每个模块相互独立。进入模块目录后运行：

```bash
cd mini-electronic-cam-gearing-camming
make all    # 构建全部
make test   # 运行测试
```

需要 **GCC** 和 **GNU Make**。

## 项目结构

```
mini-motion-control-engineering/
├── mini-electronic-cam-gearing-camming/    # 电子凸轮、电子齿轮、PID 前馈补偿
├── mini-linear-rotary-motor-selection/     # 电机选型、转速-扭矩匹配、热分析
├── mini-motion-bus-ethernet-sercos-ethercat/ # EtherCAT CoE/DC/ESC、SERCOS III 现场总线
├── mini-motion-coordinated-multi-axis/     # 多轴插补、运动学、路径规划
├── mini-motion-profile-trapezoidal-scurve/ # 梯形、S 形、加加速度限制运动曲线
├── mini-motion-safety-safe-torque-off-sto/ # STO 功能安全、SIL/PL、IEC 61800-5-2
├── mini-servo-drive-closed-loop-control/   # 级联伺服回路、滑模观测器、FOC
└── mini-stepper-motor-microstepping/       # 微步进、电流斩波、堵转检测
```

## 许可证

MIT
