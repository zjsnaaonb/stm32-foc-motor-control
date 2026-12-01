# STM32 PMSM 矢量控制（FOC）

**一台 48 V 永磁同步电机的完整矢量控制实现：Clarke / Park 变换、SVPWM、dq 电流环 + 速度环、无传感器反电动势观测器。没有开发板也能完整验证——FOC 核心是硬件无关的 C 代码，主机端用 dq 电机模型 + 逆变器模型做闭环仿真，直接调用同一份固件代码。**

```
速度参考 ──→ [速度环 PI] ──→ iq_ref ──┐
                                     ↓
ia, ib ──→ Clarke ──→ Park(θ) ──→ [电流环 PI + 前馈解耦] ──→ vd, vq
                                     ↓
                               逆 Park ──→ SVPWM ──→ 三相占空比
                                     ↑
              θ, ωe ← 编码器 或 反电动势观测器 + PLL
```

## 能跑出什么

| 场景 | 指标 | 实测 |
|---|---|---|
| 编码器模式，0 → 1000 rpm 阶跃 | 超调 | 2.04% |
| | 调节时间（2%） | 8.5 ms |
| | 稳态误差 | -0.00 rpm |
| | iq 跟踪 RMS 误差（稳态 / 阶跃暂态） | 0.000 A / 0.289 A |
| | id RMS（参考 0） | 0.000 A |
| 0.8 s 突加 0.3 N·m 负载 | 转速跌落 / 恢复时间 | 42.2 rpm / 9.8 ms |
| 无传感器模式，300 rpm 切入，阶跃到 1000 rpm | 角度估计 RMS 误差 | 1.52° |
| | 转速估计 RMS 误差 | 0.00 rpm |
| | 超调 / 调节时间 | 11.32% / 16.7 ms |
| | 负载跌落 / 恢复时间 | 60.2 rpm / 6.7 ms |
| C 单元测试 | 21050 项检查 | 全部通过 |

无传感器超调（11.32%）大于编码器模式（2.04%）是符合预期的：速度反馈来自观测器估计，估计滞后会吃掉速度环的相位裕度。角度估计 1.52° 的误差里包含约 1° 的离散化残差，见“观测器”一节。

## 文件结构

```
firmware/
  foc/                  FOC 核心算法（硬件无关，主机仿真与固件共用）
    motor_params.h      PMSM 参数（Rs / Ld / Lq / 磁链 / 极对数 / 转动惯量）
    transforms.h/.c     Clarke / Park / 逆 Park、SVPWM 七段式调制
    pi_controller.h/.c  带钳制抗饱和的离散 PI
    current_loop.h/.c   dq 电流环：PI + 前馈解耦 + 电压圆限幅
    speed_loop.h/.c     速度环 PI，输出 iq_ref 并限幅
    observer.h/.c       反电动势观测器 + PLL，含相位滞后补偿
    foc.h/.c            顶层控制器：电流环 10 kHz，速度环 1 kHz
  drivers/              STM32 HAL 风格驱动层（主机编译用 shim，见下）
    pwm.h/.c            TIM1 互补 PWM：占空比→CCR、死区 ns→DTG 换算
    adc.h/.c            ADC 码值 ↔ 电流 / 母线电压换算
    encoder.h/.c        正交编码器计数 → 角度 / 转速换算
    hal_stub.h          主机编译用的最小 HAL 替身
  main.c                固件入口：TIM1 中断里跑 foc_step
host_sim/               主机仿真（Python + ctypes，调用真实固件代码）
  plant.py              dq 电机模型 + 逆变器模型
  foc_ctypes.py         编译 FOC C 代码为共享库并封装
  run_closed_loop.py    编码器模式闭环仿真
  run_sensorless.py     无传感器模式闭环仿真
  metrics.py            超调 / 调节时间 / 稳态误差计算
tests/
  test_foc.c            C 单元测试（gcc 主机编译，不需要 pytest）
  test_foc.py           Python 闭环仿真测试
  Makefile              make test / make sim
```

## 快速开始（主机仿真，不需要硬件）

```bash
pip install -r requirements.txt   # numpy、matplotlib（画图可选）
cd tests
make test                         # C 单元测试
make sim                          # Python 闭环仿真（编码器 + 无传感器）
```

单独跑仿真：

```bash
cd host_sim
python3 run_closed_loop.py   # 编码器模式，输出指标 + closed_loop.png
python3 run_sensorless.py    # 无传感器模式，输出指标 + sensorless.png
```

## 上板（STM32）

- 芯片：STM32F4 系列（有 FPU），TIM1 做三相互补 PWM（中心对称，10 kHz），ADC 与 PWM 同步采样，TIM2/3/4 接编码器。
- 用 STM32CubeMX 生成工程后，把 `firmware/foc/`、`firmware/drivers/`、`firmware/main.c` 加进去，定义 `STM32_BUILD` 宏，`hal_stub.h` 会自动换成真正的 `stm32f4xx_hal.h`。
- 母线 48 V，电流限幅 8 A，电流环 10 kHz，速度环 1 kHz。
- 编译：`arm-none-eabi-gcc`，或直接用 STM32CubeIDE 打开工程。

## 关键设计

**电流环**：极点对消整定，Kp = L·ωc，Ki = Rs·ωc，带宽 800 Hz。前馈解耦抵消 dq 交叉耦合与反电动势：vd_ff = -ωe·Lq·iq，vq_ff = ωe·Ld·id + ωe·ψf。电压圆限幅 |V| ≤ Vdc/√3，超限按比例缩放。

**SVPWM**：七段式，占空比直接输出。参考电压超出线性区时按比例钳制到 Vdc/√3，不做过调制。占空比钳制在 [0, 1]，防浮点舍入越界。

**PI 抗饱和**：钳制法（conditional integration），输出饱和且误差继续往饱和方向推时暂停积分。

**无传感器观测器**：αβ 系 Luenberger 反电动势观测器 + 二阶 PLL。
- 观测器：dî/dt = (v - R·î - ê)/L + k1·(i - î)，dê/dt = **-k2·(i - î)**。注意反电动势估计的负号：实测电流大于估计值说明真实反电动势小于估计值，ê 应当减小；符号反了观测器误差方程会出现正实部极点而发散（这是本项目实测踩过的坑，已有回归测试覆盖）。
- 观测器传递函数 Ê/E = ωo²/(s+ωo)²，对旋转的反电动势矢量相位滞后恰为 2·atan(ωe/ωo)，输出角度按此精确补偿；再减 2·ωe·dt 修正前向欧拉离散化与 PLL 单步延迟。合成反电动势测试：角度误差 0.0002 rad，转速误差 0.00%。
- 观测器常驻运行（影子模式）：编码器模式下也在后台跟踪反电动势，切到无传感器时角度已锁定，可无缝接管。
- 带宽：观测器 600 Hz，PLL 150 Hz。取较高值的原因是无传感器模式下速度环用的是估计值，估计滞后直接吃相位裕度；带宽低了会在速度阶跃时失锁振荡（实测：观测器 300 Hz + PLL 50 Hz 时速度在 550~1380 rpm 之间持续振荡）。代价是对测量噪声更敏感，实际硬件上需按电流采样噪声折中。

**电机参数**（默认，`motor_params.h`）：Rs = 0.5 Ω，Ld = Lq = 1.5 mH，ψf = 0.05 Wb，极对数 4，转动惯量 1.0e-4 kg·m²，摩擦 1.0e-4 N·m·s。转矩常数 kt = 1.5·p·ψf = 0.3 N·m/A。

## 诚实说明（局限）

- **无传感器不适用于零速 / 极低速**：反电动势幅值正比于转速，低于约 2 V（对应约 95 rpm）时 PLL 停止更新。本仿真用编码器起动到 300 rpm 再切入观测器；真实系统需用 I-f 开环拖动或高频注入起动。
- **表贴式假设**：Ld = Lq，磁阻转矩为零；内置式 PMSM 需另加 Ld ≠ Lq 与弱磁。
- **理想逆变器模型**：仿真忽略死区、管压降与开关损耗；实际占空比需留死区裕量。
- **驱动层**：pwm/adc/encoder 里的换算函数是真实的（占空比→CCR、码值↔物理量），HAL 外设调用写在 `#ifdef STM32_BUILD` 分支里，主机编译用空实现代替；上板前需用 CubeMX 生成的外设初始化代码补齐。
- **参数敏感**：观测器默认电机参数准确；Rs、Ls 偏差会直接进入角度估计误差。

## 测试

```bash
cd tests
./test_foc     # C 单元测试：9 组，21050 项检查
python3 test_foc.py   # Python 闭环测试：编码器 + 无传感器指标断言
```

C 单元测试覆盖：Clarke/Park 正反变换往返、SVPWM 扇区与平均电压重建、过调制钳制、PI 抗饱和与收敛、观测器在合成反电动势下的收敛、FOC 单步冒烟（占空比有界、无 NaN）、ADC/编码器换算往返、以及“控制器由函数内临时参数初始化后仍可用”的回归测试。

## License

MIT
