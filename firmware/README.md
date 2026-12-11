# 整车运行代码

## 目录规划

```
Core/Inc/    board.h  adc.h  sensor.h  motor.h  encoder.h  pid.h  uart.h  button.h  calib.h
Core/Src/    main.c   board.c  adc.c  sensor.c  motor.c  encoder.c  pid.c  uart.c  button.c  calib.c
Drivers/     STM32F10x_StdPeriph_Driver（SPL 3.5.0，本目录不入库，需本地放入）
```

## 主循环

1 kHz 定时中断：

1. 读 8 路 ADC（多次平均）
2. 归一化：v[i] = (W[i] - raw[i]) / (W[i] - B[i])
3. 加权质心求偏差 error
4. PID 计算转向量 turn
5. 左 PWM = base - turn，右 PWM = base + turn
6. 限幅、软启动、丢线保护
7. 每 100 ms 串口输出调试数据

## 模块职责

- `adc`：ADC1 扫描 8 通道，DMA 或单次转换
- `sensor`：归一化、加权质心、丢线判断
- `motor`：TIM1 PWM + PB8/PB9 方向，软启动
- `encoder`：TIM2/TIM4 编码器模式，读计数换算转速
- `pid`：位置式 PID，带积分限幅、输出限幅
- `button`：PB5 消抖，短按/长按
- `calib`：白/黑采样、W/B 存 Flash、上电加载
- `uart`：USART3 115200，printf 重定向

## 编码约定

- 所有硬件引脚定义集中在 `board.h`
- 中断里只置标志，计算放主循环
- 所有浮点运算在 1 kHz 内完成，必要时改定点
- 上电默认电机停转，按键启动
