# 第三方库

本目录是 STMicroelectronics 的官方外设库与 CMSIS，供 Keil 工程直接引用。

## 内容

```
STM32F10x_StdPeriph_Driver/
  inc/    SPL 头文件（23 个）
  src/    SPL 源文件（23 个）
CMSIS/
  core/       core_cm3.c / core_cm3.h
  device/     stm32f10x.h / system_stm32f10x.c / system_stm32f10x.h
  startup/    startup_stm32f10x_md.s（中容量，64KB Flash）
```

## 版本

- STM32F10x Standard Peripheral Library 3.5.0
- CMSIS Cortex-M3 Core Peripheral Access Layer

## Keil 包含路径

```
firmware/Core/Inc
firmware/Drivers/STM32F10x_StdPeriph_Driver/inc
firmware/Drivers/CMSIS/core
firmware/Drivers/CMSIS/device
```

## 宏定义

- `USE_STDPERIPH_DRIVER`
- `STM32F10X_MD`

## 约定

- 这些是厂商源码，不要修改；需要改动时在 `Core/` 里包一层。
- 启动文件只保留 `startup_stm32f10x_md.s`（C8T6 属于中容量）。
