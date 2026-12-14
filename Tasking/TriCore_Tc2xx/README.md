# FreeRTOS Port for Infineon AURIX™ TC2xx (TriCore TC1.6E) — TASKING Compiler

This directory contains a community-supported FreeRTOS portable layer for the **Infineon AURIX™ TC2xx family (`TC1.6E` core)** using the **TASKING VX-Toolset** in **AURIX™ Development Studio (ADS)**.

## Verified Hardware & Toolchain
* **MCU:** Infineon `SAK-TC222L-16F133N` (133 MHz CPU, 1 MB PFLASH0, 88 KB DSPR0)
* **Core:** TriCore `TC1.6E` (`__CPU__=tc22x`)
* **Compiler:** TASKING VX-Toolset for TriCore (v1.1r8 / ADS 1.10.x)
* **FreeRTOS Kernel Version:** V10.5.1

## Required `FreeRTOSConfig.h` Settings
```c
#define configCPU_CLOCK_HZ                    ( ( unsigned long ) 133000000UL )
#define configSTM_CLOCK_HZ                    ( 66500000UL ) /* f_SYS / 2 */
#define configTICK_RATE_HZ                    ( ( TickType_t ) 1000UL )
#define configCONTEXT_INTERRUPT_PRIORITY      1
#define configTIMER_INTERRUPT_PRIORITY        2
#define configMAX_API_CALL_INTERRUPT_PRIORITY 31
#define configCPU_NR                          0
#define configSTM_DEBUG                       1
```

## Full Reference Project & Cyclic Scheduler Demo
A complete, ready-to-build AURIX™ Development Studio project with standalone PFLASH boot configuration (`BootModeHeader_0`) and a multi-rate cyclic scheduler (`1 ms / 10 ms / 100 ms / 1000 ms`) is available here:
* **https://github.com/shahbaz1184/TC222_RTOS.git**
