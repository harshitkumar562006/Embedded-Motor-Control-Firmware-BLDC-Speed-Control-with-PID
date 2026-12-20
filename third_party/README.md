# third_party/cmsis

Only the headers needed to build for the STM32F407 (no HAL, no CubeMX):

| File(s) | Origin | Licence |
|---|---|---|
| `stm32f407xx.h`, `stm32f4xx.h`, `system_stm32f4xx.h` | github.com/STMicroelectronics/cmsis_device_f4, tag v2.6.12 (commit 8c79dcf) | Apache-2.0 (`LICENSE_ST_device.md`) |
| `core_cm4.h`, `cmsis_compiler.h`, `cmsis_gcc.h`, `cmsis_version.h`, `mpu_armv7.h` | github.com/ARM-software/CMSIS_5 (commit 55b1983), folder `CMSIS/Core/Include` | Apache-2.0 (`LICENSE_ARM_CMSIS.txt`) |

They are unmodified copies. The project has its own startup code (`src/startup.c`) and
linker script (`src/linker.ld`), so no other ST files are needed.
