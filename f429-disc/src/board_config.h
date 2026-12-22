/****************************************************************************
 *
 * STM32F429I-DISC1 board configuration for PX4
 *
 ****************************************************************************/

#pragma once

#include <px4_platform_common/px4_config.h>
#include <nuttx/compiler.h>
#include <stdint.h>

/* Enable PX4 flash-backed parameter storage. */
#define FLASH_BASED_PARAMS 1

/*
 * STM32F429I-DISC1 user status LED
 *
 * LD4 -> PG14
 * Active high
 */
#define GPIO_LED1 \
        (GPIO_OUTPUT|GPIO_PUSHPULL|GPIO_SPEED_50MHz|GPIO_OUTPUT_CLEAR|GPIO_PORTG|GPIO_PIN14)

/*
 * PX4 DMA allocation pool.
 */
/* PX4 High-Resolution Timer */
#define HRT_TIMER              8
#define HRT_TIMER_CHANNEL      1

#define BOARD_DMA_ALLOC_POOL_SIZE 5120

__BEGIN_DECLS

#ifndef __ASSEMBLY__

/*
 * Configure board SPI chip-select GPIOs.
 */
extern void stm32_spiinitialize(void);

#include <px4_platform_common/board_common.h>

#endif /* __ASSEMBLY__ */

__END_DECLS
