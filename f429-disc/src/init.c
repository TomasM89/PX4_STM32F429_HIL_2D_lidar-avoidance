/****************************************************************************
 *
 * STM32F429I-DISC1 board initialization for PX4
 *
 ****************************************************************************/

#include <px4_platform_common/px4_config.h>

#include <errno.h>
#include <syslog.h>

#include <nuttx/board.h>
#include <nuttx/spi/spi.h>

#include <stm32.h>
#include <stm32_uart.h>

#include "board_config.h"
#include <lib/parameters/flashparams/flashfs.h>

#include <drivers/drv_hrt.h>
#include <drivers/drv_board_led.h>

#include <px4_platform_common/init.h>
#include <px4_platform/board_dma_alloc.h>

__BEGIN_DECLS
extern void stm32_usbinitialize(void);
extern void led_init(void);
extern void led_on(int led);
extern void led_off(int led);
extern void stm32_lowsetup(void);
extern void arm_lowputc(char ch);
__END_DECLS

static struct spi_dev_s *spi5;

__EXPORT void stm32_boardinitialize(void)
{
        board_autoled_initialize();

        /* Initialize STM32F429 USB OTG FS device interface */
        stm32_usbinitialize();
}

__EXPORT int board_app_initialize(uintptr_t arg)
{
        (void)arg;

        /* DEBUG: prove board_app_initialize() was reached */
        led_init();
        led_on(1);

        /* Re-initialize USART1 console */
        stm32_lowsetup();

        /* Force USART1 GPIO routing: PA9 TX / PA10 RX, AF7 */
        stm32_configgpio(GPIO_USART1_TX);
        stm32_configgpio(GPIO_USART1_RX);

        /* DEBUG: direct USART1 console test */
        const char *uart_test = "\r\nUART TEST OK\r\n";
        while (*uart_test) {
                arm_lowputc(*uart_test++);
        }

        /* Configure SPI5 GPIOs and chip select. */
        stm32_spiinitialize();

        const char *mark1 = "\r\nSPI GPIO OK\r\n";
        while (*mark1) {
                arm_lowputc(*mark1++);
        }

        /* Initialize common PX4 platform services. */
        px4_platform_init();

        /* Initialize DMA allocator. */
        if (board_dma_alloc_init() < 0) {
                syslog(LOG_ERR, "DMA alloc FAILED\n");
        }

#if defined(SERIAL_HAVE_RXDMA)
        static struct hrt_call serial_dma_call;
        hrt_call_every(&serial_dma_call, 1000, 1000,
                       (hrt_callout)stm32_serial_dma_poll, NULL);
#endif

        /* Start board LED support. */
        drv_led_start();

        /*
         * STM32F429I-DISC1 onboard I3G4250D:
         *
         * SPI5_SCK  -> PF7
         * SPI5_MISO -> PF8
         * SPI5_MOSI -> PF9
         * CS         -> PC1
         */
        spi5 = stm32_spibus_initialize(5);

        if (!spi5) {
                syslog(LOG_ERR, "[boot] FAILED to initialize SPI port 5\n");
                return -ENODEV;
        }

        SPI_SETFREQUENCY(spi5, 10000000);
        SPI_SETBITS(spi5, 8);
        SPI_SETMODE(spi5, SPIDEV_MODE3);

        const char *mark2 = "\r\nBOARD INIT DONE\r\n";
        while (*mark2) {
                arm_lowputc(*mark2++);
        }

        /* Use PX4 default board manifest configuration. */


        /* STM32F429 sector 23: reserved parameter storage (128 KB). */
#if defined(FLASH_BASED_PARAMS)
        static sector_descriptor_t params_sector_map[] = {
                {23, 128 * 1024, 0x081E0000},
                {0, 0, 0},
        };

        int result = parameter_flashfs_init(params_sector_map, NULL, 0);

        if (result != OK) {
                syslog(LOG_ERR, "[boot] Flash params init failed: %d\n", result);
                return -ENODEV;
        }
#endif

        return OK;
}
