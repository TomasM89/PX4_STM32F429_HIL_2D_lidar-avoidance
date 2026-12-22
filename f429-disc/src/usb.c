/****************************************************************************
 *
 * STM32F429I-DISC1 USB device support
 *
 ****************************************************************************/

#include <px4_platform_common/px4_config.h>

#include <stdbool.h>
#include <debug.h>

#include <nuttx/usb/usbdev.h>

#include <stm32.h>

/*
 * STM32F429 USB OTG FS:
 *
 * PA11 -> USB_DM
 * PA12 -> USB_DP
 *
 * The STM32 OTG FS peripheral configures the USB data pins.
 */

__EXPORT void stm32_usbinitialize(void)
{
        /* No FMUv2-specific VBUS GPIO configuration required here. */
}

__EXPORT void stm32_usbsuspend(FAR struct usbdev_s *dev, bool resume)
{
        uinfo("USB resume: %d\n", resume);
}

/*
 * STM32F429I-DISC1:
 * Allow PX4 CDC/ACM auto-start without a dedicated PX4 VBUS-sense GPIO.
 */
__EXPORT int board_read_VBUS_state(void)
{
        return 0;
}
