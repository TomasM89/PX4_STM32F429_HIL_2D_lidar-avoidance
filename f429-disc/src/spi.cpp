/****************************************************************************
 *
 * STM32F429I-DISC1 SPI hardware configuration for PX4
 *
 ****************************************************************************/

#include <nuttx/spi/spi.h>
#include <px4_arch/spi_hw_description.h>
#include <drivers/drv_sensor.h>

/*
 * STM32F429I-DISC1 onboard I3G4250D gyroscope
 *
 * SPI5:
 *   SCK   -> PF7
 *   MISO  -> PF8
 *   MOSI  -> PF9
 *   CS    -> PC1
 *   DRDY  -> PA1 (MEMS_INT1)
 */

constexpr px4_spi_bus_t px4_spi_buses[SPI_BUS_MAX_BUS_ITEMS] = {

        initSPIBus(SPI::Bus::SPI5, {
                initSPIDevice(
                        DRV_GYR_DEVTYPE_L3GD20,
                        SPI::CS{GPIO::PortC, GPIO::Pin1},
                        SPI::DRDY{GPIO::PortA, GPIO::Pin1}
                ),
        }),

};

static constexpr bool unused = validateSPIConfig(px4_spi_buses);
