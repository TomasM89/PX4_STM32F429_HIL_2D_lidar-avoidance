/****************************************************************************
 *
 * STM32F429I-DISC1 I2C hardware configuration for PX4
 *
 ****************************************************************************/

#include <px4_arch/i2c_hw_description.h>

/*
 * STM32F429I-DISC1 I2C3
 *
 * SCL -> PA8
 * SDA -> PC9
 */

constexpr px4_i2c_bus_t px4_i2c_buses[I2C_BUS_MAX_BUS_ITEMS] = {
        initI2CBusInternal(3),
};
