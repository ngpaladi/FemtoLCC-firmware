#pragma once

// =============================================================================
// MCP23018 I²C 16-bit IO expander driver
//
// Only the features used by FemtoLCC are implemented:
//   • GPA[0..7] – all outputs (PMOD port)
//   • GPB[0..3] – DCC-enable outputs (active high)
//   • GPB4      – LED output (active low)
//   • GPB[5..7] – direction outputs for Blocks B, C, D
// =============================================================================

#include <cstdint>
#include "esp_err.h"
#include "driver/i2c.h"
#include "hardware.h"

class MCP23018 {
public:
    // -----------------------------------------------------------------------
    // Construction / initialisation
    // -----------------------------------------------------------------------
    explicit MCP23018(i2c_port_t port   = I2C_PORT_NUM,
                      uint8_t    addr   = MCP23018_ADDR,
                      gpio_num_t sda    = GPIO_I2C_SDA,
                      gpio_num_t scl    = GPIO_I2C_SCL,
                      uint32_t   clkHz  = I2C_CLK_HZ);

    // Install the I²C driver and configure all MCP23018 pins.
    // Must be called once before any other method.
    esp_err_t begin();

    // -----------------------------------------------------------------------
    // LED indicator (active low on GPB4)
    // -----------------------------------------------------------------------
    esp_err_t setLed(bool on);

    // -----------------------------------------------------------------------
    // DCC-enable outputs (GPB[0..3], active high)
    // -----------------------------------------------------------------------
    esp_err_t setDccEnable(int blockIdx, bool enable);

    // -----------------------------------------------------------------------
    // Direction outputs for Blocks B-D (GPB[5..7])
    // Block A direction is handled directly via GPIO_DIR_A.
    // -----------------------------------------------------------------------
    esp_err_t setDirection(int blockIdx, bool forward);

    // -----------------------------------------------------------------------
    // PMOD / GPA raw access
    // -----------------------------------------------------------------------
    esp_err_t setPortA(uint8_t value);
    esp_err_t getPortA(uint8_t &value);

    // -----------------------------------------------------------------------
    // Low-level helpers (public for diagnostics)
    // -----------------------------------------------------------------------
    esp_err_t writeReg(uint8_t reg, uint8_t value);
    esp_err_t readReg(uint8_t reg, uint8_t &value);

private:
    i2c_port_t port_;
    uint8_t    addr_;
    gpio_num_t sda_;
    gpio_num_t scl_;
    uint32_t   clkHz_;

    // Shadow registers to avoid read-modify-write on every change
    uint8_t shadowA_{0x00};  // OLAT A
    uint8_t shadowB_{0x10};  // OLAT B: GPB4=1 (LED off initially)

    esp_err_t flushB();
};
