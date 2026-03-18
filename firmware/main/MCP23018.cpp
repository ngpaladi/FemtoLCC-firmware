// =============================================================================
// MCP23018 I²C IO-expander driver implementation
// =============================================================================

#include "MCP23018.h"
#include "esp_log.h"
#include <cstring>

static const char *TAG = "MCP23018";

// I²C transaction timeout (ms)
static constexpr uint32_t I2C_TIMEOUT_MS = 50;

// ---------------------------------------------------------------------------
MCP23018::MCP23018(i2c_port_t port, uint8_t addr,
                   gpio_num_t sda, gpio_num_t scl, uint32_t clkHz)
    : port_(port), addr_(addr), sda_(sda), scl_(scl), clkHz_(clkHz)
{}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::begin()
{
    // Install the I²C master driver
    i2c_config_t conf{};
    conf.mode             = I2C_MODE_MASTER;
    conf.sda_io_num       = sda_;
    conf.scl_io_num       = scl_;
    conf.sda_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.scl_pullup_en    = GPIO_PULLUP_ENABLE;
    conf.master.clk_speed = clkHz_;
    conf.clk_flags        = 0;

    esp_err_t ret = i2c_param_config(port_, &conf);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_param_config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    ret = i2c_driver_install(port_, I2C_MODE_MASTER, 0, 0, 0);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "i2c_driver_install failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // IOCON: MIRROR=0 (interrupts independent), SEQOP=0 (sequential), BANK=0
    ret = writeReg(MCP_IOCON, 0x00);
    if (ret != ESP_OK) return ret;

    // GPA[0..7] all outputs (PMOD port)
    ret = writeReg(MCP_IODIRA, 0x00);
    if (ret != ESP_OK) return ret;

    // GPB[0..7] all outputs
    ret = writeReg(MCP_IODIRB, 0x00);
    if (ret != ESP_OK) return ret;

    // No pull-ups needed on outputs
    ret = writeReg(MCP_GPPUA, 0x00);
    if (ret != ESP_OK) return ret;
    ret = writeReg(MCP_GPPUB, 0x00);
    if (ret != ESP_OK) return ret;

    // Initialise output latches:
    //   GPA = 0x00 (PMOD outputs low)
    //   GPB: DCC-enable=0, LED=off (GPB4=1), directions=forward(0)
    shadowA_ = 0x00;
    shadowB_ = MCP_GPB_LED;  // LED off initially

    ret = writeReg(MCP_OLATA, shadowA_);
    if (ret != ESP_OK) return ret;
    ret = writeReg(MCP_OLATB, shadowB_);
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "MCP23018 initialised at I²C address 0x%02X", addr_);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::setLed(bool on)
{
    // Active-low: on → clear GPB4, off → set GPB4
    if (on) {
        shadowB_ &= ~MCP_GPB_LED;
    } else {
        shadowB_ |= MCP_GPB_LED;
    }
    return flushB();
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::setDccEnable(int blockIdx, bool enable)
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return ESP_ERR_INVALID_ARG;
    uint8_t mask = MCP_GPB_DCC_EN[blockIdx];
    if (enable) {
        shadowB_ |= mask;
    } else {
        shadowB_ &= ~mask;
    }
    return flushB();
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::setDirection(int blockIdx, bool forward)
{
    // Block A is wired directly to GPIO_DIR_A – nothing to do here.
    if (blockIdx == 0) return ESP_OK;
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return ESP_ERR_INVALID_ARG;

    uint8_t mask = MCP_GPB_DIR[blockIdx];
    if (forward) {
        shadowB_ &= ~mask;  // forward = low
    } else {
        shadowB_ |= mask;   // reverse = high
    }
    return flushB();
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::setPortA(uint8_t value)
{
    shadowA_ = value;
    return writeReg(MCP_OLATA, shadowA_);
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::getPortA(uint8_t &value)
{
    return readReg(MCP_GPIOA, value);
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::flushB()
{
    return writeReg(MCP_OLATB, shadowB_);
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::writeReg(uint8_t reg, uint8_t value)
{
    uint8_t buf[2] = {reg, value};
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr_ << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write(cmd, buf, sizeof(buf), true);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(port_, cmd,
                                         pdMS_TO_TICKS(I2C_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "writeReg(0x%02X, 0x%02X) failed: %s",
                 reg, value, esp_err_to_name(ret));
    }
    return ret;
}

// ---------------------------------------------------------------------------
esp_err_t MCP23018::readReg(uint8_t reg, uint8_t &value)
{
    i2c_cmd_handle_t cmd = i2c_cmd_link_create();
    // Write register pointer
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr_ << 1) | I2C_MASTER_WRITE, true);
    i2c_master_write_byte(cmd, reg, true);
    // Repeated start + read
    i2c_master_start(cmd);
    i2c_master_write_byte(cmd, (addr_ << 1) | I2C_MASTER_READ, true);
    i2c_master_read_byte(cmd, &value, I2C_MASTER_NACK);
    i2c_master_stop(cmd);
    esp_err_t ret = i2c_master_cmd_begin(port_, cmd,
                                         pdMS_TO_TICKS(I2C_TIMEOUT_MS));
    i2c_cmd_link_delete(cmd);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "readReg(0x%02X) failed: %s", reg, esp_err_to_name(ret));
    }
    return ret;
}
