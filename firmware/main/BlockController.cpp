// =============================================================================
// BlockController implementation
// =============================================================================

#include "BlockController.h"
#include "esp_log.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include <cstring>

static const char *TAG = "BlockCtrl";

// ---------------------------------------------------------------------------
BlockController::BlockController(MCP23018 *ioExpander)
    : io_(ioExpander), adcHandle_(nullptr)
{
    for (int i = 0; i < NUM_BLOCKS; ++i) {
        mode_[i]     = BlockMode::DC;
        dir_[i]      = BlockDir::Forward;
        pwmPct_[i]   = 0;
        occupied_[i] = false;
    }
}

// ---------------------------------------------------------------------------
esp_err_t BlockController::begin()
{
    esp_err_t ret;

    ret = initGpio();
    if (ret != ESP_OK) return ret;

    ret = initAdc();
    if (ret != ESP_OK) return ret;

    ret = initLedc();
    if (ret != ESP_OK) return ret;

    ESP_LOGI(TAG, "BlockController initialised");
    return ESP_OK;
}

// ---------------------------------------------------------------------------
void BlockController::setOccupancyCallback(OccupancyCallback cb)
{
    occupancyCb_ = std::move(cb);
}

// ---------------------------------------------------------------------------
esp_err_t BlockController::setMode(int blockIdx, BlockMode mode)
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return ESP_ERR_INVALID_ARG;

    mode_[blockIdx] = mode;

    if (mode == BlockMode::DCC) {
        // Stop PWM output so the DRV8874 IN1 is low while DCC is active
        applyPwm(blockIdx, 0);
        // Enable DCC boost via MCP23018
        esp_err_t ret = io_->setDccEnable(blockIdx, true);
        ESP_LOGI(TAG, "Block %c → DCC mode", 'A' + blockIdx);
        return ret;
    } else {
        // Disable DCC boost
        esp_err_t ret = io_->setDccEnable(blockIdx, false);
        if (ret != ESP_OK) return ret;
        // Restore previous PWM duty
        uint32_t duty = (static_cast<uint32_t>(pwmPct_[blockIdx]) *
                         LEDC_MAX_DUTY) / 100u;
        applyPwm(blockIdx, duty);
        ESP_LOGI(TAG, "Block %c → DC mode", 'A' + blockIdx);
        return ESP_OK;
    }
}

// ---------------------------------------------------------------------------
BlockMode BlockController::getMode(int blockIdx) const
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return BlockMode::DC;
    return mode_[blockIdx];
}

// ---------------------------------------------------------------------------
esp_err_t BlockController::setDirection(int blockIdx, BlockDir dir)
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return ESP_ERR_INVALID_ARG;

    dir_[blockIdx] = dir;
    bool fwd = (dir == BlockDir::Forward);

    if (blockIdx == 0) {
        // Block A: direction via direct GPIO
        gpio_set_level(GPIO_DIR_A, fwd ? 0 : 1);
    } else {
        // Blocks B-D: direction via MCP23018
        esp_err_t ret = io_->setDirection(blockIdx, fwd);
        if (ret != ESP_OK) return ret;
    }

    ESP_LOGI(TAG, "Block %c direction → %s", 'A' + blockIdx,
             fwd ? "Forward" : "Reverse");
    return ESP_OK;
}

// ---------------------------------------------------------------------------
BlockDir BlockController::getDirection(int blockIdx) const
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return BlockDir::Forward;
    return dir_[blockIdx];
}

// ---------------------------------------------------------------------------
esp_err_t BlockController::setPwmPercent(int blockIdx, uint8_t pct)
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return ESP_ERR_INVALID_ARG;
    if (pct > 100) pct = 100;

    pwmPct_[blockIdx] = pct;

    // Only apply PWM if not in DCC mode
    if (mode_[blockIdx] == BlockMode::DC) {
        uint32_t duty = (static_cast<uint32_t>(pct) * LEDC_MAX_DUTY) / 100u;
        applyPwm(blockIdx, duty);
        ESP_LOGI(TAG, "Block %c PWM → %u %%", 'A' + blockIdx, pct);
    }

    return ESP_OK;
}

// ---------------------------------------------------------------------------
uint8_t BlockController::getPwmPercent(int blockIdx) const
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return 0;
    return pwmPct_[blockIdx];
}

// ---------------------------------------------------------------------------
bool BlockController::isFault(int blockIdx) const
{
    if (blockIdx < 0 || blockIdx >= NUM_BLOCKS) return false;
    // nFAULT is active-low
    return gpio_get_level(GPIO_NFAULT[blockIdx]) == 0;
}

// ---------------------------------------------------------------------------
void BlockController::startOccupancyTask()
{
    xTaskCreate(pollTaskShim, "occ_poll", 4096, this, 5, nullptr);
}

// ---------------------------------------------------------------------------
// Private helpers
// ---------------------------------------------------------------------------

esp_err_t BlockController::initGpio()
{
    // nFAULT inputs with internal pull-up (active low)
    gpio_config_t fault_cfg{};
    fault_cfg.pin_bit_mask = 0;
    for (int i = 0; i < NUM_BLOCKS; ++i) {
        fault_cfg.pin_bit_mask |= (1ULL << GPIO_NFAULT[i]);
    }
    fault_cfg.mode         = GPIO_MODE_INPUT;
    fault_cfg.pull_up_en   = GPIO_PULLUP_ENABLE;
    fault_cfg.pull_down_en = GPIO_PULLDOWN_DISABLE;
    fault_cfg.intr_type    = GPIO_INTR_DISABLE;
    esp_err_t ret = gpio_config(&fault_cfg);
    if (ret != ESP_OK) return ret;

    // Block A direction output
    gpio_config_t dir_cfg{};
    dir_cfg.pin_bit_mask  = (1ULL << GPIO_DIR_A);
    dir_cfg.mode          = GPIO_MODE_OUTPUT;
    dir_cfg.pull_up_en    = GPIO_PULLUP_DISABLE;
    dir_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    dir_cfg.intr_type     = GPIO_INTR_DISABLE;
    ret = gpio_config(&dir_cfg);
    if (ret != ESP_OK) return ret;
    gpio_set_level(GPIO_DIR_A, 0);  // forward

    // DCC signal input
    gpio_config_t dcc_cfg{};
    dcc_cfg.pin_bit_mask  = (1ULL << GPIO_DCC_IN);
    dcc_cfg.mode          = GPIO_MODE_INPUT;
    dcc_cfg.pull_up_en    = GPIO_PULLUP_DISABLE;
    dcc_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    dcc_cfg.intr_type     = GPIO_INTR_DISABLE;
    ret = gpio_config(&dcc_cfg);
    if (ret != ESP_OK) return ret;

    // MCP23018 interrupt A input
    gpio_config_t inta_cfg{};
    inta_cfg.pin_bit_mask  = (1ULL << GPIO_IOEXP_INTA);
    inta_cfg.mode          = GPIO_MODE_INPUT;
    inta_cfg.pull_up_en    = GPIO_PULLUP_ENABLE;
    inta_cfg.pull_down_en  = GPIO_PULLDOWN_DISABLE;
    inta_cfg.intr_type     = GPIO_INTR_DISABLE;
    return gpio_config(&inta_cfg);
}

// ---------------------------------------------------------------------------
esp_err_t BlockController::initAdc()
{
    // Create an ADC1 unit handle
    adc_oneshot_unit_init_cfg_t init_cfg{};
    init_cfg.unit_id  = ADC_UNIT_1;
    init_cfg.ulp_mode = ADC_ULP_MODE_DISABLE;

    esp_err_t ret = adc_oneshot_new_unit(&init_cfg, &adcHandle_);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "adc_oneshot_new_unit failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // Configure each channel
    adc_oneshot_chan_cfg_t chan_cfg{};
    chan_cfg.atten    = ADC_ATTEN_CFG;
    chan_cfg.bitwidth = ADC_BITWIDTH;

    for (int i = 0; i < NUM_BLOCKS; ++i) {
        ret = adc_oneshot_config_channel(adcHandle_, ADC_BLOCK[i], &chan_cfg);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "adc_oneshot_config_channel(%d) failed: %s",
                     ADC_BLOCK[i], esp_err_to_name(ret));
            return ret;
        }
    }

    ESP_LOGI(TAG, "ADC1 channels configured");
    return ESP_OK;
}

// ---------------------------------------------------------------------------
esp_err_t BlockController::initLedc()
{
    // Configure the LEDC timer
    ledc_timer_config_t timer_cfg{};
    timer_cfg.speed_mode      = LEDC_SPD_MODE;
    timer_cfg.duty_resolution = LEDC_DUTY_BITS;
    timer_cfg.timer_num       = LEDC_TMR;
    timer_cfg.freq_hz         = LEDC_FREQ_HZ;
    timer_cfg.clk_cfg         = LEDC_AUTO_CLK;

    esp_err_t ret = ledc_timer_config(&timer_cfg);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "ledc_timer_config failed: %s", esp_err_to_name(ret));
        return ret;
    }

    // Configure one channel per block, starting at 0 % duty
    for (int i = 0; i < NUM_BLOCKS; ++i) {
        ledc_channel_config_t ch_cfg{};
        ch_cfg.gpio_num   = GPIO_PWM[i];
        ch_cfg.speed_mode = LEDC_SPD_MODE;
        ch_cfg.channel    = LEDC_CHANNEL[i];
        ch_cfg.intr_type  = LEDC_INTR_DISABLE;
        ch_cfg.timer_sel  = LEDC_TMR;
        ch_cfg.duty       = 0;
        ch_cfg.hpoint     = 0;

        ret = ledc_channel_config(&ch_cfg);
        if (ret != ESP_OK) {
            ESP_LOGE(TAG, "ledc_channel_config(%d) failed: %s",
                     i, esp_err_to_name(ret));
            return ret;
        }
    }

    ESP_LOGI(TAG, "LEDC (PWM) channels configured at %lu Hz", LEDC_FREQ_HZ);
    return ESP_OK;
}

// ---------------------------------------------------------------------------
void BlockController::applyPwm(int blockIdx, uint32_t duty)
{
    ledc_set_duty(LEDC_SPD_MODE, LEDC_CHANNEL[blockIdx], duty);
    ledc_update_duty(LEDC_SPD_MODE, LEDC_CHANNEL[blockIdx]);
}

// ---------------------------------------------------------------------------
void BlockController::pollTaskShim(void *arg)
{
    static_cast<BlockController *>(arg)->pollTask();
}

// ---------------------------------------------------------------------------
void BlockController::pollTask()
{
    ESP_LOGI(TAG, "Occupancy polling task started");

    while (true) {
        for (int i = 0; i < NUM_BLOCKS; ++i) {
            int raw = 0;
            esp_err_t ret = adc_oneshot_read(adcHandle_, ADC_BLOCK[i], &raw);
            if (ret != ESP_OK) {
                ESP_LOGW(TAG, "ADC read block %c failed: %s",
                         'A' + i, esp_err_to_name(ret));
                continue;
            }

            bool wasOccupied = occupied_[i];
            bool nowOccupied;

            if (wasOccupied) {
                // Hysteresis: must fall below (threshold – hysteresis) to clear
                nowOccupied = (raw >= (OCCUPANCY_THRESHOLD - OCCUPANCY_HYSTERESIS));
            } else {
                nowOccupied = (raw >= OCCUPANCY_THRESHOLD);
            }

            if (nowOccupied != wasOccupied) {
                occupied_[i] = nowOccupied;
                ESP_LOGI(TAG, "Block %c occupancy → %s (ADC=%d)",
                         'A' + i,
                         nowOccupied ? "OCCUPIED" : "CLEAR",
                         raw);
                if (occupancyCb_) {
                    occupancyCb_(i, nowOccupied);
                }
            }

            // Log DRV8874 faults (non-fatal – just warn)
            if (isFault(i)) {
                ESP_LOGW(TAG, "nFAULT asserted on Block %c!", 'A' + i);
            }
        }

        vTaskDelay(pdMS_TO_TICKS(ADC_POLL_MS));
    }
}
