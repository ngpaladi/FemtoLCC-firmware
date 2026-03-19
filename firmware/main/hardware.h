#pragma once

// =============================================================================
// FemtoLCC Hardware Pin Definitions – ESP32-C6-WROOM-1
// =============================================================================

#include "driver/gpio.h"
#include "driver/ledc.h"
#include "driver/i2c.h"
#include "esp_adc/adc_oneshot.h"

// ---------------------------------------------------------------------------
// Number of power blocks
// ---------------------------------------------------------------------------
static constexpr int NUM_BLOCKS = 4;

// ---------------------------------------------------------------------------
// ADC – current sense (occupancy detection)
//   ESP32-C6: ADC1_CHANNEL_0 = GPIO0 … ADC1_CHANNEL_3 = GPIO3
// ---------------------------------------------------------------------------
static constexpr adc_channel_t ADC_BLOCK[NUM_BLOCKS] = {
    ADC_CHANNEL_0,  // Block A – GPIO0
    ADC_CHANNEL_1,  // Block B – GPIO1
    ADC_CHANNEL_2,  // Block C – GPIO2
    ADC_CHANNEL_3,  // Block D – GPIO3
};

// ADC attenuation / bit-width
static constexpr adc_atten_t   ADC_ATTEN_CFG = ADC_ATTEN_DB_12;
static constexpr adc_bitwidth_t ADC_BITWIDTH  = ADC_BITWIDTH_12;

// Occupancy thresholds (12-bit ADC counts)
// Adjust to match the DRV8874 IPROPI resistor value and expected load current.
static constexpr int OCCUPANCY_THRESHOLD  = 150;   // counts – occupied
static constexpr int OCCUPANCY_HYSTERESIS =  40;   // counts – clear

// ADC polling period (ms)
static constexpr int ADC_POLL_MS = 50;

// ---------------------------------------------------------------------------
// Direction pins
//   Block A: direct GPIO; Blocks B-D via MCP23018 (see below)
// ---------------------------------------------------------------------------
static constexpr gpio_num_t GPIO_DIR_A  = GPIO_NUM_4;

// ---------------------------------------------------------------------------
// DCC signal input (from optoisolator)
// ---------------------------------------------------------------------------
static constexpr gpio_num_t GPIO_DCC_IN = GPIO_NUM_5;

// ---------------------------------------------------------------------------
// nFAULT pins – active low, from DRV8874
// ---------------------------------------------------------------------------
static constexpr gpio_num_t GPIO_NFAULT[NUM_BLOCKS] = {
    GPIO_NUM_6,   // Block A
    GPIO_NUM_7,   // Block B
    GPIO_NUM_9,   // Block C
    GPIO_NUM_23,  // Block D
};

// ---------------------------------------------------------------------------
// PWM output pins (DRV8874 IN1 / phase input)
// ---------------------------------------------------------------------------
static constexpr gpio_num_t GPIO_PWM[NUM_BLOCKS] = {
    GPIO_NUM_8,   // Block A
    GPIO_NUM_10,  // Block B
    GPIO_NUM_11,  // Block C
    GPIO_NUM_15,  // Block D
};

// ---------------------------------------------------------------------------
// LEDC (PWM) configuration
// ---------------------------------------------------------------------------
static constexpr ledc_mode_t      LEDC_SPD_MODE  = LEDC_LOW_SPEED_MODE;
static constexpr ledc_timer_t     LEDC_TMR       = LEDC_TIMER_0;
static constexpr ledc_timer_bit_t LEDC_DUTY_BITS = LEDC_TIMER_10_BIT;
static constexpr uint32_t         LEDC_FREQ_HZ   = 20000;
static constexpr uint32_t         LEDC_MAX_DUTY  = (1u << 10) - 1;  // 1023

static constexpr ledc_channel_t LEDC_CHANNEL[NUM_BLOCKS] = {
    LEDC_CHANNEL_0,
    LEDC_CHANNEL_1,
    LEDC_CHANNEL_2,
    LEDC_CHANNEL_3,
};

// ---------------------------------------------------------------------------
// TWAI / CAN bus
// ---------------------------------------------------------------------------
static constexpr gpio_num_t GPIO_CANTX = GPIO_NUM_18;
static constexpr gpio_num_t GPIO_CANRX = GPIO_NUM_19;

// ---------------------------------------------------------------------------
// I2C bus
// ---------------------------------------------------------------------------
static constexpr i2c_port_t I2C_PORT_NUM   = I2C_NUM_0;
static constexpr gpio_num_t GPIO_I2C_SDA   = GPIO_NUM_20;
static constexpr gpio_num_t GPIO_I2C_SCL   = GPIO_NUM_21;
static constexpr uint32_t   I2C_CLK_HZ     = 400000;

// ---------------------------------------------------------------------------
// MCP23018 IO expander
//   I2C address: A2=A1=A0=0 (ADDR pin pulled low via 2.2 kΩ) → 0x20
// ---------------------------------------------------------------------------
static constexpr uint8_t MCP23018_ADDR = 0x20;

// MCP23018 register addresses (IOCON.BANK = 0, default)
static constexpr uint8_t MCP_IODIRA  = 0x00;
static constexpr uint8_t MCP_IODIRB  = 0x01;
static constexpr uint8_t MCP_IOCON   = 0x0A;
static constexpr uint8_t MCP_GPPUA   = 0x0C;
static constexpr uint8_t MCP_GPPUB   = 0x0D;
static constexpr uint8_t MCP_GPIOA   = 0x12;
static constexpr uint8_t MCP_GPIOB   = 0x13;
static constexpr uint8_t MCP_OLATA   = 0x14;
static constexpr uint8_t MCP_OLATB   = 0x15;

// GPB bit assignments
static constexpr uint8_t MCP_GPB_DCC_EN_A  = (1u << 0);  // DCC boost enable Block A
static constexpr uint8_t MCP_GPB_DCC_EN_B  = (1u << 1);  // DCC boost enable Block B
static constexpr uint8_t MCP_GPB_DCC_EN_C  = (1u << 2);  // DCC boost enable Block C
static constexpr uint8_t MCP_GPB_DCC_EN_D  = (1u << 3);  // DCC boost enable Block D
static constexpr uint8_t MCP_GPB_LED       = (1u << 4);  // Active-low LED indicator
static constexpr uint8_t MCP_GPB_DIR_B     = (1u << 5);  // Direction Block B
static constexpr uint8_t MCP_GPB_DIR_C     = (1u << 6);  // Direction Block C
static constexpr uint8_t MCP_GPB_DIR_D     = (1u << 7);  // Direction Block D

// DCC enable mask array (indexed by block)
static constexpr uint8_t MCP_GPB_DCC_EN[NUM_BLOCKS] = {
    MCP_GPB_DCC_EN_A,
    MCP_GPB_DCC_EN_B,
    MCP_GPB_DCC_EN_C,
    MCP_GPB_DCC_EN_D,
};

// Direction bit mask array for Blocks B-D (Block A handled via GPIO_DIR_A)
static constexpr uint8_t MCP_GPB_DIR[NUM_BLOCKS] = {
    0,                // Block A – not used (direct GPIO)
    MCP_GPB_DIR_B,
    MCP_GPB_DIR_C,
    MCP_GPB_DIR_D,
};

// MCP23018 interrupt A (GPA pins) → ESP32-C6 GPIO22
static constexpr gpio_num_t GPIO_IOEXP_INTA = GPIO_NUM_22;

// ---------------------------------------------------------------------------
// LCC / OpenMRN defaults
// ---------------------------------------------------------------------------
// Default node ID (upper 3 bytes = OpenMRN's example AA.BB.CC range).
// For production, set a registered unique ID via JMRI or the CDI.
#define FEMTOLCC_DEFAULT_NODE_ID  UINT64_C(0x050101011800)

// SPIFFS mount point for CDI / event config storage
#define SPIFFS_MOUNT_POINT  "/spiffs"
#define CDI_CONFIG_FILE     SPIFFS_MOUNT_POINT "/config"

// WiFi defaults (override via CDI)
#define WIFI_DEFAULT_SSID      ""
#define WIFI_DEFAULT_PASSWORD  ""
#define WIFI_DEFAULT_HOSTNAME  "FemtoLCC"
