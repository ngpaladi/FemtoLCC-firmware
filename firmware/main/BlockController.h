#pragma once

// =============================================================================
// BlockController – manages a single FemtoLCC power block
//
// Each block may operate in two modes:
//   • DCC  – the optoisolated DCC signal is boosted to track voltage via
//             the MCP23018 DCC-enable output and the DRV8874 IN1/IN2 inputs.
//   • DC   – the ESP32 LEDC peripheral generates a PWM waveform that drives
//             the DRV8874 to produce a DC voltage proportional to duty cycle.
//             Direction is controlled via the GPIO_DIR_A pin (Block A) or via
//             MCP23018 GPB[5..7] (Blocks B-D).
//
// Occupancy detection:
//   The DRV8874 IPROPI output (current-sense) feeds ADC1_CH[0..3].
//   A FreeRTOS task in BlockController periodically reads each ADC channel;
//   when the reading crosses OCCUPANCY_THRESHOLD the block is reported
//   occupied, and when it falls below (threshold - hysteresis) it is clear.
//   The caller registers a callback that fires when the occupancy state changes.
// =============================================================================

#include <cstdint>
#include <functional>
#include "esp_err.h"
#include "hardware.h"
#include "MCP23018.h"
#include "esp_adc/adc_oneshot.h"
#include "driver/ledc.h"

// ---------------------------------------------------------------------------
// Block operating mode
// ---------------------------------------------------------------------------
enum class BlockMode : uint8_t {
    DC  = 0,
    DCC = 1,
};

// ---------------------------------------------------------------------------
// Block direction (only used in DC mode)
// ---------------------------------------------------------------------------
enum class BlockDir : uint8_t {
    Forward = 0,
    Reverse = 1,
};

// ---------------------------------------------------------------------------
// Callback type: (blockIndex, isOccupied)
// Called from the ADC polling task context.
// ---------------------------------------------------------------------------
using OccupancyCallback = std::function<void(int, bool)>;

// ---------------------------------------------------------------------------
// BlockController class
// ---------------------------------------------------------------------------
class BlockController {
public:
    // -----------------------------------------------------------------------
    explicit BlockController(MCP23018 *ioExpander);

    // Initialise ADC and LEDC peripherals; configure nFAULT and DIR GPIOs.
    esp_err_t begin();

    // Register the callback invoked on occupancy transitions.
    void setOccupancyCallback(OccupancyCallback cb);

    // -----------------------------------------------------------------------
    // Per-block control
    // -----------------------------------------------------------------------

    // Switch between DCC boost and DC PWM operation.
    esp_err_t setMode(int blockIdx, BlockMode mode);
    BlockMode getMode(int blockIdx) const;

    // Set H-bridge direction (DC mode only).
    esp_err_t setDirection(int blockIdx, BlockDir dir);
    BlockDir  getDirection(int blockIdx) const;

    // Set PWM duty cycle [0-100 %] (DC mode only; 0 = stop).
    esp_err_t setPwmPercent(int blockIdx, uint8_t pct);
    uint8_t   getPwmPercent(int blockIdx) const;

    // -----------------------------------------------------------------------
    // Fault monitoring
    // -----------------------------------------------------------------------

    // Returns true when nFAULT is asserted (low) for the given block.
    bool isFault(int blockIdx) const;

    // -----------------------------------------------------------------------
    // Occupancy polling task entry point (call once from app_main)
    // -----------------------------------------------------------------------
    void startOccupancyTask();

private:
    // -----------------------------------------------------------------------
    // Private helpers
    // -----------------------------------------------------------------------
    esp_err_t initAdc();
    esp_err_t initLedc();
    esp_err_t initGpio();

    void applyPwm(int blockIdx, uint32_t duty);
    void pollTask();
    static void pollTaskShim(void *arg);

    // -----------------------------------------------------------------------
    // State
    // -----------------------------------------------------------------------
    MCP23018          *io_;
    OccupancyCallback  occupancyCb_;

    BlockMode  mode_[NUM_BLOCKS];
    BlockDir   dir_[NUM_BLOCKS];
    uint8_t    pwmPct_[NUM_BLOCKS];
    bool       occupied_[NUM_BLOCKS];

    adc_oneshot_unit_handle_t adcHandle_;
};
