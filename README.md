# FemtoLCC-firmware

ESP-IDF firmware for the **FemtoLCC** board – an ESP32-C6-WROOM-1 based
four-block DCC/DC power controller with LCC (OpenLCB) support over CAN and
WiFi.

---

## Hardware Overview

| Signal | GPIO | Notes |
|--------|------|-------|
| Current sense Block A | GPIO0 (ADC1_CH0) | DRV8874 IPROPI |
| Current sense Block B | GPIO1 (ADC1_CH1) | DRV8874 IPROPI |
| Current sense Block C | GPIO2 (ADC1_CH2) | DRV8874 IPROPI |
| Current sense Block D | GPIO3 (ADC1_CH3) | DRV8874 IPROPI |
| Direction Block A | GPIO4 | Direct GPIO |
| DCC signal input | GPIO5 | Via optoisolator |
| nFAULT Block A | GPIO6 | Active low |
| nFAULT Block B | GPIO7 | Active low |
| nFAULT Block C | GPIO9 | Active low |
| nFAULT Block D | GPIO23 | Active low |
| PWM Block A | GPIO8 | LEDC ch0, 20 kHz |
| PWM Block B | GPIO10 | LEDC ch1 |
| PWM Block C | GPIO11 | LEDC ch2 |
| PWM Block D | GPIO15 | LEDC ch3 |
| CANTX | GPIO18 | TWAI |
| CANRX | GPIO19 | TWAI |
| I2C SDA | GPIO20 | MCP23018 |
| I2C SCL | GPIO21 | MCP23018 |
| IO-expander INT A | GPIO22 | MCP23018 INTA |

### MCP23018 IO Expander (I²C 0x20)

| Pin | Assignment |
|-----|-----------|
| GPA[0..7] | PMOD connector (all outputs) |
| GPB0 | DCC-enable Block A (active high) |
| GPB1 | DCC-enable Block B |
| GPB2 | DCC-enable Block C |
| GPB3 | DCC-enable Block D |
| GPB4 | LED indicator (active low) |
| GPB5 | Direction Block B |
| GPB6 | Direction Block C |
| GPB7 | Direction Block D |

---

## LCC / OpenLCB Features

Each of the four power blocks exposes the following LCC events (configurable
via JMRI or any CDI-capable tool):

### Consumer events (received → action)
| Event | Action |
|-------|--------|
| Enable DCC Mode | Switch block to DCC boost; disable PWM |
| Enable DC Mode | Switch block to DC PWM; disable DCC |
| Direction Forward | Set H-bridge direction to forward (DC mode) |
| Direction Reverse | Set H-bridge direction to reverse (DC mode) |
| Speed 0 / 25 / 50 / 75 / 100 % | Set PWM duty cycle (DC mode) |

### Producer events (sent by node)
| Event | Trigger |
|-------|---------|
| Block Occupied | ADC current sense exceeds threshold |
| Block Clear | ADC current sense falls below threshold (with hysteresis) |

WiFi credentials and node ID can be configured persistently via the CDI.

---

## Building

### Prerequisites

* [ESP-IDF v5.2+](https://docs.espressif.com/projects/esp-idf/en/stable/esp32c6/get-started/)
* OpenMRN submodule (see below)

### Clone with submodules

```bash
git clone --recurse-submodules https://github.com/ngpaladi/FemtoLCC-firmware.git
```

Or if already cloned:

```bash
git submodule update --init --recursive
```

### Build & Flash

```bash
cd firmware
idf.py set-target esp32c6
idf.py build
idf.py -p /dev/ttyUSB0 flash monitor
```

### Configure

After first boot use JMRI (or any OpenLCB CDI configuration tool) to:
1. Assign a unique **Node ID** (store in NVS via the node's configuration page).
2. Set per-block event IDs for mode, direction, speed and occupancy.
3. Optionally set WiFi SSID / password for GridConnect over TCP-IP.

---

## Project Structure

```
firmware/
├── CMakeLists.txt          ESP-IDF top-level CMake
├── sdkconfig.defaults      Default Kconfig values
├── partitions.csv          Custom partition table
├── components/
│   └── openmrn/
│       └── CMakeLists.txt  OpenMRN component wrapper
├── lib/
│   └── OpenMRN/            OpenMRN git submodule
└── main/
    ├── main.cpp            Application entry point / LCC stack
    ├── hardware.h          Pin definitions & constants
    ├── NodeConfig.h        LCC CDI definition
    ├── BlockController.*   LEDC PWM + ADC occupancy + fault monitoring
    └── MCP23018.*          I²C IO-expander driver
```

---

## License

MIT – see [LICENSE](LICENSE).
