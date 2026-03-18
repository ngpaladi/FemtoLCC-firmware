#pragma once

// =============================================================================
// FemtoLCC – OpenMRN CDI (Configuration Description Information)
//
// Defines the persistent configuration layout stored in SPIFFS.
// JMRI, CATS, and other LCC configuration tools read/write this via the
// Memory Configuration protocol.
// =============================================================================

#include "openlcb/ConfigRepresentation.hxx"
#include "openlcb/ConfiguredConsumer.hxx"
#include "openlcb/SimpleNodeInfo.hxx"
#include "hardware.h"

// ---------------------------------------------------------------------------
// PWM speed-level event consumers (one event per speed step)
// ---------------------------------------------------------------------------
CDI_GROUP(PwmSpeedEvents);
CDI_GROUP_ENTRY(speed_0, openlcb::EventConfigEntry,
    Name("Speed Stop (0 %)"),
    Description("Received event sets the block PWM to 0 % (stop)."));
CDI_GROUP_ENTRY(speed_25, openlcb::EventConfigEntry,
    Name("Speed 25 %"),
    Description("Received event sets the block PWM to 25 %."));
CDI_GROUP_ENTRY(speed_50, openlcb::EventConfigEntry,
    Name("Speed 50 %"),
    Description("Received event sets the block PWM to 50 %."));
CDI_GROUP_ENTRY(speed_75, openlcb::EventConfigEntry,
    Name("Speed 75 %"),
    Description("Received event sets the block PWM to 75 %."));
CDI_GROUP_ENTRY(speed_100, openlcb::EventConfigEntry,
    Name("Speed Full (100 %)"),
    Description("Received event sets the block PWM to 100 %."));
CDI_GROUP_END();

// ---------------------------------------------------------------------------
// Per-block configuration
// ---------------------------------------------------------------------------
CDI_GROUP(BlockConfig);

CDI_GROUP_ENTRY(enable_dcc, openlcb::EventConfigEntry,
    Name("Enable DCC Mode"),
    Description("Received event switches this block to DCC boost mode – the "
                "optoisolated DCC signal is amplified to track voltage."));

CDI_GROUP_ENTRY(enable_dc, openlcb::EventConfigEntry,
    Name("Enable DC Mode"),
    Description("Received event switches this block to DC PWM motor-control "
                "mode (DCC boost disabled)."));

CDI_GROUP_ENTRY(dir_forward, openlcb::EventConfigEntry,
    Name("Direction: Forward"),
    Description("Received event sets the H-bridge direction to Forward "
                "(only meaningful in DC mode)."));

CDI_GROUP_ENTRY(dir_reverse, openlcb::EventConfigEntry,
    Name("Direction: Reverse"),
    Description("Received event sets the H-bridge direction to Reverse "
                "(only meaningful in DC mode)."));

CDI_GROUP_ENTRY(speeds, PwmSpeedEvents,
    Name("PWM Speed Levels"),
    Description("Events that set the PWM duty cycle to fixed speed steps "
                "(only meaningful in DC mode)."));

CDI_GROUP_ENTRY(occupied, openlcb::EventConfigEntry,
    Name("Block Occupied (produced)"),
    Description("Event sent by this node when occupancy current is detected "
                "on this block."));

CDI_GROUP_ENTRY(clear, openlcb::EventConfigEntry,
    Name("Block Clear (produced)"),
    Description("Event sent by this node when this block transitions from "
                "occupied to clear."));

CDI_GROUP_END();  // BlockConfig

// ---------------------------------------------------------------------------
// WiFi configuration segment
// ---------------------------------------------------------------------------
CDI_GROUP(WiFiConfig);
CDI_GROUP_ENTRY(ssid, openlcb::StringConfigEntry<64>,
    Name("WiFi SSID"),
    Description("SSID of the WiFi network to join for LCC/GridConnect over "
                "TCP-IP.  Leave blank to disable WiFi."));
CDI_GROUP_ENTRY(password, openlcb::StringConfigEntry<64>,
    Name("WiFi Password"),
    Description("Password for the WiFi network."));
CDI_GROUP_ENTRY(hostname, openlcb::StringConfigEntry<32>,
    Name("Hostname"),
    Description("mDNS / DHCP hostname advertised on the network."));
CDI_GROUP_END();  // WiFiConfig

// ---------------------------------------------------------------------------
// Main configuration segment (stored in SPACE_CONFIG / SPIFFS)
// ---------------------------------------------------------------------------
CDI_GROUP(FemtoLCCSegment,
    Segment(openlcb::MemoryConfigDefs::SPACE_CONFIG),
    Offset(128));

CDI_GROUP_ENTRY(blocks, openlcb::RepeatedGroup<BlockConfig, NUM_BLOCKS>,
    Name("Power Blocks"),
    Description("Configuration for each of the four DRV8874-driven power "
                "blocks."),
    RepName("Block"));

CDI_GROUP_ENTRY(wifi, WiFiConfig,
    Name("WiFi / Network"),
    Description("Optional WiFi connection for LCC GridConnect over TCP-IP."));

CDI_GROUP_END();  // FemtoLCCSegment

// ---------------------------------------------------------------------------
// Top-level CDI (combines standard LCC headers + our segment)
// ---------------------------------------------------------------------------
CDI_GROUP(FemtoLCCConfig, MainCdi());
CDI_GROUP_ENTRY(ident, openlcb::Identification);
CDI_GROUP_ENTRY(acdi, openlcb::Acdi);
CDI_GROUP_ENTRY(userinfo, openlcb::UserInfoSegment,
    Segment(openlcb::MemoryConfigDefs::SPACE_CONFIG),
    Offset(0));
CDI_GROUP_ENTRY(seg, FemtoLCCSegment);
CDI_GROUP_END();  // FemtoLCCConfig

// ---------------------------------------------------------------------------
// Config-space size (bytes) – must match the struct layout above.
//   128 (userinfo) + 4×11×8 (block events) + 64+64+32 (WiFi) = 640
// ---------------------------------------------------------------------------
static constexpr unsigned FEMTOLCC_CONFIG_SIZE =
    128u + (NUM_BLOCKS * 11u * 8u) + 64u + 64u + 32u;
