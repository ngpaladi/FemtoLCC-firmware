// =============================================================================
// FemtoLCC – main application
//
// ESP32-C6-WROOM-1 four-block DCC/DC power controller
// LCC communication via:
//   • CAN bus (TWAI)          – always active (125 kbps, standard LCC speed)
//   • WiFi / GridConnect TCP  – optional, enabled when SSID is set in CDI
//
// Built on OpenMRN (https://github.com/bakerstu/openmrn).
// Requires ESP-IDF v5.2+.
// =============================================================================

#include "sdkconfig.h"

#include <cstring>
#include <cstdio>
#include <fcntl.h>
#include <unistd.h>
#include <sys/stat.h>

#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "esp_err.h"
#include "nvs_flash.h"
#include "nvs.h"
#include "esp_spiffs.h"
#include "esp_event.h"
#include "esp_netif.h"

// ---------------------------------------------------------------------------
// OpenMRN / LCC
// ---------------------------------------------------------------------------
#include "openlcb/SimpleStack.hxx"
#include "openlcb/SimpleNodeInfo.hxx"
#include "openlcb/ConfigRepresentation.hxx"
#include "openlcb/MemoryConfig.hxx"
#include "openlcb/EventService.hxx"
#include "openlcb/EventHandlerTemplates.hxx"
#include "openlcb/WriteHelper.hxx"
#include "freertos_drivers/esp32/Esp32HardwareTwai.hxx"
#include "freertos_drivers/esp32/Esp32WiFiManager.hxx"

// ---------------------------------------------------------------------------
// Local
// ---------------------------------------------------------------------------
#include "hardware.h"
#include "NodeConfig.h"
#include "MCP23018.h"
#include "BlockController.h"

static const char *TAG = "FemtoLCC";

// ---------------------------------------------------------------------------
// CDI layout object (offset=0, default-constructed)
// The backing file is opened separately (configFd below).
// ---------------------------------------------------------------------------
static const FemtoLCCConfig cfg;

// Config file descriptor (opened after SPIFFS is mounted)
static int configFd = -1;

// ---------------------------------------------------------------------------
// Required by OpenMRN: CDI XML and static node info
// ---------------------------------------------------------------------------
namespace openlcb {

/// XML description of this node's configuration.  Must match the struct
/// layout defined in NodeConfig.h.  Values are stored in SPACE_CONFIG
/// (memory space 0xFD) backed by SPIFFS at CDI_CONFIG_FILE.
extern const char CDI_DATA[] = R"rawcdi(<?xml version="1.0"?>
<cdi xmlns:xsi="http://www.w3.org/2001/XMLSchema-instance"
     xsi:noNamespaceSchemaLocation="http://openlcb.org/schema/cdi/1/1/cdi.xsd">
<identification>
  <manufacturer>FemtoLCC</manufacturer>
  <model>FemtoLCC Board</model>
  <hardwareVersion>1.0</hardwareVersion>
  <softwareVersion>1.0</softwareVersion>
</identification>
<acdi/>
<segment space='251' origin='0'>
  <name>User Info</name>
  <string size='63'><name>User Name</name></string>
  <string size='64'><name>User Description</name></string>
</segment>
<segment space='253' origin='128'>
  <name>Settings</name>
  <group replication='4'>
    <name>Power Blocks</name>
    <repname>Block</repname>
    <eventid><name>Enable DCC Mode</name>
      <description>Received event switches this block to DCC boost mode.</description></eventid>
    <eventid><name>Enable DC Mode</name>
      <description>Received event switches this block to DC PWM mode.</description></eventid>
    <eventid><name>Direction Forward</name>
      <description>Received event sets H-bridge direction to forward (DC mode).</description></eventid>
    <eventid><name>Direction Reverse</name>
      <description>Received event sets H-bridge direction to reverse (DC mode).</description></eventid>
    <eventid><name>Speed Stop 0%</name>
      <description>Received event sets PWM duty to 0% (stop).</description></eventid>
    <eventid><name>Speed 25%</name>
      <description>Received event sets PWM duty to 25%.</description></eventid>
    <eventid><name>Speed 50%</name>
      <description>Received event sets PWM duty to 50%.</description></eventid>
    <eventid><name>Speed 75%</name>
      <description>Received event sets PWM duty to 75%.</description></eventid>
    <eventid><name>Speed Full 100%</name>
      <description>Received event sets PWM duty to 100%.</description></eventid>
    <eventid><name>Block Occupied</name>
      <description>Sent by this node when occupancy current is detected.</description></eventid>
    <eventid><name>Block Clear</name>
      <description>Sent by this node when this block transitions to clear.</description></eventid>
  </group>
  <group>
    <name>WiFi / Network</name>
    <string size='64'><name>WiFi SSID</name>
      <description>SSID of the WiFi network. Leave blank to disable WiFi.</description></string>
    <string size='64'><name>WiFi Password</name>
      <description>Password for the WiFi network.</description></string>
    <string size='32'><name>Hostname</name>
      <description>mDNS / DHCP hostname advertised on the network.</description></string>
  </group>
</segment>
</cdi>)rawcdi";

/// Required static node info (SNIP)
const SimpleNodeStaticValues SNIP_STATIC_DATA = {
    4,              ///< version
    "FemtoLCC",     ///< manufacturer
    "FemtoLCC Board",
    "1.0",          ///< hardware version
    "1.0",          ///< software version
};

}  // namespace openlcb

// ---------------------------------------------------------------------------
// Block-level command consumer
//
// Registered with the OpenMRN event registry for each command event ID.
// On receipt of the matching event, calls into BlockController.
// ---------------------------------------------------------------------------
class BlockCommandConsumer : public openlcb::SimpleEventHandler {
public:
    enum class Action : uint8_t {
        DCC      = 0,
        DC       = 1,
        Forward  = 2,
        Reverse  = 3,
        Speed0   = 4,
        Speed25  = 5,
        Speed50  = 6,
        Speed75  = 7,
        Speed100 = 8,
    };

    BlockCommandConsumer(openlcb::Node   *node,
                         BlockController *ctrl,
                         int              blockIdx,
                         openlcb::EventId eventId,
                         Action           action)
        : node_(node),
          ctrl_(ctrl),
          blockIdx_(blockIdx),
          eventId_(eventId),
          action_(action)
    {}

    // Received event report ─ execute the corresponding block action
    void handle_event_report(const openlcb::EventRegistryEntry &,
                              openlcb::EventReport              *event,
                              BarrierNotifiable                 *done) override
    {
        if (event->event == eventId_) {
            executeAction();
        }
        done->notify();
    }

    // Respond to consumer-identify queries
    void handle_identify_consumer(
            const openlcb::EventRegistryEntry &,
            openlcb::EventReport              *event,
            BarrierNotifiable                 *done) override
    {
        if (event->event != eventId_ && event->event != openlcb::EventRegistry::EMPTY_EVENT) {
            done->notify();
            return;
        }
        sendConsumerIdentified(done);
    }

    void handle_identify_global(
            const openlcb::EventRegistryEntry &,
            openlcb::EventReport              *,
            BarrierNotifiable                 *done) override
    {
        sendConsumerIdentified(done);
    }

private:
    void executeAction()
    {
        switch (action_) {
            case Action::DCC:      ctrl_->setMode(blockIdx_, BlockMode::DCC);          break;
            case Action::DC:       ctrl_->setMode(blockIdx_, BlockMode::DC);           break;
            case Action::Forward:  ctrl_->setDirection(blockIdx_, BlockDir::Forward);  break;
            case Action::Reverse:  ctrl_->setDirection(blockIdx_, BlockDir::Reverse);  break;
            case Action::Speed0:   ctrl_->setPwmPercent(blockIdx_, 0);                 break;
            case Action::Speed25:  ctrl_->setPwmPercent(blockIdx_, 25);                break;
            case Action::Speed50:  ctrl_->setPwmPercent(blockIdx_, 50);                break;
            case Action::Speed75:  ctrl_->setPwmPercent(blockIdx_, 75);                break;
            case Action::Speed100: ctrl_->setPwmPercent(blockIdx_, 100);               break;
        }
    }

    void sendConsumerIdentified(BarrierNotifiable *done)
    {
        auto *dn = done->new_child();
        openlcb::event_write_helper<1>()->WriteAsync(
            node_,
            openlcb::Defs::MTI_CONSUMER_IDENTIFIED_UNKNOWN,
            openlcb::WriteHelper::global(),
            openlcb::eventid_to_buffer(eventId_),
            dn);
        done->notify();
    }

    openlcb::Node   *node_;
    BlockController *ctrl_;
    int              blockIdx_;
    openlcb::EventId eventId_;
    Action           action_;
};

// ---------------------------------------------------------------------------
// Occupancy event producer (one instance per block)
// ---------------------------------------------------------------------------
class OccupancyProducer : public openlcb::SimpleEventHandler {
public:
    OccupancyProducer(openlcb::Node   *node,
                      openlcb::EventId occupiedId,
                      openlcb::EventId clearId)
        : node_(node),
          occupiedId_(occupiedId),
          clearId_(clearId),
          state_(false)
    {}

    // Called from the ADC task when occupancy changes
    void sendOccupancy(bool occupied)
    {
        state_         = occupied;
        openlcb::EventId id = occupied ? occupiedId_ : clearId_;

        openlcb::event_write_helper<2>()->WriteAsync(
            node_,
            openlcb::Defs::MTI_EVENT_REPORT,
            openlcb::WriteHelper::global(),
            openlcb::eventid_to_buffer(id),
            &openlcb::g_empty_notifiable);
    }

    // Register both produced event IDs with the event registry
    void registerProducers()
    {
        openlcb::EventRegistry::instance()->register_handler(
            openlcb::EventRegistryEntry(this, occupiedId_), 0);
        openlcb::EventRegistry::instance()->register_handler(
            openlcb::EventRegistryEntry(this, clearId_), 0);
    }

    // Respond to producer-identify queries
    void handle_identify_producer(
            const openlcb::EventRegistryEntry &entry,
            openlcb::EventReport              *,
            BarrierNotifiable                 *done) override
    {
        bool isOccupied = (entry.event == occupiedId_);
        openlcb::Defs::MTI mti;
        if (isOccupied) {
            mti = state_ ? openlcb::Defs::MTI_PRODUCER_IDENTIFIED_VALID
                         : openlcb::Defs::MTI_PRODUCER_IDENTIFIED_INVALID;
        } else {
            mti = state_ ? openlcb::Defs::MTI_PRODUCER_IDENTIFIED_INVALID
                         : openlcb::Defs::MTI_PRODUCER_IDENTIFIED_VALID;
        }

        auto *dn = done->new_child();
        openlcb::event_write_helper<3>()->WriteAsync(
            node_, mti,
            openlcb::WriteHelper::global(),
            openlcb::eventid_to_buffer(entry.event),
            dn);
        done->notify();
    }

    void handle_identify_global(
            const openlcb::EventRegistryEntry &entry,
            openlcb::EventReport              *event,
            BarrierNotifiable                 *done) override
    {
        handle_identify_producer(entry, event, done);
    }

private:
    openlcb::Node   *node_;
    openlcb::EventId occupiedId_;
    openlcb::EventId clearId_;
    bool             state_;
};

// ---------------------------------------------------------------------------
// Globals
// ---------------------------------------------------------------------------
static MCP23018         *g_io       = nullptr;
static BlockController  *g_ctrl     = nullptr;
static OccupancyProducer *g_prod[NUM_BLOCKS] = {};

// ---------------------------------------------------------------------------
// Helpers
// ---------------------------------------------------------------------------

/// Read or write the 64-bit node ID from NVS.
static openlcb::NodeID readNodeId()
{
    nvs_handle_t h;
    openlcb::NodeID id = FEMTOLCC_DEFAULT_NODE_ID;

    if (nvs_open("femtolcc", NVS_READONLY, &h) == ESP_OK) {
        uint64_t v = 0;
        if (nvs_get_u64(h, "node_id", &v) == ESP_OK && v != 0) {
            id = static_cast<openlcb::NodeID>(v);
        }
        nvs_close(h);
    }

    ESP_LOGI(TAG, "LCC Node ID: %012llX",
             static_cast<unsigned long long>(id));
    return id;
}

/// Mount SPIFFS for persistent CDI config storage.
static void mountSpiffs()
{
    esp_vfs_spiffs_conf_t c{};
    c.base_path              = SPIFFS_MOUNT_POINT;
    c.partition_label        = nullptr;
    c.max_files              = 5;
    c.format_if_mount_failed = true;

    esp_err_t ret = esp_vfs_spiffs_register(&c);
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "SPIFFS mount failed: %s", esp_err_to_name(ret));
    } else {
        size_t tot = 0, used = 0;
        esp_spiffs_info(nullptr, &tot, &used);
        ESP_LOGI(TAG, "SPIFFS: %u/%u bytes used",
                 (unsigned)used, (unsigned)tot);
    }
}

/// Open (or create) the CDI config file.  Ensures the file is large enough
/// for the full FemtoLCCConfig layout and writes default event IDs on first
/// creation.
/// Helper: seek + write at an absolute offset in the config file.
static void cfgPwrite(long offset, const void *buf, size_t len)
{
    lseek(configFd, offset, SEEK_SET);
    write(configFd, buf, len);
}

/// Helper: seek + read from an absolute offset in the config file.
static void cfgPread(long offset, void *buf, size_t len)
{
    lseek(configFd, offset, SEEK_SET);
    read(configFd, buf, len);
}

static void openConfigFile(openlcb::NodeID nodeId)
{
    // Total config space size: same as FEMTOLCC_CONFIG_SIZE (from NodeConfig.h)
    static constexpr size_t CONFIG_SIZE = FEMTOLCC_CONFIG_SIZE;

    configFd = open(CDI_CONFIG_FILE, O_RDWR | O_CREAT, 0600);
    if (configFd < 0) {
        ESP_LOGE(TAG, "Cannot open config file %s", CDI_CONFIG_FILE);
        return;
    }

    struct stat st{};
    fstat(configFd, &st);
    const bool isNew = (st.st_size < static_cast<off_t>(CONFIG_SIZE));

    if (isNew) {
        // Expand to full size by writing zeros to the last byte
        uint8_t zero = 0;
        lseek(configFd, static_cast<off_t>(CONFIG_SIZE) - 1, SEEK_SET);
        write(configFd, &zero, 1);

        // Write default event IDs derived from the node ID.
        // Convention: (nodeId << 8) | (blockIdx << 4) | actionIdx
        ESP_LOGI(TAG, "Writing default event IDs to config file");

        for (int b = 0; b < NUM_BLOCKS; ++b) {
            for (int a = 0; a < 11; ++a) {
                openlcb::EventId id =
                    (static_cast<openlcb::EventId>(nodeId) << 8u) |
                    (static_cast<openlcb::EventId>(b)      << 4u) |
                    static_cast<openlcb::EventId>(a);

                // Big-endian 8-byte write
                uint8_t buf[8];
                openlcb::EventId tmp = id;
                for (int byte = 7; byte >= 0; --byte) {
                    buf[byte] = static_cast<uint8_t>(tmp & 0xFFu);
                    tmp >>= 8u;
                }

                // Offset: 128 (userinfo) + block * 11 * 8 + action * 8
                long offset = 128L + (b * 11 + a) * 8;
                cfgPwrite(offset, buf, 8);
            }
        }

        // Write default hostname
        static constexpr long HOSTNAME_OFFSET =
            128L + NUM_BLOCKS * 11 * 8 + 64 + 64;
        cfgPwrite(HOSTNAME_OFFSET, WIFI_DEFAULT_HOSTNAME,
                  strlen(WIFI_DEFAULT_HOSTNAME) + 1);
    }

    ESP_LOGI(TAG, "Config file open (fd=%d, size=%lld)",
             configFd, static_cast<long long>(isNew ? CONFIG_SIZE : st.st_size));
}

/// Read the 11 event IDs for one block from the CDI config file.
/// Order: DCC, DC, fwd, rev, s0, s25, s50, s75, s100, occupied, clear
static void readBlockEventIds(int blockIdx, openlcb::EventId ids[11])
{
    if (configFd < 0) {
        ESP_LOGW(TAG, "Config file not open – using zero event IDs");
        memset(ids, 0, 11 * sizeof(openlcb::EventId));
        return;
    }
    for (int a = 0; a < 11; ++a) {
        long offset = 128L + (blockIdx * 11 + a) * 8;
        uint8_t buf[8] = {};
        cfgPread(offset, buf, 8);
        openlcb::EventId id = 0;
        for (int byte = 0; byte < 8; ++byte) {
            id = (id << 8u) | buf[byte];
        }
        ids[a] = id;
    }
}

/// Read WiFi credentials from the CDI config file.
static void readWifiCredentials(char ssid[64], char pass[64], char host[32])
{
    strncpy(ssid, WIFI_DEFAULT_SSID,      63);
    strncpy(pass, WIFI_DEFAULT_PASSWORD,  63);
    strncpy(host, WIFI_DEFAULT_HOSTNAME,  31);
    ssid[63] = pass[63] = host[31] = '\0';

    if (configFd < 0) return;

    static constexpr long WIFI_BASE = 128L + NUM_BLOCKS * 11 * 8;
    cfgPread(WIFI_BASE,       ssid, 63);
    cfgPread(WIFI_BASE + 64,  pass, 63);
    cfgPread(WIFI_BASE + 128, host, 31);

    ssid[63] = pass[63] = host[31] = '\0';
}

// ---------------------------------------------------------------------------
// app_main
// ---------------------------------------------------------------------------
extern "C" void app_main()
{
    ESP_LOGI(TAG, "FemtoLCC booting…");

    // -----------------------------------------------------------------------
    // 1. NVS (required by WiFi and our node-ID storage)
    // -----------------------------------------------------------------------
    esp_err_t ret = nvs_flash_init();
    if (ret == ESP_ERR_NVS_NO_FREE_PAGES ||
        ret == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        nvs_flash_erase();
        nvs_flash_init();
    }

    // -----------------------------------------------------------------------
    // 2. TCP/IP stack (required even if WiFi is disabled – for future use)
    // -----------------------------------------------------------------------
    esp_netif_init();
    esp_event_loop_create_default();

    // -----------------------------------------------------------------------
    // 3. SPIFFS
    // -----------------------------------------------------------------------
    mountSpiffs();

    // -----------------------------------------------------------------------
    // 4. Read node ID → open config file
    // -----------------------------------------------------------------------
    openlcb::NodeID nodeId = readNodeId();
    openConfigFile(nodeId);

    // -----------------------------------------------------------------------
    // 5. I2C + MCP23018 IO expander
    // -----------------------------------------------------------------------
    g_io = new MCP23018();
    ret  = g_io->begin();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "MCP23018 init failed (%s) – IO expander unavailable",
                 esp_err_to_name(ret));
    } else {
        g_io->setLed(true);   // LED on during boot
    }

    // -----------------------------------------------------------------------
    // 6. Block controller (ADC + LEDC + GPIO)
    // -----------------------------------------------------------------------
    g_ctrl = new BlockController(g_io);
    ret    = g_ctrl->begin();
    if (ret != ESP_OK) {
        ESP_LOGE(TAG, "BlockController init failed: %s",
                 esp_err_to_name(ret));
    }

    // -----------------------------------------------------------------------
    // 7. OpenMRN LCC stack
    // -----------------------------------------------------------------------
    static openlcb::SimpleCanStack stack(nodeId);

    // Register the CDI config file as the backing store for SPACE_CONFIG.
    // This allows JMRI and other LCC tools to read/write configuration.
    if (configFd >= 0) {
        static openlcb::FileMemorySpace cfgSpace(configFd,
                                                  FEMTOLCC_CONFIG_SIZE);
        stack.memory_config_handler()->registry()->insert(
            stack.node(),
            openlcb::MemoryConfigDefs::SPACE_CONFIG,
            &cfgSpace);
    }

    // -----------------------------------------------------------------------
    // 8. CAN bus via TWAI (125 kbps, LCC standard)
    // -----------------------------------------------------------------------
    static Esp32HardwareTwai twai(GPIO_CANTX, GPIO_CANRX);
    twai.hw_init();
    stack.add_can_port_select("/dev/twai/twai0");

    // -----------------------------------------------------------------------
    // 9. WiFi / GridConnect TCP (optional)
    // -----------------------------------------------------------------------
    char wifiSsid[64]{}, wifiPass[64]{}, wifiHost[32]{};
    readWifiCredentials(wifiSsid, wifiPass, wifiHost);

    static Esp32WiFiManager *wifiMgr = nullptr;
    if (strlen(wifiSsid) > 0) {
        ESP_LOGI(TAG, "Starting WiFi manager (SSID: %s, host: %s)",
                 wifiSsid, wifiHost);
        // Esp32WiFiManager initialises WiFi, connects, and starts a
        // GridConnect hub on TCP port 12021 (LCC standard).
        // NOTE: If your OpenMRN version requires a WiFiConfiguration CDI
        //       argument, pass cfg.seg().wifi() as the 4th parameter.
        wifiMgr = new Esp32WiFiManager(
            wifiSsid, wifiPass, &stack, wifiHost);
    } else {
        ESP_LOGI(TAG, "WiFi SSID not configured – CAN bus only");
    }

    // -----------------------------------------------------------------------
    // 10. Load per-block event IDs and register handlers
    // -----------------------------------------------------------------------
    openlcb::Node *node = stack.node();

    static constexpr BlockCommandConsumer::Action ACTIONS[9] = {
        BlockCommandConsumer::Action::DCC,
        BlockCommandConsumer::Action::DC,
        BlockCommandConsumer::Action::Forward,
        BlockCommandConsumer::Action::Reverse,
        BlockCommandConsumer::Action::Speed0,
        BlockCommandConsumer::Action::Speed25,
        BlockCommandConsumer::Action::Speed50,
        BlockCommandConsumer::Action::Speed75,
        BlockCommandConsumer::Action::Speed100,
    };

    for (int b = 0; b < NUM_BLOCKS; ++b) {
        openlcb::EventId ids[11] = {};
        readBlockEventIds(b, ids);

        ESP_LOGI(TAG,
                 "Block %c: DCC=%016llX DC=%016llX fwd=%016llX rev=%016llX "
                 "s0=%016llX s25=%016llX s50=%016llX s75=%016llX s100=%016llX "
                 "occ=%016llX clr=%016llX",
                 'A' + b,
                 (unsigned long long)ids[0], (unsigned long long)ids[1],
                 (unsigned long long)ids[2], (unsigned long long)ids[3],
                 (unsigned long long)ids[4], (unsigned long long)ids[5],
                 (unsigned long long)ids[6], (unsigned long long)ids[7],
                 (unsigned long long)ids[8],
                 (unsigned long long)ids[9], (unsigned long long)ids[10]);

        // Consumer handlers for the 9 command events
        for (int a = 0; a < 9; ++a) {
            auto *handler = new BlockCommandConsumer(
                node, g_ctrl, b, ids[a], ACTIONS[a]);
            openlcb::EventRegistry::instance()->register_handler(
                openlcb::EventRegistryEntry(handler, ids[a]), 0);
        }

        // Occupancy producer (registers both occupied + clear event IDs)
        g_prod[b] = new OccupancyProducer(node, ids[9], ids[10]);
        g_prod[b]->registerProducers();
    }

    // -----------------------------------------------------------------------
    // 11. Occupancy callback (called from ADC polling task context)
    // -----------------------------------------------------------------------
    g_ctrl->setOccupancyCallback([node](int blockIdx, bool occupied) {
        if (g_prod[blockIdx]) {
            g_prod[blockIdx]->sendOccupancy(occupied);
        }
    });

    // -----------------------------------------------------------------------
    // 12. Start the ADC occupancy polling task
    // -----------------------------------------------------------------------
    g_ctrl->startOccupancyTask();

    // -----------------------------------------------------------------------
    // 13. LED off – ready
    // -----------------------------------------------------------------------
    if (g_io) {
        g_io->setLed(false);
    }

    ESP_LOGI(TAG, "LCC stack ready – node ID %012llX",
             static_cast<unsigned long long>(nodeId));

    // -----------------------------------------------------------------------
    // 14. Run the OpenMRN executor (does not return)
    // -----------------------------------------------------------------------
    stack.loop_executor();
}
