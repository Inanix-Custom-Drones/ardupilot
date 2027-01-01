/*
  encrypted MAVLink link over a LoRa radio (Semtech SX127x or SX126x)
  connected to the flight controller by SPI

  The link appears to ArduPilot as one more serial port running MAVLink2.
  Everything that ArduPilot sends on this port is filtered, packed into
  radio frames, encrypted and broadcast. Everything that is received is
  authenticated, decrypted and handed over to ArduPilot. See
  AP_LoRa_Frame.h for the format of the radio frames.

  The radio is half-duplex. The vehicle sets the pace: it leaves a silent
  window after each of its frames for the ground to answer, and never
  starts to transmit while it is receiving something.
 */
#pragma once

#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/RingBuffer.h>
#include <AP_Param/AP_Param.h>
#include <AP_SerialManager/AP_SerialManager.h>

#include "AP_LoRa_Backend.h"
#include "AP_LoRa_Frame.h"
#include "AP_LoRa_Queue.h"

#if !AP_SERIALMANAGER_REGISTER_ENABLED
#error "AP_LoRa needs AP_SERIALMANAGER_REGISTER_ENABLED"
#endif

class AP_LoRa {
public:
    AP_LoRa();

    CLASS_NO_COPY(AP_LoRa);

    static AP_LoRa *get_singleton() { return singleton; }

    // declare the serial port and start the radio thread. Must be called
    // before the MAVLink channels are created
    void init();

    // to be called at 10Hz from the main thread
    void update();

    // true if this path designates the file holding the encryption key
    static bool is_key_file(const char *path);

    // returns false and fills in the reason if the link is enabled but not working
    bool pre_arm_check(char *reason, size_t reason_len) const;

    static const struct AP_Param::GroupInfo var_info[];

private:
    static AP_LoRa *singleton;

    enum class Type : uint8_t {
        NONE   = 0,
        SX127X = 1,
        SX1262 = 2,
        SX1261 = 3,
    };

    enum class Option : uint8_t {
        RADIO_STATUS   = 1U<<0,     // report the link quality to ArduPilot as a telemetry radio does
        PARAM_DOWNLOAD = 1U<<1,     // allow the ground station to download all the parameters
    };

    AP_Enum<Type> type;
    AP_Float freq_mhz;
    AP_Int8 spreading_factor;
    AP_Int16 bandwidth_khz;
    AP_Int8 coding_rate;
    AP_Int8 power_dbm;
    AP_Float rate_hz;
    AP_Int32 tx_mask;
    AP_Int8 duty_pct;
    AP_Int8 options;

    bool option_enabled(Option option) const { return (options & uint8_t(option)) != 0; }

    // the MAVLink serial port seen by ArduPilot
    class Port : public AP_SerialManager::RegisteredPort {
    public:
        // hand over a received MAVLink frame to ArduPilot
        bool deliver(const uint8_t *frame, uint16_t len);

        bool in_use;                    // a MAVLink channel has been attached
        uint32_t bytes_per_second;      // estimated capacity of the link

    private:
        bool is_initialized() override { return true; }
        bool tx_pending() override { return false; }
        uint32_t bw_in_bytes_per_second() const override { return bytes_per_second; }
        enum flow_control get_flow_control(void) override { return FLOW_CONTROL_ENABLE; }
        uint32_t txspace() override;
        void _begin(uint32_t b, uint16_t rxS, uint16_t txS) override;
        size_t _write(const uint8_t *buffer, size_t size) override;
        ssize_t _read(uint8_t *buffer, uint16_t count) override;
        uint32_t _available() override;
        void _end() override {}
        void _flush() override {}
        bool _discard_input() override;

        LoRaFrame::MavlinkSplitter splitter;
        HAL_Semaphore sem;
        ByteBuffer *readbuffer;
    };

    enum class State : uint8_t {
        STARTING,
        BAD_SETTINGS,
        NO_SPI_DEVICE,
        NO_KEY,
        BAD_KEY,
        NO_RANDOM,
        NO_RADIO,
        OSCILLATOR_ERROR,
        RUNNING,
    };

    // everything below is only allocated if the link is enabled
    struct Link {
        Port port;
        AP_LoRa_Queue queue;
        State state;

        AP_HAL::OwnPtr<AP_HAL::SPIDevice> dev;
        AP_LoRa_Backend *radio;
        AP_LoRa_Backend::Settings settings;
        AP_LoRa_Backend::Packet packet;

        uint8_t key[LoRaFrame::KEY_LEN];
        LoRaFrame::Session session;     // drawn at each boot
        uint32_t counter;               // of the last frame sent
        LoRaFrame::ReplayFilter replay;
        LoRaFrame::AirtimeBudget budget;

        AP_LoRa_Queue::Batch batch;
        uint8_t payload[LoRaFrame::MAX_PAYLOAD];
        uint8_t frame[LoRaFrame::MAX_FRAME];
        uint8_t max_frame_len;
        uint8_t max_frame_len_duty;     // duty cycle for which it was computed
        uint8_t mavlink_seq;

        bool transmitting;
        uint32_t tx_start_ms;
        uint32_t tx_timeout_ms;
        uint32_t last_tx_ms;            // end of the last transmission
        uint32_t quiet_since_ms;        // when the current silent window started
        uint32_t quiet_ms;              // and how long it lasts
        uint32_t busy_since_ms;         // 0: nothing is being received
        uint32_t last_cycle_ms;
        uint32_t last_check_ms;

        // quality of the link
        bool ground_heard;
        uint32_t last_rx_ms;
        int16_t rssi_dbm;
        float snr_db;
        uint8_t remote_rssi;            // as reported by the ground, see encode_rssi()

        struct {
            uint32_t tx_frames;
            uint32_t rx_frames;
            uint32_t rx_damaged;        // CRC error
            uint32_t rx_rejected;       // not authentic, or not for us
            uint32_t rx_replayed;
            uint32_t rx_overflow;       // MAVLink frames lost, ArduPilot is too slow to read them
            uint32_t radio_restarts;
            uint32_t airtime_ms;
        } stats;
    };
    Link *link;

    // radio thread
    void thread_main();
    bool check_settings();
    bool start_radio();
    bool create_radio();
    State load_key();
    bool new_session();
    void set_state(State state);
    void run_link(uint32_t now_ms);
    void handle_packet(uint32_t now_ms);
    void consider_transmitting(uint32_t now_ms);
    void transmit_batch(uint32_t now_ms, uint32_t airtime_us);
    void renumber_messages(uint8_t *msgs, uint16_t len);
    uint8_t get_max_frame_len();
    uint32_t cycle_ms() const;
    static const char *state_text(State state);

    // main thread
    uint32_t first_update_ms;
    uint32_t last_log_ms;
    struct {
        bool done;
        int32_t mask;
        float rate;
        uint32_t bytes_per_second;
    } applied;
    bool link_up;
    void apply_message_intervals();
    void report_link_changes();
    void send_radio_status();
    void log_link();
};

namespace AP {
    AP_LoRa *lora();
};

#endif // AP_LORA_ENABLED
