#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include "AP_LoRa.h"
#include "AP_LoRa_SX126x.h"
#include "AP_LoRa_SX127x.h"

#include <AP_BoardConfig/AP_BoardConfig.h>
#include <AP_CheckFirmware/monocypher.h>
#include <AP_Filesystem/AP_Filesystem.h>
#include <AP_Logger/AP_Logger.h>
#include <AP_Math/AP_Math.h>
#include <GCS_MAVLink/GCS.h>
#include <GCS_MAVLink/include/mavlink/v2.0/checksum.h>

extern const AP_HAL::HAL& hal;

const AP_Param::GroupInfo AP_LoRa::var_info[] = {
    // @Param: TYPE
    // @DisplayName: LoRa radio type
    // @Description: Type of the LoRa radio connected to the flight controller over SPI. This enables a long range encrypted MAVLink link. The 256 bit encryption key is read from the file APM/lora.key of the SD card, as 64 hexadecimal digits. Nothing is ever transmitted without a key.
    // @Values: 0:Disabled,1:SX1276/SX1277/SX1278/SX1279,2:SX1262/SX1268/LLCC68,3:SX1261
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO_FLAGS("TYPE", 1, AP_LoRa, type, uint8_t(Type::NONE), AP_PARAM_FLAG_ENABLE),

    // @Param: FREQ
    // @DisplayName: LoRa radio frequency
    // @Description: Carrier frequency in MHz. It must be the same on both ends, be supported by the radio module and its antenna, and comply with local regulations.
    // @Range: 137 1020
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("FREQ", 2, AP_LoRa, freq_mhz, 434.4f),

    // @Param: SF
    // @DisplayName: LoRa spreading factor
    // @Description: Each step up gives about 2.5dB of additional link budget, but nearly halves the data rate. It must be the same on both ends.
    // @Range: 7 12
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("SF", 3, AP_LoRa, spreading_factor, 8),

    // @Param: BW
    // @DisplayName: LoRa bandwidth
    // @Description: Halving the bandwidth gives 3dB of additional link budget and halves the data rate. 62.5kHz requires radios with a TCXO on both ends. It must be the same on both ends.
    // @Units: kHz
    // @Values: 62:62.5kHz,125:125kHz,250:250kHz,500:500kHz
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("BW", 4, AP_LoRa, bandwidth_khz, 250),

    // @Param: CR
    // @DisplayName: LoRa coding rate
    // @Description: Amount of forward error correction. Higher values resist better to interference but reduce the data rate. The receiver adapts by itself.
    // @Values: 5:4/5,6:4/6,7:4/7,8:4/8
    // @RebootRequired: True
    // @User: Advanced
    AP_GROUPINFO("CR", 5, AP_LoRa, coding_rate, 5),

    // @Param: PWR
    // @DisplayName: LoRa transmit power
    // @Description: Output power of the radio chip in dBm, limited to what it supports: 2 to 20 for the SX127x, -9 to 22 for the SX1262, -17 to 14 for the SX1261. An amplifier on the module comes in addition.
    // @Range: -17 22
    // @RebootRequired: True
    // @User: Standard
    AP_GROUPINFO("PWR", 6, AP_LoRa, power_dbm, 10),

    // @Param: RATE
    // @DisplayName: LoRa telemetry rate
    // @Description: Number of times per second that each message selected by LORA_TX_MASK is refreshed. The actual rate is lower if the link is too slow or if LORA_DUTY does not allow it. Replies and texts are sent without waiting.
    // @Units: Hz
    // @Range: 0.02 10
    // @User: Standard
    AP_GROUPINFO("RATE", 7, AP_LoRa, rate_hz, 1),

    // @Param: TX_MASK
    // @DisplayName: LoRa message selection
    // @Description: MAVLink messages sent to the ground. Everything else is filtered out. Bit 7 also covers MISSION_ITEM_REACHED, bit 10 GPS_GLOBAL_ORIGIN and bit 12 VIBRATION.
    // @Bitmask: 0:HEARTBEAT,1:SYS_STATUS,2:GPS_RAW_INT,3:GLOBAL_POSITION_INT,4:ATTITUDE,5:VFR_HUD,6:BATTERY_STATUS,7:MISSION_CURRENT,8:NAV_CONTROLLER_OUTPUT,9:RC_CHANNELS,10:HOME_POSITION,11:EXTENDED_SYS_STATE,12:EKF_STATUS_REPORT,13:WIND,14:SYSTEM_TIME,15:HIGH_LATENCY2,16:STATUSTEXT,17:COMMAND_ACK,18:PARAM_VALUE,19:Mission transfer,20:AUTOPILOT_VERSION,21:FENCE_STATUS,22:RANGEFINDER,23:All other messages
    // @User: Standard
    AP_GROUPINFO("TX_MASK", 8, AP_LoRa, tx_mask, AP_LoRa_Queue::DEFAULT_MASK),

    // @Param: DUTY
    // @DisplayName: LoRa maximum duty cycle
    // @Description: Maximum proportion of the time spent transmitting, over any period of one hour. Many license-free bands limit it, to 10% in the European 433MHz band for instance. 100 disables the limit.
    // @Units: %
    // @Range: 1 100
    // @User: Standard
    AP_GROUPINFO("DUTY", 9, AP_LoRa, duty_pct, 10),

    // @Param: OPTIONS
    // @DisplayName: LoRa options
    // @Description: Report link quality gives the signal strength to ArduPilot as a telemetry radio does, for RSSI_TYPE=5 and the RAD log message. Do not use it if there is also another telemetry radio. Allow parameter download lets the ground station fetch all the parameters at once, which uses the whole link for several minutes.
    // @Bitmask: 0:Report link quality,1:Allow parameter download
    // @User: Advanced
    AP_GROUPINFO("OPTIONS", 10, AP_LoRa, options, 0),

    AP_GROUPEND
};

AP_LoRa *AP_LoRa::singleton;

AP_LoRa::AP_LoRa()
{
    AP_Param::setup_object_defaults(this, var_info);
    singleton = this;
}

/*
  the port that ArduPilot sees
 */

void AP_LoRa::Port::_begin(uint32_t b, uint16_t rxS, uint16_t txS)
{
    WITH_SEMAPHORE(sem);
    if (readbuffer == nullptr) {
        readbuffer = NEW_NOTHROW ByteBuffer(1024);
    }
    in_use = readbuffer != nullptr;
}

uint32_t AP_LoRa::Port::txspace()
{
    return singleton->link->queue.space();
}

/*
  called with the lock of the MAVLink channel held. ArduPilot writes a
  message in several pieces
 */
size_t AP_LoRa::Port::_write(const uint8_t *buffer, size_t size)
{
    for (size_t i=0; i<size; i++) {
        if (!splitter.push(buffer[i])) {
            continue;
        }
        // do not relay the traffic of other systems and components: it
        // would use the little bandwidth that the vehicle has
        if (LoRaFrame::mavlink_sysid(splitter.frame()) == mavlink_system.sysid &&
            LoRaFrame::mavlink_compid(splitter.frame()) == mavlink_system.compid) {
            singleton->link->queue.push(splitter.frame(), splitter.length(), singleton->tx_mask);
        }
    }
    // what is filtered out is not an error for the caller
    return size;
}

ssize_t AP_LoRa::Port::_read(uint8_t *buffer, uint16_t count)
{
    WITH_SEMAPHORE(sem);
    return readbuffer != nullptr ? readbuffer->read(buffer, count) : -1;
}

uint32_t AP_LoRa::Port::_available()
{
    WITH_SEMAPHORE(sem);
    return readbuffer != nullptr ? readbuffer->available() : 0;
}

bool AP_LoRa::Port::_discard_input()
{
    WITH_SEMAPHORE(sem);
    if (readbuffer != nullptr) {
        readbuffer->clear();
    }
    return true;
}

bool AP_LoRa::Port::deliver(const uint8_t *frame, uint16_t len)
{
    WITH_SEMAPHORE(sem);
    if (readbuffer == nullptr || readbuffer->space() < len) {
        return false;
    }
    return readbuffer->write(frame, len) == len;
}

void AP_LoRa::init()
{
    if (type == Type::NONE || link != nullptr) {
        return;
    }
    link = NEW_NOTHROW Link();
    if (link == nullptr || !link->queue.allocated()) {
        AP_BoardConfig::allocation_error("LoRa");
        return;
    }
    link->port.bytes_per_second = 100;
    link->port.state.idx = AP_LORA_SERIAL_PORT_ID;
    link->port.state.protocol.set(AP_SerialManager::SerialProtocol_MAVLink2);
    AP::serialmanager().register_port(&link->port);

    if (!hal.scheduler->thread_create(FUNCTOR_BIND_MEMBER(&AP_LoRa::thread_main, void),
                                      "LoRa", 4096, AP_HAL::Scheduler::PRIORITY_IO, 0)) {
        AP_BoardConfig::allocation_error("LoRa thread");
    }
}

/*
  radio thread
 */

void AP_LoRa::thread_main()
{
    // the SD card is needed to read the key
    while (!hal.scheduler->is_system_initialized()) {
        hal.scheduler->delay(100);
    }
    while (true) {
        if (link->state != State::RUNNING && !start_radio()) {
            // try again: the key or the parameters may be corrected without a reboot
            hal.scheduler->delay(2000);
            continue;
        }
        hal.scheduler->delay_microseconds(2000);
        run_link(AP_HAL::millis());
    }
}

const char *AP_LoRa::state_text(State state)
{
    switch (state) {
    case State::STARTING:
        return "starting";
    case State::BAD_SETTINGS:
        return "invalid LORA_ parameters";
    case State::NO_SPI_DEVICE:
        return "no SPI device in hwdef";
    case State::NO_KEY:
        return "no key file";
    case State::BAD_KEY:
        return "invalid key file";
    case State::NO_RANDOM:
        return "no hardware random generator";
    case State::NO_RADIO:
        return "radio not responding";
    case State::OSCILLATOR_ERROR:
        return "oscillator error, check TCXO";
    case State::RUNNING:
        return "running";
    }
    return "";
}

void AP_LoRa::set_state(State state)
{
    if (state == link->state) {
        return;
    }
    link->state = state;
    if (state == State::RUNNING) {
        GCS_SEND_TEXT(MAV_SEVERITY_INFO, "LoRa: %.3fMHz SF%u BW%u",
                      link->settings.freq_hz * 1.0e-6,
                      unsigned(link->settings.sf),
                      unsigned(link->settings.bw_hz / 1000));
    } else {
        GCS_SEND_TEXT(MAV_SEVERITY_ERROR, "LoRa: %s", state_text(state));
    }
}

bool AP_LoRa::check_settings()
{
    auto &s = link->settings;
    const bool is_sx127x = type == Type::SX127X;
    if (!is_sx127x && type != Type::SX1262 && type != Type::SX1261) {
        return false;
    }
    if (freq_mhz < (is_sx127x ? 137 : 150) || freq_mhz > (is_sx127x ? 1020 : 960)) {
        return false;
    }
    switch (bandwidth_khz) {
    case 62:
        s.bw_hz = 62500;
        break;
    case 125:
    case 250:
    case 500:
        s.bw_hz = bandwidth_khz * 1000U;
        break;
    default:
        return false;
    }
    if (spreading_factor < 7 || spreading_factor > 12 || coding_rate < 5 || coding_rate > 8) {
        return false;
    }
    // the parameter is a float: round to the nearest kHz
    s.freq_hz = uint32_t(freq_mhz * 1000 + 0.5f) * 1000U;
    s.sf = spreading_factor;
    s.cr = coding_rate;
    s.power_dbm = power_dbm;
    return get_max_frame_len() != 0;
}

/*
  the key is never stored in a parameter: parameters can be read by any
  ground station and are copied in every log file
 */
AP_LoRa::State AP_LoRa::load_key()
{
    static const char * const paths[] { AP_LORA_KEY_FILE, AP_LORA_KEY_FILE_ROMFS };
    for (const char *path : paths) {
        const int fd = AP::FS().open(path, O_RDONLY);
        if (fd == -1) {
            continue;
        }
        char text[128];
        const int32_t len = AP::FS().read(fd, text, sizeof(text));
        AP::FS().close(fd);
        const bool ok = len > 0 && LoRaFrame::parse_key(text, len, link->key);
        crypto_wipe(text, sizeof(text));
        return ok ? State::RUNNING : State::BAD_KEY;
    }
    return State::NO_KEY;
}

/*
  the name may come in different forms: FAT ignores the case, as well as
  dots and spaces at the end. Being too strict does not hurt
 */
bool AP_LoRa::is_key_file(const char *path)
{
    static const char key_file[] = AP_LORA_KEY_FILE;
    const char *name = strrchr(key_file, '/');
    name = name != nullptr ? name + 1 : key_file;
    const size_t len = strlen(name);
    for (const char *p = path; *p != 0; p++) {
        if (strncasecmp(p, name, len) == 0) {
            return true;
        }
    }
    return false;
}

/*
  the session makes sure that no nonce is ever used twice with the same
  key: it must be different at each boot, for sure. Without a hardware
  random generator, which all the STM32H7 have, the link is not started
 */
bool AP_LoRa::new_session()
{
    uint8_t entropy[32];
#if CONFIG_HAL_BOARD == HAL_BOARD_CHIBIOS
    const bool ok = hal.util->get_true_random_vals(entropy, sizeof(entropy), 100000);
#else
    const bool ok = hal.util->get_random_vals(entropy, sizeof(entropy));
#endif
    if (!ok) {
        return false;
    }
    LoRaFrame::make_session(link->key, entropy, sizeof(entropy), link->session);
    link->counter = 0;
    return true;
}

bool AP_LoRa::start_radio()
{
    auto &l = *link;
    if (l.radio == nullptr && !create_radio()) {
        return false;
    }
    l.transmitting = false;
    switch (l.radio->init()) {
    case AP_LoRa_Backend::Status::OK:
        set_state(State::RUNNING);
        return true;
    case AP_LoRa_Backend::Status::NOT_FOUND:
        set_state(State::NO_RADIO);
        break;
    case AP_LoRa_Backend::Status::OSCILLATOR_ERROR:
        set_state(State::OSCILLATOR_ERROR);
        break;
    }
    return false;
}

/*
  gather everything that is needed to use the radio. This is only done
  once: from there on, the settings do not change until the next reboot
 */
bool AP_LoRa::create_radio()
{
    auto &l = *link;
    if (!check_settings()) {
        set_state(State::BAD_SETTINGS);
        return false;
    }
    if (!l.dev) {
        l.dev = hal.spi->get_device(AP_LORA_SPI_NAME);
        if (!l.dev) {
            set_state(State::NO_SPI_DEVICE);
            return false;
        }
        l.dev->set_speed(AP_HAL::Device::SPEED_HIGH);
    }
    const State key_state = load_key();
    if (key_state != State::RUNNING) {
        set_state(key_state);
        return false;
    }
    if (!new_session()) {
        set_state(State::NO_RANDOM);
        return false;
    }

    if (type == Type::SX127X) {
        l.radio = NEW_NOTHROW AP_LoRa_SX127x(*l.dev, l.settings);
    } else {
        l.radio = NEW_NOTHROW AP_LoRa_SX126x(*l.dev, l.settings, type == Type::SX1261);
    }
    return l.radio != nullptr;
}

/*
  the duty cycle can be changed in flight
 */
uint8_t AP_LoRa::get_max_frame_len()
{
    auto &l = *link;
    const uint8_t duty = constrain_int16(duty_pct, 1, 100);
    if (l.max_frame_len == 0 || duty != l.max_frame_len_duty) {
        const auto &s = l.settings;
        l.max_frame_len = LoRaFrame::max_frame_len(s.sf, s.bw_hz, s.cr, duty);
        l.max_frame_len_duty = duty;
        const uint32_t frame_ms = LoRaFrame::airtime_us(s.sf, s.bw_hz, s.cr, LoRaFrame::MAX_FRAME) / 1000 +
                                  LoRaFrame::reply_window_ms(s.sf, s.bw_hz);
        l.port.bytes_per_second = MAX(LoRaFrame::MAX_PAYLOAD * 10U * duty / frame_ms, 1U);
    }
    return l.max_frame_len;
}

uint32_t AP_LoRa::cycle_ms() const
{
    return 1000 / constrain_float(rate_hz, 0.02, 10);
}

void AP_LoRa::run_link(uint32_t now_ms)
{
    auto &l = *link;
    l.budget.set_duty_pct(constrain_int16(duty_pct, 1, 100));
    l.budget.update(now_ms);

    const auto event = l.radio->poll(l.packet);
    switch (event) {
    case AP_LoRa_Backend::Event::NONE:
        break;
    case AP_LoRa_Backend::Event::TX_DONE:
        l.transmitting = false;
        l.last_tx_ms = now_ms;
        // it is the turn of the ground to talk
        l.quiet_since_ms = now_ms;
        l.quiet_ms = LoRaFrame::reply_window_ms(l.settings.sf, l.settings.bw_hz);
        break;
    case AP_LoRa_Backend::Event::RX_DONE:
    case AP_LoRa_Backend::Event::RX_ERROR:
        if (event == AP_LoRa_Backend::Event::RX_DONE) {
            handle_packet(now_ms);
        } else {
            l.stats.rx_damaged++;
        }
        // the ground needs a moment to go back to receive mode
        l.quiet_since_ms = now_ms;
        l.quiet_ms = LoRaFrame::TURNAROUND_MS;
        break;
    }

    bool failed = false;
    if (l.transmitting) {
        failed = now_ms - l.tx_start_ms > l.tx_timeout_ms;
    } else if (now_ms - l.last_check_ms > 1000) {
        l.last_check_ms = now_ms;
        failed = !l.radio->receiving() && !l.radio->check_alive();
    }
    if (failed) {
        l.stats.radio_restarts++;
        start_radio();
        return;
    }

    if (!l.transmitting) {
        consider_transmitting(now_ms);
    }
}

/*
  messages from the ground that would only hurt the link
 */
static bool refused_from_ground(uint32_t msgid, bool allow_param_download)
{
    switch (msgid) {
    case MAVLINK_MSG_ID_REQUEST_DATA_STREAM:
        // the rates are set by LORA_RATE
    case MAVLINK_MSG_ID_FILE_TRANSFER_PROTOCOL:
    case MAVLINK_MSG_ID_LOG_REQUEST_LIST:
    case MAVLINK_MSG_ID_LOG_REQUEST_DATA:
        // the answers cannot be sent
        return true;
    case MAVLINK_MSG_ID_PARAM_REQUEST_LIST:
        return !allow_param_download;
    }
    return false;
}

void AP_LoRa::handle_packet(uint32_t now_ms)
{
    auto &l = *link;
    LoRaFrame::Session sender;
    uint32_t counter;
    const int16_t len = LoRaFrame::open(l.key, LoRaFrame::Direction::UPLINK, l.session,
                                        l.packet.data, l.packet.len,
                                        l.payload, sender, counter);
    if (len < 1) {
        l.stats.rx_rejected++;
        return;
    }
    if (!l.replay.accept(sender, counter)) {
        l.stats.rx_replayed++;
        return;
    }

    l.stats.rx_frames++;
    l.rssi_dbm = l.packet.rssi_dbm;
    l.snr_db = l.packet.snr_db;
    l.remote_rssi = l.payload[0];
    l.last_rx_ms = now_ms;
    l.ground_heard = true;

    uint16_t offset = 1;
    while (offset < len) {
        const uint8_t *msg = &l.payload[offset];
        const uint16_t msg_len = LoRaFrame::mavlink_length(msg, len - offset);
        if (msg_len == 0) {
            break;
        }
        offset += msg_len;
        if (refused_from_ground(LoRaFrame::mavlink_msgid(msg), option_enabled(Option::PARAM_DOWNLOAD))) {
            continue;
        }
        if (!l.port.deliver(msg, msg_len)) {
            l.stats.rx_overflow++;
        }
    }
}

void AP_LoRa::consider_transmitting(uint32_t now_ms)
{
    auto &l = *link;
    const auto &s = l.settings;

    const uint32_t period_ms = cycle_ms();
    if (now_ms - l.last_cycle_ms >= period_ms) {
        l.last_cycle_ms = now_ms;
        l.queue.start_cycle(tx_mask);
    }

    // do not talk over somebody else. No frame can last longer than the
    // limit used here: beyond that it is interference, which must not
    // reduce the vehicle to silence
    if (l.radio->receiving()) {
        if (l.busy_since_ms == 0) {
            l.busy_since_ms = MAX(now_ms, 1U);
        }
        if (now_ms - l.busy_since_ms < 50 + LoRaFrame::airtime_us(s.sf, s.bw_hz, s.cr, LoRaFrame::MAX_FRAME) / 1000) {
            return;
        }
    } else {
        l.busy_since_ms = 0;
    }
    if (now_ms - l.quiet_since_ms < l.quiet_ms) {
        return;
    }

    const uint8_t max_len = get_max_frame_len();
    if (max_len == 0) {
        // the new duty cycle is too low for these settings
        return;
    }
    const uint8_t max_payload = max_len - LoRaFrame::OVERHEAD;

    auto &batch = l.batch;
    batch.data[0] = l.ground_heard ? LoRaFrame::encode_rssi(l.rssi_dbm) : 0;
    batch.len = 1;
    l.queue.build(batch, max_payload, false);
    if (batch.len == 1 && now_ms - l.last_tx_ms < MAX(period_ms, 2000U)) {
        // nothing to send. An empty frame is still sent from time to time,
        // because the ground only talks to a vehicle that it can hear
        return;
    }
    uint32_t airtime_us = LoRaFrame::airtime_us(s.sf, s.bw_hz, s.cr, batch.len + LoRaFrame::OVERHEAD);
    if (!l.budget.allows(airtime_us, false)) {
        if (!batch.has_reply) {
            return;
        }
        // there is a reserve to send the replies alone
        batch.len = 1;
        l.queue.build(batch, max_payload, true);
        airtime_us = LoRaFrame::airtime_us(s.sf, s.bw_hz, s.cr, batch.len + LoRaFrame::OVERHEAD);
        if (!l.budget.allows(airtime_us, true)) {
            return;
        }
    }
    l.queue.commit(batch);
    transmit_batch(now_ms, airtime_us);
}

/*
  number the messages that are really sent. Otherwise the ground station
  software would count all the messages filtered out as lost, instead of
  showing the quality of the radio link
 */
void AP_LoRa::renumber_messages(uint8_t *msgs, uint16_t len)
{
    uint16_t offset = 0;
    while (offset < len) {
        uint8_t *msg = &msgs[offset];
        const uint16_t msg_len = LoRaFrame::mavlink_length(msg, len - offset);
        if (msg_len == 0) {
            break;
        }
        offset += msg_len;
        const mavlink_msg_entry_t *entry = mavlink_get_msg_entry(LoRaFrame::mavlink_msgid(msg));
        const uint8_t payload_len = LoRaFrame::mavlink_payload_len(msg);
        if (entry == nullptr || msg[0] != MAVLINK_STX || msg_len != MAVLINK_NUM_NON_PAYLOAD_BYTES + payload_len) {
            // MAVLink1 or signed message: the number cannot be changed
            continue;
        }
        msg[4] = link->mavlink_seq++;
        uint16_t crc = crc_calculate(&msg[1], MAVLINK_CORE_HEADER_LEN + payload_len);
        crc_accumulate(entry->crc_extra, &crc);
        msg[msg_len - 2] = crc & 0xFF;
        msg[msg_len - 1] = crc >> 8;
    }
}

void AP_LoRa::transmit_batch(uint32_t now_ms, uint32_t airtime_us)
{
    auto &l = *link;
    renumber_messages(&l.batch.data[1], l.batch.len - 1);
    if (l.counter >= LoRaFrame::COUNTER_MAX && !new_session()) {
        return;
    }
    // a counter value is used only once, even if the transmission fails
    l.counter++;
    const uint8_t len = LoRaFrame::seal(l.key, LoRaFrame::Direction::DOWNLINK, l.session, l.counter,
                                        l.session, l.batch.data, l.batch.len, l.frame);
    if (len == 0) {
        return;
    }
    l.budget.spend(airtime_us);
    l.transmitting = true;
    l.tx_start_ms = now_ms;
    // if this fails there is no end of transmission, and the timeout
    // restarts the radio
    l.tx_timeout_ms = l.radio->transmit(l.frame, len) ? 100 + airtime_us / 800 : 0;
    l.stats.tx_frames++;
    l.stats.airtime_ms += airtime_us / 1000;
}

/*
  main thread
 */

void AP_LoRa::update()
{
    if (link == nullptr) {
        return;
    }
    const uint32_t now_ms = AP_HAL::millis();
    if (first_update_ms == 0) {
        first_update_ms = now_ms;
    }
    // the MAVLink channel first sets the rates of its own parameters
    if (now_ms - first_update_ms > 1000) {
        apply_message_intervals();
    }
    if (now_ms - last_log_ms >= 1000) {
        last_log_ms = now_ms;
        report_link_changes();
        if (link_up && option_enabled(Option::RADIO_STATUS)) {
            send_radio_status();
        }
        log_link();
    }
}

/*
  have ArduPilot produce the selected messages without waiting for a
  request from the ground station
 */
void AP_LoRa::apply_message_intervals()
{
    if (!link->port.in_use) {
        return;
    }
    const int32_t mask = tx_mask;
    const float rate = rate_hz;
    const uint32_t bytes_per_second = link->port.bytes_per_second;
    if (applied.done && mask == applied.mask && is_equal(rate, applied.rate) &&
        bytes_per_second == applied.bytes_per_second) {
        return;
    }
    applied = { true, mask, rate, bytes_per_second };

    const uint32_t period_ms = cycle_ms();
    for (uint8_t i=0; i<AP_LoRa_Queue::num_msg_types; i++) {
        const auto &msg_type = AP_LoRa_Queue::msg_types[i];
        if (msg_type.divider == 0) {
            continue;
        }
        int32_t interval_us = -1;       // do not send
        if ((mask & (1U<<msg_type.bit)) != 0) {
            // messages sent at each cycle are produced twice as fast, so
            // that there is always a new value when the cycle starts
            const uint32_t interval_ms = msg_type.divider == 1 ? period_ms / 2 : period_ms * msg_type.divider;
            interval_us = constrain_int32(interval_ms, 50, 60000) * 1000;
        }
        gcs().set_message_interval(AP_LORA_SERIAL_PORT_ID, msg_type.msgid, interval_us);
    }

    // a parameter message takes 37 bytes. Leave half of the link to the rest
    const uint32_t param_interval_ms = constrain_int32(2 * 37 * 1000 / bytes_per_second, 100, 1000);
    gcs().set_message_interval(AP_LORA_SERIAL_PORT_ID, MAVLINK_MSG_ID_PARAM_VALUE, param_interval_ms * 1000);
}

void AP_LoRa::report_link_changes()
{
    // read in this order, as the radio thread may update it at any time
    const uint32_t last_rx_ms = link->last_rx_ms;
    const uint32_t age_ms = AP_HAL::millis() - last_rx_ms;
    const bool up = link->ground_heard && age_ms < MAX(15000U, 5 * cycle_ms());
    if (up == link_up) {
        return;
    }
    link_up = up;
    GCS_SEND_TEXT(up ? MAV_SEVERITY_INFO : MAV_SEVERITY_WARNING, "LoRa: ground link %s", up ? "up" : "lost");
}

/*
  same message, and same sender, as a SiK radio
 */
void AP_LoRa::send_radio_status()
{
    const int16_t noise_dbm = link->rssi_dbm - (link->snr_db > 0 ? int16_t(link->snr_db) : 0);
    mavlink_message_t msg;
    mavlink_status_t status {};
    mavlink_msg_radio_status_pack_status('3', 'D', &status, &msg,
                                         LoRaFrame::encode_rssi(link->rssi_dbm),
                                         link->remote_rssi,
                                         100,       // the port handles the flow control
                                         LoRaFrame::encode_rssi(noise_dbm),
                                         0,
                                         link->stats.rx_damaged,
                                         0);
    uint8_t buf[MAVLINK_MSG_ID_RADIO_STATUS_LEN + MAVLINK_NUM_NON_PAYLOAD_BYTES];
    const uint16_t len = mavlink_msg_to_send_buffer(buf, &msg);
    link->port.deliver(buf, len);
}

void AP_LoRa::log_link()
{
#if HAL_LOGGING_ENABLED
    if (link->state != State::RUNNING) {
        return;
    }
    const auto &stats = link->stats;
    // @LoggerMessage: LORA
    // @Description: LoRa MAVLink link
    // @Field: TimeUS: Time since system startup
    // @Field: Up: true if the ground has been heard recently
    // @Field: RSSI: signal strength of the last frame received from the ground
    // @Field: SNR: signal to noise ratio of the last frame received from the ground
    // @Field: RRSSI: signal strength reported by the ground. dBm = value / 1.9 - 127
    // @Field: Tx: frames sent
    // @Field: Rx: valid frames received
    // @Field: Dmg: damaged frames received
    // @Field: Rej: frames with a wrong key or not for this vehicle
    // @Field: Rpl: replayed frames
    // @Field: Drop: MAVLink messages lost in either direction because of a full queue
    // @Field: Rst: number of times the radio had to be restarted
    // @Field: Air: total transmission time
    AP::logger().WriteStreaming("LORA",
                                "TimeUS,Up,RSSI,SNR,RRSSI,Tx,Rx,Dmg,Rej,Rpl,Drop,Rst,Air",
                                "s-----------s",
                                "F-----------C",
                                "QBhfBIIIIIIII",
                                AP_HAL::micros64(),
                                uint8_t(link_up),
                                link->rssi_dbm,
                                link->snr_db,
                                link->remote_rssi,
                                stats.tx_frames,
                                stats.rx_frames,
                                stats.rx_damaged,
                                stats.rx_rejected,
                                stats.rx_replayed,
                                link->queue.get_dropped() + stats.rx_overflow,
                                stats.radio_restarts,
                                stats.airtime_ms);
#endif
}

/*
  this link is a safety net: do not let the vehicle take off with a net
  that has a hole in it
 */
bool AP_LoRa::pre_arm_check(char *reason, size_t reason_len) const
{
    if (type == Type::NONE) {
        return true;
    }
    if (link == nullptr) {
        hal.util->snprintf(reason, reason_len, "LoRa: reboot to enable");
        return false;
    }
    if (link->state != State::RUNNING) {
        hal.util->snprintf(reason, reason_len, "LoRa: %s", state_text(link->state));
        return false;
    }
    if (link->max_frame_len == 0) {
        // LORA_DUTY has been changed since the radio was started
        hal.util->snprintf(reason, reason_len, "LoRa: %s", state_text(State::BAD_SETTINGS));
        return false;
    }
    if (!link->port.in_use) {
        hal.util->snprintf(reason, reason_len, "LoRa: too many MAVLink ports");
        return false;
    }
    return true;
}

namespace AP {

AP_LoRa *lora()
{
    return AP_LoRa::get_singleton();
}

};

#endif // AP_LORA_ENABLED
