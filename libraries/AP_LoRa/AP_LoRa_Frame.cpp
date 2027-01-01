/*
  Radio frame format of the encrypted MAVLink-over-LoRa link, see
  AP_LoRa_Frame.h
 */
#include "AP_LoRa_Frame.h"

#include <string.h>

#if __has_include(<AP_CheckFirmware/monocypher.h>)
#include "AP_LoRa_config.h"
#include <AP_CheckFirmware/monocypher.h>
#else
#define AP_LORA_ENABLED 1
#include "monocypher.h"
#endif

#if AP_LORA_ENABLED

namespace LoRaFrame {

bool Session::operator==(const Session &other) const
{
    return memcmp(id, other.id, sizeof(id)) == 0;
}

void make_session(const uint8_t key[KEY_LEN], const uint8_t *entropy, size_t entropy_len, Session &session)
{
    uint8_t hash[32];
    crypto_blake2b_general(hash, sizeof(hash), key, KEY_LEN, entropy, entropy_len);
    memcpy(session.id, hash, sizeof(session.id));
    crypto_wipe(hash, sizeof(hash));
}

/*
  build the nonce and the authenticated data from a frame header. Returns
  the length of the authenticated data
 */
static uint8_t nonce_and_ad(const uint8_t *header, Direction dir, const Session &vehicle,
                            uint8_t nonce[24], uint8_t ad[HEADER_LEN + SESSION_LEN])
{
    memset(nonce, 0, 24);
    memcpy(nonce, header, HEADER_LEN);
    memcpy(ad, header, HEADER_LEN);
    if (dir != Direction::UPLINK) {
        return HEADER_LEN;
    }
    memcpy(&ad[HEADER_LEN], vehicle.id, SESSION_LEN);
    return HEADER_LEN + SESSION_LEN;
}

uint8_t seal(const uint8_t key[KEY_LEN], Direction dir, const Session &self, uint32_t counter,
             const Session &vehicle, const uint8_t *payload, uint8_t payload_len, uint8_t frame[MAX_FRAME])
{
    if (payload_len > MAX_PAYLOAD || counter == 0 || counter > COUNTER_MAX) {
        return 0;
    }
    frame[0] = uint8_t(dir);
    memcpy(&frame[1], self.id, SESSION_LEN);
    frame[1 + SESSION_LEN] = counter & 0xFF;
    frame[2 + SESSION_LEN] = (counter >> 8) & 0xFF;
    frame[3 + SESSION_LEN] = (counter >> 16) & 0xFF;

    uint8_t nonce[24];
    uint8_t ad[HEADER_LEN + SESSION_LEN];
    const uint8_t ad_len = nonce_and_ad(frame, dir, vehicle, nonce, ad);

    crypto_lock_aead(&frame[HEADER_LEN + payload_len], &frame[HEADER_LEN],
                     key, nonce, ad, ad_len, payload, payload_len);
    return HEADER_LEN + payload_len + TAG_LEN;
}

int16_t open(const uint8_t key[KEY_LEN], Direction dir, const Session &vehicle,
             const uint8_t *frame, uint16_t frame_len,
             uint8_t payload[MAX_PAYLOAD], Session &sender, uint32_t &counter)
{
    if (frame_len < OVERHEAD || frame_len > MAX_FRAME || frame[0] != uint8_t(dir)) {
        return -1;
    }
    const uint8_t payload_len = frame_len - OVERHEAD;

    uint8_t nonce[24];
    uint8_t ad[HEADER_LEN + SESSION_LEN];
    const uint8_t ad_len = nonce_and_ad(frame, dir, vehicle, nonce, ad);

    if (crypto_unlock_aead(payload, key, nonce, &frame[HEADER_LEN + payload_len],
                           ad, ad_len, &frame[HEADER_LEN], payload_len) != 0) {
        return -1;
    }
    memcpy(sender.id, &frame[1], SESSION_LEN);
    counter = uint32_t(frame[1 + SESSION_LEN]) |
              uint32_t(frame[2 + SESSION_LEN]) << 8 |
              uint32_t(frame[3 + SESSION_LEN]) << 16;
    return payload_len;
}

bool parse_key(const char *text, size_t len, uint8_t key[KEY_LEN])
{
    uint8_t digits = 0;
    uint8_t any = 0;
    memset(key, 0, KEY_LEN);
    for (size_t i=0; i<len; i++) {
        const char c = text[i];
        uint8_t v;
        if (c >= '0' && c <= '9') {
            v = c - '0';
        } else if (c >= 'a' && c <= 'f') {
            v = c - 'a' + 10;
        } else if (c >= 'A' && c <= 'F') {
            v = c - 'A' + 10;
        } else if (c == ' ' || c == '\t' || c == '\r' || c == '\n' || c == '\0') {
            continue;
        } else {
            digits = 0;
            break;
        }
        if (digits == 2 * KEY_LEN) {
            digits = 0;     // too long
            break;
        }
        key[digits / 2] |= (digits & 1) ? v : v << 4;
        any |= v;
        digits++;
    }
    if (digits != 2 * KEY_LEN || any == 0) {
        crypto_wipe(key, KEY_LEN);
        return false;
    }
    return true;
}

bool ReplayFilter::accept(const Session &session, uint32_t counter)
{
    if (counter == 0) {
        return false;
    }
    uint8_t slot = 0;
    for (uint8_t i=0; i<NUM_SESSIONS; i++) {
        if (entries[i].counter != 0 && entries[i].session == session) {
            if (counter <= entries[i].counter) {
                return false;
            }
            entries[i].counter = counter;
            entries[i].last_used = ++use_count;
            return true;
        }
        // unused entries have last_used == 0 and so are taken first
        if (entries[i].last_used < entries[slot].last_used) {
            slot = i;
        }
    }
    entries[slot].session = session;
    entries[slot].counter = counter;
    entries[slot].last_used = ++use_count;
    return true;
}

void ReplayFilter::clear()
{
    memset(entries, 0, sizeof(entries));
    use_count = 0;
}

static constexpr uint8_t MAVLINK1_MAGIC = 0xFE;
static constexpr uint8_t MAVLINK2_MAGIC = 0xFD;

uint16_t mavlink_length(const uint8_t *buf, uint16_t available)
{
    uint16_t length;
    if (available >= 2 && buf[0] == MAVLINK1_MAGIC) {
        length = 6 + buf[1] + 2;
    } else if (available >= 3 && buf[0] == MAVLINK2_MAGIC) {
        const bool is_signed = buf[2] & 0x01;
        length = 10 + buf[1] + 2 + (is_signed ? 13 : 0);
    } else {
        return 0;
    }
    return length <= available ? length : 0;
}

uint32_t mavlink_msgid(const uint8_t *frame)
{
    if (frame[0] == MAVLINK1_MAGIC) {
        return frame[5];
    }
    return uint32_t(frame[7]) | uint32_t(frame[8]) << 8 | uint32_t(frame[9]) << 16;
}

const uint8_t *mavlink_payload(const uint8_t *frame)
{
    return &frame[frame[0] == MAVLINK1_MAGIC ? 6 : 10];
}

uint8_t mavlink_payload_len(const uint8_t *frame)
{
    return frame[1];
}

uint8_t mavlink_sysid(const uint8_t *frame)
{
    return frame[frame[0] == MAVLINK1_MAGIC ? 3 : 5];
}

uint8_t mavlink_compid(const uint8_t *frame)
{
    return frame[frame[0] == MAVLINK1_MAGIC ? 4 : 6];
}

bool MavlinkSplitter::push(uint8_t c)
{
    if (complete) {
        complete = false;
        len = 0;
    }
    if (len == 0 && c != MAVLINK1_MAGIC && c != MAVLINK2_MAGIC) {
        return false;
    }
    buf[len++] = c;
    complete = mavlink_length(buf, len) != 0;
    return complete;
}

uint32_t symbol_time_us(uint8_t sf, uint32_t bw_hz)
{
    return uint32_t((1000000ULL << sf) / bw_hz);
}

bool low_data_rate_optimise(uint8_t sf, uint32_t bw_hz)
{
    // required by both chip families when a symbol lasts more than 16ms
    return symbol_time_us(sf, bw_hz) > 16000;
}

uint32_t airtime_us(uint8_t sf, uint32_t bw_hz, uint8_t cr, uint8_t frame_len)
{
    // Semtech formula, for an explicit header and the CRC enabled
    const int32_t bits = 8 * int32_t(frame_len) - 4 * sf + 28 + 16;
    const int32_t bits_per_block = 4 * (sf - (low_data_rate_optimise(sf, bw_hz) ? 2 : 0));
    const int32_t blocks = bits > 0 ? (bits + bits_per_block - 1) / bits_per_block : 0;
    // count in quarters of a symbol because of the 4.25 symbols following the preamble
    const uint32_t quarters = 4 * (PREAMBLE_SYMBOLS + 8 + blocks * cr) + 17;
    return uint32_t((250000ULL << sf) * quarters / bw_hz);
}

uint32_t reply_window_ms(uint8_t sf, uint32_t bw_hz)
{
    // time to detect a preamble, after the latest possible start
    return reply_deadline_ms(sf, bw_hz) + 5 + PREAMBLE_SYMBOLS * symbol_time_us(sf, bw_hz) / 1000;
}

uint32_t reply_deadline_ms(uint8_t sf, uint32_t bw_hz)
{
    return TURNAROUND_MS + 15 + 2 * symbol_time_us(sf, bw_hz) / 1000;
}

/*
  the credit is refilled at 90% of the duty cycle and capped to the
  remaining 10% of one hour, 360s * duty. The sum over any hour is then
  at most the duty cycle
 */
static constexpr int32_t CREDIT_US_PER_PCT = 3600000;

int32_t AirtimeBudget::capacity() const
{
    return int32_t(duty) * CREDIT_US_PER_PCT;
}

uint32_t AirtimeBudget::max_airtime_us(uint8_t duty_pct)
{
    return uint32_t(duty_pct) * CREDIT_US_PER_PCT / 4 * 3;
}

void AirtimeBudget::set_duty_pct(uint8_t pct)
{
    if (pct < 1) {
        pct = 1;
    }
    duty = pct > 100 ? 100 : pct;
}

void AirtimeBudget::update(uint32_t now_ms)
{
    if (!started) {
        started = true;
        last_ms = now_ms;
        // nothing is known about what was sent before a reboot
        credit_us = capacity() / 2;
        return;
    }
    uint32_t dt = now_ms - last_ms;
    if (dt > 60000) {
        dt = 60000;
    }
    last_ms = now_ms;
    credit_us += dt * duty * 9;    // 1ms * 1% * 0.9 = 9us
    if (credit_us > capacity()) {
        credit_us = capacity();
    }
}

bool AirtimeBudget::allows(uint32_t airtime, bool urgent) const
{
    if (duty >= 100) {
        return true;
    }
    const int32_t reserve = urgent ? 0 : capacity() / 4;
    return credit_us - reserve >= int32_t(airtime);
}

void AirtimeBudget::spend(uint32_t airtime)
{
    credit_us -= int32_t(airtime);
}

uint8_t max_frame_len(uint8_t sf, uint32_t bw_hz, uint8_t cr, uint8_t duty_pct)
{
    // the longest messages of a normal exchange (STATUSTEXT, BATTERY_STATUS)
    // need about 100 bytes: always allow that much, whatever the time it takes
    const uint8_t useful_len = 110;
    const uint32_t comfortable_us = 4000000;
    uint8_t len = MAX_FRAME;
    while (len > useful_len && airtime_us(sf, bw_hz, cr, len) > comfortable_us) {
        len--;
    }
    if (duty_pct < 100) {
        while (len >= useful_len && airtime_us(sf, bw_hz, cr, len) > AirtimeBudget::max_airtime_us(duty_pct)) {
            len--;
        }
    }
    return len >= useful_len ? len : 0;
}

uint8_t encode_rssi(int16_t dbm)
{
    const int32_t v = (int32_t(dbm) + 127) * 19 / 10;
    if (v < 1) {
        return 1;
    }
    return v > 254 ? 254 : v;
}

} // namespace LoRaFrame

#endif // AP_LORA_ENABLED
