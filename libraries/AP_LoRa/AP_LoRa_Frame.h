/*
  Radio frame format of the encrypted MAVLink-over-LoRa link.

  This file and AP_LoRa_Frame.cpp are deliberately free of any ArduPilot
  dependency: the ground side is built from the very same two files, so
  both ends always agree on the format.

  On-air frame, 255 bytes at most:

    offset  size
    0       1     type: 0xA2 = vehicle to ground, 0xA3 = ground to vehicle
    1       6     session: random, drawn by the sender each time it boots
    7       3     counter: little endian, starts at 1, +1 for every frame
    10      n     encrypted payload
    10+n    16    Poly1305 authentication tag

  The payload is encrypted and authenticated with XChaCha20-Poly1305 and
  a 256 bit pre-shared key. The 10 byte header is used as nonce (padded
  with zeros to 24 bytes). (type, session, counter) never repeats for a
  given key, which is what the cipher requires.

  Decrypted payload:

    0       1     RSSI at which the sender last heard the other end
                  (see encode_rssi()), 0 when it has heard nothing
    1       n-1   zero or more complete MAVLink frames

  Vehicle frames are a true broadcast: any receiver holding the key can
  decode them. Ground frames additionally authenticate the session of the
  vehicle they are meant for, without sending it. A recorded command is
  therefore worthless once the vehicle has rebooted, and the counter
  makes it worthless during the same flight.
 */
#pragma once

#include <stddef.h>
#include <stdint.h>

namespace LoRaFrame {

static constexpr uint8_t KEY_LEN = 32;
static constexpr uint8_t SESSION_LEN = 6;
static constexpr uint8_t COUNTER_LEN = 3;
static constexpr uint8_t HEADER_LEN = 1 + SESSION_LEN + COUNTER_LEN;
static constexpr uint8_t TAG_LEN = 16;
static constexpr uint8_t OVERHEAD = HEADER_LEN + TAG_LEN;
static constexpr uint8_t MAX_FRAME = 255;                      // LoRa modem limit
static constexpr uint8_t MAX_PAYLOAD = MAX_FRAME - OVERHEAD;   // 229
static constexpr uint32_t COUNTER_MAX = 0xFFFFFF;

// physical layer constants shared by both ends
static constexpr uint16_t PREAMBLE_SYMBOLS = 8;
static constexpr uint8_t SYNC_WORD = 0x12;                     // "private network"

enum class Direction : uint8_t {
    DOWNLINK = 0xA2,   // vehicle to ground
    UPLINK   = 0xA3,   // ground to vehicle
};

struct Session {
    uint8_t id[SESSION_LEN];
    bool operator==(const Session &other) const;
};

/*
  turn 32 bytes of whatever entropy is available into a session id. The
  key is mixed in so that the raw entropy is not exposed on air
 */
void make_session(const uint8_t key[KEY_LEN], const uint8_t *entropy, size_t entropy_len, Session &session);

/*
  encrypt a payload into a frame. For an UPLINK frame "vehicle" is the
  session of the destination vehicle; it is ignored for DOWNLINK frames.
  Returns the frame length, 0 on error
 */
uint8_t seal(const uint8_t key[KEY_LEN], Direction dir, const Session &self, uint32_t counter,
             const Session &vehicle, const uint8_t *payload, uint8_t payload_len, uint8_t frame[MAX_FRAME]);

/*
  authenticate and decrypt a frame. Returns the payload length, or -1 if
  the frame is not a valid one for this key, direction and vehicle. The
  caller must still check the counter with a ReplayFilter
 */
int16_t open(const uint8_t key[KEY_LEN], Direction dir, const Session &vehicle,
             const uint8_t *frame, uint16_t frame_len,
             uint8_t payload[MAX_PAYLOAD], Session &sender, uint32_t &counter);

/*
  parse a key given as 64 hexadecimal digits; spaces and line ends are
  ignored. Anything else, or an all-zero key, is refused
 */
bool parse_key(const char *text, size_t len, uint8_t key[KEY_LEN]);

/*
  accept every frame counter of a session at most once, in increasing
  order. Remembers the most recently used sessions
 */
class ReplayFilter {
public:
    bool accept(const Session &session, uint32_t counter);
    void clear();
private:
    static constexpr uint8_t NUM_SESSIONS = 8;
    struct {
        Session session;
        uint32_t counter;    // 0: entry unused
        uint32_t last_used;
    } entries[NUM_SESSIONS] {};
    uint32_t use_count = 0;
};

/*
  MAVLink framing helpers, for both MAVLink1 and MAVLink2
 */
static constexpr uint16_t MAVLINK_MAX_FRAME = 280;

// length of the MAVLink frame starting at buf, 0 if there is no complete frame there
uint16_t mavlink_length(const uint8_t *buf, uint16_t available);
uint32_t mavlink_msgid(const uint8_t *frame);
const uint8_t *mavlink_payload(const uint8_t *frame);
uint8_t mavlink_payload_len(const uint8_t *frame);
uint8_t mavlink_sysid(const uint8_t *frame);
uint8_t mavlink_compid(const uint8_t *frame);

// cut a byte stream into MAVLink frames
class MavlinkSplitter {
public:
    // feed one byte, returns true when frame() holds a complete frame
    bool push(uint8_t c);
    const uint8_t *frame() const { return buf; }
    uint16_t length() const { return len; }
private:
    uint8_t buf[MAVLINK_MAX_FRAME];
    uint16_t len = 0;
    bool complete = false;
};

/*
  LoRa timing. cr is the denominator of the coding rate: 5 for 4/5, up
  to 8 for 4/8
 */
uint32_t symbol_time_us(uint8_t sf, uint32_t bw_hz);
bool low_data_rate_optimise(uint8_t sf, uint32_t bw_hz);
uint32_t airtime_us(uint8_t sf, uint32_t bw_hz, uint8_t cr, uint8_t frame_len);

/*
  sharing of the channel. Nobody may transmit during TURNAROUND_MS after
  the end of a frame: the end that has just transmitted needs this time to
  go back to receive mode. The vehicle then remains silent until the end
  of reply_window_ms(), counted from the end of its frame. An answer that
  starts before reply_deadline_ms() is certain to be detected in time
 */
static constexpr uint8_t TURNAROUND_MS = 10;
uint32_t reply_window_ms(uint8_t sf, uint32_t bw_hz);
uint32_t reply_deadline_ms(uint8_t sf, uint32_t bw_hz);

/*
  airtime limiter. Bursts are allowed, but any 1 hour window contains at
  most duty_pct percent of transmission
 */
class AirtimeBudget {
public:
    void set_duty_pct(uint8_t pct);
    void update(uint32_t now_ms);
    /*
      routine traffic leaves a quarter of the burst allowance untouched,
      so that an urgent reply does not have to wait
     */
    bool allows(uint32_t airtime, bool urgent) const;
    void spend(uint32_t airtime);
    // longest frame that routine traffic can ever send
    static uint32_t max_airtime_us(uint8_t duty_pct);
private:
    int32_t capacity() const;
    uint8_t duty = 100;
    int32_t credit_us = 0;
    uint32_t last_ms = 0;
    bool started = false;
};

/*
  largest frame to use with these settings. Slow settings get shorter
  frames, so that the other end is not kept waiting for too long. Returns
  0 if the settings are too slow for the duty cycle to be of any use
 */
uint8_t max_frame_len(uint8_t sf, uint32_t bw_hz, uint8_t cr, uint8_t duty_pct);

/*
  RSSI on one byte, with the scale used by SiK radios in RADIO_STATUS:
  dBm = value / 1.9 - 127. 0 is reserved for "nothing received"
 */
uint8_t encode_rssi(int16_t dbm);

} // namespace LoRaFrame
