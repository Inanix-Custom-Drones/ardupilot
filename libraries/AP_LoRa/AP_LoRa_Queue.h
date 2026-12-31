/*
  selection and scheduling of the MAVLink messages sent over the LoRa link

  ArduPilot produces far more MAVLink traffic than a long range link can
  carry. Every message that it sends on the LoRa port goes through here:

  - messages whose bit is not set in LORA_TX_MASK are discarded
  - for periodic telemetry only the latest value of each message is kept,
    so what goes on air is always fresh, however slow the link is
  - replies, parameters and texts are queued and all sent, in order
 */
#pragma once

#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include <AP_HAL/AP_HAL.h>
#include <AP_HAL/utility/RingBuffer.h>

#include "AP_LoRa_Frame.h"

class AP_LoRa_Queue {
public:
    AP_LoRa_Queue();

    CLASS_NO_COPY(AP_LoRa_Queue);

    enum class Kind : uint8_t {
        TELEMETRY,      // periodic, only the latest value is of interest
        REPLY,          // the ground station is waiting for it
        BULK,           // must be sent, but can wait
    };

    struct MsgType {
        uint32_t msgid;
        uint8_t bit;            // bit of LORA_TX_MASK
        Kind kind;
        /*
          the message is requested from ArduPilot once every "divider"
          telemetry cycles. 0: ArduPilot sends it by itself when needed
         */
        uint8_t divider;
    };
    static const MsgType msg_types[];
    static const uint8_t num_msg_types;

    // bit for all the messages that are not in msg_types
    static constexpr uint8_t BIT_OTHERS = 23;

    /*
      LORA_TX_MASK default value. The periodic messages of this set fit
      together in a single radio frame
     */
    static constexpr uint32_t DEFAULT_MASK =
        1U<<0 |     // HEARTBEAT
        1U<<1 |     // SYS_STATUS
        1U<<2 |     // GPS_RAW_INT
        1U<<3 |     // GLOBAL_POSITION_INT
        1U<<5 |     // VFR_HUD
        1U<<7 |     // MISSION_CURRENT
        1U<<16 |    // STATUSTEXT
        1U<<17 |    // COMMAND_ACK
        1U<<18 |    // PARAM_VALUE
        1U<<19;     // mission transfer

    bool allocated() const { return replies != nullptr && bulk != nullptr; }

    // add a message sent by ArduPilot. mask is LORA_TX_MASK
    void push(const uint8_t *frame, uint16_t len, uint32_t mask);

    // room left for the messages that must not be lost
    uint32_t space();

    // time for a new round of telemetry. mask is LORA_TX_MASK
    void start_cycle(uint32_t mask);

    // content of a radio frame
    struct Batch {
        uint8_t data[LoRaFrame::MAX_PAYLOAD];
        uint8_t len;
        bool has_reply;
    private:
        friend class AP_LoRa_Queue;
        uint32_t slots;
        uint16_t reply_bytes;
        uint16_t bulk_bytes;
    };

    /*
      append as many waiting messages as possible to a batch, up to a
      total length of max_len. The caller sets batch.len, and the data
      before it, first. Nothing is removed from the queue until commit()
      is called with this batch. With replies_only, everything else is
      left out
     */
    void build(Batch &batch, uint8_t max_len, bool replies_only);
    void commit(const Batch &batch);

    uint32_t get_dropped() const { return dropped; }

private:
    HAL_Semaphore sem;

    // periodic telemetry: latest value of each message
    static constexpr uint8_t NUM_SLOTS = 24;
    struct Slot {
        uint32_t msgid;
        uint8_t instance;       // for messages describing several devices
        uint8_t bit;            // of LORA_TX_MASK
        uint8_t len;            // 0: slot unused
        bool fresh;             // not sent yet
        bool due;               // to be sent in the current cycle
        bool taken;             // in a batch that is not committed yet
        uint32_t order;         // slots are served in increasing order
        uint8_t data[LoRaFrame::MAX_PAYLOAD - 1];
    } slots[NUM_SLOTS] {};
    static_assert(NUM_SLOTS <= 32, "slots do not fit in Batch::slots");

    uint32_t next_order;

    // each message is stored as a length byte followed by the message
    ByteBuffer *replies;
    ByteBuffer *bulk;
    bool bulk_first;

    // longest message that fits in a frame with the current settings
    uint8_t max_message_len = LoRaFrame::MAX_PAYLOAD - 1;

    uint32_t dropped;

    static const MsgType *find_type(uint32_t msgid);
    void push_slot(uint32_t msgid, uint8_t bit, const uint8_t *frame, uint8_t len);
    bool push_fifo(ByteBuffer *fifo, const uint8_t *frame, uint8_t len);
    void take_fifo(const ByteBuffer *fifo, uint16_t &offset, Batch &batch, uint8_t max_len, uint8_t max_count) const;
};

#endif // AP_LORA_ENABLED
