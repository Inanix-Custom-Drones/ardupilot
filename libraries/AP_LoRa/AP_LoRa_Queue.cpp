#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include "AP_LoRa_Queue.h"

#include <GCS_MAVLink/GCS_MAVLink.h>

using Kind = AP_LoRa_Queue::Kind;

/*
  when changing this, also update the documentation of LORA_TX_MASK. The
  mask is limited to 24 bits: MAVLink transports parameters as 32 bit
  floats, which cannot represent larger integers exactly
 */
const AP_LoRa_Queue::MsgType AP_LoRa_Queue::msg_types[] {
    { MAVLINK_MSG_ID_HEARTBEAT,             0, Kind::TELEMETRY,  0 },
    { MAVLINK_MSG_ID_SYS_STATUS,            1, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_GPS_RAW_INT,           2, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_GLOBAL_POSITION_INT,   3, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_ATTITUDE,              4, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_VFR_HUD,               5, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_BATTERY_STATUS,        6, Kind::TELEMETRY,  2 },
    { MAVLINK_MSG_ID_MISSION_CURRENT,       7, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_MISSION_ITEM_REACHED,  7, Kind::BULK,       0 },
    { MAVLINK_MSG_ID_NAV_CONTROLLER_OUTPUT, 8, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_RC_CHANNELS,           9, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_HOME_POSITION,        10, Kind::TELEMETRY, 20 },
    { MAVLINK_MSG_ID_GPS_GLOBAL_ORIGIN,    10, Kind::TELEMETRY, 20 },
    { MAVLINK_MSG_ID_EXTENDED_SYS_STATE,   11, Kind::TELEMETRY,  2 },
    { MAVLINK_MSG_ID_EKF_STATUS_REPORT,    12, Kind::TELEMETRY,  2 },
    { MAVLINK_MSG_ID_VIBRATION,            12, Kind::TELEMETRY,  2 },
    { MAVLINK_MSG_ID_WIND,                 13, Kind::TELEMETRY,  2 },
    { MAVLINK_MSG_ID_SYSTEM_TIME,          14, Kind::TELEMETRY, 10 },
    { MAVLINK_MSG_ID_HIGH_LATENCY2,        15, Kind::TELEMETRY,  1 },
    { MAVLINK_MSG_ID_STATUSTEXT,           16, Kind::BULK,       0 },
    { MAVLINK_MSG_ID_COMMAND_ACK,          17, Kind::REPLY,      0 },
    { MAVLINK_MSG_ID_PARAM_VALUE,          18, Kind::BULK,       0 },
    { MAVLINK_MSG_ID_MISSION_ACK,          19, Kind::REPLY,      0 },
    { MAVLINK_MSG_ID_MISSION_COUNT,        19, Kind::REPLY,      0 },
    { MAVLINK_MSG_ID_MISSION_ITEM,         19, Kind::REPLY,      0 },
    { MAVLINK_MSG_ID_MISSION_ITEM_INT,     19, Kind::REPLY,      0 },
    { MAVLINK_MSG_ID_MISSION_REQUEST,      19, Kind::REPLY,      0 },
    { MAVLINK_MSG_ID_MISSION_REQUEST_INT,  19, Kind::REPLY,      0 },
    { MAVLINK_MSG_ID_AUTOPILOT_VERSION,    20, Kind::BULK,       0 },
    { MAVLINK_MSG_ID_FENCE_STATUS,         21, Kind::TELEMETRY,  5 },
    { MAVLINK_MSG_ID_RANGEFINDER,          22, Kind::TELEMETRY,  1 },
};
const uint8_t AP_LoRa_Queue::num_msg_types = ARRAY_SIZE(msg_types);

AP_LoRa_Queue::AP_LoRa_Queue()
{
    replies = NEW_NOTHROW ByteBuffer(512);
    bulk = NEW_NOTHROW ByteBuffer(1024);
}

const AP_LoRa_Queue::MsgType *AP_LoRa_Queue::find_type(uint32_t msgid)
{
    for (const auto &type : msg_types) {
        if (type.msgid == msgid) {
            return &type;
        }
    }
    return nullptr;
}

void AP_LoRa_Queue::push(const uint8_t *frame, uint16_t len, uint32_t mask)
{
    const uint32_t msgid = LoRaFrame::mavlink_msgid(frame);
    const MsgType *type = find_type(msgid);
    const uint8_t bit = type != nullptr ? type->bit : BIT_OTHERS;
    if ((mask & (1U<<bit)) == 0) {
        return;
    }

    WITH_SEMAPHORE(sem);

    if (len > max_message_len) {
        dropped++;
        return;
    }

    bool ok = true;
    switch (type != nullptr ? type->kind : Kind::TELEMETRY) {
    case Kind::TELEMETRY:
        push_slot(msgid, bit, frame, len);
        break;
    case Kind::REPLY:
        ok = push_fifo(replies, frame, len);
        break;
    case Kind::BULK:
        ok = push_fifo(bulk, frame, len);
        break;
    }
    if (!ok) {
        dropped++;
    }
}

void AP_LoRa_Queue::push_slot(uint32_t msgid, uint8_t bit, const uint8_t *frame, uint8_t len)
{
    // trailing zeros are removed from MAVLink2 payloads: a missing id is 0
    uint8_t instance = 0;
    const uint8_t battery_id_offset = 32;
    if (msgid == MAVLINK_MSG_ID_BATTERY_STATUS &&
        LoRaFrame::mavlink_payload_len(frame) > battery_id_offset) {
        instance = LoRaFrame::mavlink_payload(frame)[battery_id_offset];
    }

    Slot *slot = nullptr;
    for (auto &s : slots) {
        if (s.len == 0) {
            if (slot == nullptr) {
                slot = &s;
            }
        } else if (s.msgid == msgid && s.instance == instance) {
            slot = &s;
            break;
        }
    }
    if (slot == nullptr) {
        dropped++;
        return;
    }
    if (slot->len == 0) {
        slot->order = ++next_order;
    }
    slot->msgid = msgid;
    slot->instance = instance;
    slot->bit = bit;
    slot->len = len;
    memcpy(slot->data, frame, len);
    slot->fresh = true;
    slot->taken = false;
}

bool AP_LoRa_Queue::push_fifo(ByteBuffer *fifo, const uint8_t *frame, uint8_t len)
{
    if (fifo->space() < 1U + len) {
        return false;
    }
    fifo->write(&len, 1);
    fifo->write(frame, len);
    return true;
}

uint32_t AP_LoRa_Queue::space()
{
    WITH_SEMAPHORE(sem);
    const uint32_t room = replies->space();
    return room > 1 ? room - 1 : 0;
}

void AP_LoRa_Queue::start_cycle(uint32_t mask)
{
    WITH_SEMAPHORE(sem);
    for (auto &slot : slots) {
        if ((mask & (1U<<slot.bit)) == 0) {
            // no longer selected
            slot = {};
        }
        slot.due |= slot.fresh;
    }
}

/*
  copy messages from a queue to the batch, without removing them. offset
  is the number of bytes of the queue that have already been used, and is
  updated
 */
void AP_LoRa_Queue::take_fifo(const ByteBuffer *fifo, uint16_t &offset, Batch &batch, uint8_t max_len, uint8_t max_count) const
{
    while (max_count-- > 0) {
        const int16_t len = fifo->peek(offset);
        if (len <= 0) {
            break;
        }
        if (len > max_message_len) {
            // the frames have become shorter since it was queued: do not
            // let it block the others
            offset += 1 + len;
            continue;
        }
        if (batch.len + len > max_len) {
            break;
        }
        offset++;
        for (int16_t i=0; i<len; i++) {
            batch.data[batch.len++] = fifo->peek(offset++);
        }
    }
}

void AP_LoRa_Queue::build(Batch &batch, uint8_t max_len, bool replies_only)
{
    WITH_SEMAPHORE(sem);
    batch.slots = 0;
    batch.reply_bytes = 0;
    batch.bulk_bytes = 0;
    max_message_len = max_len - batch.len;

    // the heartbeat always comes first, it carries the flight mode
    if (!replies_only) {
        for (uint8_t i=0; i<NUM_SLOTS; i++) {
            Slot &slot = slots[i];
            if (slot.due && slot.msgid == MAVLINK_MSG_ID_HEARTBEAT && batch.len + slot.len <= max_len) {
                memcpy(&batch.data[batch.len], slot.data, slot.len);
                batch.len += slot.len;
                slot.taken = true;
                batch.slots |= 1U<<i;
            }
        }
    }

    take_fifo(replies, batch.reply_bytes, batch, max_len, UINT8_MAX);
    batch.has_reply = batch.reply_bytes > 0;
    if (replies_only) {
        return;
    }

    // telemetry alone can fill all the frames: reserve one place for the
    // rest every other frame
    if (bulk_first) {
        take_fifo(bulk, batch.bulk_bytes, batch, max_len, 1);
    }

    // then telemetry, starting with what has been waiting for the longest time
    while (true) {
        int8_t best = -1;
        for (uint8_t i=0; i<NUM_SLOTS; i++) {
            if (!slots[i].due || (batch.slots & (1U<<i)) != 0 || batch.len + slots[i].len > max_len) {
                continue;
            }
            if (best == -1 || slots[i].order < slots[best].order) {
                best = i;
            }
        }
        if (best == -1) {
            break;
        }
        Slot &slot = slots[best];
        memcpy(&batch.data[batch.len], slot.data, slot.len);
        batch.len += slot.len;
        slot.taken = true;
        batch.slots |= 1U<<best;
    }

    // and fill the remaining space
    take_fifo(bulk, batch.bulk_bytes, batch, max_len, UINT8_MAX);
}

void AP_LoRa_Queue::commit(const Batch &batch)
{
    WITH_SEMAPHORE(sem);
    replies->advance(batch.reply_bytes);
    bulk->advance(batch.bulk_bytes);
    for (uint8_t i=0; i<NUM_SLOTS; i++) {
        if ((batch.slots & (1U<<i)) == 0) {
            continue;
        }
        Slot &slot = slots[i];
        slot.due = false;
        slot.order = ++next_order;
        if (slot.taken) {
            // not updated since it was copied in the batch
            slot.fresh = false;
            slot.taken = false;
        }
    }
    if (batch.slots != 0 || batch.bulk_bytes != 0) {
        bulk_first = !bulk_first;
    }
}

#endif // AP_LORA_ENABLED
