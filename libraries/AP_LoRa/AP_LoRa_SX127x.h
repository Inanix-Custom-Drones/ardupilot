/*
  driver for the Semtech SX1276, SX1277, SX1278 and SX1279, also found as
  RFM95/96/98, Ra-01, Ra-02...
 */
#pragma once

#include "AP_LoRa_Backend.h"

#if AP_LORA_ENABLED

class AP_LoRa_SX127x : public AP_LoRa_Backend {
public:
    using AP_LoRa_Backend::AP_LoRa_Backend;

    Status init() override;
    bool transmit(const uint8_t *data, uint8_t len) override;
    Event poll(Packet &pkt) override;
    bool receiving() const override { return rx_active; }
    bool check_alive() override;

private:
    bool transmitting;
    bool rx_active;

    // copy of the bits that do not depend on the operating mode
    uint8_t op_mode_base;

    uint8_t read_register(uint8_t reg);
    void write_register(uint8_t reg, uint8_t value);
    void set_mode(uint8_t mode);
    void set_tx_power();
    void start_receive();
    void read_packet(Packet &pkt);
};

#endif // AP_LORA_ENABLED
