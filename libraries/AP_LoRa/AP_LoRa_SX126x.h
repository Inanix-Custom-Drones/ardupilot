/*
  driver for the Semtech SX1261, SX1262, SX1268 and LLCC68, also found as
  E22-400M, E22-900M, Ra-01S, Ra-01SH, RFM96x...
 */
#pragma once

#include "AP_LoRa_Backend.h"

#if AP_LORA_ENABLED

class AP_LoRa_SX126x : public AP_LoRa_Backend {
public:
    // the SX1261 has a different, less powerful amplifier
    AP_LoRa_SX126x(AP_HAL::SPIDevice &_dev, const Settings &_settings, bool _is_sx1261) :
        AP_LoRa_Backend(_dev, _settings),
        is_sx1261(_is_sx1261) {}

    Status init() override;
    bool transmit(const uint8_t *data, uint8_t len) override;
    Event poll(Packet &pkt) override;
    bool receiving() const override { return rx_active; }
    bool check_alive() override;

private:
    const bool is_sx1261;
    bool transmitting;

    // the radio latches the detection of a preamble and of a header. This
    // tracks for how long they have been there, to drop false detections
    bool rx_active;
    uint16_t rx_flags;
    uint32_t rx_flags_ms;

    bool wait_while_busy();
    bool command(uint8_t opcode, const uint8_t *args, uint8_t len);
    bool query(uint8_t opcode, uint8_t *reply, uint8_t len, uint8_t &status);
    bool write_registers(uint16_t reg, const uint8_t *data, uint8_t len);
    bool read_registers(uint16_t reg, uint8_t *data, uint8_t len);
    void update_register_bits(uint16_t reg, uint8_t clear, uint8_t set);

    bool start_oscillator();
    void calibrate_image();
    void set_packet_length(uint8_t len);
    void set_tx_power();
    void clear_irq(uint16_t flags);
    void start_receive();
    bool read_packet(Packet &pkt);
};

#endif // AP_LORA_ENABLED
