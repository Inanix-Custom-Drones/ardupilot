/*
  interface to a LoRa radio connected over SPI
 */
#pragma once

#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include <AP_HAL/AP_HAL.h>

#include "AP_LoRa_Frame.h"

class AP_LoRa_Backend {
public:
    struct Settings {
        uint32_t freq_hz;
        uint32_t bw_hz;
        uint8_t sf;             // spreading factor, 7 to 12
        uint8_t cr;             // denominator of the coding rate, 5 to 8
        int8_t power_dbm;
    };

    struct Packet {
        uint8_t data[LoRaFrame::MAX_FRAME];
        uint8_t len;
        int16_t rssi_dbm;
        float snr_db;
    };

    enum class Event : uint8_t {
        NONE,
        TX_DONE,        // the radio is back in receive mode
        RX_DONE,        // a packet has been read
        RX_ERROR,       // a damaged packet has been dropped
    };

    AP_LoRa_Backend(AP_HAL::SPIDevice &_dev, const Settings &_settings) :
        dev(_dev),
        settings(_settings) {}

    virtual ~AP_LoRa_Backend() {}

    CLASS_NO_COPY(AP_LoRa_Backend);

    enum class Status : uint8_t {
        OK,
        NOT_FOUND,              // nothing answers, or not the expected radio
        OSCILLATOR_ERROR,       // the radio answers but its oscillator does not start
    };

    // reset, detect and configure the radio and leave it receiving. This
    // blocks for some 30ms. Can be called again to recover from an error
    virtual Status init() = 0;

    // start sending a packet
    virtual bool transmit(const uint8_t *data, uint8_t len) = 0;

    // to be called often, this is how all events are detected
    virtual Event poll(Packet &pkt) = 0;

    // true if a packet was being received at the last call to poll()
    virtual bool receiving() const = 0;

    // check that the radio is still receiving, for instance that it has
    // not been reset by a voltage drop. Must not be called while sending
    virtual bool check_alive() = 0;

protected:
    AP_HAL::SPIDevice &dev;
    const Settings settings;

    void hardware_reset();

    enum class Antenna : uint8_t {
        RX,
        TX,
    };
    void set_antenna(Antenna path);

private:
    static void setup_output(int16_t pin, uint8_t value);
};

#endif // AP_LORA_ENABLED
