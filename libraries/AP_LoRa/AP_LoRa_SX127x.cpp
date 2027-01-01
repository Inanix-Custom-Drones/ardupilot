/*
  driver for the Semtech SX127x family in LoRa mode. Register names and
  values are from the SX1276/77/78/79 datasheet rev. 7 and the SX1276/77/78
  errata note
 */
#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include "AP_LoRa_SX127x.h"

#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL& hal;

#define REG_FIFO                 0x00
#define REG_OP_MODE              0x01
#define REG_FRF_MSB              0x06
#define REG_FRF_MID              0x07
#define REG_FRF_LSB              0x08
#define REG_PA_CONFIG            0x09
#define REG_OCP                  0x0B
#define REG_LNA                  0x0C
#define REG_FIFO_ADDR_PTR        0x0D
#define REG_FIFO_TX_BASE_ADDR    0x0E
#define REG_FIFO_RX_BASE_ADDR    0x0F
#define REG_FIFO_RX_CURRENT_ADDR 0x10
#define REG_IRQ_FLAGS_MASK       0x11
#define REG_IRQ_FLAGS            0x12
#define REG_RX_NB_BYTES          0x13
#define REG_MODEM_STAT           0x18
#define REG_PKT_SNR_VALUE        0x19
#define REG_PKT_RSSI_VALUE       0x1A
#define REG_MODEM_CONFIG1        0x1D
#define REG_MODEM_CONFIG2        0x1E
#define REG_PREAMBLE_MSB         0x20
#define REG_PREAMBLE_LSB         0x21
#define REG_PAYLOAD_LENGTH       0x22
#define REG_MODEM_CONFIG3        0x26
#define REG_IF_FREQ1             0x2F
#define REG_IF_FREQ2             0x30
#define REG_DETECT_OPTIMIZE      0x31
#define REG_HIGH_BW_OPTIMIZE1    0x36
#define REG_DETECTION_THRESHOLD  0x37
#define REG_SYNC_WORD            0x39
#define REG_HIGH_BW_OPTIMIZE2    0x3A
#define REG_VERSION              0x42
#define REG_PA_DAC               0x4D

#define OP_MODE_LONG_RANGE       0x80    // LoRa instead of FSK
#define OP_MODE_LOW_FREQUENCY    0x08    // access to the low band test registers
#define OP_MODE_SLEEP            0x00
#define OP_MODE_STANDBY          0x01
#define OP_MODE_TX               0x03
#define OP_MODE_RX_CONTINUOUS    0x05

#define IRQ_CAD_DETECTED         0x01
#define IRQ_TX_DONE              0x08
#define IRQ_PAYLOAD_CRC_ERROR    0x20
#define IRQ_RX_DONE              0x40

#define MODEM_STAT_SIGNAL_DETECTED      0x01
#define MODEM_STAT_SIGNAL_SYNCHRONIZED  0x02
#define MODEM_STAT_HEADER_VALID         0x08

#define CHIP_VERSION             0x12

// the chip has separate RF ports below and above this frequency
#define LOW_BAND_MAX_HZ          525000000U

uint8_t AP_LoRa_SX127x::read_register(uint8_t reg)
{
    uint8_t value = 0;
    WITH_SEMAPHORE(dev.get_semaphore());
    if (!dev.transfer(&reg, 1, &value, 1)) {
        return 0;
    }
    return value;
}

void AP_LoRa_SX127x::write_register(uint8_t reg, uint8_t value)
{
    const uint8_t cmd[2] { uint8_t(reg | 0x80), value };
    WITH_SEMAPHORE(dev.get_semaphore());
    dev.transfer(cmd, sizeof(cmd), nullptr, 0);
}

void AP_LoRa_SX127x::set_mode(uint8_t mode)
{
    write_register(REG_OP_MODE, op_mode_base | mode);
}

/*
  all common modules use the PA_BOOST output, which gives 2 to 17dBm, or
  20dBm with the high power setting
 */
void AP_LoRa_SX127x::set_tx_power()
{
    const uint8_t PA_BOOST_MAX_POWER = 0xF0;
    if (settings.power_dbm > 17) {
        // +20dBm mode: 5dBm + OutputPower
        const uint8_t power = constrain_int16(settings.power_dbm, 18, 20);
        write_register(REG_PA_DAC, 0x87);
        write_register(REG_OCP, 0x20 | 0x11);     // 140mA
        write_register(REG_PA_CONFIG, PA_BOOST_MAX_POWER | (power - 5));
    } else {
        const uint8_t power = constrain_int16(settings.power_dbm, 2, 17);
        write_register(REG_PA_DAC, 0x84);
        write_register(REG_OCP, 0x20 | 0x0B);     // 100mA
        write_register(REG_PA_CONFIG, PA_BOOST_MAX_POWER | (power - 2));
    }
}

AP_LoRa_Backend::Status AP_LoRa_SX127x::init()
{
    transmitting = false;
    rx_active = false;

    hardware_reset();

    if (read_register(REG_VERSION) != CHIP_VERSION) {
        return Status::NOT_FOUND;
    }

    // LoRa mode can only be entered from sleep mode
    const bool low_band = settings.freq_hz < LOW_BAND_MAX_HZ;
    op_mode_base = low_band ? OP_MODE_LOW_FREQUENCY : 0;
    set_mode(OP_MODE_SLEEP);
    hal.scheduler->delay(10);
    op_mode_base |= OP_MODE_LONG_RANGE;
    set_mode(OP_MODE_SLEEP);
    hal.scheduler->delay(10);
    set_mode(OP_MODE_STANDBY);
    hal.scheduler->delay(1);

    uint8_t bw_code;
    switch (settings.bw_hz) {
    case 62500:
        bw_code = 6;
        break;
    case 125000:
        bw_code = 7;
        break;
    case 250000:
        bw_code = 8;
        break;
    case 500000:
        bw_code = 9;
        break;
    default:
        return Status::NOT_FOUND;
    }

    // step of 32MHz / 2^19
    const uint32_t frf = (uint64_t(settings.freq_hz) << 19) / 32000000U;
    write_register(REG_FRF_MSB, frf >> 16);
    write_register(REG_FRF_MID, frf >> 8);
    write_register(REG_FRF_LSB, frf);

    // the whole FIFO is available to both directions, as they never overlap
    write_register(REG_FIFO_TX_BASE_ADDR, 0);
    write_register(REG_FIFO_RX_BASE_ADDR, 0);

    // maximum gain, high band LNA boost. The gain is then driven by the AGC
    write_register(REG_LNA, 0x23);

    // explicit header, CRC on, AGC on
    write_register(REG_MODEM_CONFIG1, bw_code << 4 | (settings.cr - 4) << 1);
    write_register(REG_MODEM_CONFIG2, settings.sf << 4 | 0x04);
    write_register(REG_MODEM_CONFIG3, 0x04 |
                   (LoRaFrame::low_data_rate_optimise(settings.sf, settings.bw_hz) ? 0x08 : 0));

    write_register(REG_PREAMBLE_MSB, LoRaFrame::PREAMBLE_SYMBOLS >> 8);
    write_register(REG_PREAMBLE_LSB, LoRaFrame::PREAMBLE_SYMBOLS & 0xFF);
    write_register(REG_SYNC_WORD, LoRaFrame::SYNC_WORD);

    // values for SF7 to SF12, and errata 2.3: spurious reception of a LoRa signal
    write_register(REG_DETECTION_THRESHOLD, 0x0A);
    if (settings.bw_hz == 500000) {
        write_register(REG_DETECT_OPTIMIZE, 0xC3);
        // errata 2.1: sensitivity with a 500kHz bandwidth
        write_register(REG_HIGH_BW_OPTIMIZE1, 0x02);
        write_register(REG_HIGH_BW_OPTIMIZE2, low_band ? 0x7F : 0x64);
    } else {
        write_register(REG_DETECT_OPTIMIZE, 0x43);
        write_register(REG_IF_FREQ1, 0x40);
        write_register(REG_IF_FREQ2, 0x00);
        write_register(REG_HIGH_BW_OPTIMIZE1, 0x03);
    }

    set_tx_power();

    write_register(REG_IRQ_FLAGS_MASK, 0);
    start_receive();
    hal.scheduler->delay(1);

    return check_alive() ? Status::OK : Status::NOT_FOUND;
}

void AP_LoRa_SX127x::start_receive()
{
    transmitting = false;
    rx_active = false;
    set_antenna(Antenna::RX);
    write_register(REG_IRQ_FLAGS, 0xFF);
    write_register(REG_FIFO_ADDR_PTR, 0);
    set_mode(OP_MODE_RX_CONTINUOUS);
}

bool AP_LoRa_SX127x::check_alive()
{
    return read_register(REG_OP_MODE) == (op_mode_base | OP_MODE_RX_CONTINUOUS) &&
           read_register(REG_MODEM_CONFIG2) == (settings.sf << 4 | 0x04) &&
           read_register(REG_SYNC_WORD) == LoRaFrame::SYNC_WORD;
}

bool AP_LoRa_SX127x::transmit(const uint8_t *data, uint8_t len)
{
    set_mode(OP_MODE_STANDBY);
    set_antenna(Antenna::TX);

    write_register(REG_FIFO_ADDR_PTR, 0);
    {
        uint8_t cmd[1 + LoRaFrame::MAX_FRAME];
        cmd[0] = REG_FIFO | 0x80;
        memcpy(&cmd[1], data, len);
        WITH_SEMAPHORE(dev.get_semaphore());
        if (!dev.transfer(cmd, 1 + len, nullptr, 0)) {
            return false;
        }
    }
    write_register(REG_PAYLOAD_LENGTH, len);
    write_register(REG_IRQ_FLAGS, 0xFF);
    set_mode(OP_MODE_TX);

    transmitting = true;
    rx_active = false;
    return true;
}

void AP_LoRa_SX127x::read_packet(Packet &pkt)
{
    pkt.len = read_register(REG_RX_NB_BYTES);
    write_register(REG_FIFO_ADDR_PTR, read_register(REG_FIFO_RX_CURRENT_ADDR));
    if (pkt.len > 0) {
        const uint8_t reg = REG_FIFO;
        WITH_SEMAPHORE(dev.get_semaphore());
        if (!dev.transfer(&reg, 1, pkt.data, pkt.len)) {
            pkt.len = 0;
        }
    }

    pkt.snr_db = int8_t(read_register(REG_PKT_SNR_VALUE)) * 0.25f;
    pkt.rssi_dbm = (settings.freq_hz < LOW_BAND_MAX_HZ ? -164 : -157) + read_register(REG_PKT_RSSI_VALUE);
    if (pkt.snr_db < 0) {
        // the RSSI is the one of the noise floor, the signal is below it
        pkt.rssi_dbm += int16_t(pkt.snr_db);
    }
}

AP_LoRa_Backend::Event AP_LoRa_SX127x::poll(Packet &pkt)
{
    const uint8_t irq = read_register(REG_IRQ_FLAGS);

    if (transmitting) {
        if ((irq & IRQ_TX_DONE) == 0) {
            return Event::NONE;
        }
        start_receive();
        return Event::TX_DONE;
    }

    if ((irq & IRQ_RX_DONE) == 0) {
        const uint8_t stat = read_register(REG_MODEM_STAT);
        rx_active = (stat & (MODEM_STAT_SIGNAL_DETECTED |
                             MODEM_STAT_SIGNAL_SYNCHRONIZED |
                             MODEM_STAT_HEADER_VALID)) != 0;
        return Event::NONE;
    }

    rx_active = false;
    const bool damaged = (irq & IRQ_PAYLOAD_CRC_ERROR) != 0;
    if (!damaged) {
        read_packet(pkt);
    }
    write_register(REG_IRQ_FLAGS, 0xFF);
    return damaged ? Event::RX_ERROR : Event::RX_DONE;
}

#endif // AP_LORA_ENABLED
