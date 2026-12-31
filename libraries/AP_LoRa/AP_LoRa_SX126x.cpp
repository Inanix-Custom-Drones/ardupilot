/*
  driver for the Semtech SX126x family in LoRa mode. Command names,
  values and workarounds are from the SX1261/2 datasheet rev. 2.1
 */
#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include "AP_LoRa_SX126x.h"

#include <AP_Math/AP_Math.h>

extern const AP_HAL::HAL& hal;

#define CMD_CLEAR_IRQ_STATUS            0x02
#define CMD_CLEAR_DEVICE_ERRORS         0x07
#define CMD_SET_DIO_IRQ_PARAMS          0x08
#define CMD_WRITE_REGISTER              0x0D
#define CMD_WRITE_BUFFER                0x0E
#define CMD_GET_IRQ_STATUS              0x12
#define CMD_GET_RX_BUFFER_STATUS        0x13
#define CMD_GET_PACKET_STATUS           0x14
#define CMD_GET_DEVICE_ERRORS           0x17
#define CMD_READ_REGISTER               0x1D
#define CMD_READ_BUFFER                 0x1E
#define CMD_SET_STANDBY                 0x80
#define CMD_SET_RX                      0x82
#define CMD_SET_TX                      0x83
#define CMD_SET_RF_FREQUENCY            0x86
#define CMD_CALIBRATE                   0x89
#define CMD_SET_PACKET_TYPE             0x8A
#define CMD_SET_MODULATION_PARAMS       0x8B
#define CMD_SET_PACKET_PARAMS           0x8C
#define CMD_SET_TX_PARAMS               0x8E
#define CMD_SET_BUFFER_BASE_ADDRESS     0x8F
#define CMD_SET_RX_TX_FALLBACK_MODE     0x93
#define CMD_SET_PA_CONFIG               0x95
#define CMD_SET_REGULATOR_MODE          0x96
#define CMD_SET_DIO3_AS_TCXO_CTRL       0x97
#define CMD_CALIBRATE_IMAGE             0x98
#define CMD_SET_DIO2_AS_RF_SWITCH_CTRL  0x9D
#define CMD_GET_STATUS                  0xC0

#define REG_IQ_POLARITY                 0x0736
#define REG_SYNC_WORD                   0x0740
#define REG_TX_MODULATION               0x0889
#define REG_RX_GAIN                     0x08AC
#define REG_TX_CLAMP_CONFIG             0x08D8

#define STANDBY_RC                      0x00
#define STANDBY_XOSC                    0x01

#define IRQ_TX_DONE                     0x0001
#define IRQ_RX_DONE                     0x0002
#define IRQ_PREAMBLE_DETECTED           0x0004
#define IRQ_HEADER_VALID                0x0010
#define IRQ_HEADER_ERROR                0x0020
#define IRQ_CRC_ERROR                   0x0040
#define IRQ_ALL                         0x43FF

#define ERROR_XOSC_START                0x0020
#define CHIP_MODE_RX                    5

// the 8 bit sync word of the SX127x is spread over two registers
static const uint8_t sync_word[2] {
    (LoRaFrame::SYNC_WORD & 0xF0) | 0x04,
    uint8_t(LoRaFrame::SYNC_WORD << 4) | 0x04,
};

/*
  the radio raises BUSY while it cannot take a command. The SPI bus is
  not held meanwhile
 */
bool AP_LoRa_SX126x::wait_while_busy()
{
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL
    // the simulated radio is never busy, and short delays are not possible
    return true;
#endif
    const int16_t busy_pin = AP_LORA_BUSY_PIN;
    if (busy_pin < 0) {
        // enough for all the commands used outside of init()
        hal.scheduler->delay_microseconds(200);
        return true;
    }
    const uint32_t start_us = AP_HAL::micros();
    while (hal.gpio->read(busy_pin)) {
        if (AP_HAL::micros() - start_us > 20000) {
            return false;
        }
        hal.scheduler->delay_microseconds(20);
    }
    return true;
}

bool AP_LoRa_SX126x::command(uint8_t opcode, const uint8_t *args, uint8_t len)
{
    uint8_t cmd[9];
    if (len >= sizeof(cmd) || !wait_while_busy()) {
        return false;
    }
    cmd[0] = opcode;
    memcpy(&cmd[1], args, len);
    WITH_SEMAPHORE(dev.get_semaphore());
    return dev.transfer(cmd, 1 + len, nullptr, 0);
}

bool AP_LoRa_SX126x::query(uint8_t opcode, uint8_t *reply, uint8_t len, uint8_t &status)
{
    uint8_t buf[4];
    if (len >= sizeof(buf) || !wait_while_busy()) {
        return false;
    }
    WITH_SEMAPHORE(dev.get_semaphore());
    if (!dev.transfer(&opcode, 1, buf, 1 + len)) {
        return false;
    }
    status = buf[0];
    if (len > 0) {
        memcpy(reply, &buf[1], len);
    }
    return true;
}

bool AP_LoRa_SX126x::write_registers(uint16_t reg, const uint8_t *data, uint8_t len)
{
    uint8_t args[2 + 4];
    if (len > 4) {
        return false;
    }
    args[0] = reg >> 8;
    args[1] = reg & 0xFF;
    memcpy(&args[2], data, len);
    return command(CMD_WRITE_REGISTER, args, 2 + len);
}

bool AP_LoRa_SX126x::read_registers(uint16_t reg, uint8_t *data, uint8_t len)
{
    if (!wait_while_busy()) {
        return false;
    }
    const uint8_t cmd[4] { CMD_READ_REGISTER, uint8_t(reg >> 8), uint8_t(reg & 0xFF), 0 };
    WITH_SEMAPHORE(dev.get_semaphore());
    return dev.transfer(cmd, sizeof(cmd), data, len);
}

void AP_LoRa_SX126x::update_register_bits(uint16_t reg, uint8_t clear, uint8_t set)
{
    uint8_t value;
    if (!read_registers(reg, &value, 1)) {
        return;
    }
    value = (value & ~clear) | set;
    write_registers(reg, &value, 1);
}

/*
  start the oscillator and calibrate everything that depends on it
 */
bool AP_LoRa_SX126x::start_oscillator()
{
    const uint8_t no_error[2] {};
    command(CMD_CLEAR_DEVICE_ERRORS, no_error, sizeof(no_error));

    const uint16_t tcxo_mv = AP_LORA_TCXO_MV;
    if (tcxo_mv != 0) {
        static const uint16_t voltages[] { 1600, 1700, 1800, 2200, 2400, 2700, 3000, 3300 };
        uint8_t code = 0;
        while (code < ARRAY_SIZE(voltages)-1 && voltages[code+1] <= tcxo_mv) {
            code++;
        }
        const uint32_t startup_steps = 5 * 64;           // 5ms, in steps of 15.625us
        const uint8_t tcxo[4] { code, uint8_t(startup_steps >> 16), uint8_t(startup_steps >> 8), uint8_t(startup_steps) };
        command(CMD_SET_DIO3_AS_TCXO_CTRL, tcxo, sizeof(tcxo));
    }

    const uint8_t calibrate_all = 0x7F;
    command(CMD_CALIBRATE, &calibrate_all, 1);
    hal.scheduler->delay(12);

    // the oscillator fails to start if a TCXO is present but not declared
    uint8_t errors[2];
    uint8_t status;
    if (!query(CMD_GET_DEVICE_ERRORS, errors, sizeof(errors), status)) {
        return false;
    }
    return ((errors[0] << 8 | errors[1]) & ERROR_XOSC_START) == 0;
}

/*
  tune the image rejection to the band in use
 */
void AP_LoRa_SX126x::calibrate_image()
{
    static const struct {
        uint16_t min_mhz;
        uint16_t max_mhz;
        uint8_t args[2];
    } bands[] {
        { 430, 440, { 0x6B, 0x6F } },
        { 470, 510, { 0x75, 0x81 } },
        { 779, 787, { 0xC1, 0xC5 } },
        { 863, 870, { 0xD7, 0xDB } },
        { 902, 928, { 0xE1, 0xE9 } },
    };
    const uint16_t mhz = settings.freq_hz / 1000000U;
    uint8_t args[2] { uint8_t((mhz - 4) / 4), uint8_t((mhz + 7) / 4) };
    for (const auto &band : bands) {
        if (mhz >= band.min_mhz && mhz <= band.max_mhz) {
            memcpy(args, band.args, sizeof(args));
        }
    }
    command(CMD_CALIBRATE_IMAGE, args, sizeof(args));
    hal.scheduler->delay(5);
}

void AP_LoRa_SX126x::set_tx_power()
{
    int8_t power;
    if (is_sx1261) {
        const uint8_t pa_config[4] { 0x04, 0x00, 0x01, 0x01 };
        command(CMD_SET_PA_CONFIG, pa_config, sizeof(pa_config));
        power = constrain_int16(settings.power_dbm, -17, 14);
    } else {
        // datasheet 15.2: better resistance to antenna mismatch
        update_register_bits(REG_TX_CLAMP_CONFIG, 0, 0x1E);
        const uint8_t pa_config[4] { 0x04, 0x07, 0x00, 0x01 };
        command(CMD_SET_PA_CONFIG, pa_config, sizeof(pa_config));
        power = constrain_int16(settings.power_dbm, -9, 22);
    }
    const uint8_t ramp_200us = 0x04;
    const uint8_t tx_params[2] { uint8_t(power), ramp_200us };
    command(CMD_SET_TX_PARAMS, tx_params, sizeof(tx_params));
}

/*
  explicit header, CRC on, standard IQ. In receive mode len is the maximum
 */
void AP_LoRa_SX126x::set_packet_length(uint8_t len)
{
    const uint8_t params[6] {
        LoRaFrame::PREAMBLE_SYMBOLS >> 8, LoRaFrame::PREAMBLE_SYMBOLS & 0xFF,
        0x00, len, 0x01, 0x00
    };
    command(CMD_SET_PACKET_PARAMS, params, sizeof(params));
    // datasheet 15.4: bit 2 must be set for the standard IQ polarity
    update_register_bits(REG_IQ_POLARITY, 0, 0x04);
}

AP_LoRa_Backend::Status AP_LoRa_SX126x::init()
{
    transmitting = false;
    rx_active = false;
    rx_flags = 0;

    uint8_t bw_code;
    switch (settings.bw_hz) {
    case 62500:
        bw_code = 0x03;
        break;
    case 125000:
        bw_code = 0x04;
        break;
    case 250000:
        bw_code = 0x05;
        break;
    case 500000:
        bw_code = 0x06;
        break;
    default:
        return Status::NOT_FOUND;
    }

    hardware_reset();

    const uint8_t standby = STANDBY_RC;
    if (!command(CMD_SET_STANDBY, &standby, 1)) {
        return Status::NOT_FOUND;
    }

    // there is no identification register: see if the sync word can be
    // written and read back
    uint8_t check[2] {};
    if (!write_registers(REG_SYNC_WORD, sync_word, sizeof(sync_word)) ||
        !read_registers(REG_SYNC_WORD, check, sizeof(check)) ||
        memcmp(check, sync_word, sizeof(check)) != 0) {
        return Status::NOT_FOUND;
    }

    const uint8_t regulator = AP_LORA_SX126X_DCDC;
    command(CMD_SET_REGULATOR_MODE, &regulator, 1);

    if (!start_oscillator()) {
        return Status::OSCILLATOR_ERROR;
    }
    calibrate_image();

    // keep the oscillator running between transmission and reception, for
    // a quick turnaround
    const uint8_t fallback_xosc = 0x30;
    command(CMD_SET_RX_TX_FALLBACK_MODE, &fallback_xosc, 1);

    // on most modules DIO2 drives the antenna switch
    const uint8_t enable = 1;
    command(CMD_SET_DIO2_AS_RF_SWITCH_CTRL, &enable, 1);

    const uint8_t packet_type_lora = 0x01;
    command(CMD_SET_PACKET_TYPE, &packet_type_lora, 1);

    // step of 32MHz / 2^25
    const uint32_t frf = (uint64_t(settings.freq_hz) << 25) / 32000000U;
    const uint8_t freq[4] { uint8_t(frf >> 24), uint8_t(frf >> 16), uint8_t(frf >> 8), uint8_t(frf) };
    command(CMD_SET_RF_FREQUENCY, freq, sizeof(freq));

    set_tx_power();

    const uint8_t base_address[2] {};
    command(CMD_SET_BUFFER_BASE_ADDRESS, base_address, sizeof(base_address));

    const uint8_t modulation[4] {
        settings.sf, bw_code, uint8_t(settings.cr - 4),
        LoRaFrame::low_data_rate_optimise(settings.sf, settings.bw_hz)
    };
    command(CMD_SET_MODULATION_PARAMS, modulation, sizeof(modulation));

    // datasheet 15.1: modulation quality with a 500kHz bandwidth
    if (settings.bw_hz == 500000) {
        update_register_bits(REG_TX_MODULATION, 0x04, 0);
    } else {
        update_register_bits(REG_TX_MODULATION, 0, 0x04);
    }

    const uint8_t boosted_gain = 0x96;
    write_registers(REG_RX_GAIN, &boosted_gain, 1);

    const uint8_t irq_params[8] { IRQ_ALL >> 8, IRQ_ALL & 0xFF, IRQ_ALL >> 8, IRQ_ALL & 0xFF };
    command(CMD_SET_DIO_IRQ_PARAMS, irq_params, sizeof(irq_params));

    start_receive();
    // a TCXO takes 5ms to start
    hal.scheduler->delay(10);

    return check_alive() ? Status::OK : Status::NOT_FOUND;
}

void AP_LoRa_SX126x::clear_irq(uint16_t flags)
{
    const uint8_t args[2] { uint8_t(flags >> 8), uint8_t(flags & 0xFF) };
    command(CMD_CLEAR_IRQ_STATUS, args, sizeof(args));
}

void AP_LoRa_SX126x::start_receive()
{
    transmitting = false;
    rx_active = false;
    rx_flags = 0;
    set_antenna(Antenna::RX);
    set_packet_length(LoRaFrame::MAX_FRAME);
    clear_irq(IRQ_ALL);
    const uint8_t continuous[3] { 0xFF, 0xFF, 0xFF };
    command(CMD_SET_RX, continuous, sizeof(continuous));
}

bool AP_LoRa_SX126x::check_alive()
{
    uint8_t status;
    uint8_t check[2];
    return query(CMD_GET_STATUS, nullptr, 0, status) &&
           ((status >> 4) & 0x07) == CHIP_MODE_RX &&
           read_registers(REG_SYNC_WORD, check, sizeof(check)) &&
           memcmp(check, sync_word, sizeof(check)) == 0;
}

bool AP_LoRa_SX126x::transmit(const uint8_t *data, uint8_t len)
{
    const uint8_t standby = STANDBY_XOSC;
    if (!command(CMD_SET_STANDBY, &standby, 1)) {
        return false;
    }
    set_antenna(Antenna::TX);
    set_packet_length(len);
    clear_irq(IRQ_ALL);
    if (!wait_while_busy()) {
        return false;
    }
    {
        uint8_t cmd[2 + LoRaFrame::MAX_FRAME];
        cmd[0] = CMD_WRITE_BUFFER;
        cmd[1] = 0;
        memcpy(&cmd[2], data, len);
        WITH_SEMAPHORE(dev.get_semaphore());
        if (!dev.transfer(cmd, 2 + len, nullptr, 0)) {
            return false;
        }
    }
    const uint8_t no_timeout[3] {};
    transmitting = command(CMD_SET_TX, no_timeout, sizeof(no_timeout));
    rx_active = false;
    return transmitting;
}

bool AP_LoRa_SX126x::read_packet(Packet &pkt)
{
    uint8_t status;
    uint8_t buffer_status[2];
    uint8_t packet_status[3];
    if (!query(CMD_GET_RX_BUFFER_STATUS, buffer_status, sizeof(buffer_status), status) ||
        !query(CMD_GET_PACKET_STATUS, packet_status, sizeof(packet_status), status) ||
        !wait_while_busy()) {
        return false;
    }
    pkt.len = buffer_status[0];
    pkt.snr_db = int8_t(packet_status[1]) * 0.25f;
    // for a signal below the noise floor, use the estimate made after despreading
    pkt.rssi_dbm = -int16_t(packet_status[pkt.snr_db < 0 ? 2 : 0]) / 2;
    if (pkt.len == 0) {
        return false;
    }
    const uint8_t cmd[3] { CMD_READ_BUFFER, buffer_status[1], 0 };
    WITH_SEMAPHORE(dev.get_semaphore());
    return dev.transfer(cmd, sizeof(cmd), pkt.data, pkt.len);
}

AP_LoRa_Backend::Event AP_LoRa_SX126x::poll(Packet &pkt)
{
    uint8_t reply[2];
    uint8_t status;
    if (!query(CMD_GET_IRQ_STATUS, reply, sizeof(reply), status)) {
        return Event::NONE;
    }
    const uint16_t irq = reply[0] << 8 | reply[1];

    if (transmitting) {
        if ((irq & IRQ_TX_DONE) == 0) {
            return Event::NONE;
        }
        start_receive();
        return Event::TX_DONE;
    }

    if (irq & IRQ_RX_DONE) {
        const bool ok = (irq & IRQ_CRC_ERROR) == 0 && read_packet(pkt);
        clear_irq(IRQ_ALL);
        rx_active = false;
        rx_flags = 0;
        return ok ? Event::RX_DONE : Event::RX_ERROR;
    }

    const uint16_t flags = irq & (IRQ_PREAMBLE_DETECTED | IRQ_HEADER_VALID | IRQ_HEADER_ERROR);
    const uint32_t now_ms = AP_HAL::millis();
    if (flags != rx_flags) {
        rx_flags = flags;
        rx_flags_ms = now_ms;
    }
    if (flags == 0) {
        rx_active = false;
        return Event::NONE;
    }

    // the header must follow the preamble, and the end of the packet the header
    const uint32_t timeout_us = (flags & IRQ_HEADER_VALID) != 0 ?
        LoRaFrame::airtime_us(settings.sf, settings.bw_hz, settings.cr, LoRaFrame::MAX_FRAME) :
        24 * LoRaFrame::symbol_time_us(settings.sf, settings.bw_hz);
    rx_active = (flags & IRQ_HEADER_ERROR) == 0 && now_ms - rx_flags_ms <= 5 + timeout_us / 1000;
    if (!rx_active) {
        clear_irq(flags);
        rx_flags = 0;
    }
    return Event::NONE;
}

#endif // AP_LORA_ENABLED
