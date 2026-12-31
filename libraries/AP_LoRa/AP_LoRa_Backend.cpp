#include "AP_LoRa_config.h"

#if AP_LORA_ENABLED

#include "AP_LoRa_Backend.h"

extern const AP_HAL::HAL& hal;

void AP_LoRa_Backend::setup_output(int16_t pin, uint8_t value)
{
    if (pin < 0) {
        return;
    }
    hal.gpio->pinMode(pin, HAL_GPIO_OUTPUT);
    hal.gpio->write(pin, value);
}

/*
  NRESET is active low on both chip families. Without a reset pin, the
  initialisation sequences rely on software only
 */
void AP_LoRa_Backend::hardware_reset()
{
    setup_output(AP_LORA_RXEN_PIN, 0);
    setup_output(AP_LORA_TXEN_PIN, 0);

    setup_output(AP_LORA_RESET_PIN, 0);
    hal.scheduler->delay(2);
    setup_output(AP_LORA_RESET_PIN, 1);
    hal.scheduler->delay(10);
}

void AP_LoRa_Backend::set_antenna(Antenna path)
{
    // never enable both paths at the same time
    if (path == Antenna::RX) {
        setup_output(AP_LORA_TXEN_PIN, 0);
        setup_output(AP_LORA_RXEN_PIN, 1);
    } else {
        setup_output(AP_LORA_RXEN_PIN, 0);
        setup_output(AP_LORA_TXEN_PIN, 1);
    }
}

#endif // AP_LORA_ENABLED
