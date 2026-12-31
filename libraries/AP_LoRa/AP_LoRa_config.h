#pragma once

#include <AP_HAL/AP_HAL_Boards.h>

/*
  On a flight controller this is enabled from hwdef.dat, once the radio
  has been declared as an SPI device named "lora":

    SPIDEV lora SPI3 DEVID1 LORA_CS MODE0 8*MHZ 8*MHZ
    define AP_LORA_ENABLED 1
 */
#ifndef AP_LORA_ENABLED
#if CONFIG_HAL_BOARD == HAL_BOARD_SITL && !defined(HAL_BUILD_AP_PERIPH)
#define AP_LORA_ENABLED 1
#else
#define AP_LORA_ENABLED 0
#endif
#endif

// name of the radio in the SPI device table of hwdef.dat
#ifndef AP_LORA_SPI_NAME
#define AP_LORA_SPI_NAME "lora"
#endif

// number of the serial port. The other libraries registering serial ports
// use numbers from 21 to 69, see AP_SERIALMANAGER_*_PORT_1
#ifndef AP_LORA_SERIAL_PORT_ID
#define AP_LORA_SERIAL_PORT_ID 91
#endif

// GPIO numbers of the control pins, as set by GPIO(n) in hwdef.dat. -1: not connected
#ifndef AP_LORA_RESET_PIN
#define AP_LORA_RESET_PIN -1
#endif

// SX126x only
#ifndef AP_LORA_BUSY_PIN
#define AP_LORA_BUSY_PIN -1
#endif

// antenna switch of modules that do not drive it by themselves. Active high
#ifndef AP_LORA_RXEN_PIN
#define AP_LORA_RXEN_PIN -1
#endif

#ifndef AP_LORA_TXEN_PIN
#define AP_LORA_TXEN_PIN -1
#endif

// SX126x only: supply voltage in mV of a TCXO powered by DIO3. 0: plain crystal
#ifndef AP_LORA_TCXO_MV
#define AP_LORA_TCXO_MV 0
#endif

// SX126x only: 1 to use the DC-DC converter of the chip, which saves a few
// mA but needs an inductor on the board. The default works on all boards
#ifndef AP_LORA_SX126X_DCDC
#define AP_LORA_SX126X_DCDC 0
#endif

// files holding the 256 bit key, as 64 hexadecimal digits. The second one
// is for boards without any storage: it is embedded in the firmware
#ifndef AP_LORA_KEY_FILE
#define AP_LORA_KEY_FILE HAL_BOARD_STORAGE_DIRECTORY "/lora.key"
#endif

#ifndef AP_LORA_KEY_FILE_ROMFS
#define AP_LORA_KEY_FILE_ROMFS "@ROMFS/lora.key"
#endif
