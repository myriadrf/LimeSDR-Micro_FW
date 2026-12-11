#ifndef LIMESDR_EEPROM_H
#define LIMESDR_EEPROM_H

#include <stdbool.h>
#include <stdint.h>

// Main memory access. Waits while the EEPROM is busy with a previous write. Return false if the EEPROM does not respond.
extern bool EEPROM_Write(uint16_t address, const void *buffer, uint32_t length);
extern bool EEPROM_Read(uint16_t address, void *buffer, uint32_t length);

// Reads the board serial number from the EEPROM identification page.
extern bool EEPROM_ReadSerialNumber(uint64_t* serial);

// Reads the serial number from the identification page into the cache that EEPROM_GetSerialNumber() returns. The cache
// becomes 0 if the identification page is not programmed or cannot be read. Needs the I2C bus initialized.
extern bool EEPROM_LoadSerialNumber(void);
// The cached serial number (EEPROM_LoadSerialNumber()), 0 if it is not known.
extern uint64_t EEPROM_GetSerialNumber(void);

// Reads whether the EEPROM identification page is permanently write protected. Returns false if the EEPROM does not respond.
// The EEPROM write control (WC) pin must be low, otherwise the page reads as locked.
extern bool EEPROM_ReadIdPageLockStatus(bool* locked);

#endif
