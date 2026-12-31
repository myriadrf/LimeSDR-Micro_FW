#ifndef LIMESDR_MICRO_RX_AGC_H
#define LIMESDR_MICRO_RX_AGC_H

#include <stdint.h>

struct rx_agc_config_payload;
struct rx_agc_status_payload;

// Rx automatic gain control, see LIME_M4_RX_AGC_CONFIG in m4_commands.h

/// LIME_M4_RX_AGC_CONFIG, also reports the status
void rx_agc_configure(const struct rx_agc_config_payload *config, struct rx_agc_status_payload *status);
/// LIME_M4_RX_AGC_GET_STATUS
void rx_agc_get_status(struct rx_agc_status_payload *status);

/// Runs the control loop. Does not block, call it continuously.
void rx_agc_process(void);

#define RX_AGC_HOST_WRITE_MAX_FRAMES 10
/// Makes the SPI frames for an LMS7002M register write that comes from the host. While the AGC is on, gains are copied to
/// the alternative gain registers and the fields that belong to the AGC are kept.
/// @param value In: the value the host writes. Out: the value to write.
/// @param frames Space for RX_AGC_HOST_WRITE_MAX_FRAMES
/// @return number of frames
uint32_t rx_agc_host_write(uint16_t addr, uint16_t *value, uint32_t *frames);

/// To be called after the LMS7002M's 0x0020 (MAC) may have been written other than through rx_agc_host_write()
void rx_agc_mac_changed(void);

#endif
