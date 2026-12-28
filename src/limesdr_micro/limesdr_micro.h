#ifndef LIMESDR_MICRO_H
#define LIMESDR_MICRO_H

#include "la9310_dcs_api.h"

#include <stdint.h>

// ADCs and DAC that are in use (vDcsInit() masks)
#define LA9310_ADC_MASK 0xF
#define LA9310_DAC_MASK 0x1
// Highest DCS_CLK at which the ADCs and the DAC run at half of DCS_CLK by default, above it they run at DCS_CLK.
// The host chooses the rates itself with LIME_M4_SET_SYSTEM_CLOCK_FREQUENCY.
#define LA9310_DCS_HALF_RATE_MAX_HZ 80000000

/// Powers up the ADCs and the DAC in use, at the default converter rate for dcs_clk_hz (LA9310_DCS_HALF_RATE_MAX_HZ).
static inline void limesdr_micro_dcs_init(uint32_t dcs_clk_hz)
{
    const int half_rate = dcs_clk_hz <= LA9310_DCS_HALF_RATE_MAX_HZ;
    vDcsInit(LA9310_ADC_MASK, half_rate ? LA9310_ADC_MASK : 0, LA9310_DAC_MASK, half_rate ? LA9310_DAC_MASK : 0);
}

int initialize_lms7002m_clock_generator();
int LMS64C_protocol_init(void);

extern uint8_t hardware_version;

int limesdr_micro_initialize(void);
/// Loads the LMS7002M VCO CSW prediction models stored in the EEPROM, models that are not stored (or all of them if the
/// stored block is not valid) get the built-in defaults. Needs the I2C bus initialized.
/// @return bit per enum lms7002m_vco_csw_model_id, set if the model was loaded from the EEPROM
uint32_t limesdr_micro_load_vco_csw_models(void);
struct spi_speed_payload;
struct spi_speed_status_payload;
struct i2c_speed_payload;
struct i2c_speed_status_payload;
// LIME_M4_SPI_SPEED and LIME_M4_I2C_SPEED: apply the request and report the resulting settings
void limesdr_micro_spi_speed(const struct spi_speed_payload *request, struct spi_speed_status_payload *status);
void limesdr_micro_i2c_speed(const struct i2c_speed_payload *request, struct i2c_speed_status_payload *status);

struct sx_frequency_payload;
struct sx_frequency_status_payload;
// LIME_M4_SET_FREQUENCY_SX: tunes the LMS7002M synthesizer and sets its TDD mode, reports the result and timing
void limesdr_micro_set_frequency_sx(const struct sx_frequency_payload *request, struct sx_frequency_status_payload *status);

struct lms7002m_poll_payload;
struct lms7002m_poll_status_payload;
// LIME_M4_LMS7002M_POLL
void limesdr_micro_lms7002m_poll(const struct lms7002m_poll_payload *request, struct lms7002m_poll_status_payload *status);

struct LA931xDspiInstance;
/// LMS7002M SPI frames (bit 31 write, address 30:16, data 15:0), each with its own chip select. miso receives the data
/// of the read frames. @return 0, or -1 on a DSPI timeout
int32_t lms7002m_spi_frames(struct LA931xDspiInstance *dspi, const uint32_t *mosi, uint32_t *miso, uint32_t count);
/// ADF4002 SPI writes, 24 bit words (bits 23:0, MSB first, control bits 1:0 select the latch), each with its own LE
/// (chip select) pulse. @return 0, or -1 on a DSPI timeout
int32_t adf4002_spi_write(struct LA931xDspiInstance *dspi, const uint32_t *words, uint32_t count);

// Sets the SPI and I2C bus dividers for a new LA9310 platform clock.
void limesdr_micro_set_bus_clocks(uint32_t platform_clock);
/// Sets the SPI bus to the default (known good) settings and the I2C bus for the highest platform clock that a CGEN
/// change can reach, so that neither is overclocked while the platform clock moves. Call
/// limesdr_micro_set_bus_clocks() once the platform clock is known again.
void limesdr_micro_set_transient_bus_clocks(uint32_t platform_clock_max);

/// @param adc_rate_mask, dac_rate_mask Converters that run at half of DCS_CLK, a set bit selects half rate.
/// @param dcs_clk_q20 DCS_CLK frequency in units of 2^-20 Hz (LMS7002M_HZ_TO_Q20())
int limesdr_micro_set_dcs_clk_q20(uint64_t dcs_clk_q20, uint32_t adc_rate_mask, uint32_t dac_rate_mask);

/// Sets the PPSDO's expected clock to the actual frequency CGEN makes, which is the nearest PLL step to the requested one.
void limesdr_micro_update_ppsdo_clock(void);

#endif