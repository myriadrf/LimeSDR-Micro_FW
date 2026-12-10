#ifndef LIMESDR_MICRO_MCLK1_H
#define LIMESDR_MICRO_MCLK1_H

#include <stdbool.h>
#include <stdint.h>

struct lms7002m_context;

// LMS7002M MCLK1 is the LA9310 DCS_CLK, which also clocks the LA9310 platform (platform clock = DCS_CLK * 4).
// If MCLK1 stops, the LA9310 halts and takes the host's PCIe bus down with it, so the LMS7002M blocks that make
// MCLK1 must stay configured and powered at all times.
//
// MCLK1 route: CGEN -> FCLKH -> DAC1 clock -> TxTSPCLKA -> MCLK1, so MCLK1 = CGEN.
// The ADC gets FCLKL = CGEN, it is not used for streaming (the LA9310 has its own ADCs), but ADC1 is kept powered:
// older firmware routes MCLK1 from RxTSPCLKA, and it can be loaded over this one without an LMS7002M reset.
// RxTSPCLKA = ADC clock / 4 = MCLK1 / 4; the host calibrations measure the loopback with the RxTSP RSSI, so FCLKL
// is not divided further. Compared to the RxTSPCLKA route, where MCLK1 = RxTSPCLKA, CGEN runs 4 times slower.
#define MCLK1_SRC_TXTSPCLKA 2 // MCLK1SRC values without the TSP clock dividers
#define MCLK1_SRC_RXTSPCLKA 3
#define MCLK1_SRC MCLK1_SRC_TXTSPCLKA
#define MCLK1_EN_ADCCLKH_CLKGN 1 // FCLKH to DAC, FCLKL to ADC
#define MCLK1_CLKH_OV_CLKL_CGEN 0 // FCLKL = FCLKH
// FCLKL = FCLKH / 4 while MCLK1 switches over from the RxTSPCLKA route, where TxTSPCLKA = FCLKL then equals RxTSPCLKA
#define MCLK1_CLKH_OV_CLKL_CGEN_SWITCH 2
#define MCLK1_CGEN_HZ(mclk1_hz) (mclk1_hz) // CGEN frequency that makes the given MCLK1 frequency
#define MCLK1_FROM_CGEN_HZ(cgen_hz) (cgen_hz) // and the inverse

#define PLATFORM_CLOCK_FROM_DCS(dcs_clk_hz) ((dcs_clk_hz) * 4)
// Highest DCS_CLK the LA9310 is run at, the platform clock is then 640MHz.
#define LA9310_DCS_CLK_MAX_HZ 160000000

/// @brief Applies the MCLK1 invariants to an LMS7002M register write that comes from the host.
///
/// Fields that keep MCLK1 alive are forced to their required values: the MCLK1 source, the AFE global power and
/// the power of both ADC1 and DAC1 (the RxTSPCLKA and TxTSPCLKA sources), the digital power of the channel A path
/// MCLK1 comes from, the CGEN direct control and the 4-wire SPI mode the firmware needs to read the chip back.
/// The CGEN registers (frequency, power, FCLKH/FCLKL routing and dividers) belong to the firmware: they are
/// changed through LIME_M4_SET_SYSTEM_CLOCK_FREQUENCY and LIME_M4_SET_REFERENCE_CLOCK_FREQUENCY only, and host writes to them are dropped.
///
/// @param addr The register address.
/// @param value In: the value the host writes. Out: the value to write.
/// @return false if the write must be dropped.
bool mclk1_filter_host_write(uint16_t addr, uint16_t *value);

/// @brief Calculates the MCLK1 frequency from the current LMS7002M configuration, whatever its routing.
uint32_t mclk1_get_frequency(struct lms7002m_context *soc);

#endif
