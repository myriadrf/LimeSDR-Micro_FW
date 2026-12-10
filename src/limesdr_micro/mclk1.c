#include "mclk1.h"

#include "limesuiteng/embedded/lms7002m/lms7002m.h"
#include "lms7002m/csr_data.h"
#include "lms7002m/spi.h"

static inline uint16_t csr_mask(const struct lms7002m_csr csr)
{
    return (uint16_t)(((1u << (csr.msb - csr.lsb + 1)) - 1) << csr.lsb);
}

static inline uint16_t csr_value(const struct lms7002m_csr csr, uint16_t value)
{
    return (uint16_t)(value << csr.lsb) & csr_mask(csr);
}

static inline bool mclk1_from_rx(uint8_t mclk1src)
{
    return (mclk1src & 1) != 0;
}

// Replaces the masked bits of value with the required ones
static inline uint16_t force_bits(uint16_t value, uint16_t mask, uint16_t required)
{
    return (value & ~mask) | (required & mask);
}

bool mclk1_filter_host_write(uint16_t addr, uint16_t *value)
{
    const bool rx = mclk1_from_rx(MCLK1_SRC);

    // CGEN block. 0x008C bits 15:12 are read only.
    if (addr >= LMS7002M_EN_G_CGEN.address && addr <= LMS7002M_CP2_CGEN.address)
        return false;

    switch (addr)
    {
    case 0x0020: {
        // Channel A power control of the TSP that MCLK1 comes from. The resets and MAC are left to the host.
        const struct lms7002m_csr en = rx ? LMS7002M_RXEN_A : LMS7002M_TXEN_A;
        *value = force_bits(*value, csr_mask(en), csr_value(en, 1));
        break;
    }
    case 0x0021:
        // 4-wire SPI, the firmware reads the LMS7002M back to manage CGEN
        *value = force_bits(*value, csr_mask(LMS7002M_SPIMODE), csr_value(LMS7002M_SPIMODE, 1));
        break;
    case 0x002B:
        *value = force_bits(*value, csr_mask(LMS7002M_MCLK1SRC), csr_value(LMS7002M_MCLK1SRC, MCLK1_SRC));
        break;
    case 0x0081:
        // CGEN power stays under the direct control the firmware configured it with
        *value = force_bits(*value, csr_mask(LMS7002M_EN_DIR_CGEN), csr_value(LMS7002M_EN_DIR_CGEN, 0));
        break;
    case 0x0082: {
        // The AFE, ADC1 and DAC1 stay powered, whichever is on the MCLK1 route, so that any firmware version,
        // including older ones that route MCLK1 from RxTSPCLKA, finds both sources running. Channel B is left to the host.
        const uint16_t mask =
            csr_mask(LMS7002M_PD_AFE) | csr_mask(LMS7002M_PD_RX_AFE1) | csr_mask(LMS7002M_PD_TX_AFE1) | csr_mask(LMS7002M_EN_G_AFE);
        *value = force_bits(*value, mask, csr_value(LMS7002M_EN_G_AFE, 1));
        break;
    }
    default:
        break;
    }
    return true;
}

uint32_t mclk1_get_frequency(struct lms7002m_context *soc)
{
    const uint8_t mclk1src = lms7002m_spi_read_csr(soc, LMS7002M_MCLK1SRC);
    const bool rx = mclk1_from_rx(mclk1src);
    uint32_t frequency = lms7002m_get_reference_clock_tsp(soc, !rx);
    // MCLK1SRC 0 and 1 are the TSP clocks after their dividers, which divide by 2 * (N + 1) when enabled
    if (mclk1src < 2 && lms7002m_spi_read_csr(soc, rx ? LMS7002M_RXDIVEN : LMS7002M_TXDIVEN))
        frequency /= 2 * (lms7002m_spi_read_csr(soc, rx ? LMS7002M_RXTSPCLKA_DIV : LMS7002M_TXTSPCLKA_DIV) + 1);
    return frequency;
}
