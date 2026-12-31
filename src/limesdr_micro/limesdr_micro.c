#include "la9310_i2cAPI.h"
#include "fsl_dspi.h"
#include "la9310_pinmux.h"

#include "io.h"
#include "log.h"
#include "immap.h"
#include "la9310.h"
#include "serial_ns16550.h"
#include "la9310_dcs_api.h"
#include "ppsdo/ppsdo.h"
#include "ppsdo/gps.h"
#include "phytimer.h"
#include "la9310_host_if.h"
#include "limesdr_micro.h"
#include "mclk1.h"
#include "m4_commands.h"
#include "eeprom.h"
#include "profiling.h"

#include "limesuiteng/embedded/lms7002m/lms7002m.h"
#include "lms7002m/spi.h"
#include "lms7002m/csr_data.h"

#include <string.h>

// LMS7002M SPI is specified up to 50MHz, but with a real 40MHz SCK the readbacks get corrupted on this
// board (CGEN tuning failed), so stay at 20MHz, which reads back reliably.
#define LMS7002M_SPI_SPEED_HZ 20000000
#define LMS7002M_SPI_MAX_SPEED_HZ 50000000 // LMS7002M specification
_Static_assert(LMS7002M_SPI_SPEED_HZ <= LMS7002M_SPI_MAX_SPEED_HZ, "LMS7002M SPI speed out of spec");
// The board's I2C devices are specified up to 400kHz: AD5693 DAC (standard/fast mode only), TMP1075 (above 400kHz
// only in high speed mode, with an Hs master code), MCP23017 (1.7MHz only with a 4.5-5.5V supply). Faster speeds are
// accepted by LIME_M4_I2C_SPEED for testing only.
#define I2C_MAX_SPEED_HZ 1000000
#define I2C_MIN_SPEED_HZ 10000

// Bus settings, changed at runtime by LIME_M4_SPI_SPEED and LIME_M4_I2C_SPEED for testing
static uint32_t spi_speed_hz = LMS7002M_SPI_SPEED_HZ;
static uint32_t spi_sample = SPI_SPEED_SAMPLE_CLASSIC;
static uint32_t i2c_speed_hz = LA9310_I2C_FREQ;
const uint8_t i2c_expander_addr = 0x20;

la9310_dspi_t g_dspi;
struct lms7002m_context *rfsoc = NULL;

extern uint16_t ReadXODAC_EEPROM();
extern void SetXODAC(uint16_t value);

uint8_t hardware_version = 0;

// LMS7002M driver statistics, for LIME_M4_SET_FREQUENCY_SX
static uint32_t spi_stat_frames = 0;
static uint32_t spi_stat_cycles = 0;
static uint32_t sleep_stat_cycles = 0;

// ARM bare metal does not have usleep(), it's used within lms7002m procedures
void usleep(int microSeconds)
{
    const uint32_t start = profiling_cycles_read();
    vUDelay(microSeconds);
    sleep_stat_cycles += profiling_cycles_elapsed(start);
}

static int i2c_write8(int module, uint32_t i2c_moduleAddress, uint8_t addr, uint8_t value)
{
    return iLa9310_I2C_Write(module, i2c_moduleAddress, addr, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, &value, 1);
}

static inline int i2c_read8(int module, uint32_t i2c_moduleAddress, uint8_t addr, uint8_t *value)
{
    return iLa9310_I2C_Read(module, i2c_moduleAddress, addr, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, value, 1);
}

// Reads of the DSPI status register without progress before a transfer is given up (a few ms)
#define DSPI_POLL_LIMIT 100000

// The DSPI chip selects. The LMS7002M is on PCS0. The ADF4002 is on PCS3, pin SPI_CS3_B, which is muxed with GPIO_16
// (PMUXCR0 bit 16, 0 = SPI_CS3_B). Both chip selects idle high (MCR[PCSIS]), the ADF4002 latches the 24 bits it has
// shifted in on the rising edge of its LE, at the end of its frame.
#define LMS7002M_SPI_CS DSPI_CS0
#define ADF4002_SPI_CS DSPI_CS3
#define DSPI_CS_MASK ((1 << LMS7002M_SPI_CS) | (1 << ADF4002_SPI_CS))
#define PMUXCR0_GPIO16_PIN 16

// Each chip has its own CTAR, which every frame selects together with the chip select in its PUSHR command. CTAR0 is
// set up by DspiInit(): 32 bit frames, CPOL 0, CPHA 0, MSB first, shortest delays.
#define LMS7002M_SPI_CTAR 0
#define ADF4002_SPI_CTAR 1
#define LMS7002M_SPI_CMD (DSPI_TFR_CS(LMS7002M_SPI_CS) | DSPI_TFR_CTAS(LMS7002M_SPI_CTAR))
#define ADF4002_SPI_CMD (DSPI_TFR_CS(ADF4002_SPI_CS) | DSPI_TFR_CTAS(ADF4002_SPI_CTAR))

// ADF4002: data latched on the rising CLK edge (CPOL 0, CPHA 0), MSB first, 24 bit frames ({CTARE FMSZE, CTAR FMSZ}
// + 1). Its CLK high and low times are 25 ns min (20 MHz), CLK to LE setup 10 ns and LE pulse width 20 ns, so the PCS
// to SCK, after SCK and after transfer delays are 3 * 4 = 12 DSPI input clocks, >= 37 ns at the highest input clock.
#define ADF4002_SPI_SPEED_HZ 10000000
#define ADF4002_SPI_FRAME_BITS 24
#define ADF4002_SPI_CTAR_VAL \
    (DSPI_CTAR_TRSZ((ADF4002_SPI_FRAME_BITS - 1) & 0xF) | DSPI_CTAR_PCSSCK(1) | DSPI_CTAR_CSSCK(1) | DSPI_CTAR_PASC(1) | \
        DSPI_CTAR_ASC(1) | DSPI_CTAR_PDT(1) | DSPI_CTAR_DT(1))
#define ADF4002_SPI_CTARE_VAL (DSPI_CTAR_X_TRSZ | DSPI_CTAR_X_DTCP(1))

static void spi_flush_fifos(struct DspiReg *regs)
{
    // CLR_TXF also flushes the CMD FIFO
    const uint32_t mcr = in_dspile32(&regs->ulMcr);
    out_le32(&regs->ulMcr, mcr | DSPI_MCR_HALT);
    out_le32(&regs->ulMcr, mcr | DSPI_MCR_HALT | DSPI_MCR_CTXF | DSPI_MCR_CRXF);
    out_le32(&regs->ulMcr, mcr & ~DSPI_MCR_HALT);
}

// SPI frames of 17 to 32 bits for the chip that cmd (PUSHR command bits: chip select and CTAR) selects. Each frame has
// its own chip select assertion. Two frames are kept in flight: the TX FIFO holds four 16 bit entries and a frame
// longer than 16 bits (DSPI XSPI mode) takes two of them; each frame gives one RX entry.
// In XSPI mode the CMD FIFO fills separately from the TX FIFO, every write of the command half of PUSHR adds a command,
// and a command is used up by one frame (CTARE DTCP 1). So only the first entry of a frame carries the command (32 bit
// write), the second one, bits 31:16 of the frame, is a 16 bit write of the data half. Two commands per frame leave
// stale commands behind, which would send a later frame to the wrong chip select; the CMD FIFO is also flushed when
// the chip select changes.
// miso, if not null, receives the data of the frames whose mosi has no bit of write_mask set.
// Returns 0, or -1 if the DSPI stopped making progress (its FIFOs are flushed then, the rest of the frames are lost).
static int32_t dspi_frames(
    la9310_dspi_t *dspi, uint32_t cmd, const uint32_t *mosi, uint32_t *miso, uint32_t write_mask, uint32_t count, const char *chip)
{
    // The command of the last transfer, chip select switching flushes the CMD FIFO. SREX[CMDCTR] does not go back to 0
    // after a transfer on this chip (it reads 1, 2, 3, 3 after 1, 2, 3, 5 frames, while CMDNXTPTR advances by one per
    // frame), so it can't tell whether commands are left over.
    static uint32_t last_cmd = UINT32_MAX;
    struct DspiReg *regs = dspi->DspiRegs;
    uint32_t sr = in_dspile32(&regs->ulSr);
    if (cmd != last_cmd || DSPI_SR_TXCTR(sr) != 0 || DSPI_SR_RXCTR(sr) != 0)
        spi_flush_fifos(regs); // another chip select, or left over from an earlier failed transfer
    last_cmd = cmd;

    uint32_t sent = 0;
    uint32_t received = 0;
    uint32_t polls = 0;
    while (received < count)
    {
        sr = in_dspile32(&regs->ulSr);
        if (DSPI_SR_RXCTR(sr) != 0)
        {
            const uint32_t rx = in_dspile32(&regs->ulRfr);
            if (miso && !(mosi[received] & write_mask))
                miso[received] = rx & 0xFFFF;
            ++received;
            polls = 0;
        }
        else if (sent < count && sent - received < 2 && DSPI_SR_TXCTR(sr) <= DSPI_TX_FIFO_SIZE - 2)
        {
            // the first entry popped forms bits 15:0 of the frame
            const uint32_t frame = mosi[sent];
            out_le32(&regs->ulTfr, cmd | (frame & 0xFFFF));
            out_le16((volatile uint16_t *)&regs->ulTfr, (uint16_t)(frame >> 16));
            ++sent;
            polls = 0;
        }
        else if (++polls > DSPI_POLL_LIMIT)
        {
            log_err("%s SPI timeout, %lu/%lu frames, SR %08lx" LOG_EOL, chip, received, count, sr);
            spi_flush_fifos(regs);
            return -1;
        }
    }
    // the transfer flags are not used here, clear them for lDspiPush(), which waits for TCF
    out_le32(&regs->ulSr, DSPI_SR_TCF | DSPI_SR_EOQF | DSPI_SR_RFDF);
    return 0;
}

// LMS7002M SPI frames: 32 bits, bit 31 set for a write, address in bits 30:16, data in 15:0.
// miso, if not null, receives the read data of the read frames, the entries of the write frames are left as they are.
int32_t lms7002m_spi_frames(la9310_dspi_t *dspi, const uint32_t *mosi, uint32_t *miso, uint32_t count)
{
    return dspi_frames(dspi, LMS7002M_SPI_CMD, mosi, miso, 1UL << 31, count, "LMS7002M");
}

int32_t adf4002_spi_write(la9310_dspi_t *dspi, const uint32_t *words, uint32_t count)
{
    return dspi_frames(dspi, ADF4002_SPI_CMD, words, NULL, 0, count, "ADF4002");
}

static int spi16_transact(const uint32_t *mosi, uint32_t *miso, uint32_t count, void *userData)
{
    const uint32_t start = profiling_cycles_read();
    const int32_t ret = lms7002m_spi_frames(userData, mosi, miso, count);
    spi_stat_cycles += profiling_cycles_elapsed(start);
    spi_stat_frames += count;
    return ret;
}

#define MCP23017_OLATA 0x14
int IsExternalRefClkUsed()
{
    uint8_t gpioa = 0;
    iLa9310_I2C_Read(LA9310_FSL_I2C1, i2c_expander_addr, MCP23017_OLATA, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, &gpioa, 1);
    return (gpioa & (1 << 5)) ? 1 : 0;
}

void UseExternalReferenceClock(bool external)
{
    uint8_t gpioa = 0;
    iLa9310_I2C_Read(LA9310_FSL_I2C1, i2c_expander_addr, MCP23017_OLATA, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, &gpioa, 1);
    gpioa &= ~(1 << 5);
    gpioa |= (external ? 1 : 0) << 5;
    iLa9310_I2C_Write(LA9310_FSL_I2C1, i2c_expander_addr, MCP23017_OLATA, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, &gpioa, 1);
}

static void initialize_power_regulators(uint32_t i2c_handle)
{
    const uint16_t dcconv_addr = 0x60; // LP8758A2E3YFFR DCDC Converter
    // Switching regulators configuration
    // const uint8_t buck_ctrl0 = 0x88; // EN_BUCK, EN_RDIS
    // const uint8_t buck_ctrl2 = 0x12; // ILIM (2.5A) SLEW_RATE (10 mV/μs)
    const uint8_t buck_ctrl[8] = { 0x88, 0x12, 0x88, 0x12, 0x88, 0x12, 0x88, 0x12 };
    {
        // set I2C_SDA_SEL to direct I2C to LA_I2C_SDA0
        uint8_t gpio_b = 0;
        gpio_b |= (0 << 3); // I2C_SDA_SEL
        i2c_write8(i2c_handle, i2c_expander_addr, 0x13, gpio_b);
        iLa9310_I2C_Write(i2c_handle, dcconv_addr, 0x02, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, buck_ctrl, 8);
        // Set output voltages
        //i2c_write8(i2c_handle, dcconv_addr, 0x0A, 0x39); // Default (0.9V) is OK. Do not touch it.
        i2c_write8(i2c_handle, dcconv_addr, 0x0C, 0x93); // BUCK1_VSET Set to 1.35V
        //i2c_write8(i2c_handle, dcconv_addr, 0x0E, 0xB1); // Default (1.8V) is OK. Do not touch it.
        i2c_write8(i2c_handle, dcconv_addr, 0x10, 0xFC); // BUCK3_VSET Set to 3.3V
    }
    {
        // set I2C_SDA_SEL to direct I2C to LA_I2C_SDA1
        uint8_t gpio_b = 0;
        gpio_b |= (1 << 3); // I2C_SDA_SEL
        gpio_b |= (1 << 2); // RX_SW3
        i2c_write8(i2c_handle, i2c_expander_addr, 0x13, gpio_b);
        iLa9310_I2C_Write(i2c_handle, dcconv_addr, 0x02, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, buck_ctrl, 8);

        // Set output voltages
        i2c_write8(i2c_handle, dcconv_addr, 0x0A, 0xA2); // BUCK0_VSET Set to 1.5V
        i2c_write8(i2c_handle, dcconv_addr, 0x0C, 0xAE); // BUCK1_VSET Set to 1.74V
        i2c_write8(i2c_handle, dcconv_addr, 0x0E, 0xBD); // BUCK2_VSET Set to 2.04V
        i2c_write8(i2c_handle, dcconv_addr, 0x10, 0xFC); // BUCK3_VSET Set to 3.3V
    }
}

// Only do LMS7002M hardware reset when LA9310 is running of a PCIe ref clock
static void i2c_reset_lms7002m(uint32_t i2c_handle)
{
    log_info("LMS7002M HW Reset" LOG_EOL);
    uint8_t gpio_a = 0;
    i2c_read8(i2c_handle, i2c_expander_addr, 0x12, &gpio_a);
    gpio_a &= ~(1 << 0); // Reset LMS7002, reset active when low
    i2c_write8(i2c_handle, i2c_expander_addr, 0x12, gpio_a);
    gpio_a |= (1 << 0);
    i2c_write8(i2c_handle, i2c_expander_addr, 0x12, gpio_a);
}

static void initialize_i2c_expander(uint32_t i2c_handle)
{
    // I2C I/O expander (IC15, MCP23017-E/ML)
    const uint8_t i2c_expander_addr = 0x20;

    // IC15 GPIOA output values
    {
        uint8_t gpio_a = 0;
        gpio_a |= (1 << 0); // LMS_RESET, reset active when low
        gpio_a |= (1 << 6); // SMB_CLK_OUT, disable ref clock output to mPCIe SMBus CLK
        // First set output values, and only then configure IODIR, to avoid connecting
        // Ref clk to SMBus CLK, as that can affect host system stability (freeze/reboot)
        i2c_write8(i2c_handle, i2c_expander_addr, 0x12, gpio_a);
    }
    {
        uint8_t iodir_a = 0; // IODIR, bits 0-output, 1-input
        iodir_a |= (1 << 4); // GNSS_FIX
        i2c_write8(i2c_handle, i2c_expander_addr, 0x00, iodir_a);
    }

    // IC15 GPB
    {
        uint8_t iodir_b = 0; // IODIR, bits 0-output, 1-input
        // inputs
        iodir_b |= (1 << 7); // PCIE_RESERVED
        iodir_b |= (1 << 6); // HW_VER1
        iodir_b |= (1 << 5); // HW_VER0
        iodir_b |= (1 << 4); // BOM_VER0
        // outputs
        iodir_b |= (0 << 3); // I2C_SDA_SEL
        iodir_b |= (0 << 2); // RX_SW3
        iodir_b |= (0 << 1); // TX_SW
        iodir_b |= (0 << 0); // RX_SW2
        i2c_write8(i2c_handle, i2c_expander_addr, 0x01, iodir_b);

        // pull-ups
        i2c_write8(i2c_handle, i2c_expander_addr, 0x0D, 0x70);
    }
}

// The bus dividers can only approximate the requested speeds, from below: report the actual ones.
static void log_bus_speed(const char *bus, uint32_t actual_hz, uint32_t requested_hz)
{
    if (actual_hz != requested_hz)
        log_info("%s speed %lu Hz (requested %lu Hz)" LOG_EOL, bus, actual_hz, requested_hz);
}

static void i2c_init(uint32_t platform_clock)
{
    const uint32_t input_clock = I2C_CLOCK_IN_FROM_PLATFORM(platform_clock);
    iLa9310_I2C_Init(LA9310_FSL_I2C1, input_clock, i2c_speed_hz);
    log_bus_speed("I2C", ulLa9310_I2C_Get_Bus_Freq(LA9310_FSL_I2C1, input_clock), i2c_speed_hz);
}

// With classic sampling the DSPI samples MISO half an SCK period after the edge that launches it, and the LMS7002M's
// MISO has to be valid by then, after its output delay and the DSPI's input synchronization (in DSPI input clocks).
// Measured: 245.76 MHz input reads back at 20.48 MHz (6 input clocks per half period) and fails at 24.58 MHz (5),
// 50 MHz input (the PCIe clock before the switch to MCLK1) reads back at 8.33 MHz (3) and fails at 12.5 MHz (2, bits
// shift by one). These fit: half period >= 16 ns + 2 input clocks. The divider nearest below a requested speed does
// not account for this, so at low input clocks a speed that the LMS7002M supports can still read back wrong.
#define LMS7002M_SPI_MISO_DELAY_NS 16
#define DSPI_MISO_SYNC_CLOCKS 2

// The SPI speed to request from the DSPI divider for the given input clock and sample point, at most requested_hz
static uint32_t spi_bus_speed(uint32_t input_clock, uint32_t requested_hz, uint32_t sample)
{
    if (sample != SPI_SPEED_SAMPLE_CLASSIC || input_clock == 0)
        return requested_hz; // the modified formats sample later, LIME_M4_SPI_SPEED selects them for testing
    const uint32_t half_period_clocks =
        DSPI_MISO_SYNC_CLOCKS + (uint32_t)(((uint64_t)input_clock * LMS7002M_SPI_MISO_DELAY_NS + 999999999) / 1000000000);
    // rounded up, so that the divider search, which rounds the divider up, picks exactly 2 * half_period_clocks
    const uint32_t max_hz = (input_clock + 2 * half_period_clocks - 1) / (2 * half_period_clocks);
    return requested_hz < max_hz ? requested_hz : max_hz;
}

static void spi_apply_sample(uint32_t sample)
{
    const bool modified = sample >= SPI_SPEED_SAMPLE_MODIFIED_0;
    vDspiSetSamplePoint(&g_dspi, modified, modified ? sample - SPI_SPEED_SAMPLE_MODIFIED_0 : 0);
}

// The ADF4002 runs at its own speed, LIME_M4_SPI_SPEED only changes the LMS7002M's
static void adf4002_spi_set_clock(uint32_t input_clock)
{
    const uint32_t hz = ulDspiCtarClkSet(&g_dspi, ADF4002_SPI_CTAR, input_clock, ADF4002_SPI_SPEED_HZ);
    log_bus_speed("ADF4002 SPI", hz, ADF4002_SPI_SPEED_HZ);
}

static void spi_set_clock(uint32_t platform_clock)
{
    const uint32_t input_clock = SPI_CLOCK_IN_FROM_PLATFORM(platform_clock);
    vDspiClkSet(&g_dspi, input_clock, spi_bus_speed(input_clock, spi_speed_hz, spi_sample));
    spi_apply_sample(spi_sample);
    log_bus_speed("SPI", g_dspi.ulBusClk, spi_speed_hz);
    adf4002_spi_set_clock(input_clock);
}

// Sets up the DSPI with both chip selects idle high, the ADF4002's CTAR and its chip select pin
static void spi_dspi_init(uint32_t input_clock, uint32_t lms7002m_hz)
{
    DspiInit(&g_dspi, DSPI_CS_MASK, input_clock, lms7002m_hz);
    vDspiCtarConfig(&g_dspi, ADF4002_SPI_CTAR, ADF4002_SPI_CTAR_VAL, ADF4002_SPI_CTARE_VAL);
    adf4002_spi_set_clock(input_clock);
    // SPI_CS3_B (reset default) instead of GPIO_16, after PCSIS has made the DSPI drive it high
    vGpioSetPinMuxSingle(PMUXCR0_GPIO16_PIN, SET_MUX_NON_GPIO_MODE);
}

static void spi_init(uint32_t platform_clock)
{
    const uint32_t input_clock = SPI_CLOCK_IN_FROM_PLATFORM(platform_clock);
    spi_dspi_init(input_clock, spi_bus_speed(input_clock, spi_speed_hz, spi_sample));
    spi_apply_sample(spi_sample);
    log_bus_speed("SPI", g_dspi.ulBusClk, spi_speed_hz);
}

static uint32_t resolve_request(uint32_t requested, uint32_t current, uint32_t default_value)
{
    if (requested == LIME_M4_BUS_KEEP)
        return current;
    if (requested == LIME_M4_BUS_DEFAULT)
        return default_value;
    return requested;
}

void limesdr_micro_spi_speed(const struct spi_speed_payload *request, struct spi_speed_status_payload *status)
{
    const uint32_t new_hz = resolve_request(request->hz, spi_speed_hz, LMS7002M_SPI_SPEED_HZ);
    const uint32_t new_sample = resolve_request(request->sample, spi_sample, SPI_SPEED_SAMPLE_CLASSIC);

    status->result = lime_Result_Success;
    if (new_hz < 100000 || new_hz > LMS7002M_SPI_MAX_SPEED_HZ)
        status->result = lime_Result_OutOfRange;
    else if (new_sample < SPI_SPEED_SAMPLE_CLASSIC || new_sample > SPI_SPEED_SAMPLE_MODIFIED_2)
        status->result = lime_Result_InvalidValue;
    else if (new_hz != spi_speed_hz || new_sample != spi_sample)
    {
        spi_speed_hz = new_hz;
        spi_sample = new_sample;
        spi_set_clock(g_la9310_current_platform_clk_hz);
        log_info("SPI speed %lu Hz, sample %lu" LOG_EOL, g_dspi.ulBusClk, spi_sample);
    }

    status->hz = g_dspi.ulBusClk;
    status->requested_hz = spi_speed_hz;
    status->input_hz = SPI_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz);
    status->sample = spi_sample;
}

void limesdr_micro_set_frequency_sx(const struct sx_frequency_payload *request, struct sx_frequency_status_payload *status)
{
    memset(status, 0, sizeof(*status));
    status->core_clock_hz = M4_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz);
    if (request->frequency_frac >= (1u << 20) || request->is_tx > 1)
    {
        status->result = lime_Result_InvalidValue;
        return;
    }
    if (request->frequency_hz > UINT32_MAX) // far above the LO range, would overflow the fixed point format
    {
        status->result = lime_Result_OutOfRange;
        return;
    }
    const bool is_tx = request->is_tx != 0;
    const uint64_t lo_q20 = LMS7002M_HZ_TO_Q20(request->frequency_hz) | request->frequency_frac;

    // same steps as the host's LMS7002M_SDRDevice::SetFrequency(). The cycle counter wraps after 2^24 cycles
    // (68 ms at 245.76 MHz), longer than an exhaustive CSW search.
    spi_stat_frames = 0;
    spi_stat_cycles = 0;
    sleep_stat_cycles = 0;
    const uint32_t start = profiling_cycles_read();
    const uint64_t other_lo_q20 = lms7002m_get_frequency_sx_q20(rfsoc, !is_tx);
    const uint32_t tune_start = profiling_cycles_read();
    const lime_Result result = lms7002m_set_frequency_sx_q20(rfsoc, is_tx, lo_q20);
    status->tune_cycles = profiling_cycles_elapsed(tune_start);
    // the read back LO frequency might not exactly match the requested one, compare with some margin
    const uint64_t diff_q20 = other_lo_q20 > lo_q20 ? other_lo_q20 - lo_q20 : lo_q20 - other_lo_q20;
    const bool tdd = diff_q20 <= LMS7002M_HZ_TO_Q20(20);
    const lime_Result tdd_result = lms7002m_enable_sxtdd(rfsoc, tdd);
    status->total_cycles = profiling_cycles_elapsed(start);
    status->spi_frames = spi_stat_frames;
    status->spi_cycles = spi_stat_cycles;
    status->sleep_cycles = sleep_stat_cycles;

    status->result = result != lime_Result_Success ? result : tdd_result;
    status->tdd = tdd;
    const enum lms7002m_channel saved_channel = lms7002m_get_active_channel(rfsoc);
    lms7002m_set_active_channel(rfsoc, is_tx ? LMS7002M_CHANNEL_SXT : LMS7002M_CHANNEL_SXR);
    status->sel_vco = lms7002m_spi_read_csr(rfsoc, LMS7002M_SEL_VCO);
    status->csw_vco = lms7002m_spi_read_csr(rfsoc, LMS7002M_CSW_VCO);
    lms7002m_set_active_channel(rfsoc, saved_channel);
}

_Static_assert(sizeof(struct lms7002m_poll_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload size");
_Static_assert(sizeof(struct lms7002m_poll_status_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload size");
_Static_assert(sizeof(struct sx_frequency_status_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload size");

void limesdr_micro_lms7002m_poll(const struct lms7002m_poll_payload *request, struct lms7002m_poll_status_payload *status)
{
    memset(status, 0, sizeof(*status));
    status->core_clock_hz = M4_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz);
    if (request->write_count > LMS7002M_POLL_MAX_WRITES || request->duration_us > LMS7002M_POLL_MAX_DURATION_US)
    {
        status->result = lime_Result_InvalidValue;
        return;
    }
    for (uint32_t i = 0; i < request->write_count; ++i)
        if (!(request->frames[i] & (1UL << 31)))
        {
            status->result = lime_Result_InvalidValue;
            return;
        }

    if (lms7002m_spi_frames(&g_dspi, request->frames, NULL, request->write_count) != 0)
    {
        status->result = lime_Result_IOFailure;
        return;
    }
    const uint32_t start = profiling_cycles_read();
    const uint32_t duration = request->duration_us * (status->core_clock_hz / 1000000);
    const uint32_t frame = (uint32_t)(request->poll_address & 0x7FFF) << 16;
    uint32_t previous = 0;
    uint32_t elapsed = 0;
    do
    {
        uint32_t value = 0;
        if (lms7002m_spi_frames(&g_dspi, &frame, &value, 1) != 0)
        {
            status->result = lime_Result_IOFailure;
            return;
        }
        elapsed = profiling_cycles_elapsed(start);
        value &= request->poll_mask;
        if (status->reads == 0 || value != previous)
        {
            if (status->reads != 0)
            {
                ++status->changes;
                status->last_change_cycles = elapsed;
            }
            const uint32_t index = status->reads == 0 ? 0 : status->changes;
            if (index < LMS7002M_POLL_MAX_CHANGES)
            {
                status->sample[index].cycles = elapsed;
                status->sample[index].value = value;
            }
            previous = value;
        }
        ++status->reads;
    } while (elapsed < duration);
    status->result = lime_Result_Success;
}

void limesdr_micro_i2c_speed(const struct i2c_speed_payload *request, struct i2c_speed_status_payload *status)
{
    const uint32_t new_hz = resolve_request(request->hz, i2c_speed_hz, LA9310_I2C_FREQ);
    const uint32_t input_clock = I2C_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz);

    status->result = lime_Result_Success;
    // below the slowest speed the divider can make the bus would run faster than requested
    if (new_hz < I2C_MIN_SPEED_HZ || new_hz > I2C_MAX_SPEED_HZ || (uint64_t)new_hz * LA9310_I2C_MAX_DIVIDER < input_clock)
        status->result = lime_Result_OutOfRange;
    else if (new_hz != i2c_speed_hz)
    {
        i2c_speed_hz = new_hz;
        i2c_init(g_la9310_current_platform_clk_hz);
        log_info("I2C speed %lu Hz" LOG_EOL, ulLa9310_I2C_Get_Bus_Freq(LA9310_FSL_I2C1, input_clock));
    }

    status->hz = ulLa9310_I2C_Get_Bus_Freq(LA9310_FSL_I2C1, input_clock);
    status->requested_hz = i2c_speed_hz;
    status->input_hz = input_clock;
}

void limesdr_micro_set_bus_clocks(uint32_t platform_clock)
{
    spi_set_clock(platform_clock);
    i2c_init(platform_clock);
}

void limesdr_micro_set_transient_bus_clocks(uint32_t platform_clock_max)
{
    // With the divider for the highest clock, a lower actual clock only gives a slower SCK and more timing margin
    const uint32_t input_clock = SPI_CLOCK_IN_FROM_PLATFORM(platform_clock_max);
    vDspiClkSet(&g_dspi, input_clock, spi_bus_speed(input_clock, LMS7002M_SPI_SPEED_HZ, SPI_SPEED_SAMPLE_CLASSIC));
    spi_apply_sample(SPI_SPEED_SAMPLE_CLASSIC);
    adf4002_spi_set_clock(input_clock);
    i2c_init(platform_clock_max);
}

// Routes MCLK1 (= DCS_CLK) as mclk1.h describes, at dcs_clk_q20 (units of 2^-20 Hz), from whatever routing the LMS7002M has now:
// the previous firmware run can have left another one (older firmware used RxTSPCLKA with CGEN = 4 * DCS_CLK).
//
// While the LA9310 platform runs from MCLK1, MCLK1 must neither stop nor overshoot:
// - ADC1 and DAC1 are both powered while the muxes change, so the old and the new source both run.
// - Every MCLK1 source is CGEN or CGEN divided down, so CGEN is tuned to its final frequency first, while the
//   old routing is still in place. After that the mux changes can't take MCLK1 above its final frequency.
//   On the old routing MCLK1 can drop below it meanwhile, which is harmless.
// - The DSPI clock is derived from the platform clock, so changing CGEN also changes the SPI clock while SPI is used
//   for the change. While CGEN is tuned, the new output divider is applied to the old VCO frequency and VCO tuning
//   sweeps CSW across the VCO range, so the clock transiently exceeds both the old and the new frequency. If the DSPI
//   divider stayed set for a lower old frequency, SPI could be overclocked beyond the LMS7002M limit and the CGEN
//   tuning readbacks would get corrupted. So during the change, the buses are configured for an upper bound of the
//   platform clock, with the default (known good) SPI settings, even if LIME_M4_SPI_SPEED selected other ones.
//
// @param platform_on_mclk1 false while the platform still runs from the PCIe clock, before the clock switch.
static lime_Result mclk1_configure(uint64_t dcs_clk_q20, bool platform_on_mclk1)
{
    const uint64_t cgen_q20 = MCLK1_CGEN_HZ(dcs_clk_q20);
    const uint32_t cgen_hz = (cgen_q20 + 0xFFFFF) >> 20; // rounded up, for the bus clock limits

    // Power the AFE, ADC1 and DAC1 and their channel A paths, keeping the other fields of these registers.
    const uint16_t afe = lms7002m_spi_read(rfsoc, LMS7002M_PD_AFE.address);
    const uint16_t afe_pd = (1 << LMS7002M_PD_AFE.lsb) | (1 << LMS7002M_PD_RX_AFE1.lsb) | (1 << LMS7002M_PD_TX_AFE1.lsb);
    lms7002m_spi_write(rfsoc, LMS7002M_PD_AFE.address, (afe & ~afe_pd) | (1 << LMS7002M_EN_G_AFE.lsb));
    const uint16_t trx_en = lms7002m_spi_read(rfsoc, LMS7002M_TXEN_A.address);
    lms7002m_spi_write(rfsoc, LMS7002M_TXEN_A.address, trx_en | (1 << LMS7002M_RXEN_A.lsb) | (1 << LMS7002M_TXEN_A.lsb));

    if (platform_on_mclk1)
    {
        // CGEN VCO range is 1.93-2.94GHz, so x2 margin covers any VCO frequency with the new output divider,
        // and MCLK1 <= CGEN with any routing.
        uint32_t transient_max = PLATFORM_CLOCK_FROM_DCS(MCLK1_FROM_CGEN_HZ(2 * cgen_hz));
        if (transient_max < g_la9310_current_platform_clk_hz)
            transient_max = g_la9310_current_platform_clk_hz;
        limesdr_micro_set_transient_bus_clocks(transient_max);
    }

    lime_Result result = lms7002m_set_frequency_cgen_q20(rfsoc, cgen_q20);
    // On failure the actual platform clock is unknown, so keep the conservative bus clocks.
    if (result != lime_Result_Success)
    {
        log_err("CGEN %lu fail" LOG_EOL, cgen_hz);
        return result;
    }

    // CGEN = MCLK1, so from here on every source is at or below the final MCLK1 frequency.
    // The source is switched first: coming from the older RxTSPCLKA routing (FCLKH to ADC, FCLKL = FCLKH / 4),
    // TxTSPCLKA = FCLKL = RxTSPCLKA, so MCLK1 doesn't change, and then FCLKH to the DAC takes it to CGEN.
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_MCLK1SRC, MCLK1_SRC);
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_CLKH_OV_CLKL_CGEN, MCLK1_CLKH_OV_CLKL_CGEN_SWITCH);
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_EN_ADCCLKH_CLKGN, MCLK1_EN_ADCCLKH_CLKGN);
    // FCLKL now goes to the ADC only, off the MCLK1 route: raise it for a faster RxTSP clock
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_CLKH_OV_CLKL_CGEN, MCLK1_CLKH_OV_CLKL_CGEN);

    // Restore the other fields; the AFE, ADC1, DAC1 and the TSP that MCLK1 comes from stay powered.
    uint16_t restore = afe;
    mclk1_filter_host_write(LMS7002M_PD_AFE.address, &restore);
    lms7002m_spi_write(rfsoc, LMS7002M_PD_AFE.address, restore);
    restore = trx_en;
    mclk1_filter_host_write(LMS7002M_TXEN_A.address, &restore);
    lms7002m_spi_write(rfsoc, LMS7002M_TXEN_A.address, restore);

    if (platform_on_mclk1)
    {
        g_la9310_current_platform_clk_hz = (PLATFORM_CLOCK_FROM_DCS(dcs_clk_q20) + 0x80000) >> 20;
        limesdr_micro_set_bus_clocks(g_la9310_current_platform_clk_hz);
    }
    return result;
}

void limesdr_micro_update_ppsdo_clock(void)
{
    const uint64_t dcs_clk_q20 = MCLK1_FROM_CGEN_HZ(lms7002m_get_frequency_cgen_q20(rfsoc));
    ppsdo_set_clock_frequency_q20(&ppsdo, PHYTIMER_CLOCK_IN_FROM_PLATFORM(PLATFORM_CLOCK_FROM_DCS(dcs_clk_q20)));
}

int limesdr_micro_set_dcs_clk_q20(uint64_t dcs_clk_q20, uint32_t adc_rate_mask, uint32_t dac_rate_mask)
{
    if (dcs_clk_q20 == 0)
        return lime_Result_InvalidValue;

    // No clear limits are known. LA9310 seems to be able to operate with DCS_CLK as low as 15MHz.
    // Going lower is possible, but appears to start to introduce digital noise in AXIQ data.
    // The ADC spec minimum is 20Msps, that would represent 40MHz DCS_CLK.
    // Practically ADC seems to work fine down to 7.5Msps, going below that starts to increasingly distort ADC samples.
    if (dcs_clk_q20 < LMS7002M_HZ_TO_Q20(15000000) || dcs_clk_q20 > LMS7002M_HZ_TO_Q20(LA9310_DCS_CLK_MAX_HZ))
        return lime_Result_OutOfRange;
    log_info("Set DCS_CLK %lu" LOG_EOL, (uint32_t)(dcs_clk_q20 >> 20));

    // Let pending UART TX finish at the current baud rate before the clock changes
    vSerialWaitTxEmpty((void *)UART_BASEADDR, UART_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz));

    // also sets the SPI and I2C buses for the new platform clock
    lime_Result result = mclk1_configure(dcs_clk_q20, true);
    if (result != lime_Result_Success)
        return result;
    limesdr_micro_update_ppsdo_clock();

    // UART bus
    gps_set_uart_clock(UART_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz));

    // ADC/DAC sample rate
    vDcsInit(LA9310_ADC_MASK, adc_rate_mask, LA9310_DAC_MASK, dac_rate_mask);
    return result;
}

uint32_t limesdr_micro_load_vco_csw_models(void)
{
    _Static_assert(LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_SIZE == LMS7002M_VCO_CSW_MODELS_SIZE, "models size mismatch");
    uint8_t data[LMS7002M_VCO_CSW_MODELS_SIZE];
    const bool read = EEPROM_Read(LIMESDR_MICRO_EEPROM_VCO_CSW_MODELS_ADDRESS, data, sizeof(data));
    uint8_t stored = 0;
    lms7002m_load_vco_csw_models(rfsoc, read ? data : NULL, &stored);
    log_info("VCO CSW models from EEPROM: 0x%02x" LOG_EOL, stored);
    return stored;
}

int limesdr_micro_initialize(void)
{
    // Enable LMS7002M transmitter, PHYTimer 19, controls LMS_TXEN pin
    vPhyTimerComparatorForce(19, ePhyTimerComparatorOut1);

    struct lms7002m_hooks hooks;
    memset(&hooks, 0, sizeof(hooks));

    hooks.spi16_userData = &g_dspi;
    hooks.spi16_transact = spi16_transact;

    rfsoc = lms7002m_create(&hooks);

    // If this is not the first firmware run, the clocks can be already changed from PCIe ref clk.
    if (la9310_clk_src_pcie())
    {
        // initial DCS_CLK state is known.
        log_info("ColdStart, platform clk %u" LOG_EOL, PRE_BOOT_PLATFORM_CLK_HZ);
        i2c_init(PRE_BOOT_PLATFORM_CLK_HZ);
        initialize_i2c_expander(LA9310_FSL_I2C1);
        initialize_power_regulators(LA9310_FSL_I2C1);
        limesdr_micro_load_vco_csw_models(); // before the first CGEN tuning
        EEPROM_LoadSerialNumber();

        spi_init(PRE_BOOT_PLATFORM_CLK_HZ);

        // On host reboot, the LA9310 gets reset, and is switched back to PCIe clock.
        // If the board still had power during reboot, LMS7002M retains state from previous session.
        // Do a hardware reset of LMS7002M in case it had broken/latched state.
        i2c_reset_lms7002m(LA9310_FSL_I2C1);

#ifdef EXT_REF_CLK_FREQ
        log_info("Ext. Ref. Clk %u" LOG_EOL, EXT_REF_CLK_FREQ);
        lms7002m_set_reference_clock(rfsoc, EXT_REF_CLK_FREQ);
        UseExternalReferenceClock(true);
#else
        UseExternalReferenceClock(false);
#endif
        log_info("Config MCLK1/DCS_CLK %u" LOG_EOL, LA9310_DCS_CLK_HZ);
        // the platform switches from the PCIe clock to MCLK1 in the host handshake, main.c sets the buses then
        lime_Result result = mclk1_configure(LMS7002M_HZ_TO_Q20(LA9310_DCS_CLK_HZ), false);
        if (result != lime_Result_Success)
        {
            log_err("MCLK1 fail" LOG_EOL);
            return -1;
        }
    }
    else
    {
        log_info("WarmStart, already on unknown DCS_CLK" LOG_EOL);
        // unknown what current DCS_CLK frequency was left over.
        // Can use any SPI speed to readback DCS_CLK, assume platform is at max freq.
        const uint32_t spi_input_max = SPI_CLOCK_IN_FROM_PLATFORM(640000000);
        spi_dspi_init(spi_input_max, spi_bus_speed(spi_input_max, LMS7002M_SPI_SPEED_HZ, SPI_SPEED_SAMPLE_CLASSIC));

#ifdef EXT_REF_CLK_FREQ
        log_info("Ext. Ref. Clk %u" LOG_EOL, EXT_REF_CLK_FREQ);
        lms7002m_set_reference_clock(rfsoc, EXT_REF_CLK_FREQ);
        UseExternalReferenceClock(true);
#else
        UseExternalReferenceClock(false);
#endif

        // The previous run may have used another MCLK1 routing, so calculate MCLK1 from the actual one
        g_la9310_current_platform_clk_hz = PLATFORM_CLOCK_FROM_DCS(mclk1_get_frequency(rfsoc));
        log_info("Current DCS_CLK:%lu" LOG_EOL, g_la9310_current_platform_clk_hz / 4);
        // the models are needed for the first CGEN tuning, before the I2C bus is set up for the new platform clock
        i2c_init(g_la9310_current_platform_clk_hz);
        limesdr_micro_load_vco_csw_models();
        EEPROM_LoadSerialNumber();

        // set comms to known speeds
        spi_init(g_la9310_current_platform_clk_hz);

        // no need to reinitialize power regulators, they are not modified after initial setup, so should be good from previous run
        log_info("Config MCLK1/DCS_CLK %u" LOG_EOL, LA9310_DCS_CLK_HZ);
        // platform clock is already running from MCLK1; this also sets the SPI and I2C buses for the new clock
        lime_Result result = mclk1_configure(LMS7002M_HZ_TO_Q20(LA9310_DCS_CLK_HZ), true);
        if (result != lime_Result_Success)
        {
            log_err("MCLK1 fail" LOG_EOL);
            return -1;
        }

        initialize_i2c_expander(LA9310_FSL_I2C1);
        // on warm start, power regulators should already be configured, but just in case reconfigure again to expected values.
        initialize_power_regulators(LA9310_FSL_I2C1);
    }

    iLa9310_I2C_Read(LA9310_FSL_I2C1, i2c_expander_addr, 0x13, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, &hardware_version, 1);
    hardware_version = (hardware_version & 0x60) >> 5;

    // clang-format off
    const uint16_t defaults[] = {
        0x0020, 0xFFFD,
        0x00A6, 0x000F,
        0x010A, 0xD54C,
        0x010C, 0x8865,
        0x010D, 0x011A,
        0x010F, 0x3142,
        0x0110, 0x2B14,
        0x0111, 0x0000,
        0x0112, 0x000C,
        0x0115, 0x000D,
        0x0118, 0x418C,
        0x0119, 0xD28C,
        0x0120, 0x29DC,
        0x0082, 0x000B, // Power down AFE channel B, reduce DAC current, ADC1 and DAC1 stay enabled for MCLK1 (mclk1.h)
        // The TSPs are not used, the LA9310 has its own converters. Disabling them keeps their clocks, and so MCLK1, running.
        0x0020, 0xFFFF, // MAC to both channels
        0x0200, 0x0080, // Disable TxTSP
        0x0400, 0x0080, // Disable RxTSP
        0x0020, 0xFFFD, // MAC to channel A
    };
    // clang-format on

    for (int i = 0; i < sizeof(defaults) / 4; ++i)
    {
        uint16_t value = defaults[i * 2 + 1];
        if (mclk1_filter_host_write(defaults[i * 2], &value))
            lms7002m_spi_write(rfsoc, defaults[i * 2], value);
    }

    // The LMS7002M keeps its registers over a firmware reload, and the AGC (rx_agc.h) starts turned off
    lms7002m_spi_modify_csr(rfsoc, LMS7002M_TRX_GAIN_SRC, 0);

    const uint16_t xo_dac = ReadXODAC_EEPROM();
    SetXODAC(xo_dac);
    log_info("ClockInit done" LOG_EOL);
    return 0;
}
