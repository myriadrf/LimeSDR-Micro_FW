#include "rx_agc.h"

#include "rx_agc_math.h"
#include "limesdr_micro.h"
#include "m4_commands.h"
#include "profiling.h"

#include "fsl_dspi.h"
#include "immap.h"
#include "io.h"
#include "la9310.h"
#include "la9310_avi_ds.h"
#include "la9310_host_if.h"
#include "log.h"
#include "phytimer.h"

#include "limesuiteng/embedded/result.h"

#include <stdbool.h>
#include <string.h>

_Static_assert(sizeof(struct rx_agc_config_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload size");
_Static_assert(sizeof(struct rx_agc_status_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload size");

extern la9310_dspi_t g_dspi;

// AXIQ peak search. A rising edge of the start trigger clears the search and starts it, a rising edge of the stop trigger
// saves the result of all four Rx channels, which the VSPA's GP_IN2 and GP_IN3 show. The VSPA firmware is not involved.
#define PHY_TIMER_COMP_START_MAX_SEARCH 21
#define PHY_TIMER_COMP_STOP_MAX_SEARCH 22
// The stop trigger is also a VSPA external GO event. It has to stay disabled: the VSPA firmware enables all of them, and
// takes every one for the end of a Tx window.
#define VSPA_EXT_GO_STOP_MAX_SEARCH (1 << 3)
#define VSPA_GP_IN_RX_PEAK 3 // RX0 in bits 15:0, RX1 in 31:16
#define VSPA_GP_OUT_AXIQ_CR0 4
#define AXIQ_CR0_RX_ENABLE(channel) (1UL << (16 + 8 * (channel))) // RX0, RX1
#define PHY_TIMER_COMP_RX_ALLOWED(channel) (PHY_TIMER_COMP_CH3_RX_ALLOWED + (channel))
// From the stop trigger to the result in GP_IN: the PHY timer, AXIQ and VSPA clock domains, a few of their cycles each.
// The slowest one, the PHY timer, has 8 core clock cycles.
#define PEAK_LATCH_CYCLES 64

#define SPI_WRITE(addr, value) ((1UL << 31) | ((uint32_t)(addr) << 16) | (uint16_t)(value))
#define ALL_CHANNELS ((1 << RX_AGC_CHANNEL_COUNT) - 1)

#define REG_MAC 0x0020
#define REG_TRX_GAIN_SRC 0x0081
#define TRX_GAIN_SRC_BIT (1 << 15)
#define REG_TXPAD 0x0101 // LOSS_LIN 10:6, LOSS_MAIN 5:1
#define REG_IAMP 0x0108 // CG_IAMP 15:10
#define REG_RFE_GAIN 0x0113 // G_LNA 9:6, G_TIA 1:0
#define REG_PGA_GAIN 0x0119 // G_PGA 4:0
#define REG_PGA_COMP 0x011A // RCC_CTL_PGA 13:9, C_CTL_PGA 6:0
#define PGA_COMP_RCC_MASK (0x1F << 9)
#define REG_ALT_TX_GAIN 0x0125 // CG_IAMP 15:10, LOSS_LIN 9:5, LOSS_MAIN 4:0
#define REG_ALT_RX_GAIN 0x0126 // C_CTL_PGA 12:11, G_PGA 10:6, G_LNA 5:2, G_TIA 1:0

typedef enum {
    AGC_IDLE, // no channel to measure
    AGC_SETTLING, // wait before a new window
    AGC_MEASURING,
} agc_state_t;

typedef struct {
    // The host's values of the normal gain registers, which do not act while the AGC is on
    uint16_t txpad;
    uint16_t iamp;
    uint16_t rfe_gain;
    uint16_t pga_gain;
    uint16_t pga_comp; // the RCC_CTL_PGA field is not used, it follows from the PGA gain

    int32_t gain_db;
    uint32_t low_windows;
    uint32_t low_peak;
    uint32_t peak;
    uint32_t gain_changes;
    uint32_t overloads;
} agc_channel_t;

static struct {
    struct rx_agc_config_payload config; // channels 0: off
    agc_channel_t channel[RX_AGC_CHANNEL_COUNT];
    agc_state_t state;
    uint32_t state_start; // profiling cycles
    uint32_t window_cycles;
    uint32_t settle_cycles;
    uint32_t windows;
    uint32_t spi_errors;
    uint16_t mac_reg; // LMS7002M 0x0020
    bool mac_valid;
} agc;

static struct vspa_regs *const vspa = (struct vspa_regs *)VSPA_BASE_ADDR;

static bool channel_active(uint32_t channel)
{
    return (agc.config.channels >> channel) & 1;
}

static bool spi_write(const uint32_t *frames, uint32_t count)
{
    if (count == 0 || lms7002m_spi_frames(&g_dspi, frames, NULL, count) == 0)
        return true;
    ++agc.spi_errors;
    return false;
}

static bool spi_read(uint16_t addr, uint16_t *value)
{
    const uint32_t frame = (uint32_t)addr << 16;
    uint32_t data = 0;
    if (lms7002m_spi_frames(&g_dspi, &frame, &data, 1) != 0)
    {
        ++agc.spi_errors;
        return false;
    }
    *value = data;
    return true;
}

static bool mac_update(void)
{
    if (!agc.mac_valid)
        agc.mac_valid = spi_read(REG_MAC, &agc.mac_reg);
    return agc.mac_valid;
}

static uint32_t mac_frame(uint32_t channels)
{
    return SPI_WRITE(REG_MAC, (agc.mac_reg & ~3) | channels);
}

// Frames that write a register of the channels in the mask. A single one if the MAC already selects them and they get the
// same value, otherwise the MAC is switched for each channel and restored. At most 5.
static uint32_t channel_frames(uint32_t *frames, uint32_t channels, uint16_t addr, const uint16_t values[RX_AGC_CHANNEL_COUNT])
{
    const uint32_t mac = agc.mac_reg & 3;
    if (channels == 0)
        return 0;
    if (channels == mac && (channels != ALL_CHANNELS || values[0] == values[1]))
    {
        frames[0] = SPI_WRITE(addr, values[channels == 2 ? 1 : 0]);
        return 1;
    }
    uint32_t count = 0;
    for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
    {
        if (!((channels >> ch) & 1))
            continue;
        frames[count++] = mac_frame(1 << ch);
        frames[count++] = SPI_WRITE(addr, values[ch]);
    }
    frames[count++] = mac_frame(mac);
    return count;
}

// RCC_CTL_PGA_RBB, the PGA's stability compensation, same as the LMS7002M driver's
static uint16_t pga_rcc(uint32_t g_pga)
{
    // clang-format off
    static const uint8_t table[32] = {
        31, 30, 29, 29, 28, 27, 26, 26,
        25, 24, 24, 23, 23, 22, 22, 21,
        21, 20, 20, 19, 19, 19, 18, 18,
        18, 17, 17, 17, 16, 16, 16, 16,
    };
    // clang-format on
    return (uint16_t)table[g_pga & 0x1F] << 9;
}

static uint16_t pga_c_ctl(uint32_t g_pga)
{
    return g_pga < 8 ? 3 : g_pga < 13 ? 2 : g_pga < 21 ? 1 : 0;
}

static uint8_t channel_pga(uint32_t channel)
{
    const agc_channel_t *const ch = &agc.channel[channel];
    uint8_t g_lna, g_pga = ch->pga_gain & 0x1F;
    if (channel_active(channel))
        rx_agc_split_gain(ch->gain_db, &g_lna, &g_pga);
    return g_pga;
}

static uint16_t alt_rx_gain(uint32_t channel)
{
    const agc_channel_t *const ch = &agc.channel[channel];
    uint8_t g_lna = (ch->rfe_gain >> 6) & 0xF;
    uint8_t g_pga = ch->pga_gain & 0x1F;
    if (channel_active(channel))
        rx_agc_split_gain(ch->gain_db, &g_lna, &g_pga);
    return (pga_c_ctl(g_pga) << 11) | (g_pga << 6) | (g_lna << 2) | (ch->rfe_gain & 3);
}

static uint16_t alt_tx_gain(uint32_t channel)
{
    const agc_channel_t *const ch = &agc.channel[channel];
    return (ch->iamp & 0xFC00) | (((ch->txpad >> 6) & 0x1F) << 5) | ((ch->txpad >> 1) & 0x1F);
}

static uint16_t pga_comp(uint32_t channel)
{
    return (agc.channel[channel].pga_comp & ~PGA_COMP_RCC_MASK) | pga_rcc(channel_pga(channel));
}

static uint32_t rx_gain_frames(uint32_t *frames, uint32_t channels)
{
    uint16_t values[RX_AGC_CHANNEL_COUNT];
    for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
        values[ch] = alt_rx_gain(ch);
    return channel_frames(frames, channels, REG_ALT_RX_GAIN, values);
}

static uint32_t tx_gain_frames(uint32_t *frames, uint32_t channels)
{
    uint16_t values[RX_AGC_CHANNEL_COUNT];
    for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
        values[ch] = alt_tx_gain(ch);
    return channel_frames(frames, channels, REG_ALT_TX_GAIN, values);
}

static uint32_t pga_comp_frames(uint32_t *frames, uint32_t channels)
{
    uint16_t values[RX_AGC_CHANNEL_COUNT];
    for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
        values[ch] = pga_comp(ch);
    return channel_frames(frames, channels, REG_PGA_COMP, values);
}

void rx_agc_mac_changed(void)
{
    agc.mac_valid = false;
}

uint32_t rx_agc_host_write(uint16_t addr, uint16_t *value, uint32_t *frames)
{
    if (agc.config.channels == 0 || !mac_update())
    {
        frames[0] = SPI_WRITE(addr, *value);
        return 1;
    }

    const uint32_t channels = agc.mac_reg & 3;
    uint32_t count = 0;
    switch (addr)
    {
    case REG_MAC:
        agc.mac_reg = *value;
        break;
    case REG_TRX_GAIN_SRC:
        *value |= TRX_GAIN_SRC_BIT;
        break;
    case REG_ALT_TX_GAIN:
    case REG_ALT_RX_GAIN:
        return 0; // made from the normal gain registers
    case REG_TXPAD:
    case REG_IAMP:
        for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
            if ((channels >> ch) & 1)
                *(addr == REG_TXPAD ? &agc.channel[ch].txpad : &agc.channel[ch].iamp) = *value;
        frames[count++] = SPI_WRITE(addr, *value);
        return count + tx_gain_frames(&frames[count], channels);
    case REG_RFE_GAIN:
    case REG_PGA_GAIN:
        for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
            if ((channels >> ch) & 1)
                *(addr == REG_RFE_GAIN ? &agc.channel[ch].rfe_gain : &agc.channel[ch].pga_gain) = *value;
        frames[count++] = SPI_WRITE(addr, *value);
        return count + rx_gain_frames(&frames[count], channels);
    case REG_PGA_COMP:
        for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
            if ((channels >> ch) & 1)
                agc.channel[ch].pga_comp = *value;
        if (channels != 0)
            return pga_comp_frames(frames, channels);
        break;
    default:
        break;
    }
    frames[count++] = SPI_WRITE(addr, *value);
    return count;
}

// The host's gains of both channels, before the alternative registers take over
static bool read_host_gains(void)
{
    agc.mac_valid = false;
    if (!mac_update())
        return false;
    bool ok = true;
    for (uint32_t i = 0; i < RX_AGC_CHANNEL_COUNT; ++i)
    {
        agc_channel_t *const ch = &agc.channel[i];
        const uint32_t select = mac_frame(1 << i);
        ok = ok && spi_write(&select, 1) && spi_read(REG_TXPAD, &ch->txpad) && spi_read(REG_IAMP, &ch->iamp) &&
             spi_read(REG_RFE_GAIN, &ch->rfe_gain) && spi_read(REG_PGA_GAIN, &ch->pga_gain) &&
             spi_read(REG_PGA_COMP, &ch->pga_comp);
    }
    const uint32_t restore = mac_frame(agc.mac_reg & 3);
    return spi_write(&restore, 1) && ok;
}

// Writes the gain registers of both channels for the current configuration
static bool write_gains(void)
{
    uint32_t frames[5];
    bool ok = spi_write(frames, tx_gain_frames(frames, ALL_CHANNELS));
    ok = spi_write(frames, rx_gain_frames(frames, ALL_CHANNELS)) && ok;
    return spi_write(frames, pga_comp_frames(frames, ALL_CHANNELS)) && ok;
}

static bool select_gain_source(bool alternative)
{
    uint16_t value;
    if (!spi_read(REG_TRX_GAIN_SRC, &value))
        return false;
    const uint32_t frame = SPI_WRITE(REG_TRX_GAIN_SRC, alternative ? value | TRX_GAIN_SRC_BIT : value & ~TRX_GAIN_SRC_BIT);
    return spi_write(&frame, 1);
}

static bool config_is_valid(const struct rx_agc_config_payload *cfg)
{
    if (cfg->channels == 0)
        return true;
    return (cfg->channels & ~ALL_CHANNELS) == 0 && cfg->high_dbfs <= -1 && cfg->target_dbfs < cfg->high_dbfs &&
           cfg->low_dbfs < cfg->target_dbfs && cfg->low_dbfs >= RX_AGC_PEAK_MIN_DBFS && cfg->gain_min_db >= RX_AGC_GAIN_MIN_DB &&
           cfg->gain_max_db <= RX_AGC_GAIN_MAX_DB && cfg->gain_min_db <= cfg->gain_max_db &&
           cfg->window_us >= RX_AGC_WINDOW_MIN_US && cfg->window_us <= RX_AGC_WINDOW_MAX_US &&
           cfg->settle_us <= RX_AGC_SETTLE_MAX_US && cfg->decay_windows > 0;
}

static void set_state(agc_state_t state)
{
    agc.state = state;
    agc.state_start = profiling_cycles_read();
}

static lime_Result configure(const struct rx_agc_config_payload *cfg)
{
    if (!config_is_valid(cfg))
        return lime_Result_InvalidValue;

    const uint32_t previous = agc.config.channels;
    if (previous == 0 && cfg->channels == 0)
        return lime_Result_Success;
    if (previous == 0)
    {
        agc.spi_errors = 0;
        agc.windows = 0;
        if (!read_host_gains())
            return lime_Result_IOFailure;
    }
    else if (!mac_update())
        return lime_Result_IOFailure;

    if (cfg->channels == 0)
        agc.config.channels = 0; // the rest stays, for the status
    else
        agc.config = *cfg;

    for (uint32_t i = 0; i < RX_AGC_CHANNEL_COUNT; ++i)
    {
        agc_channel_t *const ch = &agc.channel[i];
        ch->low_windows = 0;
        ch->low_peak = 0;
        if (!channel_active(i))
            continue;
        if (!((previous >> i) & 1))
        {
            // start from the host's gain
            ch->gain_db = rx_agc_lna_db(ch->rfe_gain >> 6) + (int32_t)(ch->pga_gain & 0x1F) - 12;
            ch->gain_changes = 0;
            ch->overloads = 0;
            ch->peak = 0;
        }
        ch->gain_db = rx_agc_clamp(ch->gain_db, cfg->gain_min_db, cfg->gain_max_db);
    }

    // The alternative registers are written before they take over, and still hold the gains when they are left, so that no
    // gain is wrong in between.
    bool ok = write_gains();
    if ((previous == 0) != (cfg->channels == 0))
        ok = select_gain_source(cfg->channels != 0) && ok;
    if (!ok && previous == 0)
    {
        select_gain_source(false);
        agc.config.channels = 0;
    }
    set_state(AGC_IDLE);
    log_info("Rx AGC channels 0x%lx" LOG_EOL, agc.config.channels);
    return ok ? lime_Result_Success : lime_Result_IOFailure;
}

void rx_agc_get_status(struct rx_agc_status_payload *status)
{
    memset(status, 0, sizeof(*status));
    status->result = lime_Result_Success;
    status->config = agc.config;
    status->windows = agc.windows;
    status->spi_errors = agc.spi_errors;
    for (uint32_t i = 0; i < RX_AGC_CHANNEL_COUNT; ++i)
    {
        const agc_channel_t *const ch = &agc.channel[i];
        status->channel[i].gain_db = ch->gain_db;
        status->channel[i].gain_reg = alt_rx_gain(i);
        status->channel[i].peak = ch->peak;
        status->channel[i].gain_changes = ch->gain_changes;
        status->channel[i].overloads = ch->overloads;
    }
}

void rx_agc_configure(const struct rx_agc_config_payload *config, struct rx_agc_status_payload *status)
{
    const lime_Result result = configure(config);
    rx_agc_get_status(status);
    status->result = (uint32_t)result;
}

static bool comparator_is_high(uint8_t comparator)
{
    return (ulPhyTimerComparatorGetStatus(comparator) & PHY_TIMER_COMPARATOR_STATUS_OUT_HIGH) != 0;
}

// The channels with AGC whose samples reach the AXIQ now. Without samples the peak search returns its previous result.
static uint32_t measurable_channels(void)
{
    if (agc.config.tx_hold && comparator_is_high(PHY_TIMER_COMP_CH5_TX_ALLOWED))
        return 0;
    const uint32_t axiq_cr0 = IN_32(&vspa->gp_out[VSPA_GP_OUT_AXIQ_CR0]);
    uint32_t channels = 0;
    for (uint32_t ch = 0; ch < RX_AGC_CHANNEL_COUNT; ++ch)
        if (channel_active(ch) && (axiq_cr0 & AXIQ_CR0_RX_ENABLE(ch)) && comparator_is_high(PHY_TIMER_COMP_RX_ALLOWED(ch)))
            channels |= 1 << ch;
    return channels;
}

static void peak_search_start(void)
{
    vPhyTimerComparatorForce(PHY_TIMER_COMP_START_MAX_SEARCH, ePhyTimerComparatorOut1);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_STOP_MAX_SEARCH, ePhyTimerComparatorOut0);
}

// Returns the peaks since peak_search_start(), RX0 in bits 15:0, RX1 in 31:16
static uint32_t peak_search_stop(void)
{
    const uint32_t ext_go = IN_32(&vspa->ext_go_ena); // enabled again whenever the VSPA firmware restarts
    if (ext_go & VSPA_EXT_GO_STOP_MAX_SEARCH)
        OUT_32(&vspa->ext_go_ena, ext_go & ~VSPA_EXT_GO_STOP_MAX_SEARCH);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_STOP_MAX_SEARCH, ePhyTimerComparatorOut1);
    vPhyTimerComparatorForce(PHY_TIMER_COMP_START_MAX_SEARCH, ePhyTimerComparatorOut0);
    profiling_cycles_delay(PEAK_LATCH_CYCLES);
    OUT_32(&vspa->ext_go_stat, VSPA_EXT_GO_STOP_MAX_SEARCH);
    return IN_32(&vspa->gp_in[VSPA_GP_IN_RX_PEAK]);
}

// Sets the gains for a window's peaks. Returns whether a gain has changed.
static bool update_gains(uint32_t measured, uint32_t peaks)
{
    int32_t previous[RX_AGC_CHANNEL_COUNT];
    uint32_t changed = 0;
    uint32_t pga_changed = 0;
    for (uint32_t i = 0; i < RX_AGC_CHANNEL_COUNT; ++i)
    {
        agc_channel_t *const ch = &agc.channel[i];
        previous[i] = ch->gain_db;
        if (!((measured >> i) & 1))
            continue;
        ch->peak = (peaks >> (16 * i)) & 0xFFFF;
        if (ch->peak >= RX_AGC_CLIP_LEVEL)
            ++ch->overloads;
        const uint8_t previous_pga = channel_pga(i);
        ch->gain_db = rx_agc_next_gain(&agc.config, ch->gain_db, ch->peak, &ch->low_windows, &ch->low_peak);
        if (ch->gain_db == previous[i])
            continue;
        changed |= 1 << i;
        if (pga_rcc(channel_pga(i)) != pga_rcc(previous_pga))
            pga_changed |= 1 << i;
    }
    if (changed == 0)
        return false;

    // The gain changes with a single write. The PGA's compensation is not in the same register, it follows.
    uint32_t frames[10];
    uint32_t count = 0;
    bool ok = mac_update();
    if (ok)
    {
        count = rx_gain_frames(frames, changed);
        count += pga_comp_frames(&frames[count], pga_changed);
        ok = spi_write(frames, count);
    }
    for (uint32_t i = 0; i < RX_AGC_CHANNEL_COUNT; ++i)
    {
        if (!((changed >> i) & 1))
            continue;
        if (ok)
            ++agc.channel[i].gain_changes;
        else
            agc.channel[i].gain_db = previous[i];
    }
    if (!ok)
        agc.mac_valid = false;
    return true;
}

void rx_agc_process(void)
{
    if (agc.config.channels == 0)
        return;

    const uint32_t channels = measurable_channels();
    if (channels == 0)
    {
        agc.state = AGC_IDLE;
        return;
    }

    switch (agc.state)
    {
    case AGC_IDLE: {
        // the sample rate, and so the core clock, does not change while streaming
        const uint32_t cycles_per_us = M4_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz) / 1000000;
        agc.window_cycles = agc.config.window_us * cycles_per_us;
        agc.settle_cycles = agc.config.settle_us * cycles_per_us;
        vPhyTimerComparatorForce(PHY_TIMER_COMP_START_MAX_SEARCH, ePhyTimerComparatorOut0);
        set_state(AGC_SETTLING);
        break;
    }
    case AGC_SETTLING:
        if (profiling_cycles_elapsed(agc.state_start) < agc.settle_cycles)
            break;
        peak_search_start();
        set_state(AGC_MEASURING);
        break;
    case AGC_MEASURING: {
        if (profiling_cycles_elapsed(agc.state_start) < agc.window_cycles)
            break;
        const uint32_t peaks = peak_search_stop();
        // still sampling, and no Tx burst has started, at the end of the window
        const uint32_t measured = channels & measurable_channels();
        if (measured == 0)
        {
            agc.state = AGC_IDLE;
            break;
        }
        ++agc.windows;
        if (update_gains(measured, peaks))
        {
            set_state(AGC_SETTLING);
            break;
        }
        peak_search_start();
        set_state(AGC_MEASURING);
        break;
    }
    }
}
