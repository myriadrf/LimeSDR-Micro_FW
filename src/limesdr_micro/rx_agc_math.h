#ifndef LIMESDR_MICRO_RX_AGC_MATH_H
#define LIMESDR_MICRO_RX_AGC_MATH_H

// The AGC's calculations, without hardware access

#include "m4_commands.h"

#include <stdint.h>

// The ADC has 12 bits, left aligned in 16. Peaks from here on are taken as clipped: how much too high the signal is, is
// not known.
#define RX_AGC_CLIP_LEVEL 32000
#define RX_AGC_CLIP_STEP_DB 12
#define RX_AGC_MAX_STEP_UP_DB 6 // the signal may be a weak part of a burst

static inline int32_t rx_agc_clamp(int32_t value, int32_t min, int32_t max)
{
    return value < min ? min : value > max ? max : value;
}

/// Peak level in dBFS, rounded down, RX_AGC_PEAK_MIN_DBFS at least
static inline int32_t rx_agc_peak_dbfs(uint32_t peak)
{
    // clang-format off
    static const uint16_t level[-RX_AGC_PEAK_MIN_DBFS + 1] = { // 32768 * 10^(-i / 20)
    32768, 29205, 26029, 23198, 20675, 18427, 16423, 14637, 13045, 11627,
    10362, 9235, 8231, 7336, 6538, 5827, 5193, 4629, 4125, 3677,
    3277, 2920, 2603, 2320, 2068, 1843, 1642, 1464, 1305, 1163,
    1036, 924, 823, 734, 654, 583, 519, 463, 413, 368,
    328, 292, 260, 232, 207, 184, 164, 146, 130, 116,
    104, 92, 82, 73, 65, 58, 52, 46, 41, 37,
    33, 29, 26, 23,
    };
    // clang-format on
    int32_t i = 0;
    while (i < -RX_AGC_PEAK_MIN_DBFS && peak < level[i])
        ++i;
    return -i;
}

/// LNA gain of G_LNA_RFE codes 1 to 15, code 0 is not used
static inline int32_t rx_agc_lna_db(uint32_t g_lna)
{
    static const uint8_t lna_db[16] = { 0, 0, 3, 6, 9, 12, 15, 18, 21, 24, 25, 26, 27, 28, 29, 30 };
    return lna_db[g_lna & 0xF];
}

/// Splits the gain between the LNA and the PGA in exact 1 dB steps: the LNA gain is lowered only after the PGA's is at 0 dB
/// (code 12), for the noise figure, and the PGA goes below 0 dB only with the lowest LNA gain.
static inline void rx_agc_split_gain(int32_t gain_db, uint8_t *g_lna, uint8_t *g_pga)
{
    uint32_t lna = 15;
    while (lna > 1 && rx_agc_lna_db(lna) > gain_db)
        --lna;
    *g_lna = lna;
    *g_pga = rx_agc_clamp(gain_db - rx_agc_lna_db(lna) + 12, 0, 31);
}

/// Decides the gain after a window.
/// @param peak the window's peak
/// @param low_windows number of windows in a row below low_dbfs, kept between the calls
/// @param low_peak the highest peak in them
/// @return the new gain
static inline int32_t rx_agc_next_gain(
    const struct rx_agc_config_payload *cfg, int32_t gain_db, uint32_t peak, uint32_t *low_windows, uint32_t *low_peak)
{
    const int32_t dbfs = rx_agc_peak_dbfs(peak);
    int32_t step = 0;
    if (dbfs >= cfg->low_dbfs)
    {
        *low_windows = 0;
        *low_peak = 0;
        if (peak >= RX_AGC_CLIP_LEVEL)
            step = -RX_AGC_CLIP_STEP_DB;
        else if (dbfs >= cfg->high_dbfs)
            step = cfg->target_dbfs - dbfs;
    }
    else
    {
        if (peak > *low_peak)
            *low_peak = peak;
        if (++*low_windows >= cfg->decay_windows)
        {
            step = rx_agc_clamp(cfg->target_dbfs - rx_agc_peak_dbfs(*low_peak), 0, RX_AGC_MAX_STEP_UP_DB);
            *low_windows = 0;
            *low_peak = 0;
        }
    }
    return rx_agc_clamp(gain_db + step, cfg->gain_min_db, cfg->gain_max_db);
}

#endif
