#include "config.h"
#include "fsl_dspi.h"
#include "la9310_avi.h"
#include "la9310_dcs_api.h"
#include "la9310_host_if.h"
#include "host_if.h"
#include "la9310_i2cAPI.h"
#include "io.h"
#include "core_cm4.h"
#include "serial_ns16550.h"
#include "la9310_avi_ds.h"
#include "la9310_boot_header.h"

#include "log.h"
#include "immap.h"
#include <string.h>

#include "la9310.h"

#include "limesuiteng/embedded/lms7002m/lms7002m.h"
#include "lms7002m/spi.h"
#include "limesdr_micro.h"
#include "mclk1.h"
#include "m4_commands.h"

#include "eeprom.h"
#include "rx_agc.h"
#include "timer64.h"
#include "ppsdo/ppsdo.h"
#include "ppsdo/gps.h"

extern la9310_dspi_t g_dspi;
extern ppsdo_context_t ppsdo;

static uint16_t xo_dac_value = 0;

struct vspa_regs *vspa_csr = (struct vspa_regs *)VSPA_BASE_ADDR;

extern void UseExternalReferenceClock(bool external);
extern int IsExternalRefClkUsed();
extern void bootloader_reset_handler(void);
extern void axiq_loopback(bool bLoopbackEnable, uint32_t rx_mask);

extern struct lms7002m_context *rfsoc;

static volatile int runEngine = 1;

static bool PPSDOEnable(bool enable)
{
    const bool success = ppsdo_enable(&ppsdo, enable);
    gps_request_pps(ppsdo.enabled);
    return success;
}

enum CommandStatus { cmd_status_Undefined, cmd_status_Completed, cmd_status_Unknown, cmd_status_Busy, cmd_status_TooManyBlocks, cmd_status_Error, cmd_status_WrongOrder, cmd_status_ResourceDenied, cmd_status_Count };

struct LMS64CPacket {
    uint8_t cmd;
    uint8_t status;
    uint8_t blockCount; ///< The count of blocks in the payload.
    uint8_t periphID; ///< The ID of the peripheral to use.
    uint8_t subDevice; ///< The ID of the subdevice to use.
    uint8_t reserved[3]; ///< Currently unused
    uint8_t payload[56]; ///< The information of the payload.
};

void ReadBigEndiann(void* littleEndiannDest, const void* srcBigEndiann, uint8_t byteCount)
{
    uint8_t* dest = (uint8_t*)littleEndiannDest;
    uint8_t* src = (uint8_t*)srcBigEndiann;
    for (int i=0; i<byteCount; ++i)
        dest[i] = src[byteCount-1-i];
}

void LMS64C_I2CWrite(const struct LMS64CPacket* packet, struct LMS64CPacket* responsePacket)
{
    uint32_t i2c_address = 0;
    uint32_t register_offset = 0;

    const int address_length = packet->payload[0];
    const int reg_offset_length = packet->payload[1];
    const int data_length = packet->payload[2];
    // payload[3] reserved

    int payloadOffset = 4;
    ReadBigEndiann(&i2c_address, &packet->payload[payloadOffset], address_length);
    payloadOffset += address_length;
    ReadBigEndiann(&register_offset, &packet->payload[payloadOffset], reg_offset_length);
    payloadOffset += reg_offset_length;
    memcpy(responsePacket->payload, packet->payload, payloadOffset + data_length);

    int bytesWritten = iLa9310_I2C_Write(LA9310_FSL_I2C1, i2c_address, register_offset, reg_offset_length, &responsePacket->payload[payloadOffset], data_length);

    responsePacket->cmd = packet->cmd;
    if (bytesWritten != data_length)
        responsePacket->status = cmd_status_Error;
    else
        responsePacket->status = cmd_status_Completed;
}

void LMS64C_I2CRead(const struct LMS64CPacket* packet, struct LMS64CPacket* responsePacket)
{
    uint32_t i2c_address = 0;
    uint32_t register_offset = 0;

    const int address_length = packet->payload[0];
    const int reg_offset_length = packet->payload[1];
    const int data_length = packet->payload[2];
    // payload[3] reserved

    int payloadOffset = 4;
    ReadBigEndiann(&i2c_address, &packet->payload[payloadOffset], address_length);
    payloadOffset += address_length;
    ReadBigEndiann(&register_offset, &packet->payload[payloadOffset], reg_offset_length);
    payloadOffset += reg_offset_length;

    memcpy(responsePacket->payload, packet->payload, payloadOffset);
    int bytesRead = iLa9310_I2C_Read(LA9310_FSL_I2C1, i2c_address, register_offset, reg_offset_length, &responsePacket->payload[payloadOffset], data_length);

    responsePacket->cmd = packet->cmd;
    if (bytesRead != data_length)
        responsePacket->status = cmd_status_Error;
    else
        responsePacket->status = cmd_status_Completed;
    responsePacket->blockCount = payloadOffset + bytesRead;
}

uint16_t ReadXODAC_EEPROM()
{
    uint16_t dac_value = 0;
    EEPROM_Read(LIMESDR_MICRO_EEPROM_XO_DAC_ADDRESS, &dac_value, 2);
    return dac_value;
}

void SetXODAC(uint16_t value)
{
    uint8_t buffer[2] = {value >> 8, value & 0xFF};
    int bytesWritten = iLa9310_I2C_Write(LA9310_FSL_I2C1, 0x4C, 0x30, LA9310_I2C_DEV_OFFSET_LEN_1_BYTE, buffer, 2);
    if (bytesWritten != 2)
    {
        log_err("Failed to write XODAC(%d)" LOG_EOL, value);
    }
    else
    {
        xo_dac_value = value;
        log_info("XO_DAC set to (%d)" LOG_EOL, value);
    }
}

uint16_t GetXODAC(void)
{
    return xo_dac_value;
}

void LMS64C_CustomParameterWrite(const struct LMS64CPacket* packet, struct LMS64CPacket* responsePacket)
{
    for (int i=0; i<packet->blockCount; ++i)
    {
        const int offset = 4*i;
        uint8_t id = packet->payload[offset];
        // uint8_t powerOf10 = packet->payload[offset+1] & 0xF;
        // uint8_t units = (packet->payload[offset+1] >> 4) & 0xF;
        uint16_t value = ((uint16_t)packet->payload[offset+2]) << 8 | packet->payload[offset+3];

        switch(id)
        {
            case 0:
            {
                SetXODAC(value);
                break;
            }
        }
    }
    memcpy(responsePacket, packet, sizeof(struct LMS64CPacket));
    responsePacket->status = cmd_status_Completed;
}

static int32_t hex2temperature_mC(int16_t raw_value)
{
    const int16_t temperature_mC[] = {-12800, -5000, -2500, -25, -6, 0, 6, 25, 2500, 5000, 7500, 8000, 10000, 12793};
    const uint16_t digital_value[] = {0x8000, 0xCE00, 0xE700, 0xFFC0, 0xFFF0, 0x0, 0x0010, 0x0040, 0x1900, 0x3200, 0x4B00, 0x5000, 0x6400, 0x7FF0};

    for (int i=0; i<sizeof(digital_value)/sizeof(digital_value[0])-1; ++i)
    {
        if (raw_value >= (int16_t)digital_value[i] && raw_value < (int16_t)digital_value[i+1])
        {
            int32_t temp_delta = temperature_mC[i+1] - temperature_mC[i];
            int32_t value_delta = digital_value[i+1] - digital_value[i];
            int32_t xrange = raw_value - digital_value[i];
            int32_t delta = (xrange << 16) / value_delta;
            int32_t temp_value = (temp_delta * delta) >> 16;
            return (temp_value + temperature_mC[i]) * 10;
        }
    }
    return 0;
}

void LMS64C_CustomParameterRead(const struct LMS64CPacket* packet, struct LMS64CPacket* responsePacket)
{
    int byteIndex = 0;
    memcpy(responsePacket, packet, 8);
    responsePacket->blockCount = 0;
    for (int i=0; i<packet->blockCount; ++i)
    {
        uint8_t id = packet->payload[i];
        switch(id)
        {
            case 0: // XO DAC
            {
                responsePacket->payload[byteIndex++] = id;
                responsePacket->payload[byteIndex++] = 0; // RAW
                responsePacket->payload[byteIndex++] = xo_dac_value >> 8;
                responsePacket->payload[byteIndex++] = xo_dac_value & 0xFF;
                ++responsePacket->blockCount;
                break;
            }
            case 1: // on board temperature
            {
                responsePacket->payload[byteIndex++] = id;
                responsePacket->payload[byteIndex++] = 5 << 4; // degrees
                uint8_t raw_value[2];
                iLa9310_I2C_Read(LA9310_FSL_I2C1, 0x4B, 0x00, 1, raw_value, 2);
                int16_t raw_value_int = ((int16_t)raw_value[0]) << 8 | raw_value[1];
                int32_t temp = hex2temperature_mC(raw_value_int) / 100;
                responsePacket->payload[byteIndex++] = temp >> 8;
                responsePacket->payload[byteIndex++] = temp & 0xFF;
                ++responsePacket->blockCount;
                break;
            }
        }
    }
    responsePacket->status = cmd_status_Completed;
}

void LMS64C_MemoryWrite(const struct LMS64CPacket* packet, struct LMS64CPacket* responsePacket)
{
    memcpy(responsePacket, packet, sizeof(struct LMS64CPacket));

    // uint8_t mode = packet->payload[0];
    uint16_t memoryTarget = (int16_t)(packet->payload[10] << 8) | packet->payload[11];
    uint8_t size = packet->payload[5];
    uint32_t address = ((int32_t)packet->payload[6]) << 24;
    address |= ((int32_t)packet->payload[7]) << 16;
    address |= ((int32_t)packet->payload[8]) << 8;
    address |= ((int32_t)packet->payload[9]);

    const uint8_t *data = &packet->payload[24];

    if (memoryTarget != 3) // EEPROM
    {
        responsePacket->status = cmd_status_Error;
        return;
    }

    if (size > sizeof(packet->payload) - 24 || !EEPROM_Write(address, data, size))
    {
        responsePacket->status = cmd_status_Error;
        return;
    }
    responsePacket->status = cmd_status_Completed;
}

void LMS64C_MemoryRead(const struct LMS64CPacket* packet, struct LMS64CPacket* responsePacket)
{
    memcpy(responsePacket, packet, sizeof(struct LMS64CPacket));

    // uint8_t mode = packet->payload[0];
    uint16_t memoryTarget = (int16_t)(packet->payload[10] << 8) | packet->payload[11];
    uint8_t size = packet->payload[5];
    uint32_t address = ((int32_t)packet->payload[6]) << 24;
    address |= ((int32_t)packet->payload[7]) << 16;
    address |= ((int32_t)packet->payload[8]) << 8;
    address |= ((int32_t)packet->payload[9]);

    if (memoryTarget != 3) // EEPROM
    {
        responsePacket->status = cmd_status_Error;
        return;
    }

    if (size > sizeof(responsePacket->payload) - 24 || !EEPROM_Read(address, &responsePacket->payload[24], size))
    {
        responsePacket->status = cmd_status_Error;
        return;
    }
    responsePacket->status = cmd_status_Completed;
}

static int ProcessLMS64C_Command(const void* dataIn, void* dataOut)
{
    const struct LMS64CPacket* packet = (struct LMS64CPacket*)(dataIn);
    struct LMS64CPacket* outPacket = (struct LMS64CPacket*)(dataOut);
    outPacket->status = 2;
    switch(packet->cmd)
    {
    case 0x00: // GET_INFO
    {
        outPacket->status = 1;
        memset(outPacket->payload, 0, sizeof(outPacket->payload));
        outPacket->payload[0] = 2; //firmware version
        outPacket->payload[1] = 29; // device id
        outPacket->payload[2] = 0; // protocol version
        outPacket->payload[3] = hardware_version; // hardware version
        outPacket->payload[4] = 0; // expansion/daughter board id
        uint64_t serial = EEPROM_GetSerialNumber(); // read at startup and by LIME_M4_EEPROM_RELOAD
        for (int i = 17; i >= 10; --i)
        {
            outPacket->payload[i] = (serial & 0xFF); // GET_INFO serial is MSB
            serial >>= 8;
        }
        break;
    }
    case 0x21: // LMS7002_WR
    {
        enum { maxCount = sizeof(packet->payload) / sizeof(uint32_t) };
        uint32_t frames[maxCount * RX_AGC_HOST_WRITE_MAX_FRAMES];
        const uint32_t count = packet->blockCount < maxCount ? packet->blockCount : maxCount;
        uint32_t frameCount = 0;
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint16_t addr = (packet->payload[i * 4] << 8) | packet->payload[i * 4 + 1];
            const uint16_t requested = (packet->payload[i * 4 + 2] << 8) | packet->payload[i * 4 + 3];
            // The host must not stop MCLK1, the LA9310 runs from it. The host sends addr with the write bit (15) set.
            // The response carries the value that was written, or the requested one if the write was dropped.
            uint16_t value = requested;
            if (mclk1_filter_host_write(addr & 0x7FFF, &value))
                frameCount += rx_agc_host_write(addr & 0x7FFF, &value, &frames[frameCount]);
            else
                log_dbg("LMS7002M 0x%04x: host write 0x%04x dropped" LOG_EOL, addr & 0x7FFF, requested);
            if (value != requested)
                log_dbg("LMS7002M 0x%04x: host 0x%04x, written 0x%04x" LOG_EOL, addr & 0x7FFF, requested, value);
            outPacket->payload[i * 4] = addr >> 8;
            outPacket->payload[i * 4 + 1] = addr;
            outPacket->payload[i * 4 + 2] = value >> 8;
            outPacket->payload[i * 4 + 3] = value;
        }
        lms7002m_spi_frames(&g_dspi, frames, NULL, frameCount);
        outPacket->status = 1;
        outPacket->blockCount = packet->blockCount;
        break;
    }
    case 0x22: // LMS7002_RD
    {
        uint32_t frames[sizeof(packet->payload) / sizeof(uint32_t)];
        uint32_t values[ARRAY_SIZE(frames)];
        const uint32_t count = packet->blockCount < ARRAY_SIZE(frames) ? packet->blockCount : ARRAY_SIZE(frames);
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint16_t addr = (packet->payload[i * 2] << 8) | packet->payload[i * 2 + 1];
            frames[i] = (uint32_t)(addr & 0x7FFF) << 16;
            values[i] = 0;
        }
        lms7002m_spi_frames(&g_dspi, frames, values, count);
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint16_t addr = frames[i] >> 16;
            outPacket->payload[i * 4] = addr >> 8;
            outPacket->payload[i * 4 + 1] = addr;
            outPacket->payload[i * 4 + 2] = values[i] >> 8;
            outPacket->payload[i * 4 + 3] = values[i];
        }
        outPacket->status = 1;
        outPacket->blockCount = packet->blockCount;
        break;
    }
    case 0x31: // ADF4002_WR
    {
        // 3 bytes per block, MSB first, each block one 24 bit ADF4002 latch write
        uint32_t words[sizeof(packet->payload) / 3];
        const uint32_t count = packet->blockCount < ARRAY_SIZE(words) ? packet->blockCount : ARRAY_SIZE(words);
        for (uint32_t i = 0; i < count; ++i)
        {
            const uint8_t *block = &packet->payload[i * 3];
            words[i] = ((uint32_t)block[0] << 16) | ((uint32_t)block[1] << 8) | block[2];
        }
        outPacket->status = adf4002_spi_write(&g_dspi, words, count) == 0 ? 1 : 5; // Completed : Error
        outPacket->blockCount = count;
        break;
    }
    case 0x25: // I2C_WR
    {
        LMS64C_I2CWrite(packet, outPacket);
        break;
    }
    case 0x26: // I2C_RD
    {
        LMS64C_I2CRead(packet, outPacket);
        break;
    }
    case 0x61: // ANALOG_VAL_WR
    {
        LMS64C_CustomParameterWrite(packet, outPacket);
        break;
    }
    case 0x62: // ANALOG_VAL_RD
    {
        LMS64C_CustomParameterRead(packet, outPacket);
        break;
    }
    case 0x8C: // Memory write
    {
        LMS64C_MemoryWrite(packet, outPacket);
        break;
    }
    case 0x8D: // Memory read
    {
        LMS64C_MemoryRead(packet, outPacket);
        break;
    }
    default:
        outPacket->status = 2; // UNKNOWN
        break;
    }
    return 0;
}

static lime_Result ConfigureReferenceClock(uint32_t clk_hz, bool external)
{
    if (clk_hz == 0)
        return lime_Result_InvalidValue;

    if (clk_hz < 10000000 || clk_hz > 52000000)
        return lime_Result_OutOfRange;

    uint32_t currentRefClk = lms7002m_get_reference_clock(rfsoc);
    if (clk_hz == currentRefClk)
    {
        // just flip the switch
        UseExternalReferenceClock(external);
        if (external)
            PPSDOEnable(false); // cannot discipline external clock
        return lime_Result_Success;
    }
    bool isExtClkUsed = IsExternalRefClkUsed();

    const uint64_t currentCGEN_q20 = lms7002m_get_frequency_cgen_q20(rfsoc); // restored exactly, it sets the sample rate
    const uint32_t currentCGEN_Hz = (currentCGEN_q20 + 0xFFFFF) >> 20; // rounded up, for the limits
    uint32_t pretuneCGEN_Hz;
    if (clk_hz < currentRefClk)
    {
        // preconfigure CGEN to a higher frequency, so that when ref clock source switches CGEN would not fall below supported frequency.
        // CGEN makes MCLK1, which clocks the LA9310, so it must not go above the highest frequency the LA9310 runs at.
        uint32_t upscaleRatio = (currentRefClk / clk_hz) + ((currentRefClk % clk_hz) != 0);
        pretuneCGEN_Hz = currentCGEN_Hz * upscaleRatio;
        if (pretuneCGEN_Hz > MCLK1_CGEN_HZ(LA9310_DCS_CLK_MAX_HZ))
            pretuneCGEN_Hz = MCLK1_CGEN_HZ(LA9310_DCS_CLK_MAX_HZ);
        if (pretuneCGEN_Hz < currentCGEN_Hz)
            pretuneCGEN_Hz = currentCGEN_Hz;
    }
    else
    {
        // preconfigure CGEN to a lower frequency, so that when ref clock source switches CGEN would not fall above supported frequency
        uint32_t downscaleRatio = (clk_hz / currentRefClk) + ((clk_hz % currentRefClk) != 0);
        pretuneCGEN_Hz = currentCGEN_Hz / downscaleRatio;
    }

    // The platform clock follows CGEN, and so do the SPI and I2C clocks (the clock source switch is on I2C).
    // Configure the buses for the highest platform clock in the sequence, with x2 for the CGEN tuning transients
    // (see mclk1_configure()).
    const uint32_t cgenMax_Hz = pretuneCGEN_Hz > currentCGEN_Hz ? pretuneCGEN_Hz : currentCGEN_Hz;
    uint32_t platformMax_Hz = PLATFORM_CLOCK_FROM_DCS(MCLK1_FROM_CGEN_HZ(2 * cgenMax_Hz));
    if (platformMax_Hz < g_la9310_current_platform_clk_hz)
        platformMax_Hz = g_la9310_current_platform_clk_hz;
    limesdr_micro_set_transient_bus_clocks(platformMax_Hz);

    lime_Result status = lms7002m_set_frequency_cgen(rfsoc, pretuneCGEN_Hz);

    // flip clock source switch
    UseExternalReferenceClock(external);
    if (external)
        PPSDOEnable(false); // cannot discipline external clock
    lms7002m_set_reference_clock(rfsoc, clk_hz);

    // retune with new reference clock values
    status = lms7002m_set_frequency_cgen_q20(rfsoc, currentCGEN_q20);
    if (status != lime_Result_Success)
    {
        // revert back to original settings
        UseExternalReferenceClock(isExtClkUsed);
        lms7002m_set_reference_clock(rfsoc, currentRefClk);
        if (lms7002m_set_frequency_cgen_q20(rfsoc, currentCGEN_q20) != lime_Result_Success)
            return status; // the platform clock is unknown, keep the conservative bus clocks
    }
    // CGEN is back at currentCGEN_Hz, the platform clock did not change
    limesdr_micro_set_bus_clocks(g_la9310_current_platform_clk_hz);
    // but the nearest PLL step can be a different one with the new reference clock
    limesdr_micro_update_ppsdo_clock();
    return status;
}

extern uint32_t vspairqcnt;
_Static_assert(sizeof(struct gps_status_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload too big");
_Static_assert(sizeof(struct gps_send_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload too big");
_Static_assert((int)GPS_SYSTEM_COUNT_PAYLOAD >= (int)NMEA_SYSTEM_COUNT, "satellites_in_view too small");

_Static_assert(sizeof(struct ppsdo_status_payload) <= sizeof(((struct la9310_sw_cmd_desc *)0)->data), "payload too big");
_Static_assert((int)PPSDO_TUNE_STATE_COARSE_MIN == (int)COARSE_TUNE_MIN &&
                   (int)PPSDO_TUNE_STATE_COARSE_MAX == (int)COARSE_TUNE_MAX &&
                   (int)PPSDO_TUNE_STATE_COARSE_DONE == (int)COARSE_TUNE_DONE && (int)PPSDO_TUNE_STATE_FINE == (int)FINE_TUNE &&
                   (int)PPSDO_TUNE_STATE_IDLE == (int)DO_NOTHING,
    "ppsdo_tune_state_payload mismatch");

static void FillPPSDOStatus(volatile struct la9310_sw_cmd_desc *desc, lime_Result result)
{
    struct ppsdo_status_payload response;
    memset(&response, 0, sizeof(response));
    response.result = (uint32_t)result;
    response.enabled = ppsdo.enabled;
    response.tune_state = ppsdo.tune_state;
    response.xo_dac_value = ppsdo.vctcxo_trim_dac_value;
    response.error_1s = -ppsdo.pps_1s.last_deviation;
    response.error_10s = -ppsdo.pps_10s.last_deviation;
    response.error_100s = -ppsdo.pps_100s.last_deviation;
    response.tolerance_1s = ppsdo.pps_1s.error_tolerance;
    response.tolerance_10s = ppsdo.pps_10s.error_tolerance;
    response.tolerance_100s = ppsdo.pps_100s.error_tolerance;
    response.accuracy = ppsdo_get_accuracy(&ppsdo);
    response.pps_active = ppsdo_is_pps_active();
    response.clock_hz = ppsdo_get_clock_frequency();
    memcpy((void *)desc->data, &response, sizeof(response));
}

static void FillGPSStatus(struct gps_status_payload *out)
{
    const gps_state_t *gps = gps_get_state();
    memset(out, 0, sizeof(*out));

    out->result = lime_Result_Success;
    out->link_state = gps->link;
    out->baudrate = gps->baudrate;
    out->data = gps->data;
    out->stats = gps->stats;
}

static lime_Result SetUARTSpeed(uint32_t baudrate)
{
    if (baudrate == LIME_M4_BUS_KEEP)
        return lime_Result_Success;
    switch (gps_set_baudrate(baudrate == LIME_M4_BUS_DEFAULT ? 0 : baudrate))
    {
    case GPS_BAUDRATE_OK:
        return lime_Result_Success;
    case GPS_BAUDRATE_UNSUPPORTED:
        return lime_Result_InvalidValue;
    case GPS_BAUDRATE_UNACHIEVABLE:
        return lime_Result_OutOfRange;
    case GPS_BAUDRATE_NO_LINK:
    default:
        return lime_Result_NotConnected;
    }
}

static void HandleCommand(volatile struct la9310_sw_cmd_desc *desc)
{
    desc->status = LA9310_SW_CMD_STATUS_IN_PROGRESS;
    uint32_t status = 0;

    switch (desc->cmd)
    {
    case LIME_M4_LMS64C_PACKET: {
        uint8_t input[64];
        uint8_t response[64];
        memcpy(input, (void *)desc->data, sizeof(input));
        ProcessLMS64C_Command(input, response);
        memcpy((void *)desc->data, response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_SET_SYSTEM_CLOCK_FREQUENCY: {
        const uint32_t adc_mask_frac = desc->data[1];
        const uint64_t dcs_clk_q20 = LMS7002M_HZ_TO_Q20(desc->data[0]) | (adc_mask_frac >> LIME_M4_SYSTEM_CLOCK_FRAC_SHIFT);
        const uint32_t adc_rate_mask = adc_mask_frac & ((1u << LIME_M4_SYSTEM_CLOCK_FRAC_SHIFT) - 1);
        desc->data[0] = limesdr_micro_set_dcs_clk_q20(dcs_clk_q20, adc_rate_mask, desc->data[2]);
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_GET_REFERENCE_CLOCK_FREQUENCY: { // Get Reference clock
        desc->status = LA9310_SW_CMD_STATUS_IN_PROGRESS;
        uint32_t frequency = lms7002m_get_reference_clock(rfsoc);
        desc->data[0] = frequency;
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_SET_REFERENCE_CLOCK_FREQUENCY: { // Set Reference clock and source
        desc->status = LA9310_SW_CMD_STATUS_IN_PROGRESS;
        uint32_t frequency = desc->data[0];
        uint32_t external = desc->data[1];
        lime_Result result = ConfigureReferenceClock(frequency, external);
        desc->data[0] = (uint32_t)result;
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_BOOTLOADER: {
        log_info("FirmwareReload" LOG_EOL);
        OUT_32(&vspa_csr->vspa_irqen, 0x0);
        desc->data[0] = 0;
        desc->status = LA9310_SW_CMD_STATUS_DONE;
        bootloader_reset_handler();
        // stops here, jumped to bootloader code.
        __builtin_unreachable();
        break;
    }
    case LIME_M4_HEARTHBEAT: { // Signalize firmware is alive
        uint32_t pattern = desc->data[0];
        desc->status = LA9310_SW_CMD_STATUS_IN_PROGRESS;
        desc->data[0] = ~pattern;
        status = LA9310_SW_CMD_STATUS_DONE;
        log_info("Alive Pattern - changed 0x%08lx to 0x%08lx" LOG_EOL, pattern, ~pattern);
        break;
    }
    case LIME_M4_HARDWARE_COUNTER_RESET: {
        desc->status = LA9310_SW_CMD_STATUS_IN_PROGRESS;
        // ClearEvents();
        timer64_reset();
        desc->data[0] = 0;
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_HARDWARE_COUNTER_GET: {
        desc->status = LA9310_SW_CMD_STATUS_IN_PROGRESS;
        uint64_t *counter = (uint64_t *)&desc->data[0];
        *counter = timer64_get_counter();
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_DIGITAL_LOOPBACK: {
        axiq_loopback(desc->data[0], SET_AXIQ_LOOPBACK_MASK_ALL);
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_DMA: {
        log_info("cmd:DMA" LOG_EOL);

        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_PPSDO_CTRL: {
        struct ppsdo_control_payload *payload = (struct ppsdo_control_payload *)desc->data;
        lime_Result result = lime_Result_Success;
        if (payload->enable && IsExternalRefClkUsed())
            result = lime_Result_NotSupported; // PPSDO tunes the on-board XO, which is not in use
        else if (!PPSDOEnable(payload->enable != 0))
            result = lime_Result_Error;
        FillPPSDOStatus(desc, result);
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_PPSDO_GET_STATUS: {
        FillPPSDOStatus(desc, lime_Result_Success);
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_PPSDO_CONFIG: {
        struct ppsdo_config_payload request;
        memcpy(&request, (void *)desc->data, sizeof(request));
        ppsdo_set_tolerance(&ppsdo, request.tolerance_ppb);
        FillPPSDOStatus(desc, lime_Result_Success);
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_GPS_GET_STATUS: {
        struct gps_status_payload response;
        FillGPSStatus(&response);
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_OTP_GET_LOCK_STATUS: {
        struct otp_lock_status_payload response = { .result = lime_Result_Success, .locked = 0 };
        bool locked = false;
        if (EEPROM_ReadIdPageLockStatus(&locked))
            response.locked = locked ? 1 : 0;
        else
            response.result = lime_Result_IOFailure;
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_EEPROM_RELOAD: {
        struct eeprom_reload_payload response = { .result = lime_Result_Success, .vco_csw_models = 0 };
        response.vco_csw_models = limesdr_micro_load_vco_csw_models();
        EEPROM_LoadSerialNumber();
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_SET_FREQUENCY_SX: {
        struct sx_frequency_payload request;
        struct sx_frequency_status_payload response;
        memcpy(&request, (void *)desc->data, sizeof(request));
        limesdr_micro_set_frequency_sx(&request, &response);
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_LMS7002M_POLL: {
        struct lms7002m_poll_payload request;
        struct lms7002m_poll_status_payload response;
        memcpy(&request, (void *)desc->data, sizeof(request));
        limesdr_micro_lms7002m_poll(&request, &response);
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_SPI_SPEED: {
        struct spi_speed_payload request;
        struct spi_speed_status_payload response;
        memcpy(&request, (void *)desc->data, sizeof(request));
        memset(&response, 0, sizeof(response));
        limesdr_micro_spi_speed(&request, &response);
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_I2C_SPEED: {
        struct i2c_speed_payload request;
        struct i2c_speed_status_payload response;
        memcpy(&request, (void *)desc->data, sizeof(request));
        memset(&response, 0, sizeof(response));
        limesdr_micro_i2c_speed(&request, &response);
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_UART_SPEED: {
        struct uart_speed_payload request;
        struct uart_speed_status_payload response;
        memcpy(&request, (void *)desc->data, sizeof(request));
        memset(&response, 0, sizeof(response));
        response.result = SetUARTSpeed(request.baudrate);
        response.baudrate = gps_get_uart_baudrate();
        response.actual_baudrate = gps_get_uart_actual_baudrate();
        response.requested_baudrate = gps_get_preferred_baudrate();
        response.input_hz = gps_get_uart_clock();
        response.link_state = gps_get_state()->link;
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_GPS_SEND: {
        struct gps_send_payload request;
        memcpy(&request, (void *)desc->data, sizeof(request));
        lime_Result result = lime_Result_Success;
        if (memchr(request.body, '\0', sizeof(request.body)) == NULL)
            result = lime_Result_InvalidValue;
        else if (!gps_send_sentence(request.body))
            result = gps_get_state()->link == GPS_LINK_RUNNING ? lime_Result_InvalidValue : lime_Result_NotConnected;
        desc->data[0] = (uint32_t)result;
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_RX_AGC_CONFIG: {
        struct rx_agc_config_payload request;
        struct rx_agc_status_payload response;
        memcpy(&request, (void *)desc->data, sizeof(request));
        rx_agc_configure(&request, &response);
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    case LIME_M4_RX_AGC_GET_STATUS: {
        struct rx_agc_status_payload response;
        rx_agc_get_status(&response);
        memcpy((void *)desc->data, &response, sizeof(response));
        status = LA9310_SW_CMD_STATUS_DONE;
        break;
    }
    default:
        log_err("sw cmd not implemented: %lu" LOG_EOL, desc->cmd);
        status = LA9310_SW_CMD_STATUS_ERROR;
        break;
    }
    if (desc->cmd == LIME_M4_LMS7002M_POLL)
        rx_agc_mac_changed(); // writes any registers. The other commands restore the MAC
    desc->status = status;
}

void ServiceCommands()
{
    timer64_reset();
    volatile struct la9310_sw_cmd_desc *pxCmdDesc = &legacy_hif.sw_cmd_desc;

    while (runEngine)
    {
        ppsdo_process(&ppsdo);
        gps_process();
        rx_agc_process();
        if (pxCmdDesc->status != LA9310_SW_CMD_STATUS_POSTED)
            continue;

        HandleCommand(pxCmdDesc);
        dsb();
    }
}

static int lSwCmdEngineInit()
{
    NVIC_SetPriority( IRQ_MSG2, 3 );
    NVIC_EnableIRQ( IRQ_MSG2 );

    return 0;
}

int LMS64C_protocol_init(void)
{
    int ret = 0;
    if( lSwCmdEngineInit() != 0 )
    {
        ret = -1;
        goto out;
    }
out:
    return ret;
}
