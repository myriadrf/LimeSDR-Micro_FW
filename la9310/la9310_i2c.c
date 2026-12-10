/* SPDX-License-Identifier: BSD-3-Clause */

/*
 * Copyright 2017, 2021-2022 NXP
 */

#include "la9310_i2c.h"
#include "la9310_i2cAPI.h"
#include "la9310_gpio.h"
#include "la9310_error_codes.h"
#include "la9310.h"

#include "cm4/config.h"
#include "la9310_log.h"
#include "io.h"
#include "immap.h"

#ifndef ARRAY_SIZE
    #define ARRAY_SIZE(x) (sizeof(x) / sizeof((x)[0]))
#endif

// clang-format off
/* Clock rate and Frequency Divider Register settings */
static const uint16_t usFsl_I2C_Speed_Map[] =
{
    20,    22,   24,   26,   28,   30,   34,   40,   28,   32,   36,    40,   44,   48,  56,  68,
    48,    56,   64,   72,   80,   88,   104,  128,  80,   96,   112,   128,  144,  160, 192,
    240,   160,  192,  224,  256,  288,  320,  384,  480,  320,  384,   448,  512,  576,
    640,   768,  960,  640,  768,  896,  1024, 1152, 1280, 1536, 1920,  1280,
    1536,  1792, 2048, 2304, 2560, 3072, 3840, 40,   44,   48,   52,    56,   60,   68,
    80,    56,   64,   72,   80,   88,   96,   112,  136,  96,   112,   128,  144,  160, 176, 208,
    256,   160,  192,  224,  256,  288,  320,  384,  480,  320,  384,   448,  512,  576,
    640,   768,  960,  640,  768,  896,  1024, 1152, 1280, 1536, 1920,  1280, 1536,
    1792,  2048, 2304, 2560, 3072, 3840, 2560, 3072, 3584, 4096, 4608,  5120,
    6144,  7680, 80,   88,   96,   104,  112,  120,  136,  160,  112,   128,  144,  160,
    176,   192,  224,  272,  192,  224,  256,  288,  320,  352,  416,   512,  320,  384,
    448,   512,  576,  640,  768,  960,  640,  768,  896,  1024, 1152,  1280, 1536,
    1920,  1280, 1536, 1792, 2048, 2304, 2560, 3072, 3840, 2560, 3072,  3584,
    4096,  4608, 5120, 6144, 7680, 5120, 6144, 7168, 8192, 9216, 10240,
    12288, LA9310_I2C_MAX_DIVIDER
};
// clang-format on

static void prvSet_I2C_Bus_Speed(i2c_regs_t *i2c_regs, uint32_t ulSys_Freq, uint32_t ulI2C_Bus_Freq)
{
    /* Round the required divider up, so the bus never runs faster than
     * requested, then pick the smallest divider in the map that is not below
     * it. The map is not sorted, so search all of it; on equal dividers keep
     * the lowest FDR. If none is large enough, use the largest divider.
     */
    const uint32_t ulDivider = (ulSys_Freq + ulI2C_Bus_Freq - 1) / ulI2C_Bus_Freq;
    int iBest = -1;
    uint8_t ucMaxFdr = 0;

    for (uint8_t i = 0; i < ARRAY_SIZE(usFsl_I2C_Speed_Map); i++)
    {
        if (usFsl_I2C_Speed_Map[i] > usFsl_I2C_Speed_Map[ucMaxFdr])
        {
            ucMaxFdr = i;
        }

        if (usFsl_I2C_Speed_Map[i] >= ulDivider && (iBest < 0 || usFsl_I2C_Speed_Map[i] < usFsl_I2C_Speed_Map[iBest]))
        {
            iBest = i;
        }
    }

    const uint8_t ucFdr = iBest < 0 ? ucMaxFdr : (uint8_t)iBest;

    la9310_log_dbg("ucFdr is::::%d" LOG_EOL, ucFdr);
    OUT_8(&i2c_regs->ucI2C_Ibfd, ucFdr); /* Write divider value */
}

uint32_t ulLa9310_I2C_Get_Bus_Freq(uint32_t ulI2C_Regs_P, uint32_t ulSys_Freq)
{
    i2c_regs_t *i2c_regs = (i2c_regs_t *)ulI2C_Regs_P;
    const uint8_t ucFdr = IN_8(&i2c_regs->ucI2C_Ibfd);

    if (ucFdr >= ARRAY_SIZE(usFsl_I2C_Speed_Map))
    {
        return 0;
    }

    return ulSys_Freq / usFsl_I2C_Speed_Map[ucFdr];
}

static void prvClear_Status_Flags(i2c_regs_t *i2c_regs, uint8_t ucFlag)
{
    /* w1c to clear */
    OUT_8(&i2c_regs->ucI2C_Ibsr, ucFlag);
}

static void prvEnable_Digital_Filter(i2c_regs_t *i2c_regs)
{
    /* Enable Digital Filter - In I2C Debug Regiter */
    OUT_8(&i2c_regs->ucI2C_Ibdbg, (LA9310_I2C_DBG_GLITCH_EN | IN_8(&i2c_regs->ucI2C_Ibdbg)));
}

int iLa9310_I2C_Init(uint32_t ulI2C_Regs_P, uint32_t ulSys_Freq, uint32_t ulI2C_Bus_Freq)
{
    uint32_t ulCount = 0;
    i2c_regs_t *i2c_regs = NULL;

    i2c_regs = (i2c_regs_t *)ulI2C_Regs_P;
    OUT_8(&i2c_regs->ucI2C_Ibcr, (LA9310_I2C_CR_MDIS | (IN_8(&i2c_regs->ucI2C_Ibcr) & 0x03))); /* Stop I2C controller */
    prvSet_I2C_Bus_Speed(i2c_regs, ulSys_Freq, ulI2C_Bus_Freq); /*setting bus
                                                                                   * speed*/
    /* Ticket TKT256758 - DesignPDM */
    prvEnable_Digital_Filter(i2c_regs);
    /* Clear status register */
    prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF | LA9310_I2C_SR_IBAL);
    la9310_log_dbg("in INIT, value of ibsr is :: %x" LOG_EOL, i2c_regs->ucI2C_Ibsr);

    /* Start I2C controller */
    if (IN_8(&i2c_regs->ucI2C_Ibcr) & LA9310_I2C_CR_MDIS)
    {
        OUT_8(&i2c_regs->ucI2C_Ibcr, (LA9310_I2C_CR_MENA | (IN_8(&i2c_regs->ucI2C_Ibcr) & 0x03)));
    }

    dmb();

    do
    {
        if (!(IN_8(&i2c_regs->ucI2C_Ibcr) & LA9310_I2C_CR_MDIS))
        {
            la9310_log_dbg("in INIT,I2C initialised" LOG_EOL);
            return 1;
        }

        vUDelay(LA9310_I2C_LOOP_DELAY_US);

    } while (++ulCount < LA9310_I2C_LOOP_COUNT);

    la9310_log_info("in INIT,No I2C wakeup " LOG_EOL);
    return -I2C_NO_WAKEUP_INIT;
}

static int prvWait_For_Bus_Free(i2c_regs_t *i2c_regs, int iCurrent_Bus_Master)
{
    uint8_t ucStatus = 0;
    uint8_t ucFlag = 0;
    uint32_t ulCount = 0;

    la9310_log_dbg("in WFBF,val of ibsr and ibcr is %x and %x" LOG_EOL, i2c_regs->ucI2C_Ibsr, i2c_regs->ucI2C_Ibcr);

    do
    {
        ucStatus = IN_8(&i2c_regs->ucI2C_Ibsr);

        if (iCurrent_Bus_Master == LA9310_IS_CURRENT_MASTER)
        {
            if (ucStatus & LA9310_I2C_SR_IBAL)
            {
                la9310_log_dbg(
                    "in WFBF,IBAL Lost ,val of ibsr anf ibcr is %x and %x" LOG_EOL, i2c_regs->ucI2C_Ibsr, i2c_regs->ucI2C_Ibcr);
                ucFlag = (LA9310_I2C_SR_IBIF | LA9310_I2C_SR_IBAL);
                prvClear_Status_Flags(i2c_regs, ucFlag);
            }
        }

        if (!(ucStatus & LA9310_I2C_SR_IBB_BUSY))
        {
            return 1;
        }

        vUDelay(LA9310_I2C_LOOP_DELAY_US);

    } while (++ulCount < LA9310_I2C_LOOP_COUNT);

    la9310_log_dbg("in WFBF,Bus not IDLE" LOG_EOL);
    return -I2C_NOT_IDLE;
}

static int prvWait_For_Status_Change(i2c_regs_t *i2c_regs, uint8_t ucState)
{
    uint8_t ucStatus = 0;
    uint32_t ulCount = 0;

    do
    {
        ucStatus = IN_8(&i2c_regs->ucI2C_Ibsr);

        if (ucStatus & LA9310_I2C_SR_IBAL)
        {
            prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF | LA9310_I2C_SR_IBAL);
            la9310_log_dbg("in WFSC,Arbitration lost with status" LOG_EOL);
            return -I2C_RESTART;
        }

        if ((ucStatus & ucState) == ucState)
        {
            return 1;
        }

        vUDelay(LA9310_I2C_LOOP_DELAY_US);

    } while (++ulCount < LA9310_I2C_LOOP_COUNT);

    la9310_log_dbg("in WFSC,I2C timeout with status" LOG_EOL);
    return -I2C_TIMEOUT;
}

#if NXP_ERRATUM_A010650
static void prvCheck_SDA_Low(i2c_regs_t *i2c_regs, i2c_pin_control_t *i2c_pin_control)
{
    uint32_t ulPMUXCR0 = 0;
    int i = 0, count = 640;
    volatile int j;

    count = (M4_CLOCK_IN_FROM_PLATFORM(g_la9310_current_platform_clk_hz) * 10) / (1000000 * 5);
    ulPMUXCR0 = IN_32(&i2c_pin_control->ulI2C_PMUXCR0);
    OUT_32(&i2c_pin_control->ulI2C_PMUXCR0, (IN_32(&i2c_pin_control->ulI2C_PMUXCR0) | LA9310_I2C_PIN_CONTROL_PMUXCR0_SCL_PIN));

    for (j = 0; j < count; j++)
    {
    }

    iGpioInit(2, output, false);
    /*Set SCL pin(i.e pin 2) in Output mode*/
    iGpioInit(2, output, true);

    /*Set SCL pin(i.e pin 2) as open drain*/
    for (i = 0; i < 9; i++)
    {
        iGpioSetData(2, 1);

        /*set SCL pin data high*/
        for (j = 0; j < count; j++)
        {
        }

        iGpioSetData(2, 0);

        /*set SCL pin data low*/
        for (j = 0; j < count; j++)
        {
        }
    }

    iGpioSetData(2, 1);

    for (j = 0; j < count; j++)
    {
    }

    OUT_8(&i2c_regs->ucI2C_Ibcr, (LA9310_I2C_CR_MENA | (IN_8(&i2c_regs->ucI2C_Ibcr) & 0x03)));

    /*enable I2C module*/
    for (j = 0; j < count; j++)
    {
    }

    OUT_8(&i2c_regs->ucI2C_Ibcr, (LA9310_I2C_CR_MDIS | (IN_8(&i2c_regs->ucI2C_Ibcr) & 0x03)));

    /*disable I2C module*/
    for (j = 0; j < count; j++)
    {
    }

    OUT_32(&i2c_pin_control->ulI2C_PMUXCR0, ulPMUXCR0);

    /*storing back
         *                           value*/
}
#endif /* if NXP_ERRATUM_A010650 */

static int prvTransmit_Byte(i2c_regs_t *i2c_regs, uint8_t ucByte)
{
    int ret = 0;
    uint8_t ucTemp = 0;

    /* Clear interrupt flag */
    prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF);
    OUT_8(&i2c_regs->ucI2C_Ibdr, ucByte);
    ret = prvWait_For_Status_Change(i2c_regs, LA9310_I2C_SR_IBIF | LA9310_I2C_SR_TCF);

    if (ret != 1)
    {
        return ret;
    }

    ucTemp = IN_8(&i2c_regs->ucI2C_Ibsr);

    if (ucTemp & LA9310_I2C_SR_NO_RXAK)
    {
        prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF);
        la9310_log_dbg("in TB,NO slave ACK" LOG_EOL);
        return -I2C_NOACK;
    }

    return 1;
}

static void prvStop_I2C_Cntrl(i2c_regs_t *i2c_regs)
{
    int ret = 0;
    uint8_t ucTemp = 0;

    ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
    ucTemp &= ~(LA9310_I2C_CR_MSSL | LA9310_I2C_CR_TXRX);

    la9310_log_dbg("in SIC ,val of ibsr and ibcr is %x and %x" LOG_EOL, i2c_regs->ucI2C_Ibsr, i2c_regs->ucI2C_Ibcr);
    OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);
    ret = prvWait_For_Bus_Free(i2c_regs, LA9310_IS_CURRENT_MASTER);

    if (ret != 1)
    {
        la9310_log_dbg("in SIC,STOP failed" LOG_EOL);
    }
}

static uint32_t prvWrite_Data(i2c_regs_t *i2c_regs, const uint8_t *psrc, uint32_t ulD_Len)
{
    int ret = 0;
    uint8_t ucTemp = 0;
    uint32_t i = 0;

    for (i = 0; i < ulD_Len; i++)
    {
        /* Clear interrupt flag */
        prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF);
        OUT_8(&i2c_regs->ucI2C_Ibdr, psrc[i]);
        ret = prvWait_For_Status_Change(i2c_regs, LA9310_I2C_SR_IBIF | LA9310_I2C_SR_TCF);

        if (ret != 1)
        {
            la9310_log_dbg("in WD, only %lu bytes wrote" LOG_EOL, i);
            return i;
        }

        ucTemp = IN_8(&i2c_regs->ucI2C_Ibsr);

        if (ucTemp & LA9310_I2C_SR_NO_RXAK)
        {
            prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF);
            la9310_log_dbg("in WD,No Ack from Slave,Thus only %lu bytes wrote" LOG_EOL, i);
            return i;
        }
    }

    return i;
}

static uint32_t prvRead_Data(i2c_regs_t *i2c_regs, uint8_t *pdes, uint32_t ulSize)
{
    uint8_t ucTemp = 0;
    uint32_t i = 0;
    int ret = 0;
    uint8_t ucFlag = 0;

    /* Prepare bus to Read data */
    ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
    ucTemp &= ~(LA9310_I2C_CR_TXRX | LA9310_I2C_CR_NOACK);

    if (ulSize == 1)
    {
        ucTemp |= LA9310_I2C_CR_NOACK;
    }

    OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);

    /* Clear interrupt flag */
    prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF);
    IN_8(&i2c_regs->ucI2C_Ibdr); /* Dummy read */

    for (i = 0; i < ulSize; i++)
    {
        ucFlag = LA9310_I2C_SR_IBIF | LA9310_I2C_SR_TCF;
        ret = prvWait_For_Status_Change(i2c_regs, ucFlag);

        if (ret != 1)
        {
            la9310_log_dbg("in RD,Only %lu bytes read" LOG_EOL, i);
            return i;
        }

        if (i == (ulSize - 1))
        {
            /* Send STOP to controller */
            prvStop_I2C_Cntrl(i2c_regs);
        }
        else if (i == (ulSize - 2))
        {
            ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
            ucTemp |= LA9310_I2C_CR_NOACK;
            OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);
        }

        /* Not really need to clear flag. Already cleared */
        prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF);
        pdes[i] = IN_8(&i2c_regs->ucI2C_Ibdr);
    }

    return i;
}

static int prvAttempt_Send_Addr(
    i2c_regs_t *i2c_regs, uint8_t ucDev_Addr, uint32_t ulDev_Offset, uint8_t ucDev_Offset_Len, uint8_t ucRead_Write)
{
    uint8_t ucTemp = 0;
    int ret = 0;
    uint8_t ucControl = 0;
    uint32_t ulCount = 0;

#if NXP_ERRATUM_A010650
    int j = 0;
    i2c_pin_control_t *i2c_pin_control;
    uint32_t ulval = PMUXCR_BASE_ADDR;

    i2c_pin_control = (i2c_pin_control_t *)ulval;
#endif
    ucControl = IN_8(&i2c_regs->ucI2C_Ibcr);
    la9310_log_dbg("in ASA,value of ibsr and ibcr is %x and %x " LOG_EOL, i2c_regs->ucI2C_Ibsr, ucControl);

    /* Enable I2C controller */
    if (ucControl & LA9310_I2C_CR_MDIS)
    {
        ucControl = ((ucControl | LA9310_I2C_CR_NOACK) & ~LA9310_I2C_CR_MDIS);
        OUT_8(&i2c_regs->ucI2C_Ibcr, ucControl);
    }

    do
    {
        if (!(IN_8(&i2c_regs->ucI2C_Ibcr) & LA9310_I2C_CR_MDIS))
        {
            break;
        }

        vUDelay(LA9310_I2C_LOOP_DELAY_US);

    } while (++ulCount < LA9310_I2C_LOOP_COUNT);

    if (IN_8(&i2c_regs->ucI2C_Ibcr) & LA9310_I2C_CR_MDIS)
    {
        la9310_log_dbg("in ASA,I2C No wakeup" LOG_EOL);
        return -I2C_NO_WAKEUP_READ;
    }

    /* This is to check whether the SLAVE addr is same as
     * the address in i2c_ibad register
     */
    if (IN_8(&i2c_regs->ucI2C_Ibad) == (uint8_t)(ucDev_Addr << 1))
    {
        la9310_log_dbg("in ASA,ibad and device address matches,ibad is %x" LOG_EOL, i2c_regs->ucI2C_Ibad);
        OUT_8(&i2c_regs->ucI2C_Ibad, (LA9310_I2C_RESERVED_ID << 1));
    }

    /* Clear All flags */
    prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBIF | LA9310_I2C_SR_IBAL);
    ret = prvWait_For_Bus_Free(i2c_regs, LA9310_ISNOT_CURRENT_MASTER);

    if (ret != 1)
    {
#if NXP_ERRATUM_A010650
        prvCheck_SDA_Low(i2c_regs, i2c_pin_control);
        OUT_8(&i2c_regs->ucI2C_Ibcr, (LA9310_I2C_CR_MENA | (IN_8(&i2c_regs->ucI2C_Ibcr) & 0x03)));

        for (j = 0; j < 10000; j++)
        {
        }

        if (IN_8(&i2c_regs->ucI2C_Ibcr) & LA9310_I2C_CR_MDIS)
        {
            la9310_log_dbg("in ASA,I2C No wakeup" LOG_EOL);
            return -I2C_NO_WAKEUP_READ;
        }

        prvClear_Status_Flags(i2c_regs, LA9310_I2C_SR_IBAL);
        ret = prvWait_For_Bus_Free(i2c_regs, LA9310_ISNOT_CURRENT_MASTER);
#endif /* if NXP_ERRATUM_A010650 */

        if (ret != 1)
        {
            return ret;
        }
    }

    /* Set MASTER mode */

    ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
    ucTemp |= LA9310_I2C_CR_MSSL;
    OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);
    la9310_log_dbg("in ASA,after master set ,val of ibsr ad ibcr is %x and %x" LOG_EOL, i2c_regs->ucI2C_Ibsr, i2c_regs->ucI2C_Ibcr);
    dmb();

    ret = prvWait_For_Status_Change(i2c_regs, LA9310_I2C_SR_IBB_BUSY);

    la9310_log_dbg("in ASA,after WFSC ,val of ibsr and ibcr is %x and %x" LOG_EOL, i2c_regs->ucI2C_Ibsr, i2c_regs->ucI2C_Ibcr);

    if (ret != 1)
    {
        la9310_log_dbg("in ASA,Bus not BUSY" LOG_EOL);
        return -I2C_NOT_BUSY;
    }

    /* Set transmit mode */
    ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
    ucTemp |= LA9310_I2C_CR_TXRX | LA9310_I2C_CR_NOACK;
    OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);

    /* Write Slave address */
    ulCount = 0;
    do
    {
        if ((ucRead_Write == 1) && (ucDev_Offset_Len == 0))
        {
            ret = prvTransmit_Byte(i2c_regs, (ucDev_Addr << 1) | 0x1);
        }
        else
        {
            ret = prvTransmit_Byte(i2c_regs, ucDev_Addr << 1);
        }

        if (ret == 1)
        {
            break;
        }
        else
        {
            ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
            ucTemp |= LA9310_I2C_CR_RSTA;
            OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);
        }

        vUDelay(LA9310_I2C_LOOP_DELAY_US);

    } while (++ulCount < LA9310_I2C_LOOP_COUNT);

    if (ret != 1)
    {
        if (ret == -I2C_NOACK)
        {
            la9310_log_dbg("in ASA,No slave ACK for SLAVE ID" LOG_EOL);
            return -I2C_NODEV;
        }
        else if (ret == -I2C_TIMEOUT)
        {
            return -I2C_SLAVE_ADDR_TIMEOUT;
        }
        else
        {
            return ret;
        }
    }

    /* Transmit source offset */
    while (ucDev_Offset_Len--)
    {
        ret = prvTransmit_Byte(i2c_regs, (ulDev_Offset >> (ucDev_Offset_Len * 8)) & 0xff);

        if (ret != 1)
        {
            if (ret == -I2C_TIMEOUT)
            {
                return -I2C_MEM_ADDR_TIMEOUT;
            }
            else
            {
                return ret;
            }
        }
    }

    return 1;
}

static int prvInit_Source_Addr(
    i2c_regs_t *i2c_regs, uint8_t ucDev_Addr, uint32_t ulDev_Offset, uint8_t ucDev_Offset_Len, uint8_t ucRead_Write)
{
    int ret = -I2C_TIMEOUT;
    int retry = 0;

    for (retry = 0; retry < 2; retry++)
    {
        ret = prvAttempt_Send_Addr(i2c_regs, ucDev_Addr, ulDev_Offset, ucDev_Offset_Len, ucRead_Write);

        if (ret == 1)
        {
            la9310_log_dbg("ISA,src_offset/alen init done" LOG_EOL);
            return 1;
        }

        prvStop_I2C_Cntrl(i2c_regs);

        if (ret == -I2C_NODEV)
        {
            return ret;
        }

        la9310_log_dbg("in ASA,Retry failed on iteration and value is %d" LOG_EOL, retry);

        /* Disabling Module
         * And waiting for it to be disabled
         */
        OUT_8(&i2c_regs->ucI2C_Ibcr, (LA9310_I2C_CR_MDIS | (IN_8(&i2c_regs->ucI2C_Ibcr) & 0x03)));
        la9310_log_dbg(
            "in ISA,after disabling ,val of ibsr and ibcr is %x and %x" LOG_EOL, i2c_regs->ucI2C_Ibsr, i2c_regs->ucI2C_Ibcr);
    }

    la9310_log_dbg("Failed to initialize transfer" LOG_EOL);
    return ret;
}

static int prvCheck_Offset(uint32_t ulDev_Offset, uint8_t ucDev_Offset_Len, uint32_t ulD_Len)
{
    int ovf_cond1, ovf_cond2, ovf_cond3;

    if (!((ucDev_Offset_Len == LA9310_I2C_DEV_OFFSET_LEN_0_BYTE) || (ucDev_Offset_Len == LA9310_I2C_DEV_OFFSET_LEN_1_BYTE) ||
            (ucDev_Offset_Len == LA9310_I2C_DEV_OFFSET_LEN_2_BYTE) || (ucDev_Offset_Len == LA9310_I2C_DEV_OFFSET_LEN_3_BYTE) ||
            (ucDev_Offset_Len == LA9310_I2C_DEV_OFFSET_LEN_4_BYTE)))
    {
        la9310_log_dbg("in CO,Invalid offset" LOG_EOL);
        return -I2C_INVALID_OFFSET;
    }

    switch (ucDev_Offset_Len)
    {
    case (LA9310_I2C_DEV_OFFSET_LEN_1_BYTE):
        ovf_cond1 = (ulDev_Offset > LA9310_I2C_MAX_SRC_OFFSET_1_BYTES);
        ovf_cond2 = ((ulDev_Offset + ulD_Len - 1) > LA9310_I2C_MAX_SRC_OFFSET_1_BYTES);
        ovf_cond3 = (ulD_Len > LA9310_I2C_MAX_READ_SIZE_1_BYTES);

        if (ovf_cond1 || ovf_cond2 || ovf_cond3)
        {
            la9310_log_dbg("in CO,Offset greater than 8-bit or invalid data length" LOG_EOL);
            return -I2C_INVALID_OFFSET;
        }

        break;

    case (LA9310_I2C_DEV_OFFSET_LEN_2_BYTE):
        ovf_cond1 = (ulDev_Offset > LA9310_I2C_MAX_SRC_OFFSET_2_BYTES);
        ovf_cond2 = ((ulDev_Offset + ulD_Len - 1) > LA9310_I2C_MAX_SRC_OFFSET_2_BYTES);
        ovf_cond3 = (ulD_Len > LA9310_I2C_MAX_READ_SIZE_2_BYTES);

        if (ovf_cond1 || ovf_cond2 || ovf_cond3)
        {
            la9310_log_dbg("in CO,Offset greater than 16-bit or invalid data length" LOG_EOL);
            return -I2C_INVALID_OFFSET;
        }

        break;

    case (LA9310_I2C_DEV_OFFSET_LEN_3_BYTE):
        ovf_cond1 = (ulDev_Offset > LA9310_I2C_MAX_SRC_OFFSET_3_BYTES);
        ovf_cond2 = ((ulDev_Offset + ulD_Len - 1) > LA9310_I2C_MAX_SRC_OFFSET_3_BYTES);
        ovf_cond3 = (ulD_Len > LA9310_I2C_MAX_READ_SIZE_3_BYTES);

        if (ovf_cond1 || ovf_cond2 || ovf_cond3)
        {
            la9310_log_dbg("in CO,Offset greater than 24-bit or invalid data length" LOG_EOL);
            return -I2C_INVALID_OFFSET;
        }

        break;

    case (LA9310_I2C_DEV_OFFSET_LEN_4_BYTE):
        ovf_cond1 = (ulDev_Offset > LA9310_I2C_MAX_SRC_OFFSET_4_BYTES);
        ovf_cond2 = ((ulDev_Offset + ulD_Len - 1) > LA9310_I2C_MAX_SRC_OFFSET_4_BYTES);
        ovf_cond3 = (ulD_Len > LA9310_I2C_MAX_READ_SIZE_4_BYTES);

        if (ovf_cond1 || ovf_cond2 || ovf_cond3)
        {
            la9310_log_dbg("in CO,Offset greater than 32-bit or invalid data length" LOG_EOL);
            return -I2C_INVALID_OFFSET;
        }

        break;

    default:
        la9310_log_dbg("in CO,valid offset" LOG_EOL);
    }

    return 1;
}

int iLa9310_I2C_Read(
    uint32_t ulI2C_Regs_P, uint8_t ucDev_Addr, uint32_t ulDev_Offset, uint8_t ucDev_Offset_Len, uint8_t *pdst, uint32_t ulD_Len)
{
    i2c_regs_t *i2c_regs = NULL;
    int ret = 0;
    uint8_t ucTemp = 0;
    uint32_t ulRet_Bytes = 0;

    ucDev_Addr += (ulDev_Offset >> 16) & 0x0F;
    ulDev_Offset = ulDev_Offset & 0xFFFF;

    i2c_regs = (i2c_regs_t *)ulI2C_Regs_P;
    ret = prvCheck_Offset(ulDev_Offset, ucDev_Offset_Len, ulD_Len);

    if (ret != 1)
    {
        return ret;
    }

    ret = prvInit_Source_Addr(i2c_regs, ucDev_Addr, ulDev_Offset, ucDev_Offset_Len, 1);

    if (ret != 1)
    {
        return ret;
    }

    /* Repeat START */
    if (ucDev_Offset_Len != 0)
    {
        ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
        ucTemp |= LA9310_I2C_CR_RSTA;
        OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);

        /* Set READ bit for read operation */
        ret = prvTransmit_Byte(i2c_regs, (ucDev_Addr << 1) | 0x1);

        if (ret != 1)
        {
            /* Send STOP to controller */
            prvStop_I2C_Cntrl(i2c_regs);
            return ret;
        }
    }

    ulRet_Bytes = prvRead_Data(i2c_regs, pdst, ulD_Len);

    if (ulRet_Bytes != ulD_Len)
    {
        la9310_log_dbg("in RIR,only %lu bytes read" LOG_EOL, ulRet_Bytes);
        prvStop_I2C_Cntrl(i2c_regs);
        return ulRet_Bytes;
    }

    prvStop_I2C_Cntrl(i2c_regs);
    la9310_log_dbg("in RIR,%lu bytes read successfully" LOG_EOL, ulD_Len);
    return ulRet_Bytes;
}

int iLa9310_I2C_Write(uint32_t ulI2C_Regs_P,
    uint8_t ucDev_Addr,
    uint32_t ulDev_Offset,
    uint8_t ucDev_Offset_Len,
    const uint8_t *psrc,
    uint32_t ulD_Len)
{
    i2c_regs_t *i2c_regs = NULL;
    int ret = 0;
    uint32_t ulRet_Bytes = 0;

    i2c_regs = (i2c_regs_t *)ulI2C_Regs_P;
    ret = prvCheck_Offset(ulDev_Offset, ucDev_Offset_Len, ulD_Len);

    if (ret != 1)
    {
        return ret;
    }

    ret = prvInit_Source_Addr(i2c_regs, ucDev_Addr, ulDev_Offset, ucDev_Offset_Len, 0);

    if (ret != 1)
    {
        return ret;
    }

    ulRet_Bytes = prvWrite_Data(i2c_regs, psrc, ulD_Len);

    if (ulRet_Bytes != ulD_Len)
    {
        la9310_log_dbg("in RIW,only %lu bytes transferred" LOG_EOL, ulRet_Bytes);
        prvStop_I2C_Cntrl(i2c_regs);
        return ulRet_Bytes;
    }

    prvStop_I2C_Cntrl(i2c_regs);
    la9310_log_dbg("in RIW,%lu bytes wrote successfully" LOG_EOL, ulD_Len);
    return ulRet_Bytes;
}

int iLa9310_I2C_WriteAckProbe(
    uint32_t ulI2C_Regs_P, uint8_t ucDev_Addr, uint32_t ulDev_Offset, uint8_t ucDev_Offset_Len, uint8_t ucData)
{
    i2c_regs_t *i2c_regs = (i2c_regs_t *)ulI2C_Regs_P;
    uint8_t ucTemp = 0;

    int ret = prvCheck_Offset(ulDev_Offset, ucDev_Offset_Len, 1);
    if (ret != 1)
    {
        return ret;
    }

    ret = prvInit_Source_Addr(i2c_regs, ucDev_Addr, ulDev_Offset, ucDev_Offset_Len, 0);
    if (ret != 1)
    {
        return ret;
    }

    ret = prvTransmit_Byte(i2c_regs, ucData);

    /* Repeated START before the STOP resets the slave's internal logic,
     * so the truncated write is not executed */
    ucTemp = IN_8(&i2c_regs->ucI2C_Ibcr);
    ucTemp |= LA9310_I2C_CR_RSTA;
    OUT_8(&i2c_regs->ucI2C_Ibcr, ucTemp);
    vUDelay(LA9310_I2C_PROBE_RESTART_DELAY_US);
    prvStop_I2C_Cntrl(i2c_regs);

    if (ret == -I2C_NOACK)
    {
        la9310_log_dbg("in WAP,data byte not acknowledged" LOG_EOL);
    }
    return ret;
}

int iLa9310_I2C_Disable(uint32_t ulI2C_Regs_P)
{
    i2c_regs_t *i2c_regs = NULL;

    i2c_regs = (i2c_regs_t *)ulI2C_Regs_P;
    OUT_8(&i2c_regs->ucI2C_Ibcr, (LA9310_I2C_CR_MDIS | (IN_8(&i2c_regs->ucI2C_Ibcr) & 0x03))); /* Stop I2C controller */
    la9310_log_dbg("in RID,I2C Module successfully  disabled" LOG_EOL);
    return 1;
}
