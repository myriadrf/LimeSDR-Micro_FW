/* SPDX-License-Identifier: BSD-3-Clause */

/*
 * Copyright 2019-2021 NXP
 *
 */

#include "fsl_dspi.h"
#include "la9310_log.h"
#include "io.h"

#include "cm4/config.h"
#include "la9310_error_codes.h"

#include <limits.h>

// clang-format off
static const uint32_t lPbrTbl[ 4 ] = { 2, 3, 5, 7 };
static const uint32_t lBrTbl[ 16 ] =
{
    2,    4,    6,     8,
    16,   32,   64,    128,
    256,  512,  1024,  2048,
    4096, 8192, 16384, 32768
};
// clang-format on

int32_t lDspiHzToBaud(uint32_t *lpbr, uint32_t *lbr, uint32_t ulSpeedHz, uint32_t ulBusClk)
{
    int lMinScale = INT_MAX;
    int lScaleNeeded = ulBusClk / ulSpeedHz;

    if (ulBusClk % ulSpeedHz)
    {
        lScaleNeeded++;
    }

    for (uint32_t i = 0; i < ARRAY_SIZE(lBrTbl); i++)
    {
        for (uint32_t j = 0; j < ARRAY_SIZE(lPbrTbl); j++)
        {
            int lScale = lBrTbl[i] * lPbrTbl[j];

            if (lScale >= lScaleNeeded)
            {
                if (lScale < lMinScale)
                {
                    lMinScale = lScale;
                    *lbr = i;
                    *lpbr = j;
                }

                break;
            }
        }
    }

    if (lMinScale == INT_MAX)
    {
        la9310_log_err(
            "Valid baud rate not found, speed_hz %lu, clkrate %lu, we use the max prescaler value." LOG_EOL, ulSpeedHz, ulBusClk);
        *lpbr = ARRAY_SIZE(lPbrTbl) - 1;
        *lbr = ARRAY_SIZE(lBrTbl) - 1;
        return DSPI_CLKSET_ERROR;
    }

    return 0;
}

uint32_t ulDspiCtarClkSet(la9310_dspi_t *xDspiHandle, uint32_t ulCtar, uint32_t ulspi_input_clk_frequency, uint32_t ulSpeed)
{
    int32_t lret;
    uint32_t lBesti, lBestj;
    uint32_t ulBusSetup, ulBusClk;

    ulBusClk = ulspi_input_clk_frequency;
    la9310_log_info("DSPI CTAR%lu Clock Set: Expected speed:%lu  Bus clock:%lu " LOG_EOL, ulCtar, ulSpeed, ulBusClk);
    ulBusSetup = in_dspile32(&xDspiHandle->DspiRegs->ulCtar[ulCtar]);
    ulBusSetup = ulBusSetup & ~DSPI_CTAR_SCK_MASK;
    lret = lDspiHzToBaud(&lBesti, &lBestj, ulSpeed, ulBusClk);

    if (lret)
    {
        ulSpeed = DSPI_DEFAULT_FREQUENCY;
        la9310_log_err("DSPI :setting failed,setting default " LOG_EOL);
        lret = lDspiHzToBaud(&lBesti, &lBestj, ulSpeed, ulBusClk);
    }

    ulBusSetup |= (DSPI_CTAR_PBR(lBesti) | DSPI_CTAR_BR(lBestj));
    out_le32(&xDspiHandle->DspiRegs->ulCtar[ulCtar], ulBusSetup);
    // DBR is cleared, so SCK = input clock / (PBR * BR)
    return ulBusClk / (lPbrTbl[lBesti] * lBrTbl[lBestj]);
}

void vDspiClkSet(la9310_dspi_t *xDspiHandle, uint32_t ulspi_input_clk_frequency, uint32_t ulSpeed)
{
    xDspiHandle->ulBusClk = ulDspiCtarClkSet(xDspiHandle, 0, ulspi_input_clk_frequency, ulSpeed);
}

void vDspiCtarConfig(la9310_dspi_t *xDspiHandle, uint32_t ulCtar, uint32_t ulCtarVal, uint32_t ulCtarXVal)
{
    struct DspiReg *pxReg = xDspiHandle->DspiRegs;
    const uint32_t ulMcrVal = in_dspile32(&pxReg->ulMcr);

    if (ulCtar >= ARRAY_SIZE(pxReg->ulCtarX))
    {
        return;
    }

    out_le32(&pxReg->ulMcr, ulMcrVal | DSPI_MCR_HALT);
    const uint32_t ulSck = in_dspile32(&pxReg->ulCtar[ulCtar]) & DSPI_CTAR_SCK_MASK;
    out_le32(&pxReg->ulCtar[ulCtar], (ulCtarVal & ~DSPI_CTAR_SCK_MASK) | ulSck);
    out_le32(&pxReg->ulCtarX[ulCtar], ulCtarXVal);
    out_le32(&pxReg->ulMcr, ulMcrVal);
}

void vDspiSetSamplePoint(la9310_dspi_t *xDspiHandle, bool bModifiedFormat, uint32_t ulSamplePoint)
{
    uint32_t ulMcrVal = in_dspile32(&xDspiHandle->DspiRegs->ulMcr);
    const bool bRunning = !(ulMcrVal & DSPI_MCR_HALT);

    // MTFE and SMPL_PT may only change while the module is halted
    if (bRunning)
    {
        out_le32(&xDspiHandle->DspiRegs->ulMcr, ulMcrVal | DSPI_MCR_HALT);
    }

    ulMcrVal &= ~(DSPI_MCR_MTFE | DSPI_MCR_SMPL_PT(0x3) | DSPI_MCR_HALT);
    if (bModifiedFormat)
    {
        ulMcrVal |= DSPI_MCR_MTFE | DSPI_MCR_SMPL_PT(ulSamplePoint);
    }
    if (!bRunning)
    {
        ulMcrVal |= DSPI_MCR_HALT;
    }
    out_le32(&xDspiHandle->DspiRegs->ulMcr, ulMcrVal);
}

static void vWaitFifo(la9310_dspi_t *xDspiHandle)
{
    uint32_t ulSrVal;

    while (1)
    {
        ulSrVal = in_dspile32(&xDspiHandle->DspiRegs->ulSr);

        if (ulSrVal & DSPI_SR_TCF)
        {
            out_le32(&xDspiHandle->DspiRegs->ulSr, ulSrVal | DSPI_SR_TCF);
            break;
        }
    }
}

static void vDspiHalt(la9310_dspi_t *xDspiHandle, uint8_t ucHalt)
{
    uint32_t ulMcrVal;

    ulMcrVal = in_dspile32(&xDspiHandle->DspiRegs->ulMcr);

    if (ucHalt)
    {
        ulMcrVal |= DSPI_MCR_HALT;
    }
    else
    {
        ulMcrVal &= (uint32_t)(~DSPI_MCR_HALT);
    }

    out_le32(&xDspiHandle->DspiRegs->ulMcr, ulMcrVal);
}

static void vDspiFslClearFifo(la9310_dspi_t *xDspiHandle)
{
    uint32_t ulMcrVal;

    vDspiHalt(xDspiHandle, 1);
    ulMcrVal = in_dspile32(&xDspiHandle->DspiRegs->ulMcr);
    /* flush RX and TX FIFO */
    ulMcrVal |= (DSPI_MCR_CTXF | DSPI_MCR_CRXF);
    out_le32(&xDspiHandle->DspiRegs->ulMcr, ulMcrVal);
    vDspiHalt(xDspiHandle, 0);
}

static int8_t lDspiClaimBus(la9310_dspi_t *xDspiHandle)
{
    uint32_t ulSrVal, retry = 10;
    int8_t ret = -1;

    vDspiFslClearFifo(xDspiHandle);

    la9310_log_dbg("MCR\t%x" LOG_EOL, in_le32(&xDspiHandle->DspiRegs->ulMcr));
    la9310_log_dbg("TCR\t%x" LOG_EOL, in_le32(&xDspiHandle->DspiRegs->ulTcr));
    la9310_log_dbg("CTAR0\t%x" LOG_EOL, in_le32(&xDspiHandle->DspiRegs->ulCtar[0]));
    la9310_log_dbg("SR\t%x" LOG_EOL, in_le32(&xDspiHandle->DspiRegs->ulSr));
    la9310_log_dbg("RSER\t%x" LOG_EOL, in_le32(&xDspiHandle->DspiRegs->ulIrsr));
    la9310_log_dbg("CTARE0\t%x" LOG_EOL, in_le32(&xDspiHandle->DspiRegs->ulCtarX[0]));

    /*Check module TX and RX status */
    while (retry)
    {
        ulSrVal = in_dspile32(&xDspiHandle->DspiRegs->ulSr);

        if ((ulSrVal & DSPI_SR_TXRXS) == DSPI_SR_TXRXS)
        {
            ret = 0;
            break;
        }

        retry--;
        la9310_log_err(" DSPI not ready SR(%lx)" LOG_EOL, ulSrVal);
    }

    return ret;
}

int32_t lDspiPush(la9310_dspi_t *pxDspiHandle, DspiChipSel_t eChipSelect, DspiOps_t eOps, uint8_t *pucData, uint32_t ulLen)
{
    struct DspiReg *pxReg = pxDspiHandle->DspiRegs;
    uint32_t ulCmdData, count;

    if (ulLen & 0x3)
    {
        return DSPI_INCORRECT_LEN;
    }

    if (DSPI_SR_TXCTR(in_dspile32(&pxReg->ulSr)) >= DSPI_TX_FIFO_SIZE - 1)
    {
        return DSPI_TXFIFO_FULL;
    }

    /* Send data in chunk of 4 bytes */
    for (count = 0; count < ulLen / 4; count += 1)
    {
        /* Select chip select */
        ulCmdData = DSPI_TFR_CS(eChipSelect);
        ulCmdData = ulCmdData | (((uint32_t)(*(pucData + 2))) << 8) | ((uint32_t)(*(pucData + 3)));
        out_le32(&pxReg->ulTfr, ulCmdData);

        ulCmdData = DSPI_TFR_CS(eChipSelect);
        ulCmdData = ulCmdData | (((uint32_t)(*pucData)) << 8) | ((uint32_t)(*(pucData + 1)));

        /* last chunk of this transfer */
        if (count == ((ulLen / 4) - 1))
        {
            ulCmdData |= DSPI_TFR_EOQ;
        }

        out_le32(&pxReg->ulTfr, ulCmdData);
        pucData += 4;

        /* Wait for completion */
        vWaitFifo(pxDspiHandle);

        /* Clear Tx FIFO */
        ulCmdData = in_le32(&pxReg->ulMcr);
        out_le32(&pxReg->ulMcr, ulCmdData | DSPI_MCR_CTXF);

        /* Clearing the Rx fifo after Write */
        if (DSPI_DEV_WRITE == eOps)
        {
            ulCmdData = in_le32(&pxReg->ulMcr);
            out_le32(&pxReg->ulMcr, ulCmdData | DSPI_MCR_CRXF);
        }
    }

    return DSPI_WRITE_SUCCESS;
}

int32_t lDspiPop(la9310_dspi_t *pxDspiHandle, uint8_t *pucData, uint32_t ulLen)
{
    uint32_t ulRegData;
    uint8_t ucAvailData, count;

    ulRegData = in_dspile32(&pxDspiHandle->DspiRegs->ulSr);

    if (ulRegData & DSPI_SR_SPEF)
    {
        out_le32(&pxDspiHandle->DspiRegs->ulSr, DSPI_SR_SPEF | ulRegData);
        return DSPI_ERROR_PARITY;
    }

    if (ulRegData & DSPI_SR_RFOF)
    {
        out_le32(&pxDspiHandle->DspiRegs->ulSr, DSPI_SR_RFOF | ulRegData);
        return DSPI_ERR_RX_OVERFLOW;
    }

    if (0 != (ulLen % 4))
    {
        return DSPI_INCORRECT_LEN;
    }

    ucAvailData = (((ulRegData & DSPI_SR_COUNT_RX) >> 4) * 4);

    if (ucAvailData < ulLen)
    {
        return DSPI_NOT_ENOUGH_DATA;
    }

    for (count = 0; count < ulLen / 4; count += 1)
    {
        ulRegData = in_dspile32(&pxDspiHandle->DspiRegs->ulRfr);

        *(pucData + count) = ((ulRegData >> 24) & 0xFF);
        *(pucData + count + 1) = ((ulRegData >> 16) & 0xFF);
        *(pucData + count + 2) = ((ulRegData >> 8) & 0xFF);
        *(pucData + count + 3) = ((ulRegData) & 0xFF);
    }

    return DSPI_READ_SUCCESS;
}

int DspiInit(la9310_dspi_t *dspi, uint8_t ucCsMask, uint32_t ulspi_input_clk_frequency, uint32_t ulClk)
{
    uint32_t ulMcrCfgVal;
    uint32_t ulCtarCfgVal;
    uint32_t ulSrCfgVal;
    uint32_t ulIrsrCfgVal;
    uint32_t ulCtarXVal;

    if (dspi == NULL)
        return FAILURE;

    dspi->DspiRegs = (struct DspiReg *)(DSPI_REG_BASE_ADDRESS + ((0) * DSPI_REG_BASE_OFFSET));
    dspi->ucCsMask = ucCsMask;

    /* frame data length in bits, default 16 bits */
    /* default: all CS signals inactive state is high */
    ulMcrCfgVal = (DSPI_MCR_MSTR | DSPI_MCR_PCSIS(ucCsMask) | DSPI_MCR_CTXF | DSPI_MCR_CRXF | DSPI_MCR_XSPI | DSPI_MCR_DTXF |
                   DSPI_MCR_DRXF | DSPI_MCR_HALT);
    ulCtarCfgVal = (uint32_t)DSPI_CTAR_TRSZ(0xf);
    ulCtarXVal = DSPI_CTAR_X_TRSZ | DSPI_CTAR_X_DTCP(0x1);
    ulSrCfgVal =
        (DSPI_SR_TCF | DSPI_SR_EOQF | DSPI_SR_TFFF | DSPI_SR_RFOF | DSPI_SR_RFDF | DSPI_SR_TFIWF | DSPI_SR_SPEF | DSPI_SR_CTCF);
    ulIrsrCfgVal = DSPI_IRSR_DISABLE;

    out_le32(&dspi->DspiRegs->ulMcr, ulMcrCfgVal);
    out_le32(&dspi->DspiRegs->ulCtar[0], ulCtarCfgVal);
    out_le32(&dspi->DspiRegs->ulCtarX[0], ulCtarXVal);
    out_le32(&dspi->DspiRegs->ulSr, ulSrCfgVal);
    out_le32(&dspi->DspiRegs->ulIrsr, ulIrsrCfgVal);

    /* Enabling the Tx and RxFifo */
    ulMcrCfgVal = (ulMcrCfgVal & DSPI_MCR_TXRX_ENABLE);
    out_le32(&dspi->DspiRegs->ulMcr, ulMcrCfgVal);

    /*Setting Default frequency 8MHz*/
    vDspiClkSet(dspi, ulspi_input_clk_frequency, ulClk);

    /* remove DSPI halt */
    vDspiHalt(dspi, 0);

    if (lDspiClaimBus(dspi) < 0)
        return FAILURE;

    return SUCCESS;
}
