/* ============================================================================
 *
 * DTC-1200 Digital Transport Controller for Ampex MM-1200 Tape Machines
 *
 * Copyright (C) 2021-2024, RTZ Professional Audio, LLC
 * All Rights Reserved
 *
 * RTZ is registered trademark of RTZ Professional Audio, LLC
 *
 * ============================================================================
 *
 * Copyright (c) 2014, Texas Instruments Incorporated
 * All rights reserved.
 *
 * Redistribution and use in source and binary forms, with or without
 * modification, are permitted provided that the following conditions
 * are met:
 *
 * *  Redistributions of source code must retain the above copyright
 *    notice, this list of conditions and the following disclaimer.
 *
 * *  Redistributions in binary form must reproduce the above copyright
 *    notice, this list of conditions and the following disclaimer in the
 *    documentation and/or other materials provided with the distribution.
 *
 * *  Neither the name of Texas Instruments Incorporated nor the names of
 *    its contributors may be used to endorse or promote products derived
 *    from this software without specific prior written permission.
 *
 * THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
 * AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO,
 * THE IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR
 * PURPOSE ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT OWNER OR
 * CONTRIBUTORS BE LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL,
 * EXEMPLARY, OR CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO,
 * PROCUREMENT OF SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS;
 * OR BUSINESS INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY,
 * WHETHER IN CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR
 * OTHERWISE) ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE,
 * EVEN IF ADVISED OF THE POSSIBILITY OF SUCH DAMAGE.
 * ============================================================================ */

#include <xdc/std.h>
#include <xdc/cfg/global.h>
#include <xdc/runtime/System.h>
#include <xdc/runtime/Error.h>
#include <xdc/runtime/Gate.h>

/* BIOS Header files */
#include <ti/sysbios/BIOS.h>
#include <ti/sysbios/knl/Semaphore.h>
#include <ti/sysbios/knl/Event.h>
#include <ti/sysbios/knl/Mailbox.h>
#include <ti/sysbios/knl/Task.h>
#include <ti/sysbios/knl/Clock.h>
#include <ti/sysbios/knl/Queue.h>
//#include <ti/sysbios/hal/Timer.h>
#include <ti/sysbios/family/arm/m3/Hwi.h>

/* TI-RTOS Driver files */
#include <ti/drivers/GPIO.h>
#include <ti/drivers/SPI.h>
#include <ti/drivers/I2C.h>
#include <ti/drivers/UART.h>

/* Tivaware Driver files */
#include <driverlib/eeprom.h>
#include <driverlib/fpu.h>
#include <driverlib/rom.h>
#include <driverlib/rom_map.h>
#include <driverlib/adc.h>
#include <driverlib/can.h>
#include <driverlib/debug.h>
#include <driverlib/gpio.h>
#include <driverlib/pin_map.h>
#include <driverlib/ssi.h>
#include <driverlib/i2c.h>
#include <driverlib/qei.h>
#include <driverlib/interrupt.h>
#include <driverlib/pwm.h>
#include <driverlib/sysctl.h>
#include <driverlib/systick.h>
#include <driverlib/timer.h>
#include <driverlib/uart.h>

#include <inc/hw_ints.h>
#include <inc/hw_memmap.h>
#include <inc/hw_sysctl.h>
#include <inc/hw_types.h>
#include <inc/hw_ssi.h>
#include <inc/hw_i2c.h>
#include <inc/hw_timer.h>

/* Generic Includes */
#include <file.h>
#include <stdio.h>
#include <stdint.h>
#include <string.h>
#include <ctype.h>
#include <stdbool.h>

/* XDCtools Header files */
#include "Board.h"
#include "STC_SMPTE.h"
#include "STC_SMPTE_CTL.h"
#include "STC_SMPTE_Decoder.h"
#include "STC_SMPTE_Encoder.h"

/* Constants and Macros */

/* Global Data Items */
SYSCFG g_cfg;
uint32_t g_systemClock;

/* External Data Items */
extern SMPTETimecode g_timecode;
extern SMPTETimecode g_txTime;
extern volatile bool g_bPostInterrupts;
extern volatile bool g_encoderEnabled;

/* Static Function Prototypes */
static bool SMPTE_WriteReg(I2C_Handle handle, uint16_t regdata);
static bool SMPTE_ReadReg(I2C_Handle handle, uint16_t *result);

//*****************************************************************************
// Main Program Entry Point
//*****************************************************************************

Int main()
{
    Error_Block eb;
    Task_Params taskParams;

    /* Get the system clock frequency */
    g_systemClock = SysCtlClockGet();

    /* Enable the floating point hardware unit */
    FPUEnable();

    /* Initialize peripherals for our board hardware */
    Board_initGeneral();
    Board_initGPIO();
    Board_initSPI();
    Board_initI2C();

    /* Now start the main SPI slave task */
    Error_init(&eb);
    Task_Params_init(&taskParams);
    taskParams.stackSize = 2948;
    taskParams.priority  = 10;

    if (Task_create(ControlTask, &taskParams, &eb) == NULL) {
        System_abort("ControlTask!\n");
    }

    BIOS_start();    /* does not return */

    return 0;
}


/* SMPTE CONTROLLER I2C SLAVE REGISTERS
 *
 * All registers are 16-bits with the upper word containing the command
 * and flag bits. The lower 8-bits contains any associated data byte.
 *
 *   +---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
 *   | R | A | A | A | C | C | C | C | B | B | B | B | B | B | B | B |
 *   | W | 6 | 5 | 4 | 3 | 2 | 1 | 0 | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
 *   +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *     |   |       |   |           |   |                           |
 *     |   +---+---+   +-----+-----+   +-------------+-------------+
 *     |       |             |                       |
 *    R/W     RSVD          REG                  DATA/FLAGS
 *
 *
 * The SMPTE_REG_DATA command register returns an additional 32-bits
 * of time code data containing the HH:MM:SS:FF as follows.
 *
 *   +---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
 *   | D | D | D | D | D | D | D | D | D | D | D | D | D | D | D | D |
 *   |15 |14 |13 |12 |11 |10 | 9 | 8 | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
 *   +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *     |                           |   |                           |
 *     +-------------+-------------+   +-------------+-------------+
 *                   |                               |
 *                  SECS                           FRAME
 *
 *   +---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
 *   | D | D | D | D | D | D | D | D | D | D | D | D | D | D | D | D |
 *   |31 |30 |29 |28 |27 |26 |25 |24 |23 |22 |21 |20 |19 |18 |17 |16 |
 *   +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *     |                           |   |                           |
 *     +-------------+-------------+   +-------------+-------------+
 *                   |                               |
 *                 HOUR                             MINS
 */

//*****************************************************************************
// Read/Write a command to the SMPTE slave board
//*****************************************************************************

static bool SMPTE_WriteReg(I2C_Handle handle, uint16_t regdata)
{
    bool success;
    I2C_Transaction i2cTransaction;

    uint16_t txWord = regdata;
    uint16_t rxWord = 0;

    i2cTransaction.writeCount = 2;
    i2cTransaction.writeBuf   = &txWord;
    i2cTransaction.readCount  = 0;
    i2cTransaction.readBuf    = &rxWord;

    i2cTransaction.slaveAddress = SMPTE_I2C_WRITE;

    /* Initiate SPI transfer */
    success = I2C_transfer(handle, &i2cTransaction);

    return success;
}

static bool SMPTE_ReadReg(I2C_Handle handle, uint16_t *result)
{
    bool success;
    I2C_Transaction i2cTransaction;

    uint16_t txWord = 0;
    uint16_t rxWord = 0;

    i2cTransaction.writeCount = 0;
    i2cTransaction.writeBuf   = &txWord;
    i2cTransaction.readCount  = 2;
    i2cTransaction.readBuf    = &rxWord;

    i2cTransaction.slaveAddress = SMPTE_I2C_READ;

    /* Initiate SPI transfer */
    success = I2C_transfer(handle, &i2cTransaction);

    if (success)
        *result = rxWord;

    return success;
}

//*****************************************************************************
// This is the main I2C slave task that handles commands from the STC
// master to control and configure the encode and decode services.
//*****************************************************************************

Void ControlTask(UArg a0, UArg a1)
{
    bool success;
    uint8_t  cmd;
    uint16_t uRequest;
    uint16_t uReply;
    uint16_t uData;
    I2C_Handle handle;
    I2C_Params i2cParams;

    /* Read system parameters from EEPROM */
    SysConfig_Init(&g_cfg);
    //SysConfig_Read(&g_cfg);

    /* Open I2C0 bus from the STC to receive commands from
     * the STC to configure or control the SMPTE decoder.
     * It receives a 16-bit command and replies back with
     * a 16-bit response word.
     */
    I2C_Params_init(&i2cParams);
    i2cParams.transferCallbackFxn = NULL;
    i2cParams.transferMode        = I2C_MODE_BLOCKING;
    i2cParams.bitRate             = I2C_100kHz;

    if ((handle = I2C_open(Board_I2C, &i2cParams)) == NULL) {
        System_abort("Unable to open I2C port\n");
    }

    /* Initialize the encoder and decoder */
    SMPTE_initEncoder();
    SMPTE_initDecoder();

    /*
     * Enter the main SPI slave processing loop
     */

    for(;;)
    {
        uRequest = uReply = 0;

        /* Read the first 16-bits with the command and flag bits */

        success = SMPTE_ReadReg(handle, &uRequest);

        if (!success)
        {
            /* Loop if error reading SPI! */
            System_printf("SPI slave rx failed\n");
            continue;
        }

        /* Get the command portion bits from upper word */
        cmd = SMPTE_REG_GET(uRequest);

        /* The lower 8-bits contains any data/flags */
        uData = SMPTE_DATA_GET(uRequest);

        /*
         * Handle the register command from the master
         */

        switch(cmd)
        {
        case SMPTE_REG_REVID:
            /* ====================================================
             * SMPTE CARD REV/ID REGISTER (RO)
             * ====================================================
             */
            uReply = SMPTE_REVID;
            /* Just echo the word back for now */
            success = SMPTE_WriteReg(handle, uReply);
            break;

#if 0
        case SMPTE_REG_ENCCTL:
            /* ====================================================
             * SMPTE GENERATOR CONTROL REGISTER (RW)
             * ====================================================
             */
            if (uRequest & SMPTE_F_READ)
            {
                /* READ SMPTE GENERATOR CONTROL REGISTER */

                switch(g_cfg.frame_rate)
                {
                case 24:
                    uReply = SMPTE_CTL_FPS24;
                    break;
                case 25:
                    uReply = SMPTE_CTL_FPS25;
                    break;
                case 30:
                    uReply = (g_cfg.drop_frame) ? SMPTE_CTL_FPS30D : SMPTE_CTL_FPS30;
                    break;
                default:
                    uReply = 0;
                    break;
                }

                if (g_encoderEnabled)
                    uReply |= SMPTE_ENCCTL_ENABLE;

                /* Send the reply word back */
                transaction2.count = 1;
                transaction2.txBuf = (Ptr)&uReply;
                transaction2.rxBuf = (Ptr)&uDummy;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            else
            {
                /* WRITE SMPTE GENERATOR CONTROL REGISTER */

                /* Stop the generator if it's already running */
                SMPTE_Encoder_Stop();

                /* Determine the frame rate requested */
                switch(SMPTE_ENCCTL_FPS(uRequest))
                {
                case SMPTE_CTL_FPS24:
                    g_cfg.frame_rate = 24;
                    g_cfg.drop_frame = false;
                    break;
                case SMPTE_CTL_FPS25:
                    g_cfg.frame_rate = 25;
                    g_cfg.drop_frame = false;
                    break;
                case SMPTE_CTL_FPS30:
                    g_cfg.frame_rate = 30;
                    g_cfg.drop_frame = false;
                    break;
                case SMPTE_CTL_FPS30D:
                    g_cfg.frame_rate = 30;
                    g_cfg.drop_frame = true;
                    break;
                default:
                    g_cfg.frame_rate = 30;
                    g_cfg.drop_frame = true;
                    break;
                }

                /* Start the SMPTE generator if enable flag set */
                if (uRequest & SMPTE_ENCCTL_ENABLE)
                {
                    /* Reset frame counts on requested */
                    if (uRequest & SMPTE_ENCCTL_RESET)
                        SMPTE_Encoder_Reset();

                    SMPTE_Encoder_Start();
                }
            }
            break;

        case SMPTE_REG_DECCTL:

            /* ====================================================
             * SMPTE DECODER CONTROL REGISTER (RW)
             * ====================================================
             */

            if (uRequest & SMPTE_F_READ)
            {
                /* READ SMPTE DECODER CONTROL REGISTER */

                switch(g_cfg.frame_rate)
                {
                case 24:
                    uReply = SMPTE_CTL_FPS24;
                    break;
                case 25:
                    uReply = SMPTE_CTL_FPS25;
                    break;
                case 30:
                    uReply = (g_cfg.drop_frame) ? SMPTE_CTL_FPS30D : SMPTE_CTL_FPS30;
                    break;
                default:
                    uReply = 0;
                    break;
                }

                if (SMPTE_HW_isRunning())
                    uReply |= SMPTE_DECCTL_ENABLE;

                if (g_bPostInterrupts)
                    uReply |= SMPTE_DECCTL_INT;

                /* Send the reply word back */
                transaction2.count = 1;
                transaction2.txBuf = (Ptr)&uReply;
                transaction2.rxBuf = (Ptr)&uDummy;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            else
            {
                /* WRITE SMPTE DECODER CONTROL REGISTER */

                /* Stop the generator if it's already running */
                SMPTE_Decoder_Stop();

                /* Determine the frame rate requested */
                switch(SMPTE_DECCTL_FPS(uRequest))
                {
                case SMPTE_CTL_FPS24:
                    g_cfg.frame_rate = 24;
                    g_cfg.drop_frame = false;
                    break;
                case SMPTE_CTL_FPS25:
                    g_cfg.frame_rate = 25;
                    g_cfg.drop_frame = false;
                    break;
                case SMPTE_CTL_FPS30:
                    g_cfg.frame_rate = 30;
                    g_cfg.drop_frame = false;
                    break;
                case SMPTE_CTL_FPS30D:
                    g_cfg.frame_rate = 30;
                    g_cfg.drop_frame = true;
                    break;
                default:
                    g_cfg.frame_rate = 30;
                    g_cfg.drop_frame = true;
                    break;
                }

                /* Start the SMPTE decoder if enable flag set */
                if (uRequest & SMPTE_DECCTL_ENABLE)
                {
                    /* Reset frame counts if requested */
                    if (uRequest & SMPTE_DECCTL_RESET)
                        SMPTE_Decoder_Reset();

                    /* Restart the decoder */
                    SMPTE_Decoder_Start();
                }

                /* Interrupt on SMPTE packet receive */
                if (uRequest & SMPTE_DECCTL_INT)
                    g_bPostInterrupts = true;
            }
            break;

        case SMPTE_REG_STAT:

            /* ====================================================
             * SMPTE STATUS REGISTER (RO)
             * ====================================================
             */

            /* Release the active low interrupt line */
            GPIO_write(Board_SMPTE_INT_N, PIN_HIGH);

            if (uRequest & SMPTE_F_READ)
            {
                if (SMPTE_HW_isRunning())
                    uReply |= SMPTE_DECCTL_ENABLE;

                if (g_bPostInterrupts)
                    uReply |= SMPTE_DECCTL_INT;

                /* Send the reply word back */
                transaction2.count = 1;
                transaction2.txBuf = (Ptr)&uReply;
                transaction2.rxBuf = (Ptr)&uDummy;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            break;

        case SMPTE_REG_DATA:

            /* ====================================================
             * SMPTE INT DATA REGISTER (RO)
             * ====================================================
             */

            /* Release the active low interrupt line */
            GPIO_write(Board_SMPTE_INT_N, PIN_HIGH);

            if (uRequest & SMPTE_F_READ)
            {
                if (g_bPostInterrupts)
                    uReply |= SMPTE_DECCTL_INT;

                key = GateMutex_enter(gateMutex0);

                uiData[0] = uReply;
                uiData[1] = (((uint16_t)g_timecode.secs  << 8) | ((uint16_t)g_timecode.frame & 0xFF));
                uiData[2] = (((uint16_t)g_timecode.hours << 8) | ((uint16_t)g_timecode.mins  & 0xFF));

                GateMutex_leave(gateMutex0, key);

                /* Send the 48-bit reply word back */
                transaction2.count = 3;
                transaction2.txBuf = (Ptr)&uiData;
                transaction2.rxBuf = (Ptr)&uiReply;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            break;

        case SMPTE_REG_HOUR:

            /* ====================================================
             * SMPTE (HOUR) REGISTER (0-23)
             * ====================================================
             */

            if (uRequest & SMPTE_F_READ)
            {
                uReply = (uint16_t)g_txTime.hours;

                /* Send the reply word back */
                transaction2.count = 1;
                transaction2.txBuf = (Ptr)&uReply;
                transaction2.rxBuf = (Ptr)&uDummy;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            else
            {
                if (uData < 24)
                {
                    g_txTime.hours = (uint8_t)uData;
                }
            }
            break;

        case SMPTE_REG_MINS:

            /* ====================================================
             * SMPTE (MINS) REGISTER (0-59)
             * ====================================================
             */

            if (uRequest & SMPTE_F_READ)
            {
                uReply = (uint16_t)g_txTime.mins;

                /* Send the reply word back */
                transaction2.count = 1;
                transaction2.txBuf = (Ptr)&uReply;
                transaction2.rxBuf = (Ptr)&uDummy;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            else
            {
                if (uData < 60)
                {
                    g_txTime.mins = (uint8_t)uData;
                }
            }
            break;

        case SMPTE_REG_SECS:

            /* ====================================================
             * SMPTE (SECS) REGISTER (0-59)
             * ====================================================
             */

            if (uRequest & SMPTE_F_READ)
            {
                uReply = (uint16_t)g_txTime.secs;

                /* Send the reply word back */
                transaction2.count = 1;
                transaction2.txBuf = (Ptr)&uReply;
                transaction2.rxBuf = (Ptr)&uDummy;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            else
            {
                if (uData < 60)
                {
                    g_txTime.secs = (uint8_t)uData;
                }
            }
            break;

        case SMPTE_REG_FRAME:

            /* ====================================================
             * SMPTE (FRAME) NUMBER REGISTER (0-29)
             * ====================================================
             */

            if (uRequest & SMPTE_F_READ)
            {
                uReply = (uint16_t)g_txTime.frame;

                /* Send the reply word back */
                transaction2.count = 1;
                transaction2.txBuf = (Ptr)&uReply;
                transaction2.rxBuf = (Ptr)&uDummy;

                /* Send the SPI transaction */
                success = SPI_transferSync(hSlave, &transaction2);
            }
            else
            {
                if (uData < 30)
                {
                    g_txTime.frame = (uint8_t)uData;
                }
            }
            break;
#endif

        default:
            /* Just echo back any unknown word */
            success = SMPTE_WriteReg(handle, uData);
            break;
        }
    }
}

//*****************************************************************************
// Set default runtime values
//*****************************************************************************

void SysConfig_Init(SYSCFG* p)
{
    /* zero out config structure */
    memset(p, 0, sizeof(SYSCFG));

    /* set default parameters */
    p->version    = MAKEREV(FIRMWARE_VER, FIRMWARE_REV);
    p->build      = FIRMWARE_BUILD;
    p->debug      = 0;
    p->sysflags   = 0;
    p->frame_rate = 30;
    p->drop_frame = false;

    strcpy(p->timezone, "+0100");
}

//*****************************************************************************
// Write system parameters from our global settings buffer to EEPROM.
//
// Returns:  0 = Sucess
//          -1 = Error writing EEPROM data
//*****************************************************************************

int32_t SysConfig_Write(SYSCFG* sp)
{
    int32_t rc = 0;

    sp->version = MAKEREV(FIRMWARE_VER, FIRMWARE_REV);
    sp->build   = FIRMWARE_BUILD;
    sp->magic   = MAGIC;

    rc = EEPROMProgram((uint32_t *)sp, 0, sizeof(SYSCFG));

    System_printf("Writing System Parameters (size=%d)\n", sizeof(SYSCFG));
    System_flush();

    return rc;
 }

//*****************************************************************************
// Read system parameters into our global settings buffer from EEPROM.
//
// Returns:  0 = Success
//          -1 = Error reading flash
//
//*****************************************************************************

int32_t SysConfig_Read(SYSCFG* sp)
{
    SysConfig_Init(sp);

    EEPROMRead((uint32_t *)sp, 0, sizeof(SYSCFG));

    if (sp->magic != MAGIC)
    {
        System_printf("ERROR Reading System Parameters - Resetting Defaults...\n");
        System_flush();
        SysConfig_Init(sp);
        SysConfig_Write(sp);
        return -1;
    }

    if (sp->version != MAKEREV(FIRMWARE_VER, FIRMWARE_REV))
    {
        System_printf("WARNING New Firmware Version - Resetting Defaults...\n");
        System_flush();
        SysConfig_Init(sp);
        SysConfig_Write(sp);
        return -1;
    }

    if (sp->build < FIRMWARE_MIN_BUILD)
    {
        System_printf("WARNING New Firmware BUILD - Resetting Defaults...\n");
        System_flush();
        SysConfig_Init(sp);
        SysConfig_Write(sp);
        return -1;
    }

    System_printf("System Parameters Loaded (size=%d)\n", sizeof(SYSCFG));
    System_flush();

    return 0;
}

/* End-Of-File */
