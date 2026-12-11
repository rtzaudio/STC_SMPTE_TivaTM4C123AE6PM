/* ============================================================================
 *
 * SMPTE Encoder/Decoder for Ampex MM-1200 using the STC-1200 controller
 *
 * Copyright (C) 2021-2026, RTZ Professional Audio, LLC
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
#include <ti/sysbios/hal/Hwi.h>
#include <ti/sysbios/knl/Mailbox.h>
#include <ti/sysbios/knl/Task.h>
//#include <ti/sysbios/family/arm/m3/Hwi.h>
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
/* Tivaware Driver files */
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
/* Application Headers */
#include "Board.h"
#include "STC_SMPTE.h"
#include "STC_SMPTE_CTL.h"
#include "STC_SMPTE_Decoder.h"
#include "STC_SMPTE_Encoder.h"

/* Constants and Macros */
#define MAILBOX_DEPTH   8

/* Global Data Items */
SYSCFG g_cfg;
uint32_t g_systemClock;

static Mailbox_Handle   cmdMailbox;

/* Shared 16-bit response value read by the ISR during master read-back */
static volatile uint16_t g_txResponse = 0x0000;

/* External Data Items */
extern SMPTETimecode g_timecode;
extern SMPTETimecode g_txTime;
extern volatile bool g_bPostInterrupts;
extern volatile bool g_encoderEnabled;

/* Static Function Prototypes */
static void initI2C0Slave(void);
static void i2c0SlaveISR(UArg arg);
static Void I2CSlaveTask(UArg a0, UArg a1);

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

    /* Initialize GPIO states */
    GPIO_write(Board_SMPTE_INT_N, PIN_HIGH);
    GPIO_write(Board_BUSY_N, PIN_HIGH);

    /* Set the relay off by default */
    GPIO_write(Board_RELAY, Board_RELAY_OFF);

    /* Set output status siganl pins */
    GPIO_write(Board_CHANGE, PIN_LOW);
    GPIO_write(Board_DIRECTION, PIN_LOW);
    GPIO_write(Board_SLOWCODE, PIN_LOW);

    /* Set SMPTE data output pin low */
    GPIO_write(Board_SMPTE_OUT, PIN_LOW);

    /* LEDs off initally at startup up */
    GPIO_write(Board_LED_RXD, Board_LED_OFF);
    GPIO_write(Board_LED_TXD, Board_LED_OFF);

    /* Initialize configuration defaults */
    SysConfig_Init(&g_cfg);

    /* Now start the main I2C slave task. Note TI-RTOS does not support
     * slave mode in their I2C driver. So, we handle it via low level
     * I2C interrupts to create our own slave receiver.
     */
    Error_init(&eb);
    Task_Params_init(&taskParams);
    taskParams.stackSize = 2948;
    taskParams.priority  = 10;

    if (Task_create(I2CSlaveTask, &taskParams, &eb) == NULL) {
        System_abort("I2CSlaveTask!\n");
    }

    BIOS_start();    /* does not return */

    return 0;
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

/* ============================================================================
 * I2C Slave Initialization - Note the TI-RTOS I2C driver only supports
 * master mode operation. Here's were handling the I2C interrupts directly
 * to support slave mode operation. Every I2C command is a 16-bit command
 * word followed by a 16-bit return status or data word.
 *
 * SMPTE I2C CONTROL REGISTER COMMANDS
 *
 * All I2C control registers are 16-bits with the lower nibble of the upper
 * word containing the register number. The lower 8-bits contains any data
 * or flags. All commands respond back with a 16-bit word in the same basic
 * format with the lower word DATA/FLAGS containing any return data.
 *
 *   +---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
 *   | A | A | A | A | C | C | C | C | B | B | B | B | B | B | B | B |
 *   | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
 *   +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *     |   !       |   |           |   |                           |
 *     |   +---+---+   +-----+-----+   +-------------+-------------+
 *     |       |             |                       |
 *    R/W     RSVD          REG                  DATA/FLAGS
 * ============================================================================ */

void initI2C0Slave(void)
{
    Error_Block eb;
    Error_init(&eb);

    /* Mailbox configured for 16-bit commands */
    cmdMailbox = Mailbox_create(sizeof(uint16_t), MAILBOX_DEPTH, NULL, &eb);

    SysCtlPeripheralEnable(SYSCTL_PERIPH_I2C0);
    SysCtlPeripheralEnable(SYSCTL_PERIPH_GPIOB);
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_I2C0));
    while (!SysCtlPeripheralReady(SYSCTL_PERIPH_GPIOB));

    GPIOPinConfigure(GPIO_PB2_I2C0SCL);
    GPIOPinConfigure(GPIO_PB3_I2C0SDA);
    GPIOPinTypeI2CSCL(GPIO_PORTB_BASE, GPIO_PIN_2);
    GPIOPinTypeI2C(GPIO_PORTB_BASE, GPIO_PIN_3);

    I2CSlaveInit(I2C0_BASE, SMPTE_I2C_ADDR);
    I2CSlaveIntClearEx(I2C0_BASE, I2C_SLAVE_INT_DATA | I2C_SLAVE_INT_START | I2C_SLAVE_INT_STOP);
    I2CSlaveIntEnableEx(I2C0_BASE, I2C_SLAVE_INT_DATA | I2C_SLAVE_INT_START | I2C_SLAVE_INT_STOP);

    Hwi_Params hwiParams;
    Hwi_Params_init(&hwiParams);
    Hwi_create(INT_I2C0, i2c0SlaveISR, &hwiParams, &eb);
}

//*****************************************************************************
// ISR: Handles 16-bit command writes and 16-bit response reads
//*****************************************************************************

void i2c0SlaveISR(UArg arg)
{
    static uint8_t rxIdx = 0;
    static uint8_t txIdx = 0;
    static uint16_t rxCmd = 0;
    static uint16_t latchedResp = 0;

    uint32_t intStatus = I2CSlaveIntStatusEx(I2C0_BASE, true);

    I2CSlaveIntClearEx(I2C0_BASE, intStatus);

    /* Reset byte indices on START or Repeated START */
    if (intStatus & I2C_SLAVE_INT_START)
    {
        rxIdx = 0;
        txIdx = 0;
        rxCmd = 0;
    }

    if (intStatus & I2C_SLAVE_INT_DATA)
    {
        uint32_t status = I2CSlaveStatus(I2C0_BASE);

        /* 1. Master Writing 16-Bit Command to Slave (RREQ) */
        if (status & I2C_SLAVE_ACT_RREQ)
        {
            uint8_t byte = (uint8_t)I2CSlaveDataGet(I2C0_BASE);

            if (rxIdx == 0)
            {
                //rxCmd = ((uint16_t)byte << 8);
                rxCmd = (uint16_t)byte & 0xFF;
                rxIdx = 1;
            }
            else if (rxIdx == 1)
            {
                //rxCmd |= (uint16_t)byte;
                rxCmd |= ((uint16_t)byte << 8);
                rxIdx = 2;

                /* Post completed 16-bit command to Task */
                Mailbox_post(cmdMailbox, &rxCmd, BIOS_NO_WAIT);
            }
        }
        /* 2. Master Reading 16-Bit Response from Slave (TREQ) */
        else if (status & I2C_SLAVE_ACT_TREQ)
        {
            if (txIdx == 0)
            {
                /* Latch latest 16-bit response on first byte request */
                latchedResp = g_txResponse;
                //I2CSlaveDataPut(I2C0_BASE, (uint8_t)(latchedResp >> 8));
                I2CSlaveDataPut(I2C0_BASE, (uint8_t)(latchedResp & 0xFF));
                txIdx = 1;
            }
            else if (txIdx == 1)
            {
                //I2CSlaveDataPut(I2C0_BASE, (uint8_t)(latchedResp & 0xFF));
                I2CSlaveDataPut(I2C0_BASE, (uint8_t)(latchedResp >> 8));
                txIdx = 2;
            }
            else
            {
                /* Pad with 0xFF if master clocks extra bytes */
                I2CSlaveDataPut(I2C0_BASE, 0xFF);
            }
        }
    }

    if (intStatus & I2C_SLAVE_INT_STOP)
    {
        rxIdx = 0;
        txIdx = 0;
    }
}

//*****************************************************************************
// This is the main I2C slave task that handles commands from the STC
// master to control and configure the encode and decode services.
//
// Single-Byte Response:
// g_txResponse is a volatile uint8_t, and the ISR sends it on the
// first I2C_SLAVE_ACT_TREQ event without multi-byte shifting or latching.
//
// Bus Turnaround Reminder:
// Because commandConsumerTask runs after the Hwi exits, ensure your I2C
// master either issues a STOP followed by a brief delay before reading back,
// or uses clock stretching if performing an immediate Repeated START.
//*****************************************************************************

Void I2CSlaveTask(UArg a0, UArg a1)
{
    uint8_t  uCmd;
    uint8_t  uData;
    uint16_t uRequest;
    uint16_t uReply;

    /* Initialize the encoder and decoder */
    SMPTE_initEncoder();
    SMPTE_initDecoder();

    /* Initialize SMPTE slave device. Note TI-RTOS does not support slave
     * mode operation for I2C, so we handle the communications ourselves
     * using interrupts.
     */
    initI2C0Slave();

    /*
     * Enter the main slave command processing loop
     */

    while(1)
    {
        if (!Mailbox_pend(cmdMailbox, &uRequest, BIOS_WAIT_FOREVER)) {
            continue;
        }

        /* Get command and any data */

        uCmd = SMPTE_REG_GET(uRequest);

        uData = SMPTE_DATA_GET(uRequest);

        uReply = 0;

        /*
         * Determine the command requested and execute it
         */

        switch(uCmd)
        {
        case SMPTE_REG_REVID:
            g_txResponse = SMPTE_CARD_REVID;
            break;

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

                /* Set the reply word */
                g_txResponse = uReply;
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

                    /* Start the encoder writing */
                    SMPTE_Encoder_Start();
                }
            }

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

                /* Set the reply word to go back */
                g_txResponse = uReply;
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

                /* Set the reply word to go back */
                g_txResponse = 0;
            }
            break;

        case SMPTE_REG_STAT:

            /* ====================================================
             * SMPTE STATUS REGISTER (RO)
             * ====================================================
             */

            if (uRequest & SMPTE_F_READ)
            {
                if (SMPTE_HW_isRunning())
                    uReply |= SMPTE_DECCTL_ENABLE;

                g_txResponse =  uReply;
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

                g_txResponse = uReply;
            }
            else
            {
                if (uData < 24)
                {
                    g_txTime.hours = uData;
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

                g_txResponse = uReply;
            }
            else
            {
                if (uData < 60)
                {
                    g_txTime.mins = uData;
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

                g_txResponse = uReply;
            }
            else
            {
                if (uData < 60)
                {
                    g_txTime.secs = uData;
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

                g_txResponse = uReply;
            }
            else
            {
                if (uData < 30)
                {
                    g_txTime.frame = uData;
                }
            }
            break;
        }
    }
}

/* End-Of-File */
