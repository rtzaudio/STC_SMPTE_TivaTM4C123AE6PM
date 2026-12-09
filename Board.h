/*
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
 */

#ifndef __BOARD_H
#define __BOARD_H

#ifdef __cplusplus
extern "C" {
#endif

#include "STC_SMPTE_TivaTM4C123AE6PMI.h"

#define Board_initGeneral           STC_SMPTE_initGeneral
#define Board_initGPIO              STC_SMPTE_initGPIO
#define Board_initSPI               STC_SMPTE_initSPI
#define Board_initI2C               STC_SMPTE_initI2C

#define Board_initWatchdog          STC_SMPTE_initWatchdog

#define Board_I2C                   STC_SMPTE_I2C0          /* I2C0 : command and control requests */
#define Board_SPI                   STC_SMPTE_SPI0		    /* SSI0 : SPI slave to STC timecode streamer */

#define Board_BOOTLOAD              STC_SMPTE_BOOTLOAD      /* 0 = PA7 */
#define Board_SMPTE_INT_N           STC_SMPTE_INT_N         /* 2 = PA6 */
#define Board_SMPTE_OUT             STC_SMPTE_OUT           /* 3 = PB6 */
#define Board_SMPTE_MUTE            STC_SMPTE_MUTE          /* 4 = PB7 */
#define Board_LED_RXD               STC_SMPTE_LED_RXD       /* 5 = PC6 */
#define Board_LED_TXD               STC_SMPTE_LED_TXD       /* 6 = PC7 */
#define Board_SLOWCODE              STC_SMPTE_SLOWCODE      /* 7 = PE0 */
#define Board_FRAME_SYNC            STC_SMPTE_FRAMESYNC     /* 8 = PE1 */
#define Board_DIRECTION             STC_SMPTE_DIRECTION     /* 9 = PE2 */
#define Board_CHANGE                STC_SMPTE_CHANGE
#define Board_RELAY                 STC_SMPTE_RELAY
#define Board_WATCHDOG0             STC_SMPTE_WATCHDOG0
#define Board_BUSY_N                STC_SMPTE_BUSY_N        /* PA7 */

#define Board_LED_ON                STC_SMPTE_LED_ON
#define Board_LED_OFF               STC_SMPTE_LED_OFF

#define Board_RELAY_ON              STC_SMPTE_RELAY_ON
#define Board_RELAY_OFF             STC_SMPTE_RELAY_OFF

/* GPIO Pin Mappings */
#define Board_CS_SPI0				STC_SMPTE_SSI0FSS				/* PA3 */


#ifdef __cplusplus
}
#endif

#endif /* __BOARD_H */
