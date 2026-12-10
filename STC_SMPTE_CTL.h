/* ============================================================================
 *
 * STC_SMPTE Time Code Controller for Ampex MM-1200 Tape Machines
 *
 * SMPTE-SPI v1.02
 *
 * Copyright (C) 2021-2024, RTZ Professional Audio, LLC
 * All Rights Reserved
 *
 * RTZ is registered trademark of RTZ Professional Audio, LLC
 *
 * ============================================================================ */

#ifndef _STC_SMPTE_CTL_H_
#define _STC_SMPTE_CTL_H_

/* SMPTE I2C CONTROL REGISTER COMMANDS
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
 */

/* Default I2C Addresses for R/W */
#define SMPTE_I2C_ADDR          (0x78 >> 1)     /* SMPTE device address        */

/* SMPTE Daughter Card ID */
#define SMPTE_CARD_REVID        0xBA10          /* upper nibble always BA      */

#define SMPTE_REG_MASK          0x0F00          /* C0-C3 register op-code      */
#define SMPTE_DATA_MASK         0x00FF          /* B7-B0 data lower 8-bits     */

#define SMPTE_F_READ            0x8000          /* Bit A7 R/W indicator flag   */

/* SMPTE Controller Registers (C0-C3) */
#define SMPTE_REG_REVID         1               /* Rev=low nibble (RO, 16-bit) */
#define SMPTE_REG_ENCCTL        2               /* Encoder Cntrl  (RW, 16-bit) */
#define SMPTE_REG_DECCTL        3               /* Decoder Cntrl  (RW, 16-bit) */
#define SMPTE_REG_STAT          4               /* Decode Status  (RO, 16-bit) */
#define SMPTE_REG_DATA          5               /* Data Register  (RO, 48-bit) */
#define SMPTE_REG_HOUR          6               /* Hour (0-1)     (RW, 16-bit) */
#define SMPTE_REG_MINS          7               /* Minutes (0-59) (RW, 16-bit) */
#define SMPTE_REG_SECS          8               /* Seconds (0-59) (RW, 16-bit) */
#define SMPTE_REG_FRAME         9               /* Frame# (0-29)  (RW, 16-bit) */

/* Helpful macros for combining bit masks */
#define SMPTE_REG_SET(x)        (((x) << 8) & SMPTE_REG_MASK)
#define SMPTE_REG_GET(x)        (((x) & SMPTE_REG_MASK) >> 8)
#define SMPTE_DATA_SET(x)       (x & SMPTE_DATA_MASK)
#define SMPTE_DATA_GET(x)       (x & SMPTE_DATA_MASK)

/* Control bits for encoder or decoder (B0-B1) */
#define SMPTE_CTL_FPS24         0               /* Generator set for 24 FPS    */
#define SMPTE_CTL_FPS25         1               /* Generator set for 25 FPS    */
#define SMPTE_CTL_FPS30         2               /* Generator set for 30 FPS    */
#define SMPTE_CTL_FPS30D        3               /* Set for 30 FPS drop frame   */

/* Encoder SMPTE_REG_ENCCTL Register (B0-B7) */
#define SMPTE_ENCCTL_FPS(x)     (((x) & 0x03))
#define SMPTE_ENCCTL_RESET      (1 << 2)        /* reset time before starting  */
#define SMPTE_ENCCTL_ENABLE     (1 << 7)        /* SMPTE generator enable bit  */
#define SMPTE_ENCCTL_DISABLE    (0)

/* Decoder SMPTE_REG_DECCTL Register (B0-B7) */
#define SMPTE_DECCTL_FPS(x)     (((x) & 0x03))
#define SMPTE_DECCTL_RESET      (1 << 2)        /* reset SMPTE frame decoder   */
#define SMPTE_DECCTL_INT        (1 << 6)        /* SMPTE decoder int enable    */
#define SMPTE_DECCTL_ENABLE     (1 << 7)        /* SMPTE decoder enable bit    */
#define SMPTE_DECCTL_DISABLE    (0)


/* SMPTE SPI TIME CODE DATA STRUCTURE
 *
 * All registers are 16-bits with the upper word containing the command
 * and flag bits. The lower 8-bits contains any data or flags.
 *
 *   +---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+---+
 *   | A | A | A | A | C | C | C | C | B | B | B | B | B | B | B | B |
 *   | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 | 7 | 6 | 5 | 4 | 3 | 2 | 1 | 0 |
 *   +-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+-+
 *     |           |   |           |   |                           |
 *     +-----+-----+   +-----+-----+   +-------------+-------------+
 *           |               |                       |
 *          RSVD            REG                  DATA/FLAGS
 *
 * The SMPTE_REG_DATA command register returns an additional 32-bits
 * time code data containing the HH:MM:SS:FF as follows.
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

#endif /* _STC_SMPTE_CTL_H_ */

/* End-Of-File */
