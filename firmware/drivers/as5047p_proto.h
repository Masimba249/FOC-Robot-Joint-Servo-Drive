/**
 * @file as5047p_proto.h
 * @brief AS5047P SPI frame encoding/decoding (pure, unit-tested).
 *
 * Command frame:  bit15 PARC (even parity) | bit14 R/W (1 = read) | bits13:0 address
 * Read frame:     bit15 PARD (even parity) | bit14 EF (error flag) | bits13:0 data
 */
#ifndef AS5047P_PROTO_H
#define AS5047P_PROTO_H

#include <stdbool.h>
#include <stdint.h>

#define AS5047P_REG_NOP       0x0000U
#define AS5047P_REG_ERRFL     0x0001U
#define AS5047P_REG_DIAAGC    0x3FFCU
#define AS5047P_REG_ANGLEUNC  0x3FFEU
#define AS5047P_REG_ANGLECOM  0x3FFFU

static inline uint16_t as5047p_parity(uint16_t v)
{
    v ^= (uint16_t)(v >> 8);
    v ^= (uint16_t)(v >> 4);
    v ^= (uint16_t)(v >> 2);
    v ^= (uint16_t)(v >> 1);
    return (uint16_t)(v & 1U);
}

/** Build a read command for a register. */
static inline uint16_t as5047p_read_cmd(uint16_t addr)
{
    uint16_t f = (uint16_t)((addr & 0x3FFFU) | 0x4000U);
    f |= (uint16_t)(as5047p_parity(f) << 15);
    return f;
}

/**
 * Decode a response frame.
 * @return true if parity is correct and the error flag is clear.
 */
static inline bool as5047p_decode(uint16_t frame, uint16_t *data)
{
    *data = (uint16_t)(frame & 0x3FFFU);
    if (as5047p_parity(frame) != 0U) {
        return false;                       /* even parity over all 16 bits */
    }
    return (frame & 0x4000U) == 0U;
}

#endif /* AS5047P_PROTO_H */
