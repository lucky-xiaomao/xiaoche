#include "JY60_Parser.h"
#include <string.h>
#define INTERBYTE_TIMEOUT_MS 50UL
static uint8_t KnownType(uint8_t type) { return type >= 0x51U && type <= 0x53U; }
static int16_t SignedLE(const uint8_t *bytes)
{
    uint16_t value = (uint16_t)(bytes[0] | ((uint16_t)bytes[1] << 8));
    return (int16_t)((value < 32768U) ? (int32_t)value : (int32_t)value - 65536L);
}
void JY60_ParserInit(JY60_Parser *parser) { memset(parser, 0, sizeof(*parser)); }
void JY60_ParserInvalidate(JY60_Parser *parser)
{
    parser->used = 0;
    parser->data.valid = 0;
    ++parser->data.gap_resets;
}
void JY60_ParserFeed(JY60_Parser *p, uint8_t byte, uint32_t received_ms)
{
    uint8_t i, sum = 0, offset;
    int16_t *destination;
    if (p->used && (uint32_t)(received_ms - p->last_byte_ms) > INTERBYTE_TIMEOUT_MS) {
        p->used = 0;
        ++p->data.gap_resets;
    }
    p->last_byte_ms = received_ms;
    if (p->used == 0 && byte != 0x55U) return;
    if (p->used == 1 && !KnownType(byte)) {
        p->used = (byte == 0x55U) ? 1U : 0U;
        return;
    }
    p->frame[p->used++] = byte;
    if (p->used < 11U) return;
    for (i = 0; i < 10U; ++i) sum = (uint8_t)(sum + p->frame[i]);
    if (sum == p->frame[10]) {
        if (p->frame[1] == 0x51U) {
            destination = p->data.accel_raw;
            p->data.accel_ms = received_ms;
            p->data.valid |= JY60_ACCEL_VALID;
        } else if (p->frame[1] == 0x52U) {
            destination = p->data.gyro_raw;
            p->data.gyro_ms = received_ms;
            p->data.valid |= JY60_GYRO_VALID;
        } else {
            destination = p->data.angle_raw;
            p->data.angle_ms = received_ms;
            p->data.valid |= JY60_ANGLE_VALID;
        }
        for (i = 0; i < 3U; ++i) destination[i] = SignedLE(&p->frame[2U + 2U * i]);
        ++p->data.valid_frames;
        p->used = 0;
    } else {
        ++p->data.bad_checksums;
        /* Preserve any plausible next header, including one inside bad payload. */
        offset = 1;
        while (offset < 11U) {
            if (p->frame[offset] == 0x55U &&
                (offset == 10U || KnownType(p->frame[offset + 1U]))) break;
            ++offset;
        }
        p->used = (uint8_t)(11U - offset);
        for (i = 0; i < p->used; ++i) p->frame[i] = p->frame[offset + i];
    }
}
uint8_t JY60_ParserFresh(const JY60_Parser *p, uint8_t fields,
                         uint32_t now_ms, uint32_t max_age_ms)
{
    if (fields == 0 || (p->data.valid & fields) != fields) return 0;
    if ((fields & JY60_ACCEL_VALID) && (uint32_t)(now_ms - p->data.accel_ms) >= max_age_ms) return 0;
    if ((fields & JY60_GYRO_VALID) && (uint32_t)(now_ms - p->data.gyro_ms) >= max_age_ms) return 0;
    if ((fields & JY60_ANGLE_VALID) && (uint32_t)(now_ms - p->data.angle_ms) >= max_age_ms) return 0;
    return 1;
}
int32_t JY60_AngleCentiDegrees(int16_t raw)
{
    return ((int32_t)raw * 18000L) / 32768L;
}
