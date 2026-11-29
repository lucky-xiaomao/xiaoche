#ifndef JY60_PARSER_H
#define JY60_PARSER_H
#include <stdint.h>
#define JY60_ACCEL_VALID 0x01U
#define JY60_GYRO_VALID  0x02U
#define JY60_ANGLE_VALID 0x04U
typedef struct {
    int16_t accel_raw[3], gyro_raw[3], angle_raw[3];
    uint32_t accel_ms, gyro_ms, angle_ms;
    uint32_t valid_frames, bad_checksums, gap_resets;
    uint8_t valid;
} JY60_Data;
typedef struct {
    JY60_Data data;
    uint8_t frame[11], used;
    uint32_t last_byte_ms;
} JY60_Parser;
void JY60_ParserInit(JY60_Parser *parser);
void JY60_ParserFeed(JY60_Parser *parser, uint8_t byte, uint32_t received_ms);
void JY60_ParserInvalidate(JY60_Parser *parser);
uint8_t JY60_ParserFresh(const JY60_Parser *parser, uint8_t fields,
                         uint32_t now_ms, uint32_t max_age_ms);
int32_t JY60_AngleCentiDegrees(int16_t raw);
#endif
