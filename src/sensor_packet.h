#ifndef SENSOR_PACKET_H_
#define SENSOR_PACKET_H_
#include <stdint.h>

/* MLX wire format, explicitly little-endian, with unavailable temperatures = 0. */
struct sensor_packet {
    uint8_t bytes[12];
};
_Static_assert(sizeof(struct sensor_packet) == 12, "MLX packet must be 12 bytes");

static inline uint8_t encode_battery(uint32_t mv)
{
    mv = mv < 3000U ? 3000U : (mv > 4300U ? 4300U : mv);
    return (uint8_t)((mv - 3000U + 50U) / 100U);
}

static inline void pack_sensor_packet(struct sensor_packet *packet,
                                     uint32_t counter, uint32_t green,
                                     uint32_t red, uint32_t ir, uint8_t battery)
{
    green &= 0x7FFFFU;
    red &= 0x7FFFFU;
    ir &= 0x7FFFFU;
    uint32_t words[3] = {
        green | ((red & 0x1FFFU) << 19),
        ((red >> 13) & 0x3FU) | (ir << 6),
        ((uint32_t)(battery & 0x0FU) << 17) | ((counter & 0x7FFU) << 21),
    };
    for (unsigned i = 0; i < 3; ++i) {
        for (unsigned j = 0; j < 4; ++j) {
            packet->bytes[4 * i + j] = (uint8_t)(words[i] >> (8 * j));
        }
    }
}
#endif
