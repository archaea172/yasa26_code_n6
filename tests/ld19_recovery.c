/* Host test: gcc -IDrivers/LD19/Inc tests/ld19_recovery.c Drivers/LD19/Src/ld19.c */
#include "ld19.h"
#include <assert.h>
#include <stdio.h>

static ld19_scan_t scans[2];
static ld19_parser_t parser;
static unsigned active;

/* Simulate 40 packets per revolution. Each sample spans 0.75 degrees. */
static size_t feed(unsigned index, size_t length, bool corrupt)
{
    unsigned start = index * 900;
    unsigned end = start + 825;
    uint8_t bytes[LD19_PACKET_SIZE] = {0x54, 0x2c};
    bytes[4] = (uint8_t)start;
    bytes[5] = start >> 8;
    bytes[42] = (uint8_t)end;
    bytes[43] = end >> 8;
    uint8_t crc = 0;
    for (unsigned i = 0; i < 46; ++i) {
        crc ^= bytes[i];
        for (int j = 0; j < 8; ++j)
            crc = (crc << 1) ^ ((crc & 128) ? 0x4d : 0);
    }
    bytes[46] = crc ^ corrupt;
    size_t count = 0;
    for (size_t i = 0; i < length; ++i) {
        if (ld19_byte_parse(&parser, bytes[i], &scans[active], &scans[active ^ 1]) == SCAN_OK) {
            count = scans[active].count;
            active ^= 1;
        }
    }
    return count;
}

int main(void)
{
    assert(feed(0, 47, false) == 0);
    for (int turn = 0; turn < 100; ++turn) {
        for (unsigned i = 1; i < 40; ++i) {
            if (turn && i == 20) continue;
            assert(feed(i, turn && i == 5 ? 16 : 47, turn && i == 32) == 0);
        }
        assert(feed(0, 47, false) == (turn ? 444 : 480));
    }
    /* A gap larger than a quarter turn invalidates that revolution only. */
    for (unsigned i = 15; i < 40; ++i) assert(feed(i, 47, false) == 0);
    assert(feed(0, 47, false) == 0);
    for (unsigned i = 1; i < 40; ++i) assert(feed(i, 47, false) == 0);
    assert(feed(0, 47, false) == 480);
    puts("LD19 recovery OK");
}
