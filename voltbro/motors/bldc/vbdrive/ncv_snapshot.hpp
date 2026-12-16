#pragma once
#include <cstdint>
namespace ncv {
// ATM-8, seed FF before the leading zero byte (VBDrive position frame 000000D1).
constexpr uint32_t frame(uint32_t payload) {
    uint8_t crc = 0xff;
    for (int shift = 24; shift >= 0; shift -= 8) {
        crc ^= payload >> shift;
        for (int i = 0; i < 8; ++i)
            crc = (crc << 1) ^ ((crc & 0x80) ? 7 : 0);
    }
    return (payload << 8) | crc;
}

// NCV77320 memory CRC: highest address first, polynomial 0x13D65, trailing zero word.
constexpr uint16_t memory_crc(const uint16_t* words, unsigned count) {
    uint32_t crc = 0xffff;
    do {
        for (int bit = 0; bit < 16; ++bit)
            crc = (crc << 1) ^ ((crc & 0x8000) ? 0x13d65 : 0);
        if (count) crc ^= words[count - 1];
    } while (count--);
    return crc;
}

constexpr uint16_t calibration[] = {4, 0, 0, 0};
constexpr uint16_t position[] = {0, 65535, 65535, 0, 0, 0, 0, 0};
constexpr uint16_t crc_cal = memory_crc(calibration, 4);
constexpr uint16_t crc_pos1 = memory_crc(position, 8);

struct Snapshot {
    // Keep complete replies so a sensor fault can be distinguished from a bad SPI frame.
    static constexpr unsigned count = 42;
    uint32_t replies[count]{}; // prior, position, RT 8, memory 7..43, position twice.
    uint16_t error = 0;
    uint16_t programmed = 0;

    uint16_t memory(unsigned address) const { return replies[address - 4] >> 16; }

    bool matches_profile() const {
        for (unsigned i = 0; i < 4; ++i)
            if (memory(8 + i) != calibration[i]) return false;
        for (unsigned i = 0; i < 8; ++i)
            if (memory(13 + i) != position[i]) return false;
        return true;
    }

    template<class Transfer>
    bool read(Transfer transfer) {
        // A response belongs to the preceding request. Finish with two
        // verified position responses before handing SPI back to the 16-bit poll.
        error = 0;
        replies[0] = transfer(frame(0));
        uint32_t command = 0;
        bool restored = false;
        for (unsigned i = 0; i < count - 1; ++i) {
            const unsigned next = i == 0 ? 32 : i < 38 ? ((i + 6) << 2) | 1 : 0;
            const uint32_t rx = transfer(frame(next));
            replies[i + 1] = rx;
            // POS_ERR qualifies position data only. Retain it in all raw replies.
            const unsigned mask = command == 0 ? 0xf : 0xb;
            const bool valid = frame(rx >> 8) == rx && ((rx >> 8) & mask) == (command & 3)
                && (((rx >> 12) - (replies[i] >> 12)) & 15) == 1;
            if (!valid && !error) error = i + 1;
            if (i == count - 3) restored = valid;
            if (i == count - 2) restored &= valid;
            command = next;
        }
        return restored;
    }
};
}
