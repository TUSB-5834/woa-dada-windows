#pragma once

/* Qualcomm NVM TLV, with little-endian tag headers and a 24-bit body length. */
static inline int QbtPatchNvm(unsigned char *bytes, unsigned size, const unsigned char *address) {
    unsigned baud_at = 0, address_at = 0;
    if (size < 4 || bytes[0] != 2 ||
        ((unsigned)bytes[1] | ((unsigned)bytes[2] << 8) | ((unsigned)bytes[3] << 16)) != size - 4)
        return 0;
    for (unsigned at = 4; at < size;) {
        if (size - at < 12)
            return 0;
        unsigned tag = (unsigned)bytes[at] | ((unsigned)bytes[at + 1] << 8);
        unsigned length = (unsigned)bytes[at + 2] | ((unsigned)bytes[at + 3] << 8);
        at += 12;
        if (length > size - at)
            return 0;
        if (tag == 17) {
            if (baud_at || length < 2)
                return 0;
            baud_at = at + 1;
        }
        if (tag == 2) {
            if (address_at || length != 6)
                return 0;
            address_at = at;
        }
        at += length;
    }
    if (!baud_at || (address && !address_at))
        return 0;
    /* Validate the entire blob before changing a single byte. */
    bytes[baud_at] = 0x15;
    if (address)
        for (unsigned i = 0; i < 6; i++)
            bytes[address_at + i] = address[i];
    return 1;
}
