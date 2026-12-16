// license:BSD-3-Clause
#pragma once
#include "isp1161.h"
#include "neo_usb_packets.h"

namespace neo {
// Neo DUSB peers leave DATA toggles to the link unless flag 3 is set.
// The shared controller accepts explicit DATA0/1 as used by Dana.
class isp1161 : public isp1161a1::isp1161 {
public:
    neo_usb::reply upstream(std::uint8_t op, std::uint8_t addr, std::uint8_t ep,
            std::uint8_t flags, const std::uint8_t *out, std::uint8_t *in, std::uint16_t n) {
        if ((op == 8 || op == 9) && !(flags & 8))
            flags = (flags & ~1) | next_toggle(ep, op == 9);
        return isp1161a1::isp1161::upstream(op, addr, ep, flags, out, in, n);
    }
};
} // namespace neo
