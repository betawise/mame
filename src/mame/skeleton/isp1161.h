// license:BSD-3-Clause
// copyright-holders:SamDelorean contributors
// ISP1161A family, Philips Rev 03 sections 8, 11-13. PIO device port.
// Adapted from SamDelorean/DANA-emu 69ee213, isp1161_dana.h.
#pragma once
#include "isp1161_fifo.h"

namespace isp1161a1 {
class isp1161 {
    using u8 = std::uint8_t;
    using u16 = std::uint16_t;
    using u32 = std::uint32_t;
    static constexpr u16 chip_id = 0x6123;
    dc_endpoints fifo{};
    u8 ram[2462]{};
    u16 config[16]{};
    u16 mode = 0, hardware = 0, address = 0, scratch = 0;
    u32 pending = 0, enable = 0, snapshot = 0;
    u8 cmd = 0xff, host_cmd = 0xff;
    u16 low = 0, host_scratch = 0;
    bool high = false, powered = false, suspended = false, clocked = false;

    void event(u32 bits) { pending |= bits & enable; }

    void command(u8 value) {
        cmd = value;
        high = false;
        fifo.port_mode = 0;
        unsigned const ep = cmd & 15;
        switch (cmd >> 4) {
        case 0:
            if (fifo.direction(ep, config)) fifo.select(ep, true);
            break;
        case 1:
            if (!fifo.direction(ep, config)) fifo.select(ep, false);
            break;
        case 4: fifo.stalled[ep] = 1; break;
        case 6: fifo.validate(ep, config); break;
        case 7: fifo.clear(ep, config); break;
        case 8:
            fifo.stalled[ep] = 0;
            fifo.flush(ep);
            break;
        case 12: snapshot = cmd == 0xc0 ? pending : enable; break;
        case 15:
            if (cmd == 0xf4) fifo.setup_ack = 1;
            if (cmd == 0xf6) {
                // Software device reset leaves the cable and host port alone.
                fifo = {};
                std::fill_n(config, 16, 0);
                mode = hardware = address = scratch = 0;
                pending = enable = 0;
                suspended = false;
            }
            break;
        }
    }

    u16 data_read() {
        if (fifo.port_mode == 2) return fifo.read(ram);
        unsigned const ep = cmd & 15;
        switch (cmd >> 4) {
        case 3: return config[ep];
        case 5: {
            u16 const status = fifo.status(ep);
            pending &= ~(1U << (8 + ep));
            if (ep < 2) fifo.overwrite = 0;
            return status;
        }
        case 10: {
            u8 const error = fifo.error[ep];
            fifo.error_pending[ep] = 0;
            fifo.error[ep] &= 0x7f;
            return error;
        }
        case 13: return fifo.status(ep); // status image does not acknowledge
        }
        switch (cmd) {
        case 0xb3: return scratch;
        case 0xb4: return fifo.frame;
        case 0xb5: return chip_id;
        case 0xb7: return address;
        case 0xb9: return mode;
        case 0xbb: return hardware;
        case 0xc0:
        case 0xc3:
            if (!high) {
                high = true;
                return u16(snapshot);
            }
            if (cmd == 0xc0) pending &= ~(snapshot & 0x5b);
            cmd = 0xff;
            return u16(snapshot >> 16);
        default: return 0xffff;
        }
    }

    void data_write(u16 value) {
        if (fifo.port_mode == 1) {
            fifo.write(value, ram);
            return;
        }
        if ((cmd & 0xf0) == 0x20) {
            // A partial reconfiguration must never index old single-bank
            // storage using a new double-buffered layout.
            fifo.allocation_valid = 0;
            config[cmd & 15] = value & 0xff;
            if (cmd == 0x2f) fifo.allocate(config);
        }
        switch (cmd) {
        case 0xb2: scratch = value & 0x1fff; break;
        case 0xb6:
            address = value & 0xff;
            fifo.enabled = bool(address & 0x80);
            fifo.pending_address = address & 0x7f;
            fifo.address_pending = 1;
            break;
        case 0xb8: mode = value & 0xad; break;
        case 0xba: hardware = value & 0x7fff; break;
        case 0xc2:
            if (!high) {
                low = value;
                high = true;
                return;
            }
            enable = ((u32(value) << 16) | low) & 0xffff7f;
            break;
        }
        cmd = 0xff;
    }

public:
    bool vbus() const { return powered; }
    bool connected() const { return powered && ((mode & 1) || (hardware & 0x4000)); }
    bool irq() const { return (mode & 8) && (pending & enable); }

    u16 read(u16 offset) {
        if (offset == 4) return data_read();
        // Only probe registers are implemented on the downstream port.
        if (offset == 0 && host_cmd == 0x27) return chip_id;
        if (offset == 0 && host_cmd == 0x28) return host_scratch;
        return 0xffff;
    }

    void write(u16 offset, u16 value) {
        switch (offset) {
        case 0: if (host_cmd == 0xa8) host_scratch = value; break;
        case 2: host_cmd = u8(value); break;
        case 4: data_write(value); break;
        case 6: command(u8(value)); break;
        }
    }

    void tick_1ms() {
        if (connected() && clocked && !suspended) {
            fifo.frame = (fifo.frame + 1) & 0x7ff;
            event(0x10);
        }
    }

    bool next_toggle(u8 ep, bool input) const {
        return ep <= 14 && fifo.toggle[ep ? ep + 1 : unsigned(input)];
    }

    reply upstream(u8 op, u8 addr, u8 ep, u8 flags, u8 const *out, u8 *in, u16 n) {
        constexpr reply ack{handshake::ack, 0};
        if (op == 1 || op == 2) {
            powered = op == 1;
            clocked = powered && (flags & 1);
            suspended = false;
            pending &= ~0x84U;
            return ack;
        }
        if (op == 0x10 && in) {
            u8 const status[] = {powered, connected(), fifo.active_address,
                fifo.allocation_valid, u8(address), irq(), suspended, 0};
            std::copy_n(status, 8, in);
            return {handshake::ack, 8};
        }
        if (!connected()) return {handshake::timeout, 0};
        switch (op) {
        case 3:
            fifo = {};
            fifo.enabled = 1;
            std::fill_n(config, 16, 0);
            suspended = false;
            mode &= ~0x20;
            pending = 0;
            event(1);
            return ack;
        case 4:
            fifo.frame = (addr | (ep << 8)) & 0x7ff;
            event(0x10);
            return ack;
        case 5:
            suspended = true;
            pending |= 0x80;
            event(4);
            return ack;
        case 6:
            suspended = false;
            pending &= ~0x84U;
            event(2);
            return ack;
        case 0x11: clocked = flags & 1; return ack;
        }
        if (op < 7 || op > 9 || ep > 14) return {handshake::pid_error, 0};
        if (suspended) return {handshake::timeout, 0};
        transaction const tx{addr, ep, op == 7 ? pid::setup : op == 8 ? pid::out : pid::in,
            bool(flags & 4), bool(flags & 2), bool(flags & 1), n};
        auto result = fifo.transfer(tx, out, in, n, config, ram, handshake(flags >> 4));
        if (fifo.event_good || (mode & 4) || tx.isochronous) event(fifo.events);
        return result;
    }
};
} // namespace isp1161a1
