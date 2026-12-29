#pragma once
#include <stdint.h>

// Synopsys DWC2, the USB 2 controller behind the USB-C port, working as a USB device. It moves data by DMA and
// knows nothing about IOKit. Everything runs on one thread, except pending() and quiet() in the interrupt.
// TinyUSB's dwc2 driver was the reference for the registers and the order of the steps.
//
// Io:      rd32, wr32, barrier, delay (microseconds), sleep (milliseconds)
// Request: next, length, actual
// Client:  load and store copy a request's data, finish ends it. bus_reset, enumerated, idle, unplugged, setup,
//          control and failed report what the host did.
namespace pectin::usb::dwc2 {

constexpr uint8_t in = 0x80; // direction bit of an endpoint address

enum class Speed : int32_t { full = 1, high = 2 };
enum class Type : uint8_t { control, isochronous, bulk, interrupt };
enum class Result : uint8_t { done, aborted, overrun };

namespace reg {
constexpr uint32_t otg = 0x000, otg_events = 0x004, ahb = 0x008, usb = 0x00c, reset = 0x010, events = 0x014,
                   mask = 0x018, receive_fifo = 0x024, id = 0x040, hardware2 = 0x048, hardware3 = 0x04c,
                   hardware4 = 0x050, fifo_info = 0x05c, config = 0x800, control = 0x804, status = 0x808,
                   in_mask = 0x810, out_mask = 0x814, endpoints = 0x818, endpoint_mask = 0x81c, clocks = 0xe00;
constexpr uint32_t transmit_fifo(unsigned n) noexcept { return n ? 0x104 + 4 * (n - 1) : 0x028; }
constexpr uint32_t endpoint(uint8_t address) noexcept {
    return (address & in ? 0x900 : 0xb00) + 0x20 * (address & 15);
}
// Within an endpoint
constexpr uint32_t ep_control = 0, ep_events = 8, ep_size = 0x10, ep_dma = 0x14;
} // namespace reg

namespace bit {
constexpr uint32_t session_valid = 1u << 19;                                             // otg
constexpr uint32_t session_end = 1u << 2;                                                // otg_events
constexpr uint32_t interrupts = 1u << 0, finish_writes = 1u << 4, dma = 1u << 5;         // ahb
constexpr uint32_t timeout = 7u << 0, wide_phy = 1u << 3, ulpi = 1u << 4, serial_phy = 1u << 6,
                   turnaround = 15u << 10, force_host = 1u << 29, force_device = 1u << 30; // usb
constexpr uint32_t core_reset = 1u << 0, flush_receive = 1u << 4, flush_transmit = 1u << 5,
                   reset_done = 1u << 29, idle = 1u << 31;                               // reset
constexpr uint32_t host_mode = 1u << 0, otg_event = 1u << 2, out_nak = 1u << 7, suspend = 1u << 11,
                   bus_reset = 1u << 12, enumerated = 1u << 13, in_event = 1u << 18, out_event = 1u << 19,
                   wakeup = 1u << 31;                                                    // events
constexpr uint32_t address = 127u << 4, speed = 3u << 0;                                 // config
constexpr uint32_t disconnect = 1u << 1, set_out_nak = 1u << 9, clear_out_nak = 1u << 10; // control
constexpr uint32_t active = 1u << 15, nak_status = 1u << 17, stall = 1u << 21, clear_nak = 1u << 26,
                   set_nak = 1u << 27, data0 = 1u << 28, disable = 1u << 30, enable = 1u << 31; // ep_control
constexpr uint32_t complete = 1u << 0, disabled = 1u << 1, bus_error = 1u << 2, setup = 1u << 3,
                   nak_effective = 1u << 6, setup_received = 1u << 15;                   // ep_events
} // namespace bit

// How the controller was built.
struct Hardware {
    uint32_t id;
    uint32_t endpoints; // of each direction, beside endpoint 0
    uint32_t fifo_words;
    bool wide_phy;
    bool usable;

    constexpr uint32_t revision() const noexcept { return id & 0xffff; }

    // FIFO memory in 32-bit words. The receive FIFO takes four packets of 512 bytes, each with a status word, 14
    // words for setup packets and the stop marker, and two for the end of each transfer. Every transmit FIFO holds
    // two packets. The controller keeps its DMA addresses in the last words.
    static constexpr uint32_t control_words = 16, transmit_words = 256;
    constexpr uint32_t receive_words() const noexcept { return 14 + 4 * (512 / 4 + 1) + 2 * (endpoints + 1); }
    constexpr uint32_t dma_words() const noexcept { return fifo_words - 2 * (endpoints + 1); }
    constexpr uint32_t transmit_start(unsigned n) const noexcept {
        return receive_words() + (n ? control_words + (n - 1) * transmit_words : 0);
    }
};

template<class Io>
Hardware probe(Io &io) noexcept {
    Hardware h{};
    h.id = io.rd32(reg::id);
    if (h.id >> 16 != 0x4f54) return h;
    const uint32_t two = io.rd32(reg::hardware2), three = io.rd32(reg::hardware3), four = io.rd32(reg::hardware4);
    const uint32_t outs = (two >> 10) & 15, ins = (four >> 26) & 15;
    h.endpoints = outs < ins ? outs : ins;
    h.fifo_words = three >> 16;
    h.wide_phy = (four >> 14) & 3;
    const bool internal_dma = ((two >> 3) & 3) == 2, utmi = (two >> 6) & 1, own_fifos = four & (1u << 25);
    const bool counts_32k = (three & 15) + 11 >= 16 && ((three >> 4) & 7) + 4 >= 10;
    h.usable = internal_dma && utmi && own_fifos && counts_32k && h.endpoints >= 2 &&
               h.transmit_start(h.endpoints + 1) + 2 * (h.endpoints + 1) <= h.fifo_words;
    return h;
}

// Memory that the controller and the CPU share, below 4 GB.
struct Memory {
    uint8_t *bytes;
    uint32_t address;
    constexpr Memory at(uint32_t offset) const noexcept { return {bytes + offset, address + offset}; }
};

constexpr uint32_t bulk_bytes = 32768, small_bytes = 64;
// One page for endpoint 0 and the interrupt endpoints, then two buffers for bulk data in each direction.
constexpr uint32_t memory_bytes = 4096 + 4 * bulk_bytes;

template<class Io, class Client, class Request>
class Controller {
public:
    Controller(Io &registers, Client &owner, Hardware hardware, Memory shared) noexcept
        : io(registers), client(owner), hw(hardware), memory(shared) {}

    // Resets the controller and prepares it, still invisible to a host.
    bool start() noexcept {
        io.wr32(reg::ahb, 0);
        change(reg::usb, bit::serial_phy | bit::ulpi | bit::wide_phy, hw.wide_phy ? bit::wide_phy : 0);
        if (!core_reset()) return false;
        change(reg::usb, bit::force_host | bit::turnaround | bit::timeout,
               bit::force_device | (hw.wide_phy ? 5u : 9u) << 10 | bit::timeout);
        if (!settle(reg::events, bit::host_mode, 0)) return false;
        change(reg::control, 0, bit::disconnect);
        io.wr32(reg::clocks, 0);
        change(reg::config, bit::speed | bit::address, 0);
        if (!lay_out_fifos()) return false;
        io.wr32(reg::mask, 0);
        io.wr32(reg::endpoint_mask, 0);
        io.wr32(reg::in_mask, bit::complete | bit::bus_error);
        io.wr32(reg::out_mask, bit::complete | bit::bus_error | bit::setup);
        io.wr32(reg::otg_events, ~0u);
        io.wr32(reg::events, ~0u);
        return true;
    }

    void connect() noexcept {
        auto &control = endpoint[1][0];
        control = {};
        control.active = true;
        control.packet = small_bytes;
        control.capacity = small_bytes;
        control.buffer[0] = memory.at(256);
        control.buffer[1] = memory.at(256 + small_bytes);
        io.wr32(reg::endpoint_mask, 1u << 16 | 1u);
        io.wr32(reg::mask, bit::otg_event | bit::suspend | bit::bus_reset | bit::enumerated | bit::in_event |
                               bit::out_event | bit::wakeup);
        listen();
        interrupts();
        change(reg::control, bit::disconnect, 0);
    }

    void disconnect() noexcept {
        change(reg::control, 0, bit::disconnect);
        quiet();
        io.wr32(reg::mask, 0);
        abort_all();
        endpoint[1][0].active = false;
    }

    bool session_valid() noexcept { return io.rd32(reg::otg) & bit::session_valid; }

    // The interrupt only checks and silences the controller. service() does the work, then interrupts() again.
    bool pending() noexcept { return io.rd32(reg::events) & io.rd32(reg::mask); }
    void quiet() noexcept { io.wr32(reg::ahb, bit::dma | bit::finish_writes); }
    // Bit 4 is Broadcom's: a transfer only counts as complete once its data is in memory. See page 204 of
    // https://pip.raspberrypi.com/documents/RP-008249-DS-bcm2835-peripherals.pdf
    void interrupts() noexcept { io.wr32(reg::ahb, bit::dma | bit::finish_writes | bit::interrupts); }

    void service() noexcept {
        const uint32_t events = io.rd32(reg::events) & io.rd32(reg::mask);
        if (events & bit::otg_event) {
            const uint32_t cause = io.rd32(reg::otg_events);
            io.wr32(reg::otg_events, cause);
            if (cause & bit::session_end) {
                abort_all();
                client.unplugged();
            }
        }
        if (events & bit::bus_reset) {
            io.wr32(reg::events, bit::bus_reset);
            abort_all();
            set_address(0);
            client.bus_reset();
        }
        if (events & bit::enumerated) {
            io.wr32(reg::events, bit::enumerated);
            listen();
            client.enumerated((io.rd32(reg::status) >> 1) & 3 ? Speed::full : Speed::high);
        }
        const uint32_t waiting = io.rd32(reg::endpoints) & io.rd32(reg::endpoint_mask);
        for (unsigned n = 0; n <= hw.endpoints; ++n) {
            if (waiting & (1u << 16 << n)) out_event(static_cast<uint8_t>(n));
            if (waiting & (1u << n)) in_event(static_cast<uint8_t>(n | in));
        }
        if (events & (bit::suspend | bit::wakeup)) {
            io.wr32(reg::events, events & (bit::suspend | bit::wakeup));
            client.idle(io.rd32(reg::status) & 1);
        }
    }

    void set_address(uint8_t address) noexcept { change(reg::config, bit::address, (address & 127u) << 4); }

    bool activate(uint8_t address, Type type, uint32_t packet) noexcept {
        const unsigned n = address & 15;
        auto &side = endpoint[address & in ? 1 : 0];
        if (!n || n > hw.endpoints || !packet) return false;
        auto &e = side[n];
        const bool bulk = type == Type::bulk;
        if (bulk ? packet > 512 : type != Type::interrupt || !(address & in) || packet > small_bytes) return false;
        for (auto &other : side)
            if (bulk && &other != &e && other.active && other.capacity == bulk_bytes) return false;
        if (e.active) deactivate(address);
        e = {};
        e.packet = packet;
        e.capacity = bulk ? bulk_bytes : small_bytes;
        e.periodic = !bulk;
        const uint32_t offset = bulk ? 4096 + (address & in ? 0 : 2 * bulk_bytes) : 512 + n * 2 * small_bytes;
        e.buffer[0] = memory.at(offset);
        e.buffer[1] = memory.at(offset + e.capacity);
        e.active = true;
        io.wr32(reg::endpoint(address) + reg::ep_control,
                packet | bit::active | static_cast<uint32_t>(type) << 18 | (address & in ? n << 22 : 0) |
                    bit::data0 | bit::set_nak);
        change(reg::endpoint_mask, 0, mask_bit(address));
        return true;
    }

    bool deactivate(uint8_t address) noexcept {
        auto *e = find(address);
        if (!e || !(address & 15)) return false;
        abort(address);
        e->active = false;
        change(reg::endpoint_mask, mask_bit(address), 0);
        change(reg::endpoint(address) + reg::ep_control, bit::active | bit::stall, 0);
        return true;
    }

    bool submit(uint8_t address, Request &request) noexcept {
        auto *e = find(address);
        if (!e || (!(address & in) && request.length > e->capacity)) return false;
        request.next = nullptr;
        request.actual = 0;
        (e->first ? e->last->next : e->first) = &request;
        e->last = &request;
        if (address & in) {
            if (!e->loading) e->loading = &request;
            send(*e, address);
        } else {
            receive(*e, address);
        }
        return true;
    }

    // Stops the endpoint and returns all its requests, in order.
    void abort(uint8_t address) noexcept {
        auto *e = find(address);
        if (!e) return;
        halt(address);
        auto *request = e->first;
        e->first = e->last = e->loading = nullptr;
        e->loaded = 0;
        e->chunk[0] = e->chunk[1] = {};
        e->busy = false;
        while (request) {
            auto *next = request->next;
            client.finish(*request, Result::aborted);
            request = next;
        }
    }

    // Endpoint 0 recovers by itself with the next setup packet.
    void stall(uint8_t address, bool on) noexcept {
        const uint32_t control = reg::endpoint(address) + reg::ep_control;
        if (on) change(control, 0, bit::stall);
        else if (address & 15) change(control, bit::stall, bit::data0);
    }
    bool stalled(uint8_t address) noexcept { return io.rd32(reg::endpoint(address)) & bit::stall; }
    void reset_toggle(uint8_t address) noexcept { change(reg::endpoint(address), 0, bit::data0); }

    // Takes one packet from the host on endpoint 0: data, or the empty one that ends a control transfer.
    void expect_control() noexcept {
        if (expecting) return;
        expecting = true;
        arm(0, control_data(), small_bytes, small_bytes, three_setups);
    }

private:
    struct Chunk {
        Request *request;
        uint32_t bytes;
        bool last;
    };
    // The controller works on buffer[turn] while the CPU fills or empties the other one.
    struct Endpoint {
        bool active, busy, periodic;
        uint8_t turn;
        uint32_t packet, capacity, armed;
        Memory buffer[2];
        Request *first, *last;
        Request *loading; // next request to copy from, and how much of it is done
        uint32_t loaded;
        Chunk chunk[2];
    };
    static constexpr uint32_t three_setups = 3u << 29, count_bits = 0x7ffff;

    Io &io;
    Client &client;
    const Hardware hw;
    const Memory memory;
    Endpoint endpoint[2][16]{}; // OUT, IN
    bool expecting{};

    // Each has room for the packet it asks for and three setup packets that can arrive at the same place.
    Memory setup_data() const noexcept { return memory; }
    Memory control_data() const noexcept { return memory.at(128); }

    static constexpr uint32_t mask_bit(uint8_t address) noexcept {
        return (address & in ? 1u : 1u << 16) << (address & 15);
    }
    void change(uint32_t offset, uint32_t clear, uint32_t set) noexcept {
        io.wr32(offset, (io.rd32(offset) & ~clear) | set);
    }
    Endpoint *find(uint8_t address) noexcept {
        auto &e = endpoint[address & in ? 1 : 0][address & 15];
        return e.active ? &e : nullptr;
    }

    // Up to 100 ms for a reset or a change of mode, 1 ms for an endpoint.
    bool settle(uint32_t offset, uint32_t bits, uint32_t value) noexcept {
        for (unsigned i = 0; i < 100; ++i) {
            if ((io.rd32(offset) & bits) == value) return true;
            io.sleep(1);
        }
        return false;
    }
    bool wait(uint32_t offset, uint32_t bits, uint32_t value) noexcept {
        for (unsigned i = 0; i < 1000; ++i) {
            if ((io.rd32(offset) & bits) == value) return true;
            io.delay(1);
        }
        return false;
    }

    bool core_reset() noexcept {
        if (!settle(reg::reset, bit::idle, bit::idle)) return false;
        change(reg::reset, 0, bit::core_reset);
        if (hw.revision() < 0x420a) {
            if (!settle(reg::reset, bit::core_reset, 0)) return false;
        } else {
            if (!settle(reg::reset, bit::reset_done, bit::reset_done)) return false;
            change(reg::reset, bit::core_reset, bit::reset_done);
        }
        return settle(reg::reset, bit::idle, bit::idle);
    }

    bool lay_out_fifos() noexcept {
        io.wr32(reg::receive_fifo, hw.receive_words());
        io.wr32(reg::fifo_info, hw.dma_words() << 16 | hw.dma_words());
        for (unsigned n = 0; n <= hw.endpoints; ++n) {
            const uint32_t value = (n ? hw.transmit_words : hw.control_words) << 16 | hw.transmit_start(n);
            io.wr32(reg::transmit_fifo(n), value);
            if (io.rd32(reg::transmit_fifo(n)) != value) return false;
        }
        return io.rd32(reg::receive_fifo) == hw.receive_words() && flush(16) &&
               (io.wr32(reg::reset, bit::flush_receive), wait(reg::reset, bit::flush_receive, 0));
    }
    // 16 stands for all transmit FIFOs.
    bool flush(unsigned fifo) noexcept {
        io.wr32(reg::reset, fifo << 6 | bit::flush_transmit);
        return wait(reg::reset, bit::flush_transmit, 0);
    }

    void arm(uint8_t address, Memory at, uint32_t bytes, uint32_t packet, uint32_t extra) noexcept {
        const uint32_t base = reg::endpoint(address);
        const uint32_t packets = bytes ? (bytes + packet - 1) / packet : 1;
        io.barrier();
        io.wr32(base + reg::ep_size, bytes | packets << 19 | extra);
        io.wr32(base + reg::ep_dma, at.address);
        change(base + reg::ep_control, 0, bit::clear_nak | bit::enable);
    }

    // Only takes setup packets. From revision 3.00a on, the endpoint can still be on from before.
    void listen() noexcept {
        const uint32_t base = reg::endpoint(0);
        expecting = false;
        if (hw.revision() >= 0x300a && (io.rd32(base) & bit::enable)) return;
        io.wr32(base + reg::ep_size, three_setups | 1u << 19 | 3 * 8);
        io.wr32(base + reg::ep_dma, setup_data().address);
        change(base, 0, bit::enable);
    }

    void send(Endpoint &e, uint8_t address) noexcept {
        if (!e.busy) {
            load(e, e.turn);
            const auto &chunk = e.chunk[e.turn];
            if (!chunk.request) return;
            e.busy = true;
            arm(address, e.buffer[e.turn], chunk.bytes, e.packet, e.periodic ? 1u << 29 : 0);
        }
        load(e, e.turn ^ 1);
    }
    void load(Endpoint &e, unsigned slot) noexcept {
        auto *request = e.loading;
        if (e.chunk[slot].request || !request) return;
        const uint32_t left = static_cast<uint32_t>(request->length) - e.loaded;
        const uint32_t bytes = left < e.capacity ? left : e.capacity;
        client.load(*request, e.loaded, e.buffer[slot].bytes, bytes);
        e.loaded += bytes;
        const bool last = bytes == left;
        e.chunk[slot] = {request, bytes, last};
        if (last) {
            e.loading = request->next;
            e.loaded = 0;
        }
    }
    void in_event(uint8_t address) noexcept {
        const uint32_t cause = take_events(address);
        auto *e = find(address);
        if (!(cause & bit::complete) || !e || !e->busy) return;
        const auto sent = e->chunk[e->turn];
        e->chunk[e->turn] = {};
        e->turn ^= 1;
        e->busy = false;
        send(*e, address);
        sent.request->actual += sent.bytes;
        if (!sent.last) return;
        e->first = sent.request->next;
        client.finish(*sent.request, Result::done);
    }

    void receive(Endpoint &e, uint8_t address) noexcept {
        if (e.busy || !e.first) return;
        const uint32_t length = static_cast<uint32_t>(e.first->length);
        e.armed = length ? (length + e.packet - 1) / e.packet * e.packet : e.packet;
        e.busy = true;
        arm(address, e.buffer[e.turn], e.armed, e.packet, 0);
    }
    void out_event(uint8_t address) noexcept {
        const uint32_t cause = take_events(address);
        if (!(address & 15)) return control_event(cause);
        auto *e = find(address);
        if (!(cause & bit::complete) || !e || !e->busy) return;
        const uint32_t got = e->armed - (io.rd32(reg::endpoint(address) + reg::ep_size) & count_bits);
        const auto *data = e->buffer[e->turn].bytes;
        auto &request = *e->first;
        e->first = request.next;
        e->turn ^= 1;
        e->busy = false;
        receive(*e, address);
        io.barrier();
        const bool fits = got <= request.length;
        request.actual = fits ? got : static_cast<uint32_t>(request.length);
        client.store(request, data, static_cast<uint32_t>(request.actual));
        client.finish(request, fits ? Result::done : Result::overrun);
    }
    void control_event(uint32_t cause) noexcept {
        if (cause & bit::setup) {
            // The newest setup packet lies right before the DMA address.
            const uint32_t offset = io.rd32(reg::endpoint(0) + reg::ep_dma) - 8 - memory.address;
            uint8_t packet[8];
            io.barrier();
            const bool found = offset <= 256 - sizeof packet;
            for (unsigned i = 0; found && i < sizeof packet; ++i) packet[i] = memory.bytes[offset + i];
            listen();
            if (found) client.setup(packet);
        } else if ((cause & bit::complete) && expecting && !(cause & bit::setup_received)) {
            const uint32_t left = io.rd32(reg::endpoint(0) + reg::ep_size) & 127;
            io.barrier();
            listen();
            client.control(control_data().bytes, left < small_bytes ? small_bytes - left : 0);
        }
    }

    uint32_t take_events(uint8_t address) noexcept {
        const uint32_t offset = reg::endpoint(address) + reg::ep_events, cause = io.rd32(offset);
        io.wr32(offset, cause);
        if (cause & bit::bus_error) client.failed(address);
        return cause;
    }

    void halt(uint8_t address) noexcept {
        const uint32_t base = reg::endpoint(address);
        if (const uint32_t control = io.rd32(base); control & bit::enable) {
            if (address & in) {
                if (!(control & bit::nak_status)) {
                    change(base, 0, bit::set_nak);
                    wait(base + reg::ep_events, bit::nak_effective, bit::nak_effective);
                }
                change(base, 0, bit::set_nak | bit::disable);
                wait(base + reg::ep_events, bit::disabled, bit::disabled);
                flush(address & 15);
            } else {
                // An OUT endpoint only stops while the controller refuses all data from the host.
                change(reg::control, 0, bit::set_out_nak);
                wait(reg::events, bit::out_nak, bit::out_nak);
                change(base, 0, bit::set_nak | bit::disable);
                wait(base + reg::ep_events, bit::disabled, bit::disabled);
                change(reg::control, 0, bit::clear_out_nak);
            }
        }
        io.wr32(base + reg::ep_events, ~0u);
    }
    void abort_all() noexcept {
        expecting = false;
        for (unsigned n = 0; n <= hw.endpoints; ++n) {
            abort(static_cast<uint8_t>(n | in));
            abort(static_cast<uint8_t>(n));
        }
    }
};
} // namespace pectin::usb::dwc2
