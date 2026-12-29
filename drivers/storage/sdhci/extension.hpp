#pragma once
#include "card_queue.hpp"
#include "cqhci.hpp"

// Reading and changing the card's extension registers with CMD48 and CMD49.
// Both work in queue mode while the controller's queue is halted and empty.
namespace pectin::sdhci::card {

// `status` collects the card status of every reply, as the card reports an
// error only once.
template<class Host>
bool read(Host &host, Registers set, unsigned offset, unsigned bytes, uint8_t (&data)[page],
          uint32_t *status = nullptr) noexcept {
    uint32_t reply = 0;
    const bool ok = host.data(command::read(48, extension(set, offset, bytes), page), &reply, data);
    if (status) *status |= reply;
    return ok;
}

// Out of range, write protected, illegal, or failed inside the card.
constexpr uint32_t refused = 0x84780000;

// Whether the card accepted the byte and is no longer busy with it.
template<class Host>
bool write(Host &host, Registers set, unsigned offset, uint8_t value) noexcept {
    uint8_t data[page]{value};
    uint32_t reply = 0;
    return host.data(command::write(49, extension(set, offset, 1), page), &reply, data) && !(reply & refused);
}

template<class Host>
bool shows(Host &host, Registers set, unsigned offset, uint8_t value, uint64_t limit,
           uint32_t *status = nullptr) noexcept {
    uint8_t data[page];
    return host.wait(limit, [&] { return read(host, set, offset, 1, data, status) && (data[0] & 1) == value; });
}

// Turn a feature on or off and see that the card did.
template<class Host>
bool turn(Host &host, Registers set, unsigned offset, bool on) noexcept {
    return write(host, set, offset, on) && shows(host, set, offset, on, 10000);
}

struct Capabilities {
    Functions functions;
    unsigned tasks = 0;
};

// `buffer` holds two pages.
template<class Host>
Capabilities inspect(Host &host, uint8_t (&buffer)[2][page]) noexcept {
    if (!read(host, {}, 0, page, buffer[0])) return {};
    const auto bytes = general_bytes(buffer[0]);
    if (bytes > page && !read(host, {0, page, true}, 0, page, buffer[1])) return {};
    Capabilities found{card::functions(buffer[0], bytes)};
    const auto &[power, performance] = found.functions;
    if (!power.valid || !performance.valid || !read(host, power, 0, power_setting + 1, buffer[0]) ||
        !read(host, performance, 0, page, buffer[1])) return {};
    found.tasks = queue_tasks(buffer[0], buffer[1]);
    return found;
}

} // namespace pectin::sdhci::card
