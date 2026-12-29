#pragma once
#include <stdint.h>

namespace pectin::whisplay_audio {
bool detected() noexcept;
bool prepare() noexcept;
bool start(void (*wrap)(void *, uint64_t) noexcept, void *engine) noexcept;
bool stop() noexcept;
bool start_input(void (*wrap)(void *, uint64_t) noexcept, void *engine) noexcept;
bool stop_input() noexcept;
bool input_frame(uint32_t &position) noexcept;
void *input_buffer() noexcept;
bool frame(uint32_t &position) noexcept;
void write(uint32_t index, const int32_t *samples) noexcept;
void report() noexcept;
}
