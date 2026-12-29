#pragma once

namespace pectin::dummy_audio {

// The output that snd-dummy adds on Raspberry Pi OS. Apps can play to it when nothing else is there.
void register_device() noexcept;

} // namespace pectin::dummy_audio
