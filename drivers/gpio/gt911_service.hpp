#pragma once
#include <stdint.h>
namespace pectin::gt911 {
using Transfer = bool (*)(const uint8_t *, unsigned, uint8_t *, unsigned);
bool start(Transfer transfer);
void notify(bool woke);
void checkPending();
}
