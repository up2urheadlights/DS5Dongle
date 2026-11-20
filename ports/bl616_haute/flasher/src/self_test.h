// --self-test: everything the flasher does except open a serial port. Checks
// the image, then runs the whole backup -> write -> verify -> restore sequence
// against the simulated ROM, with a failed handshake, a corrupted read and a
// lost reply injected.
#pragma once

#include <cstdint>
#include <span>

#include "operations.h"

namespace haute {

bool run_self_test(std::span<const uint8_t> image, Reporter& rep);

}  // namespace haute
