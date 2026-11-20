// SHA-256 through Windows' own CNG (bcrypt.dll): no third-party code.
#pragma once

#include <cstdint>
#include <span>
#include <string>

namespace haute {

// Upper-case hex, as PowerShell's Get-FileHash prints it.
std::string sha256_hex(std::span<const uint8_t> data);

}  // namespace haute
