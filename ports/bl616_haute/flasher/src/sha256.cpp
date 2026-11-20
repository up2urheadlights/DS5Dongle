#include "sha256.h"

#include <windows.h>
#include <bcrypt.h>

#include <algorithm>
#include <stdexcept>

namespace haute {

std::string sha256_hex(std::span<const uint8_t> data) {
    BCRYPT_ALG_HANDLE alg = nullptr;
    BCRYPT_HASH_HANDLE h = nullptr;
    unsigned char digest[32];
    bool ok = BCryptOpenAlgorithmProvider(&alg, BCRYPT_SHA256_ALGORITHM, nullptr, 0) == 0 &&
              BCryptCreateHash(alg, &h, nullptr, 0, nullptr, 0, 0) == 0;
    size_t off = 0;
    while (ok && off < data.size()) {
        const ULONG n = static_cast<ULONG>(std::min<size_t>(data.size() - off, 1u << 30));
        ok = BCryptHashData(h, const_cast<PUCHAR>(data.data() + off), n, 0) == 0;
        off += n;
    }
    ok = ok && BCryptFinishHash(h, digest, sizeof digest, 0) == 0;
    if (h) BCryptDestroyHash(h);
    if (alg) BCryptCloseAlgorithmProvider(alg, 0);
    if (!ok) throw std::runtime_error("SHA-256 failed");
    static const char* kHex = "0123456789ABCDEF";
    std::string s;
    for (unsigned char b : digest) {
        s.push_back(kHex[b >> 4]);
        s.push_back(kHex[b & 15]);
    }
    return s;
}

}  // namespace haute
