#include "image.h"

#include <algorithm>
#include <cstdio>
#include <cstring>

#include "isp_protocol.h"

namespace haute {
namespace {

std::string hex(uint32_t v) {
    char s[16];
    std::snprintf(s, sizeof s, "0x%06X", v);
    return s;
}

const PartitionEntry* find_entry(const std::vector<PartitionEntry>& v, const char* name) {
    for (const auto& e : v) {
        if (e.name == name) return &e;
    }
    return nullptr;
}

RegionResult compare(const char* name, uint32_t start, uint32_t end, std::span<const uint8_t> got,
                     std::span<const uint8_t> want, uint32_t want_offset) {
    RegionResult r{name, start, end, false, start};
    if (end < start || got.size() < end || want.size() < (end - start) + want_offset) return r;
    for (uint32_t a = start; a < end; ++a) {
        if (got[a] != want[a - start + want_offset]) {
            r.first_bad = a;
            return r;
        }
    }
    r.ok = true;
    return r;
}

}  // namespace

uint32_t crc32(std::span<const uint8_t> data) {
    uint32_t c = 0xFFFFFFFFu;
    for (uint8_t b : data) {
        c ^= b;
        for (int k = 0; k < 8; ++k) c = (c >> 1) ^ (0xEDB88320u & (0u - (c & 1u)));
    }
    return ~c;
}

bool parse_partition_table(std::span<const uint8_t> p, std::vector<PartitionEntry>& out,
                           std::string& error) {
    out.clear();
    if (p.size() < 16 || std::memcmp(p.data(), "BFPT", 4) != 0) {
        error = "no partition table magic";
        return false;
    }
    if (get_le32(&p[12]) != crc32(p.subspan(0, 12))) {
        error = "partition table header CRC does not match";
        return false;
    }
    const uint32_t count = get_le16(&p[6]);
    if (count == 0 || count > 16 || 16 + count * 36 + 4 > p.size()) {
        error = "partition table entry count " + std::to_string(count) + " is not plausible";
        return false;
    }
    const auto entries = p.subspan(16, count * 36);
    if (get_le32(&p[16 + count * 36]) != crc32(entries)) {
        error = "partition table entries CRC does not match";
        return false;
    }
    for (uint32_t i = 0; i < count; ++i) {
        const uint8_t* e = &entries[i * 36];
        PartitionEntry pe;
        pe.type = e[0];
        const char* name = reinterpret_cast<const char*>(e + 3);
        pe.name.assign(name, strnlen(name, 9));
        pe.addr0 = get_le32(e + 12);
        pe.addr1 = get_le32(e + 16);
        pe.maxlen0 = get_le32(e + 20);
        pe.maxlen1 = get_le32(e + 24);
        out.push_back(pe);
    }
    return true;
}

ImageReport check_merged_image(std::span<const uint8_t> img) {
    using namespace layout;
    ImageReport r;
    auto fail = [&](std::string s) { r.problems.push_back(std::move(s)); };

    if (img.size() > kFlashSize) {
        fail("image is " + std::to_string(img.size()) + " bytes, larger than the 4 MB flash");
        return r;
    }
    r.size = static_cast<uint32_t>(img.size());
    r.padded_end = (r.size + kSector - 1) / kSector * kSector;
    if (r.size <= kFirmware + 0x100) {
        fail("image has no firmware after 0x10000");
        return r;
    }
    r.firmware_size = r.size - kFirmware;

    if (std::memcmp(&img[kBoot2], "BFNP", 4) != 0) fail("no boot2 header at 0x0");
    if (std::memcmp(&img[kFirmware], "BFNP", 4) != 0) fail("no firmware header at 0x10000");

    const auto pt1 = img.subspan(kPartition1, kPartition2 - kPartition1);
    const auto pt2 = img.subspan(kPartition2, kFirmware - kPartition2);
    if (!std::equal(pt1.begin(), pt1.end(), pt2.begin())) fail("the two partition table copies differ");
    std::string err;
    if (!parse_partition_table(pt1, r.partitions, err)) {
        fail(err);
    } else {
        const auto* fw = find_entry(r.partitions, "FW");
        const auto* media = find_entry(r.partitions, "media");
        if (!fw || fw->addr0 != kFirmware) {
            fail("partition table has no FW slot at 0x10000");
        } else if (r.firmware_size > fw->maxlen0) {
            fail("firmware (" + std::to_string(r.firmware_size) + " bytes) is larger than its slot (" +
                 std::to_string(fw->maxlen0) + ")");
        }
        if (!media || media->addr0 != kBondStore) {
            fail("partition table's media partition is not at " + hex(kBondStore));
        }
    }
    if (r.padded_end > kBondStore) {
        fail("image would erase up to " + hex(r.padded_end) + ", into the pairing store at " +
             hex(kBondStore));
    }
    r.ok = r.problems.empty();
    return r;
}

std::vector<uint8_t> pad_to_sector(std::span<const uint8_t> image) {
    const size_t padded = (image.size() + layout::kSector - 1) / layout::kSector * layout::kSector;
    std::vector<uint8_t> out(image.begin(), image.end());
    out.resize(padded, 0xFF);
    return out;
}

std::vector<RegionResult> verify_flash(std::span<const uint8_t> rb, std::span<const uint8_t> img,
                                       std::span<const uint8_t> backup) {
    using namespace layout;
    const uint32_t end = static_cast<uint32_t>(img.size());
    const uint32_t size = static_cast<uint32_t>(backup.size());
    std::vector<RegionResult> v;
    if (rb.size() != size || end < kFirmware || end > size) {
        v.push_back({"read-back size", 0, size, false, 0});
        return v;
    }
    v.push_back(compare("boot2", kBoot2, kPartition1, rb, img, 0));
    v.push_back(compare("partition table", kPartition1, kPartition2, rb, img, kPartition1));
    v.push_back(compare("partition table copy", kPartition2, kFirmware, rb, img, kPartition2));
    v.push_back(compare("firmware", kFirmware, end, rb, img, kFirmware));
    v.push_back(compare("rest of flash unchanged (pairings, settings)", end, size, rb, backup, end));
    return v;
}

std::vector<RegionResult> verify_restore(std::span<const uint8_t> rb, std::span<const uint8_t> want) {
    using namespace layout;
    std::vector<RegionResult> v;
    if (rb.size() != want.size() || want.size() != kFlashSize) {
        v.push_back({"read-back size", 0, static_cast<uint32_t>(want.size()), false, 0});
        return v;
    }
    v.push_back(compare("boot2", kBoot2, kPartition1, rb, want, 0));
    v.push_back(compare("partition table", kPartition1, kPartition2, rb, want, kPartition1));
    v.push_back(compare("partition table copy", kPartition2, kFirmware, rb, want, kPartition2));
    v.push_back(compare("firmware area", kFirmware, kBondStore, rb, want, kFirmware));
    v.push_back(compare("data area", kBondStore, kFlashSize, rb, want, kBondStore));
    return v;
}

bool all_ok(const std::vector<RegionResult>& r) {
    return !r.empty() && std::all_of(r.begin(), r.end(), [](const RegionResult& x) { return x.ok; });
}

bool check_backup_file(std::span<const uint8_t> data, std::string& error) {
    if (data.size() != layout::kFlashSize) {
        error = "the file is " + std::to_string(data.size()) +
                " bytes; a full backup of this adapter is exactly 4194304 bytes (4 MB)";
        return false;
    }
    return true;
}

}  // namespace haute
