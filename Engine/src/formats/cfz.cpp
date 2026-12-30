#include "formats/cfz.hpp"

#include <cstring>
#include <fstream>
#include <stdexcept>

extern "C" int ra2_sinflate(void* out, int cap, const void* in, int size);

namespace ra2 {
namespace {

std::uint16_t readU16(const std::uint8_t* p) {
    return static_cast<std::uint16_t>(p[0]) | (static_cast<std::uint16_t>(p[1]) << 8);
}

std::uint32_t readU32(const std::uint8_t* p) {
    return static_cast<std::uint32_t>(p[0]) |
           (static_cast<std::uint32_t>(p[1]) << 8) |
           (static_cast<std::uint32_t>(p[2]) << 16) |
           (static_cast<std::uint32_t>(p[3]) << 24);
}

std::vector<std::uint8_t> inflateZlibNoAdler(const std::uint8_t* src, std::size_t srcLen, std::size_t expectedUsize) {
    if (expectedUsize == 0) return {};
    if (srcLen < 2) throw std::runtime_error("cfz: compressed stream truncated before zlib header");
    std::vector<std::uint8_t> out(expectedUsize);
    const int n = ra2_sinflate(out.data(), static_cast<int>(expectedUsize), src + 2, static_cast<int>(srcLen - 2));
    if (n < 0 || static_cast<std::size_t>(n) != expectedUsize) {
        throw std::runtime_error("cfz: inflate size mismatch");
    }
    return out;
}

}  // namespace

std::vector<CfzEntry> loadCfz(const std::vector<std::uint8_t>& bytes) {
    if (bytes.size() < 16) {
        throw std::runtime_error("cfz: file too small");
    }
    if (std::memcmp(bytes.data(), "CFL3", 4) != 0 ||
        std::memcmp(bytes.data() + bytes.size() - 4, "3CFL", 4) != 0) {
        throw std::runtime_error("cfz: invalid CFL3 magic/trailer");
    }

    const std::uint32_t indexOffset = readU32(bytes.data() + 4);
    const std::uint32_t indexUsize = readU32(bytes.data() + 8);
    if (static_cast<std::size_t>(indexOffset) + 8 > bytes.size()) {
        throw std::runtime_error("cfz: index header out of bounds");
    }

    // Index at indexOffset:
    //   flag == 0: [u32 flag=0][u32 usize][raw index bytes]
    //   flag != 0: [u32 flag][u32 csize][u32 usize][zlib stream of csize - 4 bytes, Adler-32 omitted]
    const std::uint32_t indexFlag = readU32(bytes.data() + indexOffset);
    std::vector<std::uint8_t> idxBuf;
    if (indexFlag == 0) {
        const std::uint32_t indexUs = readU32(bytes.data() + indexOffset + 4);
        if (indexUs != indexUsize) {
            throw std::runtime_error("cfz: index uncompressed size mismatch");
        }
        if (static_cast<std::size_t>(indexOffset) + 8 + indexUsize > bytes.size()) {
            throw std::runtime_error("cfz: index stream out of bounds");
        }
        idxBuf.assign(bytes.data() + indexOffset + 8,
                      bytes.data() + indexOffset + 8 + indexUsize);
    } else {
        if (static_cast<std::size_t>(indexOffset) + 12 > bytes.size()) {
            throw std::runtime_error("cfz: index header out of bounds");
        }
        const std::uint32_t indexCsize = readU32(bytes.data() + indexOffset + 4);
        const std::uint32_t indexUs = readU32(bytes.data() + indexOffset + 8);
        if (indexUs != indexUsize) {
            throw std::runtime_error("cfz: index uncompressed size mismatch");
        }
        if (indexCsize < 6 || static_cast<std::size_t>(indexOffset) + 8 + indexCsize > bytes.size()) {
            throw std::runtime_error("cfz: index stream out of bounds");
        }
        idxBuf = inflateZlibNoAdler(bytes.data() + indexOffset + 12,
                                    static_cast<std::size_t>(indexCsize) - 4,
                                    indexUsize);
    }

    std::vector<CfzEntry> entries;
    std::size_t p = 0;
    while (p < idxBuf.size()) {
        if (p + 14 > idxBuf.size()) {
            throw std::runtime_error("cfz: truncated index record");
        }
        const std::uint32_t usize = readU32(idxBuf.data() + p);
        const std::uint32_t entryOffset = readU32(idxBuf.data() + p + 4);
        // +8 is u32 flag
        const std::uint16_t nameLen = readU16(idxBuf.data() + p + 12);
        p += 14;
        if (p + nameLen > idxBuf.size()) {
            throw std::runtime_error("cfz: truncated entry filename");
        }
        CfzEntry entry;
        entry.name.assign(reinterpret_cast<const char*>(idxBuf.data() + p), nameLen);
        p += nameLen;

        if (static_cast<std::size_t>(entryOffset) + 8 > bytes.size()) {
            throw std::runtime_error("cfz: entry header out of bounds: " + entry.name);
        }
        const std::uint32_t csize = readU32(bytes.data() + entryOffset);
        const std::uint32_t us = readU32(bytes.data() + entryOffset + 4);
        if (us != usize) {
            throw std::runtime_error("cfz: entry size mismatch: " + entry.name);
        }
        if (usize == 0 && us == 0) {
            entries.push_back(std::move(entry));
            continue;
        }
        if (csize < 6 || static_cast<std::size_t>(entryOffset) + 4 + csize > bytes.size()) {
            throw std::runtime_error("cfz: entry stream out of bounds: " + entry.name);
        }
        entry.data = inflateZlibNoAdler(bytes.data() + entryOffset + 8, static_cast<std::size_t>(csize) - 4, usize);
        entries.push_back(std::move(entry));
    }
    return entries;
}

std::vector<CfzEntry> loadCfzFile(const std::string& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        throw std::runtime_error("cfz: cannot open " + path);
    }
    const std::streamsize sz = f.tellg();
    if (sz < 0) {
        throw std::runtime_error("cfz: cannot stat " + path);
    }
    std::vector<std::uint8_t> bytes(static_cast<std::size_t>(sz));
    f.seekg(0, std::ios::beg);
    if (sz > 0 && !f.read(reinterpret_cast<char*>(bytes.data()), sz)) {
        throw std::runtime_error("cfz: read failed for " + path);
    }
    return loadCfz(bytes);
}

std::vector<std::string> loadCfzIndexNames(const std::filesystem::path& path) {
    std::ifstream f(path, std::ios::binary | std::ios::ate);
    if (!f) {
        throw std::runtime_error("cfz: cannot open");
    }
    const std::streamsize sz = f.tellg();
    if (sz < 16) {
        throw std::runtime_error("cfz: file too small");
    }
    const std::uint64_t fileSize = static_cast<std::uint64_t>(sz);

    std::uint8_t header[12] = {};
    f.seekg(0, std::ios::beg);
    if (!f.read(reinterpret_cast<char*>(header), sizeof(header))) {
        throw std::runtime_error("cfz: read failed");
    }
    std::uint8_t trailer[4] = {};
    f.seekg(static_cast<std::streamoff>(fileSize - 4), std::ios::beg);
    if (!f.read(reinterpret_cast<char*>(trailer), sizeof(trailer))) {
        throw std::runtime_error("cfz: read failed");
    }
    if (std::memcmp(header, "CFL3", 4) != 0 || std::memcmp(trailer, "3CFL", 4) != 0) {
        throw std::runtime_error("cfz: invalid CFL3 magic/trailer");
    }

    const std::uint32_t indexOffset = readU32(header + 4);
    const std::uint32_t indexUsize = readU32(header + 8);
    if (static_cast<std::uint64_t>(indexOffset) + 8 > fileSize) {
        throw std::runtime_error("cfz: index header out of bounds");
    }

    std::uint8_t idxHdr[8] = {};
    f.seekg(static_cast<std::streamoff>(indexOffset), std::ios::beg);
    if (!f.read(reinterpret_cast<char*>(idxHdr), sizeof(idxHdr))) {
        throw std::runtime_error("cfz: index read failed");
    }
    const std::uint32_t indexFlag = readU32(idxHdr);
    std::vector<std::uint8_t> idxBuf;
    if (indexFlag == 0) {
        const std::uint32_t indexUs = readU32(idxHdr + 4);
        if (indexUs != indexUsize) {
            throw std::runtime_error("cfz: index uncompressed size mismatch");
        }
        if (static_cast<std::uint64_t>(indexOffset) + 8 + indexUsize > fileSize) {
            throw std::runtime_error("cfz: index stream out of bounds");
        }
        idxBuf.resize(indexUsize);
        if (indexUsize > 0 &&
            !f.read(reinterpret_cast<char*>(idxBuf.data()), static_cast<std::streamsize>(indexUsize))) {
            throw std::runtime_error("cfz: index stream read failed");
        }
    } else {
        if (static_cast<std::uint64_t>(indexOffset) + 12 > fileSize) {
            throw std::runtime_error("cfz: index header out of bounds");
        }
        std::uint8_t idxUsBytes[4] = {};
        if (!f.read(reinterpret_cast<char*>(idxUsBytes), sizeof(idxUsBytes))) {
            throw std::runtime_error("cfz: index read failed");
        }
        const std::uint32_t indexCsize = readU32(idxHdr + 4);
        const std::uint32_t indexUs = readU32(idxUsBytes);
        if (indexUs != indexUsize) {
            throw std::runtime_error("cfz: index uncompressed size mismatch");
        }
        if (indexCsize < 6 || static_cast<std::uint64_t>(indexOffset) + 8 + indexCsize > fileSize) {
            throw std::runtime_error("cfz: index stream out of bounds");
        }
        const std::size_t compLen = static_cast<std::size_t>(indexCsize) - 4;
        std::vector<std::uint8_t> compBuf(compLen);
        if (!f.read(reinterpret_cast<char*>(compBuf.data()), static_cast<std::streamsize>(compLen))) {
            throw std::runtime_error("cfz: index stream read failed");
        }
        idxBuf = inflateZlibNoAdler(compBuf.data(), compLen, indexUsize);
    }
    std::vector<std::string> names;
    std::size_t p = 0;
    while (p < idxBuf.size()) {
        if (p + 14 > idxBuf.size()) {
            throw std::runtime_error("cfz: truncated index record");
        }
        const std::uint16_t nameLen = readU16(idxBuf.data() + p + 12);
        p += 14;
        if (p + nameLen > idxBuf.size()) {
            throw std::runtime_error("cfz: truncated entry filename");
        }
        names.emplace_back(reinterpret_cast<const char*>(idxBuf.data() + p), nameLen);
        p += nameLen;
    }
    return names;
}

}  // namespace ra2
