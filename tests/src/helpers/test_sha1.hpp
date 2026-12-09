#pragma once

#include <algorithm>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

// Independent SHA-1. The replay node has its own hash; tests must not call it.
namespace test_hash {

inline std::uint32_t rotl(std::uint32_t value, std::uint32_t bits) {
    return (value << bits) | (value >> (32U - bits));
}

inline std::string sha1Hex(const std::uint8_t* data, std::size_t length) {
    std::uint32_t h0 = 0x67452301u;
    std::uint32_t h1 = 0xefcdab89u;
    std::uint32_t h2 = 0x98badcfeu;
    std::uint32_t h3 = 0x10325476u;
    std::uint32_t h4 = 0xc3d2e1f0u;

    std::vector<std::uint8_t> message(data, data + length);
    const std::uint64_t bitLength = static_cast<std::uint64_t>(length) * 8ULL;
    message.push_back(0x80);
    while((message.size() % 64ULL) != 56ULL) {
        message.push_back(0);
    }
    for(int shift = 56; shift >= 0; shift -= 8) {
        message.push_back(static_cast<std::uint8_t>((bitLength >> shift) & 0xffU));
    }

    for(std::size_t offset = 0; offset < message.size(); offset += 64) {
        std::uint32_t w[80];
        for(int i = 0; i < 16; ++i) {
            const std::size_t base = offset + static_cast<std::size_t>(i) * 4ULL;
            w[i] = (static_cast<std::uint32_t>(message[base]) << 24) | (static_cast<std::uint32_t>(message[base + 1]) << 16)
                   | (static_cast<std::uint32_t>(message[base + 2]) << 8) | static_cast<std::uint32_t>(message[base + 3]);
        }
        for(int i = 16; i < 80; ++i) {
            w[i] = rotl(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
        }
        std::uint32_t a = h0;
        std::uint32_t b = h1;
        std::uint32_t c = h2;
        std::uint32_t d = h3;
        std::uint32_t e = h4;
        for(int i = 0; i < 80; ++i) {
            std::uint32_t f = 0;
            std::uint32_t k = 0;
            if(i < 20) {
                f = (b & c) | ((~b) & d);
                k = 0x5a827999u;
            } else if(i < 40) {
                f = b ^ c ^ d;
                k = 0x6ed9eba1u;
            } else if(i < 60) {
                f = (b & c) | (b & d) | (c & d);
                k = 0x8f1bbcdcu;
            } else {
                f = b ^ c ^ d;
                k = 0xca62c1d6u;
            }
            const std::uint32_t temp = rotl(a, 5) + f + e + k + w[i];
            e = d;
            d = c;
            c = rotl(b, 30);
            b = a;
            a = temp;
        }
        h0 += a;
        h1 += b;
        h2 += c;
        h3 += d;
        h4 += e;
    }

    const std::uint32_t words[5] = {h0, h1, h2, h3, h4};
    std::ostringstream out;
    out << std::hex;
    for(std::uint32_t word : words) {
        for(int shift = 28; shift >= 0; shift -= 4) {
            out << "0123456789abcdef"[(word >> shift) & 0xfU];
        }
    }
    return out.str();
}

inline std::string sha1Hex(const std::vector<std::uint8_t>& bytes) {
    return sha1Hex(bytes.data(), bytes.size());
}

inline std::vector<std::uint8_t> readBytes(const std::filesystem::path& path) {
    std::ifstream input(path, std::ios::binary);
    if(!input) {
        throw std::runtime_error("cannot read " + path.string());
    }
    return std::vector<std::uint8_t>(std::istreambuf_iterator<char>(input), std::istreambuf_iterator<char>());
}

inline std::string sha1File(const std::filesystem::path& path) {
    const auto bytes = readBytes(path);
    return sha1Hex(bytes.data(), bytes.size());
}

inline bool nameBefore(const std::string& left, const std::string& right) {
    return std::lexicographical_compare(reinterpret_cast<const unsigned char*>(left.data()),
                                        reinterpret_cast<const unsigned char*>(left.data() + left.size()),
                                        reinterpret_cast<const unsigned char*>(right.data()),
                                        reinterpret_cast<const unsigned char*>(right.data() + right.size()));
}

// Directory hash: each non-dot regular file, ordered by unsigned-char UTF-8 name: name, 0x00, bytes.
inline std::string sha1Dir(const std::filesystem::path& dir) {
    std::vector<std::string> names;
    for(const auto& entry : std::filesystem::directory_iterator(dir)) {
        if(!entry.is_regular_file()) continue;
        const auto name = entry.path().filename().string();
        if(name.empty() || name[0] == '.') continue;
        names.push_back(name);
    }
    std::sort(names.begin(), names.end(), nameBefore);
    std::vector<std::uint8_t> blob;
    for(const auto& name : names) {
        blob.insert(blob.end(), name.begin(), name.end());
        blob.push_back(0);
        const auto bytes = readBytes(dir / name);
        blob.insert(blob.end(), bytes.begin(), bytes.end());
    }
    return sha1Hex(blob.data(), blob.size());
}

// File plus metadata: fileName, 0x00, file bytes, metaName, 0x00, meta bytes. Names are base names.
inline std::string sha1FileAndMetadata(const std::filesystem::path& file, const std::filesystem::path& metadata) {
    std::vector<std::uint8_t> blob;
    const auto fileName = file.filename().string();
    const auto metaName = metadata.filename().string();
    blob.insert(blob.end(), fileName.begin(), fileName.end());
    blob.push_back(0);
    const auto fileBytes = readBytes(file);
    blob.insert(blob.end(), fileBytes.begin(), fileBytes.end());
    blob.insert(blob.end(), metaName.begin(), metaName.end());
    blob.push_back(0);
    const auto metaBytes = readBytes(metadata);
    blob.insert(blob.end(), metaBytes.begin(), metaBytes.end());
    return sha1Hex(blob.data(), blob.size());
}

}  // namespace test_hash
