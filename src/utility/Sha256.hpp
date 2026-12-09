#pragma once  // SHA-256 of FIPS 180-4, written for depthai-core (MIT license of this repository)

#include <algorithm>
#include <array>
#include <cstddef>
#include <cstdint>
#include <istream>
#include <string>

namespace dai {
namespace utility {

class Sha256 {
   public:
    void update(const void* data, std::size_t size) {
        const auto* bytes = static_cast<const std::uint8_t*>(data);
        totalBytes += size;
        while(size > 0) {
            const std::size_t count = std::min(size, block.size() - blockSize);
            std::copy(bytes, bytes + count, block.begin() + blockSize);
            blockSize += count;
            bytes += count;
            size -= count;
            if(blockSize == block.size()) {
                compress();
                blockSize = 0;
            }
        }
    }

    void update(std::istream& stream) {
        std::array<char, 64 * 1024> buffer{};
        while(stream.read(buffer.data(), buffer.size()) || stream.gcount() > 0) {
            update(buffer.data(), static_cast<std::size_t>(stream.gcount()));
        }
    }

    std::string finalHex() {
        const std::uint64_t totalBits = totalBytes * 8;
        const std::uint8_t padding = 0x80;
        update(&padding, 1);
        const std::uint8_t zero = 0;
        while(blockSize != block.size() - 8) update(&zero, 1);
        std::array<std::uint8_t, 8> length{};
        for(int i = 0; i < 8; ++i) length[i] = static_cast<std::uint8_t>(totalBits >> (56 - 8 * i));
        update(length.data(), length.size());

        static constexpr char hexDigits[] = "0123456789abcdef";
        std::string hex;
        hex.reserve(64);
        for(const auto word : state) {
            for(int shift = 28; shift >= 0; shift -= 4) hex.push_back(hexDigits[(word >> shift) & 0xF]);
        }
        *this = Sha256();
        return hex;
    }

   private:
    static std::uint32_t rotr(std::uint32_t x, int n) {
        return (x >> n) | (x << (32 - n));
    }

    void compress() {
        static constexpr std::array<std::uint32_t, 64> k = {
            0x428a2f98, 0x71374491, 0xb5c0fbcf, 0xe9b5dba5, 0x3956c25b, 0x59f111f1, 0x923f82a4, 0xab1c5ed5, 0xd807aa98, 0x12835b01, 0x243185be,
            0x550c7dc3, 0x72be5d74, 0x80deb1fe, 0x9bdc06a7, 0xc19bf174, 0xe49b69c1, 0xefbe4786, 0x0fc19dc6, 0x240ca1cc, 0x2de92c6f, 0x4a7484aa,
            0x5cb0a9dc, 0x76f988da, 0x983e5152, 0xa831c66d, 0xb00327c8, 0xbf597fc7, 0xc6e00bf3, 0xd5a79147, 0x06ca6351, 0x14292967, 0x27b70a85,
            0x2e1b2138, 0x4d2c6dfc, 0x53380d13, 0x650a7354, 0x766a0abb, 0x81c2c92e, 0x92722c85, 0xa2bfe8a1, 0xa81a664b, 0xc24b8b70, 0xc76c51a3,
            0xd192e819, 0xd6990624, 0xf40e3585, 0x106aa070, 0x19a4c116, 0x1e376c08, 0x2748774c, 0x34b0bcb5, 0x391c0cb3, 0x4ed8aa4a, 0x5b9cca4f,
            0x682e6ff3, 0x748f82ee, 0x78a5636f, 0x84c87814, 0x8cc70208, 0x90befffa, 0xa4506ceb, 0xbef9a3f7, 0xc67178f2};

        std::array<std::uint32_t, 64> w{};
        for(int i = 0; i < 16; ++i) {
            w[i] = (std::uint32_t(block[4 * i]) << 24) | (std::uint32_t(block[4 * i + 1]) << 16) | (std::uint32_t(block[4 * i + 2]) << 8)
                   | std::uint32_t(block[4 * i + 3]);
        }
        for(int i = 16; i < 64; ++i) {
            const std::uint32_t s0 = rotr(w[i - 15], 7) ^ rotr(w[i - 15], 18) ^ (w[i - 15] >> 3);
            const std::uint32_t s1 = rotr(w[i - 2], 17) ^ rotr(w[i - 2], 19) ^ (w[i - 2] >> 10);
            w[i] = w[i - 16] + s0 + w[i - 7] + s1;
        }

        auto [a, b, c, d, e, f, g, h] = state;
        for(int i = 0; i < 64; ++i) {
            const std::uint32_t s1 = rotr(e, 6) ^ rotr(e, 11) ^ rotr(e, 25);
            const std::uint32_t ch = (e & f) ^ (~e & g);
            const std::uint32_t t1 = h + s1 + ch + k[i] + w[i];
            const std::uint32_t s0 = rotr(a, 2) ^ rotr(a, 13) ^ rotr(a, 22);
            const std::uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const std::uint32_t t2 = s0 + maj;
            h = g;
            g = f;
            f = e;
            e = d + t1;
            d = c;
            c = b;
            b = a;
            a = t1 + t2;
        }
        state[0] += a;
        state[1] += b;
        state[2] += c;
        state[3] += d;
        state[4] += e;
        state[5] += f;
        state[6] += g;
        state[7] += h;
    }

    std::array<std::uint32_t, 8> state = {0x6a09e667, 0xbb67ae85, 0x3c6ef372, 0xa54ff53a, 0x510e527f, 0x9b05688c, 0x1f83d9ab, 0x5be0cd19};
    std::array<std::uint8_t, 64> block{};
    std::size_t blockSize = 0;
    std::uint64_t totalBytes = 0;
};

}  // namespace utility
}  // namespace dai
