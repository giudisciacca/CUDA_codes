// Minimal PNG reader: DEFLATE (RFC 1951), zlib (RFC 1950) and PNG scanline filters.

#include "slam/dataset.hpp"

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <fstream>
#include <iterator>
#include <stdexcept>

namespace slam {
namespace {

using Bytes = std::vector<std::uint8_t>;

[[noreturn]] void corrupt(const char* what) { throw std::runtime_error(what); }

// DEFLATE stores bits starting from the least significant one.
class BitReader {
public:
    BitReader(const std::uint8_t* data, std::size_t size) : data_(data), size_(size) {}

    unsigned bits(int count) {
        while (available_ < count) {
            if (at_ == size_) corrupt("truncated compressed data");
            buffer_ |= static_cast<std::uint64_t>(data_[at_++]) << available_;
            available_ += 8;
        }
        const auto value = static_cast<unsigned>(buffer_ & ((1u << count) - 1));
        buffer_ >>= count;
        available_ -= count;
        return value;
    }

    // Drops the rest of the current byte. bits() never holds a whole unread byte.
    void alignToByte() {
        buffer_ = 0;
        available_ = 0;
    }

    void copyTo(Bytes& out, std::size_t count) {
        if (count > size_ - at_) corrupt("truncated compressed data");
        out.insert(out.end(), data_ + at_, data_ + at_ + count);
        at_ += count;
    }

private:
    const std::uint8_t* data_;
    std::size_t size_, at_ = 0;
    std::uint64_t buffer_ = 0;
    int available_ = 0;
};

// Canonical Huffman code, stored as symbols sorted by code length.
class Huffman {
public:
    Huffman(const std::uint8_t* lengths, int count) : symbols_(count) {
        for (int i = 0; i < count; ++i) ++counts_[lengths[i]];
        counts_[0] = 0;
        int left = 1;
        for (int length = 1; length <= 15; ++length) {
            left = 2 * left - counts_[length];
            if (left < 0) corrupt("invalid Huffman code");
        }
        int offsets[16] = {};
        for (int length = 1; length < 15; ++length)
            offsets[length + 1] = offsets[length] + counts_[length];
        for (int i = 0; i < count; ++i)
            if (lengths[i]) symbols_[offsets[lengths[i]]++] = i;
    }

    int decode(BitReader& in) const {
        int code = 0, first = 0, index = 0;
        for (int length = 1; length <= 15; ++length) {
            code |= static_cast<int>(in.bits(1));
            if (code - first < counts_[length]) return symbols_[index + code - first];
            index += counts_[length];
            first = (first + counts_[length]) << 1;
            code <<= 1;
        }
        corrupt("invalid Huffman symbol");
    }

private:
    int counts_[16] = {};
    std::vector<int> symbols_;
};

void inflateBlock(BitReader& in, const Huffman& literals, const Huffman& distances, Bytes& out,
                  std::size_t limit) {
    static const int lengthBase[] = {3,  4,  5,  6,  7,  8,  9,  10, 11,  13,  15,  17,  19,  23, 27,
                                     31, 35, 43, 51, 59, 67, 83, 99, 115, 131, 163, 195, 227, 258};
    static const int lengthExtra[] = {0, 0, 0, 0, 0, 0, 0, 0, 1, 1, 1, 1, 2, 2, 2,
                                      2, 3, 3, 3, 3, 4, 4, 4, 4, 5, 5, 5, 5, 0};
    static const int distBase[] = {1,   2,   3,   4,   5,   7,    9,    13,   17,   25,
                                   33,  49,  65,  97,  129, 193,  257,  385,  513,  769,
                                   1025, 1537, 2049, 3073, 4097, 6145, 8193, 12289, 16385, 24577};
    static const int distExtra[] = {0, 0, 0, 0, 1, 1, 2, 2,  3,  3,  4,  4,  5,  5,  6,
                                    6, 7, 7, 8, 8, 9, 9, 10, 10, 11, 11, 12, 12, 13, 13};
    while (true) {
        const int symbol = literals.decode(in);
        if (symbol == 256) return;
        if (symbol < 256) {
            if (out.size() == limit) corrupt("too much image data");
            out.push_back(static_cast<std::uint8_t>(symbol));
            continue;
        }
        if (symbol > 285) corrupt("invalid length symbol");
        const std::size_t length =
            lengthBase[symbol - 257] + in.bits(lengthExtra[symbol - 257]);
        const int d = distances.decode(in);
        if (d > 29) corrupt("invalid distance symbol");
        const std::size_t distance = distBase[d] + in.bits(distExtra[d]);
        if (distance > out.size()) corrupt("invalid distance");
        if (length > limit - out.size()) corrupt("too much image data");
        // Byte by byte: source and destination may overlap.
        for (std::size_t i = 0; i < length; ++i) out.push_back(out[out.size() - distance]);
    }
}

void inflateDynamicBlock(BitReader& in, Bytes& out, std::size_t limit) {
    static const int order[19] = {16, 17, 18, 0, 8,  7, 9,  6, 10, 5,
                                  11, 4,  12, 3, 13, 2, 14, 1, 15};
    const int literalCount = in.bits(5) + 257;
    const int distanceCount = in.bits(5) + 1;
    const int codeCount = in.bits(4) + 4;
    if (literalCount > 286 || distanceCount > 30) corrupt("invalid Huffman table");

    std::uint8_t codeLengths[19] = {};
    for (int i = 0; i < codeCount; ++i)
        codeLengths[order[i]] = static_cast<std::uint8_t>(in.bits(3));
    const Huffman codes(codeLengths, 19);

    std::uint8_t lengths[286 + 30] = {};
    const int total = literalCount + distanceCount;
    for (int i = 0; i < total;) {
        const int symbol = codes.decode(in);
        if (symbol < 16) {
            lengths[i++] = static_cast<std::uint8_t>(symbol);
            continue;
        }
        std::uint8_t value = 0;
        int repeat;
        if (symbol == 16) {
            if (i == 0) corrupt("invalid Huffman table");
            value = lengths[i - 1];
            repeat = 3 + in.bits(2);
        } else {
            repeat = symbol == 17 ? 3 + in.bits(3) : 11 + in.bits(7);
        }
        if (repeat > total - i) corrupt("invalid Huffman table");
        while (repeat--) lengths[i++] = value;
    }
    inflateBlock(in, Huffman(lengths, literalCount), Huffman(lengths + literalCount, distanceCount),
                 out, limit);
}

// Decompresses a zlib stream that must contain exactly `expected` bytes.
Bytes inflateZlib(const Bytes& data, std::size_t expected) {
    if (data.size() < 6 || (data[0] & 15) != 8 || (data[0] * 256 + data[1]) % 31 != 0 ||
        (data[1] & 32))
        corrupt("invalid zlib header");
    BitReader in(data.data() + 2, data.size() - 2);
    Bytes out;
    out.reserve(expected);

    bool last = false;
    while (!last) {
        last = in.bits(1) != 0;
        const unsigned type = in.bits(2);
        if (type == 0) {
            in.alignToByte();
            const unsigned length = in.bits(16);
            if ((in.bits(16) ^ 0xFFFFu) != length) corrupt("invalid stored block");
            if (length > expected - out.size()) corrupt("too much image data");
            in.copyTo(out, length);
        } else if (type == 1) {
            std::uint8_t lengths[288 + 30];
            std::fill(lengths, lengths + 144, std::uint8_t{8});
            std::fill(lengths + 144, lengths + 256, std::uint8_t{9});
            std::fill(lengths + 256, lengths + 280, std::uint8_t{7});
            std::fill(lengths + 280, lengths + 288, std::uint8_t{8});
            std::fill(lengths + 288, lengths + 318, std::uint8_t{5});
            inflateBlock(in, Huffman(lengths, 288), Huffman(lengths + 288, 30), out, expected);
        } else if (type == 2) {
            inflateDynamicBlock(in, out, expected);
        } else {
            corrupt("invalid block type");
        }
    }
    if (out.size() != expected) corrupt("not enough image data");

    in.alignToByte();
    std::uint32_t stored = 0;
    for (int i = 0; i < 4; ++i) stored = stored << 8 | in.bits(8);
    std::uint32_t a = 1, b = 0;  // Adler-32
    for (const auto byte : out) {
        a = (a + byte) % 65521;
        b = (b + a) % 65521;
    }
    if (stored != (b << 16 | a)) corrupt("checksum mismatch");
    return out;
}

std::uint32_t bigEndian32(const std::uint8_t* p) {
    return std::uint32_t{p[0]} << 24 | std::uint32_t{p[1]} << 16 | std::uint32_t{p[2]} << 8 | p[3];
}

int paeth(int left, int up, int upLeft) {
    const int p = left + up - upLeft;
    const int a = std::abs(p - left), b = std::abs(p - up), c = std::abs(p - upLeft);
    if (a <= b && a <= c) return left;
    return b <= c ? up : upLeft;
}

Image decodePng(const Bytes& file) {
    static const std::uint8_t signature[8] = {137, 80, 78, 71, 13, 10, 26, 10};
    if (file.size() < 8 || std::memcmp(file.data(), signature, 8) != 0) corrupt("not a PNG file");

    std::uint32_t width = 0, height = 0;
    std::size_t channels = 0, sampleBytes = 0;
    Bytes compressed;
    bool ended = false;
    for (std::size_t at = 8; !ended;) {
        if (file.size() - at < 12) corrupt("truncated PNG file");
        const std::size_t length = bigEndian32(&file[at]);
        if (length > file.size() - at - 12) corrupt("truncated PNG file");
        const std::uint8_t* type = &file[at + 4];
        const std::uint8_t* body = type + 4;
        if (std::memcmp(type, "IHDR", 4) == 0) {
            if (length != 13) corrupt("invalid PNG header");
            width = bigEndian32(body);
            height = bigEndian32(body + 4);
            const int depth = body[8], color = body[9];
            if (width == 0 || height == 0 || width > 32768 || height > 32768)
                corrupt("invalid image size");
            if ((depth != 8 && depth != 16) || (color != 0 && color != 2) || body[12] != 0)
                corrupt("unsupported PNG: need non-interlaced gray or RGB, 8 or 16 bit");
            channels = color == 0 ? 1 : 3;
            sampleBytes = depth / 8;
        } else if (std::memcmp(type, "IDAT", 4) == 0) {
            compressed.insert(compressed.end(), body, body + length);
        } else if (std::memcmp(type, "IEND", 4) == 0) {
            ended = true;
        }
        at += length + 12;
    }
    if (channels == 0) corrupt("missing PNG header");

    const std::size_t pixelBytes = channels * sampleBytes;
    const std::size_t rowBytes = width * pixelBytes;
    Bytes raw = inflateZlib(compressed, (rowBytes + 1) * height);

    Image image;
    image.width = static_cast<int>(width);
    image.height = static_cast<int>(height);
    image.pixels.resize(std::size_t{width} * height);
    const Bytes zeros(rowBytes, 0);
    const std::uint8_t* previous = zeros.data();
    for (std::size_t y = 0; y < height; ++y) {
        const int filter = raw[y * (rowBytes + 1)];
        std::uint8_t* row = &raw[y * (rowBytes + 1) + 1];
        if (filter > 4) corrupt("invalid PNG filter");
        for (std::size_t i = 0; i < rowBytes; ++i) {
            const int left = i >= pixelBytes ? row[i - pixelBytes] : 0;
            const int up = previous[i];
            const int upLeft = i >= pixelBytes ? previous[i - pixelBytes] : 0;
            int prediction = 0;
            if (filter == 1) prediction = left;
            else if (filter == 2) prediction = up;
            else if (filter == 3) prediction = (left + up) / 2;
            else if (filter == 4) prediction = paeth(left, up, upLeft);
            row[i] = static_cast<std::uint8_t>(row[i] + prediction);
        }
        for (std::size_t x = 0; x < width; ++x) {
            // 16-bit samples are big-endian: the first byte is the most significant.
            const std::uint8_t* p = row + x * pixelBytes;
            image.pixels[y * width + x] =
                channels == 1 ? p[0]
                              : static_cast<std::uint8_t>((299 * p[0] + 587 * p[sampleBytes] +
                                                           114 * p[2 * sampleBytes] + 500) / 1000);
        }
        previous = row;
    }
    return image;
}

}  // namespace

Image loadPng(const std::filesystem::path& file) {
    std::ifstream in(file, std::ios::binary);
    if (!in) throw std::runtime_error(file.string() + ": cannot open file");
    const Bytes bytes{std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
    try {
        return decodePng(bytes);
    } catch (const std::runtime_error& error) {
        throw std::runtime_error(file.string() + ": " + error.what());
    }
}

}  // namespace slam
