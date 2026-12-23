#pragma once
// Packing a whole RGB888 frame into the DMA bit-planes
// (MatrixPanel_I2S_DMA::updateMatrixDMABufferRGB888). On its own, with nothing
// of the ESP in it, so a PC test runs the very code the panels get
// (tests/rgb888_pack_test.cpp).
//
// A DMA row holds two panel rows (the top and bottom halves scan together):
// for each bit-plane, one 16-bit word a pixel, whose low six bits are that
// plane's R1 G1 B1 R2 G2 B2 and whose other bits (row address, latch, output
// enable) are the library's and must be kept.
//
// What makes it quick on an ESP32-S3:
//
//  - Work that need not be done. A DMA buffer keeps what it was last packed
//    with, so each has a RowMemory: a fingerprint of every DMA row's pixels,
//    and which stretches of it (32 pixels) held any colour. A row whose
//    fingerprint is unchanged is left alone; in one that changed, a stretch
//    that is black now and was black then is too. Most frames of a face change
//    a few rows, and most of a face is black. (With two DMA buffers each has
//    its own memory: the one being written last held the frame before last.)
//
//  - A stretch is packed in two steps. First each pixel's colour values become
//    two words holding every plane's six bits (the spread table; a black
//    half-pixel skips its lookups). Then each plane is one tight loop over
//    those words: load, take six bits, merge, store. Done a pixel at a time
//    across the planes instead, the loop needs a pointer a plane and the
//    compiler keeps them in memory.

#include <cstddef>
#include <cstdint>
#include <cstring>

namespace hub75_pack
{

constexpr unsigned kColourBits = 0x3Fu;  // R1 G1 B1 R2 G2 B2 in a DMA word
constexpr int kMaxTablePlanes = 8;       // what two 32-bit spread words hold
constexpr int kStretch = 32;             // pixels packed, or skipped, together
constexpr int kTrackedStretches = 32;    // a row's first stretches have a bit each in RowMemory

// Every plane's bits for one value: bit d of it at bit 8 * d of `lo` (planes
// 0 .. 3) or 8 * (d - 4) of `hi` (4 .. 7).
struct Spread
{
    uint32_t lo, hi;
};

// For each 8-bit colour value: its brightness-compensated value, spread.
// OR-ing a pixel's six, each shifted by its place among the six colour bits,
// gives every plane's six bits at once. (The two words sit together: a colour
// value is one place to look, and one table address to keep.)
struct SpreadTables
{
    Spread of[256];
    uint8_t depth = 0;         // the planes they were built for (0: not built)
    bool blackIsZero = false;  // value 0 gives no bits: a black pixel needs no lookup

    // `compensate(v)`: the library's brightness compensation of one colour value.
    template <class Compensate>
    void Build(uint8_t planes, Compensate&& compensate)
    {
        for (int v = 0; v < 256; ++v)
        {
            const uint32_t value = static_cast<uint32_t>(compensate(static_cast<uint8_t>(v)));
            uint32_t low = 0, high = 0;
            for (unsigned d = 0; d < planes && d < static_cast<unsigned>(kMaxTablePlanes); ++d)
            {
                if (!((value >> d) & 1u)) continue;
                if (d < 4) low |= 1u << (8u * d);
                else high |= 1u << (8u * (d - 4u));
            }
            of[v].lo = low;
            of[v].hi = high;
        }
        depth = planes;
        blackIsZero = of[0].lo == 0 && of[0].hi == 0;
    }
};

namespace detail
{
// One plane of `count` pixels: its six colour bits, from bit `Shift` of each
// pixel's spread word (`word`, then every second one), into the DMA words
// (their other bits kept).
template <unsigned Shift>
inline void PutPlane(uint16_t* out, const uint32_t* word, int count)
{
#if defined(__GNUC__) && !defined(__clang__)
#pragma GCC unroll 4
#endif
    for (int i = 0; i < count; ++i)
        out[i] = static_cast<uint16_t>((out[i] & ~kColourBits) | ((word[2 * i] >> Shift) & kColourBits));
}

// Three colour values of one panel row's pixel, spread: R at bit 0 of each
// plane's field, G at 1, B at 2.
inline Spread Half(const Spread* of, const uint8_t* rgb)
{
    const Spread& r = of[rgb[0]];
    const Spread& g = of[rgb[1]];
    const Spread& b = of[rgb[2]];
    return {r.lo | (g.lo << 1) | (b.lo << 2), r.hi | (g.hi << 1) | (b.hi << 2)};
}

inline bool AllZero(const uint8_t* p, size_t bytes)
{
    size_t i = 0;
    if ((reinterpret_cast<uintptr_t>(p) & 3u) == 0)
    {
        const uint32_t* words = reinterpret_cast<const uint32_t*>(p);
        for (; i + 4 <= bytes; i += 4)
            if (*words++) return false;
    }
    for (; i < bytes; ++i)
        if (p[i]) return false;
    return true;
}

// `count` pixels (at most kStretch) of the top and bottom panel rows into the
// planes, from their words at `x`.
inline void PackStretch(uint16_t* const* planes, int depth, int x, const uint8_t* top, const uint8_t* bottom, int count,
                        const SpreadTables& tables, bool swapPairs)
{
    Spread words[kStretch];
    const Spread* const of = tables.of;
    if (tables.blackIsZero)
    {
        for (int i = 0; i < count; ++i, top += 3, bottom += 3)
        {
            Spread word = {0, 0};
            if (top[0] | top[1] | top[2]) word = Half(of, top);
            if (bottom[0] | bottom[1] | bottom[2])
            {
                const Spread lower = Half(of, bottom);
                word.lo |= lower.lo << 3;
                word.hi |= lower.hi << 3;
            }
            words[i] = word;
        }
    }
    else
    {
        for (int i = 0; i < count; ++i, top += 3, bottom += 3)
        {
            const Spread upper = Half(of, top), lower = Half(of, bottom);
            words[i] = {upper.lo | (lower.lo << 3), upper.hi | (lower.hi << 3)};
        }
    }
    if (swapPairs)
    {
        // The original ESP32's I2S FIFO sends each pair of words in reverse.
        for (int i = 0; i + 1 < count; i += 2)
        {
            const Spread first = words[i];
            words[i] = words[i + 1];
            words[i + 1] = first;
        }
    }
    for (int d = 0; d < depth; ++d)
    {
        uint16_t* const out = planes[d] + x;
        const uint32_t* const word = d < 4 ? &words[0].lo : &words[0].hi;
        switch (d & 3)
        {
        case 0: PutPlane<0>(out, word, count); break;
        case 1: PutPlane<8>(out, word, count); break;
        case 2: PutPlane<16>(out, word, count); break;
        default: PutPlane<24>(out, word, count); break;
        }
    }
}
} // namespace detail

constexpr uint32_t kAllLit = 0xFFFFFFFFu;

// One DMA row: `width` pixels of the top and bottom panel rows (RGB888) into
// planes[0 .. depth - 1]. `swapPairs`: the original ESP32's order (above).
//
// `wasLit`: bit s set when stretch s of this row may hold colour in the
// buffer (kAllLit when it is not known). A stretch that is black now and
// held none is skipped. Returns the same for what the row holds now.
inline uint32_t PackRow(uint16_t* const* planes, int depth, const uint8_t* top, const uint8_t* bottom, int width,
                        const SpreadTables& tables, bool swapPairs, uint32_t wasLit = kAllLit)
{
    uint32_t lit = 0;
    for (int x = 0, stretch = 0; x < width; x += kStretch, ++stretch)
    {
        const int count = width - x < kStretch ? width - x : kStretch;
        const uint8_t* const upper = top + static_cast<size_t>(x) * 3u;
        const uint8_t* const lower = bottom + static_cast<size_t>(x) * 3u;
        const bool tracked = stretch < kTrackedStretches;
        const uint32_t bit = tracked ? 1u << stretch : 0u;
        // (Only where black packs to nothing can a black stretch be told from its pixels.)
        const bool black = tables.blackIsZero && detail::AllZero(upper, static_cast<size_t>(count) * 3u)
                           && detail::AllZero(lower, static_cast<size_t>(count) * 3u);
        if (!black) lit |= bit;
        if (black && tracked && !(wasLit & bit)) continue;
        detail::PackStretch(planes, depth, x, upper, lower, count, tables, swapPairs);
    }
    return lit;
}

// A fingerprint of a DMA row's pixels: 64 bits from two different mixes of its
// 32-bit words. Two rows that differ in one word never share the first half
// (each step is one-to-one in its state); any other pair shares both halves
// once in 2^64 tries.
inline uint64_t RowFingerprint(const uint8_t* top, const uint8_t* bottom, size_t bytes)
{
    uint32_t a = 0x811C9DC5u, b = 0x9E3779B9u;
    const auto mix = [&](const uint8_t* p) {
        size_t i = 0;
        if ((reinterpret_cast<uintptr_t>(p) & 3u) == 0)
        {
            const uint32_t* words = reinterpret_cast<const uint32_t*>(p);
            for (; i + 4 <= bytes; i += 4)
            {
                const uint32_t w = *words++;
                a = (a ^ w) * 0x01000193u;
                b = ((b << 5) | (b >> 27)) + w;
            }
        }
        for (; i < bytes; ++i)
        {
            const uint32_t w = p[i];
            a = (a ^ w) * 0x01000193u;
            b = ((b << 5) | (b >> 27)) + w;
        }
    };
    mix(top);
    mix(bottom);
    return (static_cast<uint64_t>(a) << 32) | b;
}

// What one DMA buffer was last packed with, a DMA row at a time. Forget() when
// anything else writes colours into that buffer (a clear, a pixel, a fill), or
// the tables change.
struct RowMemory
{
    struct Row
    {
        uint64_t fingerprint = 0;
        uint32_t lit = kAllLit;  // PackRow's
    };
    Row* row = nullptr;  // `rows` of them, the caller's
    int rows = 0;
    bool known = false;  // they say what the buffer holds

    void Forget() { known = false; }
};

// The whole frame: `rows` DMA rows of `width` pixels from `rgb` (RGB888, the
// top halves' rows first, then the bottom halves'). planesOf(row, planes)
// fills planes[0 .. depth - 1] with that DMA row's plane pointers;
// packed(row, planes) is called after a row was written to (a cache
// write-back, where the buffers need one). Returns how many rows it wrote to.
//
// `memory`: the buffer's (null: everything is written).
template <class PlanesOf, class Packed>
inline int PackFrame(const uint8_t* rgb, int width, int rows, int depth, const SpreadTables& tables, bool swapPairs,
                     RowMemory* memory, PlanesOf&& planesOf, Packed&& packed)
{
    const size_t rowBytes = static_cast<size_t>(width) * 3u;
    const bool remember = memory && memory->row && memory->rows >= rows;
    const bool known = remember && memory->known;
    uint16_t* planes[kMaxTablePlanes];
    int written = 0;
    for (int row = 0; row < rows; ++row)
    {
        const uint8_t* const top = rgb + static_cast<size_t>(row) * rowBytes;
        const uint8_t* const bottom = top + static_cast<size_t>(rows) * rowBytes;
        uint32_t wasLit = kAllLit;
        if (remember)
        {
            RowMemory::Row& kept = memory->row[row];
            const uint64_t fingerprint = RowFingerprint(top, bottom, rowBytes);
            if (known && kept.fingerprint == fingerprint) continue;
            kept.fingerprint = fingerprint;
            if (known) wasLit = kept.lit;
        }
        planesOf(row, planes);
        const uint32_t lit = PackRow(planes, depth, top, bottom, width, tables, swapPairs, wasLit);
        if (remember) memory->row[row].lit = lit;
        packed(row, planes);
        ++written;
    }
    if (remember) memory->known = true;
    return written;
}

} // namespace hub75_pack
