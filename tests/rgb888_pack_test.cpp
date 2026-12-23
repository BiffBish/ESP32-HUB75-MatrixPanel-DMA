// PC test of src/hub75_rgb888_pack.hpp: the packed DMA words must equal what
// the pixel-at-a-time code it replaced wrote, bit for bit, for every depth the
// tables hold, with and without the original ESP32's pair swap, and with the
// row memory skipping rows over a run of frames on two alternating buffers.
//
//   g++ -O2 -std=c++17 -Wall -I../src rgb888_pack_test.cpp -o rgb888_pack_test && ./rgb888_pack_test
//
// Also prints how long each takes on this PC (a rough ratio only: the visor's
// costs are different).

#include <chrono>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <vector>

#include "hub75_rgb888_pack.hpp"

namespace
{

constexpr uint16_t kClear = 0xFFC0;  // BITMASK_RGB12_CLEAR

uint32_t g_seed = 12345u;
uint32_t Next()
{
    g_seed = g_seed * 1664525u + 1013904223u;
    return g_seed >> 8;
}

// Something like the library's compensation: a curve, 0 stays 0.
uint16_t Compensate(uint8_t v, int depth)
{
    const unsigned max = (1u << depth) - 1u;
    return static_cast<uint16_t>((static_cast<unsigned>(v) * v * max + 32512u) / 65025u);
}

// The code this replaced (MatrixPanel_I2S_DMA::updateMatrixDMABufferRGB888 at
// 9509525), with the planes as one array per DMA row.
void OldPack(std::vector<std::vector<uint16_t>>& rowData, const uint8_t* rgb, int width, int rowsPerFrame, int depth,
             bool swapPairs)
{
    static uint32_t spreadLo[256], spreadHi[256];
    for (int v = 0; v < 256; ++v)
    {
        const uint16_t value = Compensate(static_cast<uint8_t>(v), depth);
        uint32_t lo = 0, hi = 0;
        for (int d = 0; d < depth; ++d)
            if ((value >> d) & 1u)
            {
                if (d < 4) lo |= 1u << (8u * d);
                else hi |= 1u << (8u * (d - 4u));
            }
        spreadLo[v] = lo, spreadHi[v] = hi;
    }
    const size_t rowStride = static_cast<size_t>(width) * 3u;
    uint16_t* planes[12];
    for (int row = 0; row < rowsPerFrame; ++row)
    {
        for (int d = 0; d < depth; ++d) planes[d] = rowData[row].data() + static_cast<size_t>(d) * width;
        const uint8_t* top = rgb + static_cast<size_t>(row) * rowStride;
        const uint8_t* bottom = top + static_cast<size_t>(rowsPerFrame) * rowStride;
        for (int x = 0; x < width; ++x)
        {
            const uint32_t lo = spreadLo[top[0]] | (spreadLo[top[1]] << 1) | (spreadLo[top[2]] << 2)
                                | (spreadLo[bottom[0]] << 3) | (spreadLo[bottom[1]] << 4) | (spreadLo[bottom[2]] << 5);
            const uint32_t hi = spreadHi[top[0]] | (spreadHi[top[1]] << 1) | (spreadHi[top[2]] << 2)
                                | (spreadHi[bottom[0]] << 3) | (spreadHi[bottom[1]] << 4) | (spreadHi[bottom[2]] << 5);
            top += 3;
            bottom += 3;
            const int fx = swapPairs ? ((x & 1) ? x - 1 : x + 1) : x;
            for (int d = 0; d < depth; ++d)
            {
                const uint32_t source = d < 4 ? lo : hi;
                const uint16_t bits = static_cast<uint16_t>((source >> (8u * (d & 3u))) & 0x3Fu);
                uint16_t& word = planes[d][fx];
                word = static_cast<uint16_t>((word & kClear) | bits);
            }
        }
    }
}

int NewPack(std::vector<std::vector<uint16_t>>& rowData, const uint8_t* rgb, int width, int rowsPerFrame, int depth,
            bool swapPairs, hub75_pack::RowMemory* memory)
{
    static hub75_pack::SpreadTables tables;
    tables.Build(static_cast<uint8_t>(depth), [depth](uint8_t v) { return Compensate(v, depth); });
    return hub75_pack::PackFrame(
        rgb, width, rowsPerFrame, depth, tables, swapPairs, memory,
        [&](int row, uint16_t** planes) {
            for (int d = 0; d < depth; ++d) planes[d] = rowData[row].data() + static_cast<size_t>(d) * width;
        },
        [](int, uint16_t**) {});
}

// A frame like a face: mostly black, some lit runs, a little noise.
void RandomFrame(std::vector<uint8_t>& rgb, int width, int height, int litPercent)
{
    for (int y = 0; y < height; ++y)
        for (int x = 0; x < width;)
        {
            const int run = 1 + static_cast<int>(Next() % 24);
            const bool lit = static_cast<int>(Next() % 100) < litPercent;
            for (int i = 0; i < run && x < width; ++i, ++x)
                for (int c = 0; c < 3; ++c)
                    rgb[(static_cast<size_t>(y) * width + x) * 3 + c] = lit ? static_cast<uint8_t>(Next()) : uint8_t{0};
        }
}

// A filled or blacked-out box somewhere: what a face's parts do from frame to frame.
void Box(std::vector<uint8_t>& rgb, int width, int height, bool lit)
{
    const int w = 1 + static_cast<int>(Next() % 90), h = 1 + static_cast<int>(Next() % 12);
    const int x0 = static_cast<int>(Next() % width), y0 = static_cast<int>(Next() % height);
    for (int y = y0; y < y0 + h && y < height; ++y)
        for (int x = x0; x < x0 + w && x < width; ++x)
            for (int c = 0; c < 3; ++c)
                rgb[(static_cast<size_t>(y) * width + x) * 3 + c] = lit ? static_cast<uint8_t>(Next() | 1u) : uint8_t{0};
}

std::vector<std::vector<uint16_t>> RandomBuffer(int width, int rowsPerFrame, int depth)
{
    std::vector<std::vector<uint16_t>> rows(rowsPerFrame, std::vector<uint16_t>(static_cast<size_t>(width) * depth));
    for (auto& row : rows)
        for (uint16_t& word : row) word = static_cast<uint16_t>(Next());  // control bits and old colours
    return rows;
}

} // namespace

int main()
{
    int checks = 0, failures = 0;

    // ---- Every row written: the same words as before ----
    for (int depth = 1; depth <= 8; ++depth)
        for (int width : {64, 126, 128, 192, 256, 320})
            for (int rowsPerFrame : {8, 16, 32})
                for (int swap = 0; swap < 2; ++swap)
                    for (int lit : {0, 30, 100})
                    {
                        std::vector<uint8_t> rgb(static_cast<size_t>(width) * rowsPerFrame * 2 * 3);
                        RandomFrame(rgb, width, rowsPerFrame * 2, lit);
                        auto before = RandomBuffer(width, rowsPerFrame, depth);
                        auto after = before;
                        OldPack(before, rgb.data(), width, rowsPerFrame, depth, swap != 0);
                        NewPack(after, rgb.data(), width, rowsPerFrame, depth, swap != 0, nullptr);
                        ++checks;
                        if (before != after)
                        {
                            ++failures;
                            std::printf("DIFFERENT: depth %d width %d rows %d swap %d lit %d\n", depth, width, rowsPerFrame,
                                        swap, lit);
                        }
                    }

    // ---- The row memory: two buffers in turn, frames that change a few rows ----
    {
        const int width = 256, rowsPerFrame = 16, depth = 6;
        std::vector<uint8_t> rgb(static_cast<size_t>(width) * rowsPerFrame * 2 * 3);
        RandomFrame(rgb, width, rowsPerFrame * 2, 30);
        std::vector<std::vector<uint16_t>> expect[2] = {RandomBuffer(width, rowsPerFrame, depth),
                                                        RandomBuffer(width, rowsPerFrame, depth)};
        std::vector<std::vector<uint16_t>> got[2] = {expect[0], expect[1]};
        std::vector<hub75_pack::RowMemory::Row> kept[2] = {std::vector<hub75_pack::RowMemory::Row>(rowsPerFrame),
                                                           std::vector<hub75_pack::RowMemory::Row>(rowsPerFrame)};
        hub75_pack::RowMemory memory[2];
        for (int b = 0; b < 2; ++b) memory[b].row = kept[b].data(), memory[b].rows = rowsPerFrame;
        long written = 0, possible = 0;
        for (int frame = 0; frame < 20000; ++frame)
        {
            const int buffer = frame & 1;
            // Change a few panel rows (sometimes none, sometimes all); now and
            // then something else writes the buffer and the memory is told.
            const int kind = static_cast<int>(Next() % 20);
            if (kind == 0)
                RandomFrame(rgb, width, rowsPerFrame * 2, 40);
            else if (kind == 1)
                std::memset(rgb.data(), 0, rgb.size());  // a black frame: then boxes come and go on it
            else if (kind < 12)
                for (int n = 1 + static_cast<int>(Next() % 3); n > 0; --n) Box(rgb, width, rowsPerFrame * 2, Next() % 3 != 0);
            else if (kind > 13)
                for (int n = static_cast<int>(Next() % 4); n > 0; --n)
                {
                    const int y = static_cast<int>(Next() % (rowsPerFrame * 2));
                    const int x = static_cast<int>(Next() % width);
                    rgb[(static_cast<size_t>(y) * width + x) * 3 + Next() % 3] ^= static_cast<uint8_t>(1u << (Next() % 8));
                }
            if (Next() % 97 == 0)
            {
                for (auto& row : got[buffer])
                    for (uint16_t& word : row) word = static_cast<uint16_t>(Next());
                expect[buffer] = got[buffer];
                memory[buffer].Forget();
            }
            OldPack(expect[buffer], rgb.data(), width, rowsPerFrame, depth, false);
            written += NewPack(got[buffer], rgb.data(), width, rowsPerFrame, depth, false, &memory[buffer]);
            possible += rowsPerFrame;
            ++checks;
            if (expect[buffer] != got[buffer])
            {
                ++failures;
                std::printf("DIFFERENT with the row memory at frame %d\n", frame);
                break;
            }
        }
        std::printf("row memory: wrote to %ld of %ld rows over 20000 frames\n", written, possible);
    }

    // ---- Rough timing on this PC: a 256 x 32 frame, 6 planes ----
    {
        const int width = 256, rowsPerFrame = 16, depth = 6, runs = 2000;
        for (int lit : {30, 100})
        {
            std::vector<uint8_t> rgb(static_cast<size_t>(width) * rowsPerFrame * 2 * 3);
            RandomFrame(rgb, width, rowsPerFrame * 2, lit);
            auto buffer = RandomBuffer(width, rowsPerFrame, depth);
            using Clock = std::chrono::high_resolution_clock;
            const auto t0 = Clock::now();
            for (int i = 0; i < runs; ++i) OldPack(buffer, rgb.data(), width, rowsPerFrame, depth, false);
            const auto t1 = Clock::now();
            for (int i = 0; i < runs; ++i) NewPack(buffer, rgb.data(), width, rowsPerFrame, depth, false, nullptr);
            const auto t2 = Clock::now();
            std::printf("%3d%% lit: old %.1f us, new %.1f us a frame (PC)\n", lit,
                        std::chrono::duration<double, std::micro>(t1 - t0).count() / runs,
                        std::chrono::duration<double, std::micro>(t2 - t1).count() / runs);
        }
    }

    std::printf("%d checks, %d failures\n", checks, failures);
    return failures ? 1 : 0;
}
