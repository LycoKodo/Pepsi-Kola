// Laptop check of the run log's buffer (runlog::Ring, include/runlog.hpp). No PROS needed:
//   c++ -std=c++20 -Iinclude tools/runlog_selftest.cpp -o /tmp/runlog_selftest && /tmp/runlog_selftest
// Prints "selftest passed: N checks" or the first check that failed.
#include <cstdio>
#include <cstdlib>
#include <string>

#include "runlog.hpp"

static int checks = 0;
#define CHECK(what)                                                              \
    do {                                                                         \
        checks++;                                                                \
        if (!(what)) {                                                           \
            std::printf("FAILED line %d: %s\n", __LINE__, #what);                \
            return 1;                                                            \
        }                                                                        \
    } while (0)

int main() {
    // 1. what goes in comes out, in order, across many wrap-arounds, taken in pieces of odd sizes
    {
        static runlog::Ring<64> ring;
        std::string in, out;
        unsigned seed = 12345;
        for (int i = 0; i < 5000; i++) {
            seed = seed * 1103515245u + 12345u;
            char line[40];
            const int length = std::snprintf(line, sizeof(line), "[%d] line %u\n", i, (seed >> 16) % 100000);
            if (ring.put(line, length)) in.append(line, length);
            seed = seed * 1103515245u + 12345u;
            char piece[16];
            const std::size_t got = ring.take(piece, 1 + (seed >> 16) % 15);
            out.append(piece, got);
        }
        char rest[64];
        out.append(rest, ring.take(rest, sizeof(rest)));
        CHECK(in == out);
        CHECK(ring.used == 0);
        CHECK(in.size() > 20000); // most lines fitted
    }
    // 2. a line that does not fit is dropped whole and counted; what was there is untouched
    {
        static runlog::Ring<16> ring;
        CHECK(ring.put("0123456789", 10));
        CHECK(!ring.put("abcdefg", 7)); // 6 free
        CHECK(ring.dropped == 1);
        CHECK(ring.used == 10);
        CHECK(ring.put("abcdef", 6)); // exactly full
        CHECK(!ring.put("x", 1));
        CHECK(ring.takeDropped() == 2);
        CHECK(ring.takeDropped() == 0);
        char out[16];
        CHECK(ring.take(out, 16) == 16);
        CHECK(std::string(out, 16) == "0123456789abcdef");
        CHECK(ring.take(out, 16) == 0);
    }
    // 3. wrap-around inside one put and one take
    {
        static runlog::Ring<8> ring;
        char out[8];
        CHECK(ring.put("abcdef", 6));
        CHECK(ring.take(out, 5) == 5);
        CHECK(ring.put("123456", 6)); // wraps: 3 at the end, 3 at the start
        CHECK(ring.used == 7);
        CHECK(ring.take(out, 8) == 7);
        CHECK(std::string(out, 7) == "f123456");
        CHECK(ring.put("", 0));
        CHECK(!ring.put("123456789", 9)); // longer than the whole buffer
        CHECK(ring.takeDropped() == 1);
    }
    std::printf("selftest passed: %d checks\n", checks);
    return 0;
}
