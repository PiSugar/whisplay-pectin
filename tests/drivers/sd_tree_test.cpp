#include "sd_tree.hpp"
#include <cassert>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <vector>

using namespace pectin;

// Each argument is <tree>:<expected setting>.
int main(int argc, char **argv) {
    assert(argc > 1);
    for (int i = 1; i < argc; ++i) {
        char *expected = strrchr(argv[i], ':');
        assert(expected);
        *expected++ = 0;
        auto *f = fopen(argv[i], "rb");
        assert(f);
        std::vector<uint8_t> bytes(1 << 20);
        const auto size = static_cast<uint32_t>(fread(bytes.data(), 1, bytes.size(), f));
        fclose(f);
        const int got = int(sd::discover({bytes.data(), size}));
        if (got != atoi(expected)) {
            fprintf(stderr, "%s: got %d, expected %s\n", argv[i], got, expected);
            return 1;
        }
    }
    puts("PASS microSD queueing setting from the firmware tree");
}
