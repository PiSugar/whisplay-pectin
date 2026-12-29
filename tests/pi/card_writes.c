// Writes to a microSD card in the built-in slot from several threads, reads it back and compares.
// ERASES THE CARD. It only accepts a card that isn't the startup disk, has the given size and no mounted volume.
// xcrun clang -O2 -Wall -Wextra -Werror card_writes.c -framework IOKit -framework CoreFoundation -o card-writes
// sudo ./card-writes find <size in GB>                    shows the card and changes nothing
// sudo ./card-writes write <size in GB> [MiB] [nosync]    512 MiB by default, then asks the card to save everything
// sudo ./card-writes check <size in GB> <run> [MiB]       compares with what that run wrote
//
// The size is the one printed on the card. To see that a write really is on the card, take it out and put it back
// before the check, as the card itself could otherwise answer from its cache.
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/storage/IOBlockStorageDevice.h>
#include <IOKit/storage/IOMedia.h>
#include <IOKit/storage/IOStorageProtocolCharacteristics.h>
#include <errno.h>
#include <fcntl.h>
#include <inttypes.h>
#include <pthread.h>
#include <stdatomic.h>
#include <stdbool.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/disk.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

#ifndef DRIVER
#define DRIVER "PectinPi5SDHCI"
#define LOCATION kIOPropertyExternalKey
#endif

enum { block = 4096, most_blocks = 256, page = 16384, writers = 8, readers = 8 };

static uint64_t now(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW); }

// Find the card

static io_service_t media_named(const char *bsd) {
    return IOServiceGetMatchingService(kIOMainPortDefault, IOBSDNameMatching(kIOMainPortDefault, 0, bsd));
}

// Whether `entry` is stored on `device`, also through APFS containers. True when that can't be told.
static bool is_on(io_service_t entry, uint64_t device) {
    io_iterator_t parents;
    if (IORegistryEntryCreateIterator(entry, kIOServicePlane,
                                      kIORegistryIterateRecursively | kIORegistryIterateParents, &parents)) return true;
    bool found = false;
    for (io_service_t parent; (parent = IOIteratorNext(parents)); IOObjectRelease(parent)) {
        uint64_t id = 0;
        found |= IORegistryEntryGetRegistryEntryID(parent, &id) || id == device;
    }
    found |= !IOIteratorIsValid(parents);
    IOObjectRelease(parents);
    return found;
}

static bool in_use(uint64_t device) {
    struct statfs *volumes;
    const int count = getmntinfo(&volumes, MNT_NOWAIT);
    bool used = count <= 0, root = false;
    for (int i = 0; i < count; ++i) {
        // Such as /dev/disk3s1, or msdos://disk4s1/BOOT for a file system outside the kernel.
        const char *found = strstr(volumes[i].f_mntfromname, "/disk");
        if (!found || found[5] < '0' || found[5] > '9') continue;
        char bsd[32] = "disk";
        const size_t length = strspn(found + 5, "0123456789s");
        if (length < sizeof bsd - 4) memcpy(bsd + 4, found + 5, length);
        const io_service_t media = media_named(bsd);
        const bool here = !media || is_on(media, device);
        if (media) IOObjectRelease(media);
        root |= !strcmp(volumes[i].f_mntonname, "/");
        if (here) printf("%s is on this card, or can't be told apart from it\n", volumes[i].f_mntonname);
        used |= here;
    }
    if (!root) puts("The startup disk is unknown");
    return used || !root;
}

static bool text_is(CFTypeRef value, CFStringRef expected) {
    return value && CFGetTypeID(value) == CFStringGetTypeID() && CFEqual(value, expected);
}

static bool is_external(io_service_t device) {
    const CFTypeRef protocol = IORegistryEntryCreateCFProperty(device,
        CFSTR(kIOPropertyProtocolCharacteristicsKey), NULL, 0);
    const bool external = protocol && CFGetTypeID(protocol) == CFDictionaryGetTypeID() &&
        text_is(CFDictionaryGetValue(protocol, CFSTR(kIOPropertyPhysicalInterconnectLocationKey)), CFSTR(LOCATION));
    if (protocol) CFRelease(protocol);
    return external;
}

// The whole disk of `device`.
static bool whole_disk(io_service_t device, char *bsd, size_t length, uint64_t *size) {
    io_iterator_t children;
    if (IORegistryEntryCreateIterator(device, kIOServicePlane, kIORegistryIterateRecursively, &children)) return false;
    unsigned found = 0;
    for (io_service_t child; (child = IOIteratorNext(children)); IOObjectRelease(child)) {
        if (found || !IOObjectConformsTo(child, kIOMediaClass)) continue;
        const CFTypeRef name = IORegistryEntryCreateCFProperty(child, CFSTR(kIOBSDNameKey), NULL, 0);
        const CFTypeRef bytes = IORegistryEntryCreateCFProperty(child, CFSTR(kIOMediaSizeKey), NULL, 0);
        found = name && bytes && CFStringGetCString(name, bsd, (CFIndex)length, kCFStringEncodingUTF8) &&
                CFNumberGetValue(bytes, kCFNumberSInt64Type, size);
        if (name) CFRelease(name);
        if (bytes) CFRelease(bytes);
    }
    IOObjectRelease(children);
    return found;
}

// Exactly one disk may fit.
static bool find_card(double gigabytes, char *bsd, size_t length, uint64_t *size) {
    io_iterator_t devices;
    if (IOServiceGetMatchingServices(kIOMainPortDefault, IOServiceMatching(DRIVER), &devices)) return false;
    unsigned cards = 0;
    bool fits = false;
    for (io_service_t device; (device = IOIteratorNext(devices)); IOObjectRelease(device)) {
        ++cards;
        uint64_t id = 0;
        if (IORegistryEntryGetRegistryEntryID(device, &id) || !whole_disk(device, bsd, length, size)) {
            puts("A card without a disk");
            continue;
        }
        const double real = *size / 1e9;
        const bool right_size = real > gigabytes * 0.9 && real < gigabytes * 1.05, external = is_external(device);
        printf("%s: %.1f GB (%" PRIu64 " bytes), %s\n", bsd, real, *size, external ? "external" : "not external");
        if (!right_size) printf("This isn't a %.0f GB card\n", gigabytes);
        fits = right_size && external && !in_use(id);
    }
    IOObjectRelease(devices);
    if (cards != 1) printf("%u cards found, expected 1\n", cards);
    return cards == 1 && fits;
}

// What belongs in a block. Another run or place gives other contents.
static void fill(uint64_t *words, uint32_t run, uint32_t number) {
    uint64_t x = ((uint64_t)run << 32 | number) * 0x9e3779b97f4a7c15 + 1;
    words[0] = (uint64_t)run << 32 | number;
    for (unsigned i = 1; i < block / 8; ++i) {
        x ^= x << 13;
        x ^= x >> 7;
        x ^= x << 17;
        words[i] = x;
    }
}

typedef struct {
    uint32_t first, count;
    atomic_bool written;
} Piece;

typedef struct {
    int disk;
    uint32_t run, pieces;
    Piece *piece;
    uint32_t *order;
    atomic_uint next, writing, bad, failed;
    atomic_ullong checked;
} Work;

static void compare(Work *w, const Piece *p, uint8_t *memory) {
    uint64_t expected[block / 8];
    const size_t bytes = (size_t)p->count * block;
    memset(memory, 0xa5, bytes);
    const ssize_t got = pread(w->disk, memory, bytes, (off_t)p->first * block);
    if (got != (ssize_t)bytes) {
        fprintf(stderr, "Reading block %u failed: %s\n", p->first, got < 0 ? strerror(errno) : "too short");
        ++w->failed;
        return;
    }
    for (uint32_t i = 0; i < p->count; ++i) {
        fill(expected, w->run, p->first + i);
        if (!memcmp(memory + (size_t)i * block, expected, block)) continue;
        if (w->bad++ < 10) {
            uint64_t found;
            memcpy(&found, memory + (size_t)i * block, sizeof found);
            fprintf(stderr, "Block %u is wrong, it starts with %016" PRIx64 "\n", p->first + i, found);
        }
    }
    w->checked += bytes;
}

// Some buffers start where the controller can't reach them directly.
static uint8_t *buffer(unsigned thread) {
    static const unsigned starts[] = {0, 0, 0, 4, 0, 64, 1, 2050};
    void *memory;
    if (posix_memalign(&memory, page, most_blocks * block + page)) exit(1);
    return (uint8_t *)memory + starts[thread % 8];
}

static atomic_uint threads;

static void *write_pieces(void *context) {
    Work *w = context;
    uint8_t *memory = buffer(threads++);
    for (uint32_t i; (i = w->next++) < w->pieces;) {
        Piece *p = &w->piece[w->order[i]];
        uint64_t words[block / 8];
        for (uint32_t b = 0; b < p->count; ++b) {
            fill(words, w->run, p->first + b);
            memcpy(memory + (size_t)b * block, words, block);
        }
        const size_t bytes = (size_t)p->count * block;
        const ssize_t sent = pwrite(w->disk, memory, bytes, (off_t)p->first * block);
        if (sent == (ssize_t)bytes) p->written = true;
        else {
            fprintf(stderr, "Writing block %u failed: %s\n", p->first, sent < 0 ? strerror(errno) : "too short");
            ++w->failed;
        }
    }
    --w->writing;
    return NULL;
}

// While others write.
static void *read_written(void *context) {
    Work *w = context;
    uint8_t *memory = buffer(threads++);
    while (w->writing && w->failed < 10) {
        const Piece *p = &w->piece[arc4random_uniform(w->pieces)];
        if (p->written) compare(w, p, memory);
        else usleep(100);
    }
    return NULL;
}

static void *read_all(void *context) {
    Work *w = context;
    uint8_t *memory = buffer(threads++);
    for (uint32_t i; (i = w->next++) < w->pieces && w->failed < 10;) compare(w, &w->piece[w->order[i]], memory);
    return NULL;
}

static void start(pthread_t *thread, unsigned count, void *(*body)(void *), Work *w) {
    for (unsigned i = 0; i < count; ++i)
        if (pthread_create(&thread[i], NULL, body, w)) { perror("thread"); exit(1); }
}

static void finish(pthread_t *thread, unsigned count) {
    for (unsigned i = 0; i < count; ++i) pthread_join(thread[i], NULL);
}

// Pieces of 4 KiB to 1 MiB in a random order, more small ones than large ones.
static void divide(Work *w, uint32_t blocks) {
    w->piece = calloc(blocks, sizeof *w->piece);
    w->order = calloc(blocks, sizeof *w->order);
    if (!w->piece || !w->order) exit(1);
    for (uint32_t at = 0; at < blocks; ++w->pieces) {
        uint32_t count = 1u << arc4random_uniform(9);
        if (count > blocks - at) count = blocks - at;
        w->piece[w->pieces].first = at;
        w->piece[w->pieces].count = count;
        at += count;
    }
    for (uint32_t i = 0; i < w->pieces; ++i) {
        const uint32_t j = arc4random_uniform(i + 1);
        w->order[i] = w->order[j];
        w->order[j] = i;
    }
}

int main(int argc, char **argv) {
    const char *mode = argc > 2 ? argv[1] : "";
    const bool writing = !strcmp(mode, "write"), checking = !strcmp(mode, "check"), finding = !strcmp(mode, "find");
    const double gigabytes = argc > 2 ? atof(argv[2]) : 0;
    const bool nosync = writing && !strcmp(argv[argc - 1], "nosync");
    const int extra = checking ? 4 : 3, last = argc - nosync;
    const uint32_t run = writing ? arc4random_uniform(999999) + 1 :
                         checking && argc > 3 ? (uint32_t)strtoul(argv[3], NULL, 10) : 0;
    const uint64_t megabytes = last > extra ? strtoull(argv[extra], NULL, 10) : 512;
    if (!(writing || checking || finding) || gigabytes < 1 || (checking && !run) || last > extra + 1 ||
        (finding && argc > 3) || !megabytes || megabytes > 65536) {
        fprintf(stderr, "usage: %s find <size in GB>\n       %s write <size in GB> [MiB] [nosync]\n"
                        "       %s check <size in GB> <run> [MiB]\n", argv[0], argv[0], argv[0]);
        return 2;
    }

    char bsd[64], path[80];
    uint64_t size = 0;
    setvbuf(stdout, NULL, _IOLBF, 0);
    if (!find_card(gigabytes, bsd, sizeof bsd, &size)) {
        puts("Stopped, nothing was changed");
        return 1;
    }
    if (finding) {
        puts("This card would be erased");
        return 0;
    }
    if (megabytes << 20 > size) {
        puts("The card is smaller than that");
        return 1;
    }

    snprintf(path, sizeof path, "/dev/r%s", bsd);
    static Work w;
    w.run = run;
    // For writing, the lock keeps volumes from mounting meanwhile.
    w.disk = open(path, writing ? O_RDWR | O_EXLOCK | O_NONBLOCK : O_RDONLY);
    uint64_t count = 0;
    uint32_t unit = 0;
    if (w.disk < 0 || ioctl(w.disk, DKIOCGETBLOCKCOUNT, &count) || ioctl(w.disk, DKIOCGETBLOCKSIZE, &unit) ||
        count * unit != size) {
        perror(path);
        puts("Stopped, nothing was changed");
        return 1;
    }
    // Still the same card, now that the lock keeps others away?
    char again[64];
    if (!find_card(gigabytes, again, sizeof again, &size) || strcmp(again, bsd) || count * unit != size) {
        puts("Stopped, nothing was changed");
        return 1;
    }
    divide(&w, (uint32_t)(megabytes * (1 << 20) / block));

    pthread_t thread[writers + readers];
    if (writing) {
        printf("Run %u, %" PRIu64 " MiB\n", run, megabytes);
        w.writing = writers;
        const uint64_t began = now();
        start(thread, writers, write_pieces, &w);
        start(thread + writers, readers, read_written, &w);
        finish(thread, writers);
        const uint64_t wrote = now();
        finish(thread + writers, readers);
        printf("Wrote at %.1f MB/s while comparing %.0f MB\n", (megabytes << 20) * 1e3 / (wrote - began),
               w.checked / 1e6);
        if (nosync) {
            puts("The card wasn't asked to save it");
        } else {
            const uint64_t asked = now();
            if (ioctl(w.disk, DKIOCSYNCHRONIZECACHE)) {
                perror("The card did NOT save it");
                ++w.failed;
            } else {
                printf("The card saved it in %.1f ms\n", (now() - asked) / 1e6);
            }
        }
    }
    w.next = 0;
    w.checked = 0;
    const uint64_t began = now();
    start(thread, readers, read_all, &w);
    finish(thread, readers);
    printf("Read %.0f MB at %.1f MB/s\n", w.checked / 1e6, w.checked * 1e3 / (now() - began));
    const bool complete = w.checked == megabytes << 20;
    close(w.disk);
    printf("%s: run %u, %u wrong blocks, %u errors\n", complete && !w.bad && !w.failed ? "PASS" : "FAIL", run, w.bad,
           w.failed);
    if (writing) printf("Later: %s check %.0f %u %" PRIu64 "\n", argv[0], gigabytes, run, megabytes);
    return !complete || w.bad || w.failed;
}
