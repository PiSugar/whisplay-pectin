// How many reads macOS has outstanding on a disk, and how fast the disk answers random 4 KB reads. Never writes.
// xcrun clang -O2 -Wall -Wextra -Werror disk_queue.c -framework IOKit -framework CoreFoundation -o disk-queue
// ./disk-queue watch disk0 [seconds] [interval in ms]    counts for the whole disk, 60 s and 100 ms by default
// ./disk-queue read <file or /dev/rdiskN> [seconds]      1 thread, then 32 threads, 10 s each by default
//
// IOBlockStorageDriver times each request from before it calls the disk's driver until its completion, so the
// time includes waiting for a lock in that driver. The time counts in the interval in which the request ends.
// An average over an interval includes its idle time, so short bursts look smaller than they were.
// A driver that only returns once a request is done also holds up its caller. Requests that the same thread
// would have sent next don't count.
#include <CoreFoundation/CoreFoundation.h>
#include <IOKit/IOBSD.h>
#include <IOKit/IOKitLib.h>
#include <IOKit/storage/IOBlockStorageDriver.h>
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
#include <sys/resource.h>
#include <sys/stat.h>
#include <time.h>
#include <unistd.h>

enum { block = 4096, most_threads = 32, slowest_us = 1 << 20 };

static uint64_t now(void) { return clock_gettime_nsec_np(CLOCK_UPTIME_RAW); }

// Watch

typedef struct {
    uint64_t operations, bytes, nanoseconds;
} Counts;

typedef struct {
    uint64_t at;
    Counts reads, writes;
} Sample;

static io_service_t block_driver(const char *bsd) {
    io_service_t entry = IOServiceGetMatchingService(kIOMainPortDefault,
        IOBSDNameMatching(kIOMainPortDefault, 0, bsd));
    while (entry && !IOObjectConformsTo(entry, kIOBlockStorageDriverClass)) {
        io_service_t parent = IO_OBJECT_NULL;
        const IOReturn status = IORegistryEntryGetParentEntry(entry, kIOServicePlane, &parent);
        IOObjectRelease(entry);
        if (status) return IO_OBJECT_NULL;
        entry = parent;
    }
    return entry;
}

static bool number(CFDictionaryRef statistics, CFStringRef key, uint64_t *value) {
    const CFNumberRef found = CFDictionaryGetValue(statistics, key);
    return found && CFNumberGetValue(found, kCFNumberSInt64Type, value);
}

static bool sample(io_service_t driver, Sample *s) {
    const CFDictionaryRef statistics = IORegistryEntryCreateCFProperty(driver,
        CFSTR(kIOBlockStorageDriverStatisticsKey), NULL, 0);
    if (!statistics) return false;
    s->at = now();
    const bool complete =
        number(statistics, CFSTR(kIOBlockStorageDriverStatisticsReadsKey), &s->reads.operations) &&
        number(statistics, CFSTR(kIOBlockStorageDriverStatisticsBytesReadKey), &s->reads.bytes) &&
        number(statistics, CFSTR(kIOBlockStorageDriverStatisticsTotalReadTimeKey), &s->reads.nanoseconds) &&
        number(statistics, CFSTR(kIOBlockStorageDriverStatisticsWritesKey), &s->writes.operations) &&
        number(statistics, CFSTR(kIOBlockStorageDriverStatisticsBytesWrittenKey), &s->writes.bytes) &&
        number(statistics, CFSTR(kIOBlockStorageDriverStatisticsTotalWriteTimeKey), &s->writes.nanoseconds);
    CFRelease(statistics);
    return complete;
}

static Counts since(Counts from, Counts to) {
    return (Counts){to.operations - from.operations, to.bytes - from.bytes, to.nanoseconds - from.nanoseconds};
}

static double kilobytes(Counts c) { return c.operations ? c.bytes / 1024.0 / c.operations : 0; }
static double milliseconds(Counts c) { return c.operations ? c.nanoseconds / 1e6 / c.operations : 0; }

static void print_rates(Counts c, uint64_t elapsed) {
    printf(" %9.0f %8.1f %9.3f %11.2f", c.operations * 1e9 / elapsed, kilobytes(c), milliseconds(c),
           (double)c.nanoseconds / elapsed);
}

static void print_total(const char *name, Counts c) {
    printf("  %s: %" PRIu64 ", %.1f GB, %.1f KB and %.3f ms on average\n", name, c.operations, c.bytes / 1e9,
           kilobytes(c), milliseconds(c));
}

static int watch(const char *bsd, double seconds, double interval_ms) {
    const io_service_t driver = block_driver(bsd);
    if (!driver) {
        fprintf(stderr, "No IOBlockStorageDriver for %s\n", bsd);
        return 1;
    }
    Sample first, last, next;
    if (!sample(driver, &first)) {
        fprintf(stderr, "No complete statistics for %s\n", bsd);
        IOObjectRelease(driver);
        return 1;
    }
    puts("                       reads                                    writes\n"
         "  second     per s  KB each   ms each outstanding     per s  KB each   ms each outstanding");
    const uint64_t interval = (uint64_t)(interval_ms * 1e6), end = first.at + (uint64_t)(seconds * 1e9);
    unsigned with_reads = 0, above[3] = {0};
    static const unsigned limits[] = {1, 4, 16};
    last = first;
    for (uint64_t due = first.at + interval; due <= end; due += interval) {
        const uint64_t time = now();
        if (due > time) usleep((useconds_t)((due - time) / 1000));
        if (!sample(driver, &next)) {
            fprintf(stderr, "%s went away\n", bsd);
            IOObjectRelease(driver);
            return 1;
        }
        const Counts reads = since(last.reads, next.reads), writes = since(last.writes, next.writes);
        const uint64_t elapsed = next.at - last.at;
        if (reads.operations) {
            ++with_reads;
            for (unsigned i = 0; i < 3; ++i) above[i] += (double)reads.nanoseconds / elapsed > limits[i];
        }
        if (reads.operations || writes.operations) {
            printf("%8.1f", (next.at - first.at) / 1e9);
            print_rates(reads, elapsed);
            print_rates(writes, elapsed);
            putchar('\n');
            fflush(stdout);
        }
        last = next;
    }
    IOObjectRelease(driver);

    printf("\n%u intervals with reads", with_reads);
    for (unsigned i = 0; with_reads && i < 3; ++i)
        printf("%s %.1f%% above %u", i ? "," : ". Average reads outstanding:", 100.0 * above[i] / with_reads,
               limits[i]);
    puts("\nWhile watching");
    print_total("reads", since(first.reads, last.reads));
    print_total("writes", since(first.writes, last.writes));
    puts("Since the disk appeared");
    print_total("reads", last.reads);
    print_total("writes", last.writes);
    return 0;
}

// Read test

typedef struct {
    int disk;
    io_service_t driver;
    uint32_t blocks;
    uint64_t end;
    atomic_int error;
    atomic_uint took[slowest_us + 1];  // Reads by whole microseconds. The last one also holds slower reads.
} Test;

static void *read_blocks(void *context) {
    Test *t = context;
    void *buffer;
    if (posix_memalign(&buffer, 16384, block)) {
        atomic_store(&t->error, ENOMEM);
        return NULL;
    }
    for (uint64_t start = now(); start < t->end && !atomic_load_explicit(&t->error, memory_order_relaxed);) {
        const ssize_t got = pread(t->disk, buffer, block, (off_t)arc4random_uniform(t->blocks) * block);
        const uint64_t done = now(), us = (done - start) / 1000;
        if (got != block) atomic_store(&t->error, got < 0 ? errno : EIO);
        else atomic_fetch_add_explicit(&t->took[us < slowest_us ? us : slowest_us], 1, memory_order_relaxed);
        start = done;
    }
    free(buffer);
    return NULL;
}

static unsigned percentile(const Test *t, uint64_t reads, unsigned percent) {
    uint64_t seen = 0;
    for (unsigned us = 0; us < slowest_us; ++us)
        if ((seen += t->took[us]) * 100 >= reads * percent) return us;
    return slowest_us;
}

static int read_with(Test *t, unsigned threads, double seconds) {
    pthread_t thread[most_threads];
    Sample before, after;
    const bool counted = t->driver && sample(t->driver, &before);
    memset(t->took, 0, sizeof t->took);
    const uint64_t start = now();
    t->end = start + (uint64_t)(seconds * 1e9);
    unsigned started = 0;
    while (started < threads && !pthread_create(&thread[started], NULL, read_blocks, t)) ++started;
    if (started < threads) atomic_store(&t->error, EAGAIN);
    for (unsigned i = 0; i < started; ++i) pthread_join(thread[i], NULL);
    const uint64_t elapsed = now() - start;
    if (t->error) {
        fprintf(stderr, "Read failed: %s\n", strerror(t->error));
        return 1;
    }
    uint64_t reads = 0;
    for (unsigned us = 0; us <= slowest_us; ++us) reads += t->took[us];
    printf("%2u thread%s %8.0f reads/s, median %u us, 99th percentile %u us\n", threads, threads > 1 ? "s:" : ": ",
           reads * 1e9 / elapsed, percentile(t, reads, 50), percentile(t, reads, 99));
    fflush(stdout);
    // F_NOCACHE still takes what is already in memory from there.
    if (counted && sample(t->driver, &after)) {
        const uint64_t disk = since(before.reads, after.reads).operations;
        if (disk < reads / 10 * 9) {
            fprintf(stderr, "Only %" PRIu64 " of %" PRIu64 " reads reached the disk. The file is in memory. "
                            "Restart, or run sudo purge.\n", disk, reads);
            return 1;
        }
    }
    return 0;
}

static int read_test(const char *path, double seconds) {
    static Test t;
    struct stat info;
    // Reading a file would otherwise change its access time on the disk.
    if (setiopolicy_np(IOPOL_TYPE_VFS_ATIME_UPDATES, IOPOL_SCOPE_PROCESS, IOPOL_ATIME_UPDATES_OFF)) {
        perror("access time");
        return 1;
    }
    t.disk = open(path, O_RDONLY);
    if (t.disk < 0 || fstat(t.disk, &info)) {
        perror(path);
        return 1;
    }
    uint64_t bytes = (uint64_t)info.st_size;
    if (S_ISCHR(info.st_mode)) {
        uint32_t size = 0;
        uint64_t count = 0;
        if (ioctl(t.disk, DKIOCGETBLOCKSIZE, &size) || ioctl(t.disk, DKIOCGETBLOCKCOUNT, &count)) {
            perror(path);
            return 1;
        }
        bytes = size * count;
    } else if (!S_ISREG(info.st_mode)) {
        fprintf(stderr, "%s is neither a file nor a raw disk (/dev/rdiskN)\n", path);
        return 1;
    } else if (fcntl(t.disk, F_NOCACHE, 1)) {
        perror("F_NOCACHE");
        return 1;
    }
    if (bytes < block || bytes / block > UINT32_MAX) {
        fprintf(stderr, "%s has an unsupported size\n", path);
        return 1;
    }
    struct statfs volume;
    if (S_ISREG(info.st_mode) && !fstatfs(t.disk, &volume) && !strncmp(volume.f_mntfromname, "/dev/", 5))
        t.driver = block_driver(volume.f_mntfromname + 5);
    t.blocks = (uint32_t)(bytes / block);
    const int failed = read_with(&t, 1, seconds) || read_with(&t, most_threads, seconds);
    if (t.driver) IOObjectRelease(t.driver);
    close(t.disk);
    return failed;
}

int main(int argc, char **argv) {
    const char *mode = argc > 2 ? argv[1] : "";
    const bool watching = !strcmp(mode, "watch"), reading = !strcmp(mode, "read");
    const double seconds = argc > 3 ? atof(argv[3]) : watching ? 60 : 10;
    const double interval_ms = argc > 4 ? atof(argv[4]) : 100;
    if (!(watching || reading) || argc > (watching ? 5 : 4) || seconds <= 0 || interval_ms < 1) {
        fprintf(stderr, "usage: %s watch diskN [seconds] [interval in ms]\n"
                        "       %s read <file or /dev/rdiskN> [seconds]\n", argv[0], argv[0]);
        return 2;
    }
    return watching ? watch(argv[2], seconds, interval_ms) : read_test(argv[2], seconds);
}
