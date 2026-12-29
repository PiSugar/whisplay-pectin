// Run on a Pi with the Whisplay Plus desktop active. No root needed.
// Exercise the framebuffer's 16.16 brightness endpoints and restore the
// initial setting. Register readback does not measure physical brightness.
#include <IOKit/IOKitLib.h>
#include <stdio.h>
#include <unistd.h>

static int read_level(io_connect_t client, uint64_t *value) {
    uint32_t count = 1;
    return !IOConnectCallScalarMethod(client, 67, NULL, 0, value, &count) &&
           count == 1 && *value <= 65536;
}

static int apply(io_connect_t client, uint64_t value) {
    uint64_t actual;
    return !IOConnectCallScalarMethod(client, 66, &value, 1, NULL, NULL) &&
           read_level(client, &actual) && value == actual;
}

int main(void) {
    io_service_t panel = IOServiceGetMatchingService(kIOMainPortDefault, IOServiceMatching("PectinMobileFramebuffer"));
    if (!panel) return 1;
    io_connect_t client = 0;
    kern_return_t result = IOServiceOpen(panel, mach_task_self(), 0, &client);
    IOObjectRelease(panel);
    if (result) return 1;

    uint64_t initial;
    int success = 0;
    if (read_level(client, &initial)) {
        success = apply(client, 19661); // 30 percent
        if (success) sleep(5);
        if (!apply(client, initial)) {
            fprintf(stderr, "Failed to restore initial brightness %llu\n", initial);
            success = 0;
        }
    }
    IOServiceClose(client);
    if (success) puts("PASS Whisplay brightness and restore");
    return success ? 0 : 1;
}
