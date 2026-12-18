// Init for a disposable Lotus test disk. Observe notifications, not _LID polls.
#include <sys/mount.h>
#include <sys/stat.h>
#include "fw16-lid.h"

int main(void)
{
    if (getpid() != 1)
        return 1;
    mkdir("/dev", 0755);
    mount("devtmpfs", "/dev", "devtmpfs", 0, NULL);
    int log = open("/dev/kmsg", O_WRONLY);
    int lid = open_lid();
    if (lid < 0) {
        dprintf(log, "no lid input device\n");
        return 1;
    }
    dprintf(log, "lid listener ready\n");
    if (wait_lid(lid) != 1)
        return 1;
    dprintf(log, "SW_LID=1\n");
    if (wait_lid(lid) != 0)
        return 1;
    dprintf(log, "SW_LID=0\n");

    // Close it again with the interrupt masked. Reading the EC directly
    // would see a closed lid, but Linux must not deliver another switch.
    mkdir("/sys", 0755);
    mount("sysfs", "/sys", "sysfs", 0, NULL);
    int gpe = open("/sys/firmware/acpi/interrupts/gpe0B", O_WRONLY);
    if (gpe < 0 || write(gpe, "mask\n", 5) != 5) {
        dprintf(log, "cannot mask GPE 0x0b\n");
        return 1;
    }
    close(gpe);
    dprintf(log, "lid GPE masked\n");
    if (wait_lid(lid) != -1)
        return 1;
    dprintf(log, "lid cycle passed\n");
    for (;;)
        pause();
}
