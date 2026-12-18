// Init for a disposable Lotus test disk. Observe notifications, not _LID polls.
#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <stdio.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include <unistd.h>

// Ignore SYN_REPORT records, but never accept an unexpected switch state.
static int wait_lid(int fd)
{
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    for (;;) {
        int n = poll(&pfd, 1, 500);
        if (n == 0)
            return -1;
        struct input_event ev;
        if (n < 0 || read(fd, &ev, sizeof(ev)) != sizeof(ev))
            return -2;
        if (ev.type == EV_SW && ev.code == SW_LID)
            return ev.value;
    }
}

int main(void)
{
    if (getpid() != 1)
        return 1;
    mkdir("/dev", 0755);
    mount("devtmpfs", "/dev", "devtmpfs", 0, NULL);
    int log = open("/dev/kmsg", O_WRONLY);
    int lid = -1;
    for (int i = 0; i < 32; i++) {
        char path[64];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY);
        if (fd < 0)
            continue;
        unsigned long switches = 0;
        if (ioctl(fd, EVIOCGBIT(EV_SW, sizeof(switches)), &switches) > 0 &&
            (switches & (1UL << SW_LID))) {
            lid = fd;
            break;
        }
        close(fd);
    }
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
