// PID 1 on a disposable Lotus EFI disk. No filesystem or device writes.
#define _GNU_SOURCE
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/mount.h>
#include <sys/stat.h>
#include "fw16-lid.h"

static int logfd;

static void put(const char *path, const char *value)
{
    int fd = open(path, O_WRONLY);
    if (fd < 0 || write(fd, value, strlen(value)) != (ssize_t)strlen(value)) {
        dprintf(logfd, "cannot write %s\n", path);
        exit(1);
    }
    close(fd);
}

static uint32_t smn(int bridge, uint32_t address)
{
    uint32_t value;
    if (pwrite(bridge, &address, 4, 0xb8) != 4 || pread(bridge, &value, 4, 0xbc) != 4)
        exit(1);
    return value;
}

static int touchpad_mux(void)
{
    int bridge = open("/sys/bus/pci/devices/0000:00:00.0/config", O_RDWR);
    unsigned scl = smn(bridge, 0x02d01d10) >> 24;
    unsigned sda = smn(bridge, 0x02d01d14) & 0xff;
    close(bridge);
    dprintf(logfd, "touchpad mux %u,%u\n", scl, sda);
    return scl == 1 && sda == 1;
}

static int open_pad(void)
{
    for (int i = 0; i < 32; i++) {
        char path[64];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY);
        if (fd < 0)
            continue;
        struct input_id id;
        struct input_absinfo x, y;
        if (!ioctl(fd, EVIOCGID, &id) && id.bustype == BUS_I2C &&
            id.vendor == 0x093a && id.product == 0x0274 &&
            !ioctl(fd, EVIOCGABS(ABS_MT_POSITION_X), &x) && x.maximum == 3841 &&
            !ioctl(fd, EVIOCGABS(ABS_MT_POSITION_Y), &y) && y.maximum == 2392)
            return fd;
        close(fd);
    }
    dprintf(logfd, "no PixArt multitouch input\n");
    exit(1);
}

static void check_tap(int fd, int cycle)
{
    struct pollfd pfd = { .fd = fd, .events = POLLIN };
    int x = -1, y = -1, down = 0;
    while (poll(&pfd, 1, 500) > 0) {
        struct input_event ev;
        if (read(fd, &ev, sizeof(ev)) != sizeof(ev))
            break;
        if (ev.type == EV_ABS && ev.code == ABS_MT_POSITION_X)
            x = ev.value;
        if (ev.type == EV_ABS && ev.code == ABS_MT_POSITION_Y)
            y = ev.value;
        if (ev.type == EV_KEY && ev.code == BTN_TOUCH) {
            if (down && !ev.value && x == 1200 + 300 * cycle && y == 800 + 200 * cycle)
                return;
            down = ev.value;
        }
    }
    dprintf(logfd, "touchpad tap %d failed at %d,%d down=%d\n", cycle, x, y, down);
    exit(1);
}

static void read_disk(void *buf)
{
    int disk = open("/dev/nvme0n1", O_RDONLY | O_DIRECT);
    if (disk < 0 || pread(disk, buf, 4096, 0) != 4096 || memcmp((char *)buf + 512, "EFI PART", 8)) {
        dprintf(logfd, "NVMe direct read failed\n");
        exit(1);
    }
    close(disk);
}

int main(void)
{
    if (getpid() != 1)
        return 1;
    mkdir("/dev", 0755);
    mkdir("/sys", 0755);
    mkdir("/proc", 0755);
    mount("devtmpfs", "/dev", "devtmpfs", 0, NULL);
    logfd = open("/dev/kmsg", O_WRONLY);
    if (mount("sysfs", "/sys", "sysfs", 0, NULL) || mount("proc", "/proc", "proc", 0, NULL))
        return 1;
    put("/proc/sys/kernel/printk", "8\n");
    put("/sys/module/printk/parameters/console_suspend", "N\n");
    put("/sys/power/pm_debug_messages", "1\n");
    int lid = open_lid();
    int pad = open_pad();
    static _Alignas(4096) unsigned char before[4096], after[4096];
    read_disk(before);
    if (lid < 0 || !touchpad_mux())
        return 1;
    check_tap(pad, 0);
    for (int cycle = 1; cycle <= 2; cycle++) {
        dprintf(logfd, "close for suspend %d\n", cycle);
        if (wait_lid(lid) != 1)
            return 1;
        put("/sys/power/state", "freeze\n");
        if (wait_lid(lid) != 0)
            return 1;
        read_disk(after);
        if (memcmp(before, after, sizeof(before)))
            return 1;
        dprintf(logfd, "NVMe direct read OK after wake %d\n", cycle);
        if (!touchpad_mux()) {
            dprintf(logfd, "touchpad pins lost\n");
            for (;;) pause();
        }
        check_tap(pad, cycle);
        usleep(210000);
    }
    dprintf(logfd, "Lotus resume passed\n");
    for (;;) pause();
}
