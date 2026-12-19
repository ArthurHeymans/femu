// PID 1 on a disposable Lotus disk. Only use the guest's Linux drivers.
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

static void read_attr(const char *path, char *out, size_t size)
{
    int fd = open(path, O_RDONLY);
    ssize_t n = fd < 0 ? -1 : read(fd, out, size - 1);
    if (n <= 0) {
        dprintf(logfd, "cannot read %s\n", path);
        exit(1);
    }
    close(fd);
    out[n] = 0;
    out[strcspn(out, "\n")] = 0;
}

static int number(const char *path)
{
    char buf[128];
    read_attr(path, buf, sizeof(buf));
    return atoi(buf);
}

static void power(int online, int capacity, const char *status)
{
    // The donor calls these devices ACAD and BAT1, fstart uses AC and BAT0.
    const char *ac = access("AC", F_OK) ? "ACAD/online" : "AC/online";
    const char *soc = access("BAT0", F_OK) ? "BAT1/capacity" : "BAT0/capacity";
    const char *charging = access("BAT0", F_OK) ? "BAT1/status" : "BAT0/status";
    char state[64];
    // The Linux ACPI battery driver caches _BST for up to one second.
    for (int i = 0; i < 80; i++) {
        read_attr(charging, state, sizeof(state));
        if (number(ac) == online && number(soc) == capacity && !strcmp(state, status)) {
            dprintf(logfd, "AC=%d battery=%d %s\n", online, capacity, state);
            return;
        }
        usleep(25000);
    }
    dprintf(logfd, "unexpected AC=%d battery=%d %s\n", number(ac), number(soc), state);
    exit(1);
}

static void change(int online, int capacity, const char *status)
{
    const char *gpe = "/sys/firmware/acpi/interrupts/gpe0B";
    int before = number(gpe);
    // The report triggers the next input. Require an EC interrupt too:
    // a later sysfs read alone would also see changes without an SCI.
    power(online, capacity, status);
    for (int i = 0; i < 50; i++) {
        usleep(10000);
        if (number(gpe) > before)
            return;
    }
    dprintf(logfd, "no EC interrupt\n");
    exit(1);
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
    if (lid < 0)
        return 1;
    for (int cycle = 1; cycle <= 2; cycle++) {
        dprintf(logfd, "close for suspend %d\n", cycle);
        if (wait_lid(lid) != 1)
            return 1;
        put("/sys/power/state", "freeze\n");
        if (wait_lid(lid) != 0)
            return 1;
        // Allow one EC tick to consume the resume indication before re-entry.
        usleep(210000);
    }
    if (chdir("/sys/class/power_supply"))
        return 1;
    change(1, 60, "Charging");
    change(0, 60, "Discharging");
    change(0, 8, "Discharging");
    power(1, 8, "Charging");
    const char *die = "/sys/class/thermal/thermal_zone3/temp";
    int temp = number(die);
    dprintf(logfd, "die initial=%d\n", temp);
    if (temp < 57500 || temp > 58000)
        return 1;
    usleep(1100000);
    temp = number(die);
    dprintf(logfd, "die final=%d\n", temp);
    if (temp < 84500 || temp > 85000)
        return 1;
    dprintf(logfd, "power test passed\n");
    for (;;)
        pause();
}
