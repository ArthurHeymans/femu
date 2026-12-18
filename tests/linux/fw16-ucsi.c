// PID 1 on a disposable Lotus disk. Exercises Linux ucsi_acpi + typec + PD psy
// across an S0i3 suspend/resume cycle.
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

static int try_read_attr(const char *path, char *out, size_t size)
{
    int fd = open(path, O_RDONLY);
    if (fd < 0)
        return -1;
    ssize_t n = read(fd, out, size - 1);
    close(fd);
    if (n <= 0)
        return -1;
    out[n] = 0;
    out[strcspn(out, "\n")] = 0;
    return 0;
}

static void read_attr(const char *path, char *out, size_t size)
{
    if (try_read_attr(path, out, size) < 0) {
        dprintf(logfd, "cannot read %s\n", path);
        exit(1);
    }
}

static int number(const char *path)
{
    char buf[128];
    read_attr(path, buf, sizeof(buf));
    return atoi(buf);
}

static const char *ac_online_path(void)
{
    if (!access("/sys/class/power_supply/AC/online", F_OK))
        return "/sys/class/power_supply/AC/online";
    return "/sys/class/power_supply/ACAD/online";
}

static void wait_path(const char *path, int present)
{
    for (int i = 0; i < 200; i++) {
        if ((access(path, F_OK) == 0) == present)
            return;
        usleep(25000);
    }
    dprintf(logfd, "timeout waiting for %s present=%d\n", path, present);
    exit(1);
}

static void wait_attr(const char *path, const char *expect)
{
    char buf[128] = "";
    for (int i = 0; i < 200; i++) {
        if (try_read_attr(path, buf, sizeof(buf)) == 0 && !strcmp(buf, expect))
            return;
        usleep(25000);
    }
    dprintf(logfd, "unexpected %s=%s (expected %s)\n", path, buf, expect);
    exit(1);
}

static void wait_gpe_advance(int before)
{
    const char *gpe = "/sys/firmware/acpi/interrupts/gpe0B";
    for (int i = 0; i < 100; i++) {
        if (number(gpe) > before)
            return;
        usleep(10000);
    }
    dprintf(logfd, "no EC GPE0B interrupt (still %d)\n", before);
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

    // Wait for all 4 UCSI ports to finish probing.
    for (int p = 0; p < 4; p++) {
        char path[128];
        snprintf(path, sizeof(path), "/sys/class/typec/port%d", p);
        wait_path(path, 1);
    }

    // Port 0 (UCSI connector 1): boot-time 20V/5A PD charger.
    wait_path("/sys/class/typec/port0/port0-partner", 1);
    wait_attr("/sys/class/typec/port0/power_role", "source [sink]");
    wait_attr("/sys/class/typec/port0/power_operation_mode", "usb_power_delivery");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:001/online", "1");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:001/voltage_now", "20000000");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:001/current_now", "5000000");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:001/status", "Charging");
    wait_attr(ac_online_path(), "1");

    // Step 1: Hotplug a USB-C device/expansion card on port 1 (connector 2).
    int gpe = number("/sys/firmware/acpi/interrupts/gpe0B");
    dprintf(logfd, "ucsi ready\n");
    wait_gpe_advance(gpe);
    wait_path("/sys/class/typec/port1/port1-partner", 1);
    wait_attr("/sys/class/typec/port1/power_role", "[source] sink");
    wait_attr("/sys/class/typec/port1/data_role", "[host] device");
    wait_attr("/sys/class/typec/port1/orientation", "reverse");
    wait_attr("/sys/class/typec/port1/power_operation_mode", "1.5A");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:002/status", "Discharging");

    // Step 2: Suspend to idle and wake on lid open; verify UCSI survives S0i3.
    dprintf(logfd, "close for suspend\n");
    if (wait_lid(lid) != 1)
        return 1;
    put("/sys/power/state", "freeze\n");
    if (wait_lid(lid) != 0)
        return 1;
    // Allow one EC tick for RESUME_S0IX and ucsi_resume_work to re-enable notifications.
    usleep(250000);

    // Step 3: Unplug charger from port 0 (connector 1) after wake.
    gpe = number("/sys/firmware/acpi/interrupts/gpe0B");
    dprintf(logfd, "port1 device ready\n");
    wait_gpe_advance(gpe);
    wait_path("/sys/class/typec/port0/port0-partner", 0);
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:001/online", "0");
    wait_attr(ac_online_path(), "0");

    // Step 3: Plug a 15V/3A PD charger into port 3 (connector 4).
    gpe = number("/sys/firmware/acpi/interrupts/gpe0B");
    dprintf(logfd, "port0 unplugged\n");
    wait_gpe_advance(gpe);
    wait_path("/sys/class/typec/port3/port3-partner", 1);
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:004/online", "1");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:004/voltage_now", "15000000");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:004/current_now", "3000000");
    wait_attr("/sys/class/power_supply/ucsi-source-psy-USBC000:004/status", "Charging");
    wait_attr(ac_online_path(), "1");

    dprintf(logfd, "ucsi test passed\n");
    for (;;)
        pause();
}
