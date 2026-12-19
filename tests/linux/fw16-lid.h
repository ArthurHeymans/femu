#include <fcntl.h>
#include <linux/input.h>
#include <poll.h>
#include <stdio.h>
#include <unistd.h>

// Opening the lid device also arms the ACPI button driver's wake handling.
static int open_lid(void)
{
    for (int i = 0; i < 32; i++) {
        char path[64];
        snprintf(path, sizeof(path), "/dev/input/event%d", i);
        int fd = open(path, O_RDONLY);
        if (fd < 0)
            continue;
        unsigned long switches = 0;
        if (ioctl(fd, EVIOCGBIT(EV_SW, sizeof(switches)), &switches) > 0 &&
            (switches & (1UL << SW_LID)))
            return fd;
        close(fd);
    }
    return -1;
}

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
