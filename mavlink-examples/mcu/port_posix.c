/* port_posix.c: port.h on a PC, so the MCU code can talk to a real flight
 * controller over a USB-serial adapter, or to SITL over a pseudo-terminal.
 *
 *   ./hello_component /dev/ttyUSB0 57600
 *   ./component /dev/pts/5            (baud is ignored by a pseudo-terminal)
 *
 * main() here plays the part of the MCU's main(): set up, then app_loop() forever.
 */
#include <errno.h>
#include <fcntl.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#include "port.h"

void app_setup(void);
void app_loop(void);

static int fd = -1;
static struct timespec t0;

uint32_t port_millis(void)
{
    struct timespec t;
    clock_gettime(CLOCK_MONOTONIC, &t);
    return (uint32_t)((t.tv_sec - t0.tv_sec) * 1000 + (t.tv_nsec - t0.tv_nsec) / 1000000);
}

int port_read(uint8_t *buf, int max)
{
    ssize_t n = read(fd, buf, max);
    return n > 0 ? (int)n : 0;                 /* EAGAIN: nothing yet */
}

int port_tx_free(void)
{
    int queued = 0;
    if (ioctl(fd, TIOCOUTQ, &queued) != 0)
        queued = 0;
    return queued < 4096 ? 4096 - queued : 0;  /* pretend the driver has a 4 KiB buffer */
}

int port_write(const uint8_t *buf, int len)
{
    ssize_t n = write(fd, buf, len);
    return n > 0 ? (int)n : 0;
}

void port_log(const char *text)
{
    fprintf(stderr, "%8.3f %s\n", port_millis() / 1000.0, text);
}

static speed_t baud_constant(long baud)
{
    switch (baud) {
    case 9600: return B9600;
    case 19200: return B19200;
    case 38400: return B38400;
    case 115200: return B115200;
    case 230400: return B230400;
    case 921600: return B921600;
    default: return B57600;
    }
}

int main(int argc, char **argv)
{
    const char *dev = argc > 1 ? argv[1] : "/dev/ttyUSB0";
    long baud = argc > 2 ? strtol(argv[2], NULL, 10) : 57600;

    fd = open(dev, O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) {
        fprintf(stderr, "open %s: %s\n", dev, strerror(errno));
        return 1;
    }
    struct termios tio;
    if (tcgetattr(fd, &tio) == 0) {            /* raw 8N1, no flow control */
        cfmakeraw(&tio);
        cfsetispeed(&tio, baud_constant(baud));
        cfsetospeed(&tio, baud_constant(baud));
        tio.c_cflag |= CLOCAL | CREAD;
        tio.c_cflag &= ~CRTSCTS;
        tcsetattr(fd, TCSANOW, &tio);
    }
    clock_gettime(CLOCK_MONOTONIC, &t0);
    setvbuf(stderr, NULL, _IOLBF, 0);

    app_setup();
    for (;;) {
        app_loop();
        usleep(1000);                          /* an MCU would sleep until the next interrupt */
    }
}
