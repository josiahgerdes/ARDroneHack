/* slowspin - runs on the AR.Drone 1.0 and turns its motors slowly.
 *
 * Usage: slowspin <throttle 1-120> <seconds 1-10> <kick 0|1> <motor 0-4>
 * Motor 0 means all; 1-4 are front left, front right, rear right, rear left.
 * The limits live here, on the drone, so losing WiFi can't leave it running.
 * Motor protocol documented by Hugo Perquin's motorboard.c (blog.perquin.com).
 */
#include <fcntl.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <sys/wait.h>
#include <termios.h>
#include <time.h>
#include <unistd.h>

#define MAX_THROTTLE 120 /* of 511 */
#define MAX_SECONDS 10
#define KICK_THROTTLE 255
#define KICK_MS 200

static int fd = -1;
static volatile sig_atomic_t stop;

static void on_signal(int s) { (void)s; stop = 1; }

static long now_ms(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t)) return -1;
    return (long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

/* value: 0 = output low, 1 = output high, -1 = input */
static int gpio(int pin, int value)
{
    char nr[8];
    int status;
    pid_t pid;
    snprintf(nr, sizeof nr, "%d", pin);
    pid = fork();
    if (pid == 0) {
        if (value < 0) execl("/usr/sbin/gpio", "gpio", nr, "-d", "i", (char *)0);
        else execl("/usr/sbin/gpio", "gpio", nr, "-d", "ho", value ? "1" : "0", (char *)0);
        _exit(127);
    }
    if (pid < 0) return -1;
    while (waitpid(pid, &status, 0) < 0)
        if (!stop) return -1;
    return WIFEXITED(status) && WEXITSTATUS(status) != 127 ? 0 : -1;
}

/* Send one byte and collect up to n reply bytes; gives up after 0.3 s of silence. */
static int ask(unsigned char cmd, unsigned char *reply, int n)
{
    int got = 0, r;
    if (write(fd, &cmd, 1) != 1) return -1;
    while (got < n && (r = read(fd, reply + got, n - got)) > 0) got += r;
    return got;
}

/* 001aaaaa aaaabbbb bbbbbccc ccccccdd ddddddd0: nine bits per motor */
static int throttle(unsigned p, int motor)
{
    unsigned a = motor == 0 || motor == 1 ? p : 0, b = motor == 0 || motor == 2 ? p : 0;
    unsigned d = motor == 0 || motor == 3 ? p : 0, e = motor == 0 || motor == 4 ? p : 0;
    unsigned char c[5] = {0x20 | (a >> 4), (a << 4) | (b >> 5), (b << 3) | (d >> 6),
                          (d << 2) | (e >> 7), e << 1};
    return write(fd, c, 5) == 5 ? 0 : -1;
}

static int reset_fault(void) { return gpio(106, -1) | gpio(107, 0) | gpio(107, 1); }

static int setup(void)
{
    struct termios t;
    unsigned char r[2];
    int m, bad = 0;

    fd = open("/dev/ttyPA1", O_RDWR | O_NOCTTY | O_NONBLOCK);
    if (fd < 0) { perror("/dev/ttyPA1"); return -1; }
    fcntl(fd, F_SETFL, 0);
    if (tcgetattr(fd, &t)) { perror("tcgetattr"); return -1; }
    cfsetispeed(&t, B115200);
    cfsetospeed(&t, B115200);
    t.c_cflag |= CLOCAL | CREAD;
    t.c_iflag = t.c_lflag = 0;
    t.c_oflag &= ~OPOST;
    t.c_cc[VMIN] = 0;
    t.c_cc[VTIME] = 3;
    if (tcsetattr(fd, TCSANOW, &t)) { perror("tcsetattr"); return -1; }

    if (reset_fault()) { puts("Can't run /usr/sbin/gpio"); return -1; }
    for (m = 0; m < 4; m++) if (gpio(68 + m, 1)) return -1;
    tcflush(fd, TCIOFLUSH);
    for (m = 0; m < 4 && !stop; m++) {
        if (gpio(68 + m, -1)) return -1;
        r[0] = r[1] = 0xff;
        int n = ask(0xe0, r, 2);
        if (n != 2 || r[0] != 0xe0 || r[1] != 0) {
            printf("Motor %d: bad reply (%d bytes: %02x %02x)\n", m + 1, n, r[0], r[1]);
            bad = 1;
        } else {
            printf("Motor %d: OK\n", m + 1);
        }
        ask(m + 1, r, 1); /* give this controller its address */
        if (gpio(68 + m, 1)) return -1;
    }
    if (bad || stop) return -1;
    for (m = 0; m < 4; m++) if (gpio(68 + m, -1)) return -1;
    for (m = 0; m < 5; m++) ask(0xa0, r, 1); /* start multicast */
    return reset_fault();
}

int main(int argc, char **argv)
{
    int power = argc == 5 ? atoi(argv[1]) : 0, secs = argc == 5 ? atoi(argv[2]) : 0;
    int kick = argc == 5 && atoi(argv[3]) == 1, motor = argc == 5 ? atoi(argv[4]) : -1, i, failed = 0;
    long start, t;
    struct sigaction sa = {0};

    setvbuf(stdout, 0, _IONBF, 0);
    if (power < 1 || power > MAX_THROTTLE || secs < 1 || secs > MAX_SECONDS ||
        motor < 0 || motor > 4) {
        printf("usage: slowspin <throttle 1-%d> <seconds 1-%d> <kick 0|1> <motor 0-4>\n",
               MAX_THROTTLE, MAX_SECONDS);
        return 2;
    }
    sa.sa_handler = on_signal; /* no SA_RESTART: signals interrupt waits */
    sigaction(SIGINT, &sa, 0);
    sigaction(SIGTERM, &sa, 0);
    sigaction(SIGHUP, &sa, 0);
    sigaction(SIGALRM, &sa, 0);
    signal(SIGPIPE, SIG_IGN);

    if (setup() || stop) {
        puts("Motor setup failed or was cancelled. Motors were not started.");
        return 1;
    }
    start = now_ms();
    if (start < 0) { puts("No usable clock. Motors were not started."); return 1; }
    alarm(secs + 1); /* backup for the time limit below */
    printf("Spinning at %d/511 for %d s\n", power, secs);
    while (!stop) {
        t = now_ms() - start;
        if (t < 0 || t >= secs * 1000L) break;
        if (throttle(kick && t < KICK_MS ? KICK_THROTTLE : power, motor)) { failed = 1; break; }
        usleep(5000);
    }
    alarm(0);
    for (i = 0; i < 100; i++) { throttle(0, 0); usleep(5000); }
    tcdrain(fd);
    puts(failed ? "Write error. Stop sent." : stop ? "Stopped early." : "Finished. Motors stopped.");
    return failed;
}
