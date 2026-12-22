/* hoverguard - fail-safe that runs on the AR.Drone and lands it.
 *
 * Usage: hoverguard <max flight seconds 5-90>
 * The phone sends single-letter UDP messages to port 5600; each is echoed back:
 *   P       ping
 *   L<seq>  blink the LEDs red, to prove this program can command the drone
 *   H       heartbeat; the first one arms the guard
 *   D       landed; disarm and exit
 * Once armed, 1 s without a heartbeat or reaching the time limit makes it land
 * the drone. Its high sequence numbers make the drone ignore later phone commands.
 */
#include <arpa/inet.h>
#include <signal.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/select.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

#define SILENCE_MS 1000
#define IDLE_MS 180000
#define LANDING_MS 20000

static int sock;
static struct sockaddr_in drone;

static long now_ms(void)
{
    struct timespec t;
    if (clock_gettime(CLOCK_MONOTONIC, &t)) return -1;
    return (long)t.tv_sec * 1000 + t.tv_nsec / 1000000;
}

static void at(const char *text)
{
    sendto(sock, text, strlen(text), 0, (struct sockaddr *)&drone, sizeof drone);
}

static void land(void)
{
    long seq = 1000000000, start = now_ms();
    int i;
    char s[96];
    for (i = 0; i < LANDING_MS / 30 && now_ms() - start < LANDING_MS; i++) {
        snprintf(s, sizeof s, "AT*COMWDG=%ld\rAT*REF=%ld,290717696\r", seq, seq + 1);
        seq += 2;
        at(s);
        usleep(30000);
    }
}

int main(int argc, char **argv)
{
    int limit = argc == 2 ? atoi(argv[1]) : 0, armed = 0;
    struct sockaddr_in me, from, phone;
    long begin = now_ms(), last = 0, start = 0, t;
    char b[32], s[64];

    if (limit < 5 || limit > 90 || begin < 0) { puts("bad limit or clock"); return 2; }
    memset(&me, 0, sizeof me);
    memset(&phone, 0, sizeof phone);
    me.sin_family = AF_INET;
    me.sin_port = htons(5600);
    drone = me;
    drone.sin_port = htons(5556);
    drone.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    sock = socket(AF_INET, SOCK_DGRAM, 0);
    if (sock < 0 || bind(sock, (struct sockaddr *)&me, sizeof me)) { perror("guard"); return 1; }

    /* Detach, so losing the telnet session can't kill the guard. */
    signal(SIGHUP, SIG_IGN);
    signal(SIGPIPE, SIG_IGN);
    switch (fork()) {
    case -1: perror("fork"); return 1;
    case 0: break;
    default: return 0;
    }
    setsid();
    close(0); close(1); close(2);

    for (;;) {
        struct timeval tv = {0, 50000};
        fd_set set;
        FD_ZERO(&set);
        FD_SET(sock, &set);
        if (select(sock + 1, &set, 0, 0, &tv) > 0) {
            socklen_t len = sizeof from;
            int n = recvfrom(sock, b, sizeof b - 1, 0, (struct sockaddr *)&from, &len);
            if (n > 0) {
                b[n] = 0;
                if (!phone.sin_port) phone = from;
                if (from.sin_addr.s_addr == phone.sin_addr.s_addr && from.sin_port == phone.sin_port) {
                    if (b[0] == 'L' && !armed) {
                        /* 1073741824 is the bit pattern of 2.0 (Hz) */
                        snprintf(s, sizeof s, "AT*LED=%ld,2,1073741824,3\r", atol(b + 1));
                        at(s);
                    }
                    if (b[0] == 'H') {
                        last = now_ms();
                        if (!armed) { armed = 1; start = last; }
                    }
                    sendto(sock, b, 1, 0, (struct sockaddr *)&from, len);
                    if (b[0] == 'D') return 0;
                }
            }
        }
        t = now_ms();
        if (!armed && t - begin > IDLE_MS) return 0;
        if (armed && (t < 0 || t - last > SILENCE_MS || t - start > limit * 1000L)) {
            land();
            return 0;
        }
    }
}
