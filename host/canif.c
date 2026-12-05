#define _GNU_SOURCE
#include "canif.h"

#include <arpa/inet.h>
#include <errno.h>
#include <linux/can.h>
#include <linux/can/raw.h>
#include <net/if.h>
#include <netinet/in.h>
#include <poll.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/ioctl.h>
#include <sys/socket.h>
#include <time.h>
#include <unistd.h>

struct canif {
    int                fd;
    int                udp;
    uint32_t           tag; /* UDP: öz çərçivələrimizi tanımaq üçün */
    struct sockaddr_in dst;
};

/* UDP datagramı: 'C' 'B' | tag u32 | id u16 | len u8 | data[8]  (little-endian) */
#define UDP_LEN 17

static void set_err(char *err, size_t n, const char *what)
{
    if (err != NULL && n > 0) {
        snprintf(err, n, "%s: %s", what, strerror(errno));
    }
}

static canif_t *open_socketcan(const char *ifname, char *err, size_t errlen)
{
    const int fd = socket(PF_CAN, SOCK_RAW, CAN_RAW);
    if (fd < 0) {
        set_err(err, errlen, "socket(PF_CAN)");
        return NULL;
    }
    struct ifreq ifr;
    memset(&ifr, 0, sizeof ifr);
    snprintf(ifr.ifr_name, sizeof ifr.ifr_name, "%s", ifname);
    if (ioctl(fd, SIOCGIFINDEX, &ifr) < 0) {
        set_err(err, errlen, ifname);
        close(fd);
        return NULL;
    }
    struct sockaddr_can addr;
    memset(&addr, 0, sizeof addr);
    addr.can_family  = AF_CAN;
    addr.can_ifindex = ifr.ifr_ifindex;
    if (bind(fd, (struct sockaddr *)&addr, sizeof addr) < 0) {
        set_err(err, errlen, "bind(CAN)");
        close(fd);
        return NULL;
    }
    canif_t *c = calloc(1, sizeof *c);
    if (c == NULL) {
        close(fd);
        return NULL;
    }
    c->fd = fd;
    return c;
}

static canif_t *open_udp(int port, char *err, size_t errlen)
{
    const int fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (fd < 0) {
        set_err(err, errlen, "socket(UDP)");
        return NULL;
    }
    const int one = 1;
    if (setsockopt(fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one) < 0 ||
        setsockopt(fd, SOL_SOCKET, SO_BROADCAST, &one, sizeof one) < 0) {
        set_err(err, errlen, "setsockopt");
        close(fd);
        return NULL;
    }
    struct sockaddr_in a;
    memset(&a, 0, sizeof a);
    a.sin_family      = AF_INET;
    a.sin_port        = htons((uint16_t)port);
    a.sin_addr.s_addr = htonl(INADDR_ANY);
    if (bind(fd, (struct sockaddr *)&a, sizeof a) < 0) {
        set_err(err, errlen, "bind(UDP)");
        close(fd);
        return NULL;
    }
    canif_t *c = calloc(1, sizeof *c);
    if (c == NULL) {
        close(fd);
        return NULL;
    }
    struct timespec ts;
    clock_gettime(CLOCK_MONOTONIC, &ts);
    c->fd                  = fd;
    c->udp                 = 1;
    c->tag                 = (uint32_t)getpid() * 2654435761u ^ (uint32_t)ts.tv_nsec;
    c->dst.sin_family      = AF_INET;
    c->dst.sin_port        = htons((uint16_t)port);
    c->dst.sin_addr.s_addr = inet_addr("127.255.255.255");
    return c;
}

canif_t *canif_open(const char *spec, char *err, size_t errlen)
{
    if (spec == NULL || spec[0] == '\0') {
        spec = "udp";
    }
    if (strncmp(spec, "udp", 3) == 0) {
        int port = CANIF_UDP_PORT;
        if (spec[3] == ':') {
            port = atoi(spec + 4);
        }
        return open_udp(port, err, errlen);
    }
    return open_socketcan(spec, err, errlen);
}

void canif_close(canif_t *c)
{
    if (c != NULL) {
        close(c->fd);
        free(c);
    }
}

const char *canif_kind(const canif_t *c)
{
    return c->udp ? "udp" : "socketcan";
}

int canif_send(canif_t *c, const cp_frame_t *f)
{
    if (f->len > 8u) {
        return -1;
    }
    if (c->udp) {
        uint8_t b[UDP_LEN];
        memset(b, 0, sizeof b);
        b[0] = 'C';
        b[1] = 'B';
        for (int i = 0; i < 4; i++) {
            b[2 + i] = (uint8_t)(c->tag >> (8 * i));
        }
        b[6] = (uint8_t)(f->id & 0xFFu);
        b[7] = (uint8_t)(f->id >> 8);
        b[8] = f->len;
        memcpy(&b[9], f->data, f->len);
        const ssize_t n = sendto(c->fd, b, sizeof b, 0, (struct sockaddr *)&c->dst, sizeof c->dst);
        return n == (ssize_t)sizeof b ? 0 : -1;
    }
    struct can_frame cf;
    memset(&cf, 0, sizeof cf);
    cf.can_id  = f->id & CAN_SFF_MASK;
    cf.can_dlc = f->len;
    memcpy(cf.data, f->data, f->len);
    const ssize_t n = write(c->fd, &cf, sizeof cf);
    return n == (ssize_t)sizeof cf ? 0 : -1;
}

static int wait_readable(int fd, long timeout_us)
{
    struct pollfd p = {fd, POLLIN, 0};
    struct timespec ts;
    ts.tv_sec  = timeout_us / 1000000L;
    ts.tv_nsec = (timeout_us % 1000000L) * 1000L;
    const int r = ppoll(&p, 1, &ts, NULL);
    if (r < 0) {
        return errno == EINTR ? 0 : -1;
    }
    return r > 0 ? 1 : 0;
}

int canif_recv(canif_t *c, cp_frame_t *f, long timeout_us)
{
    for (;;) {
        const int w = wait_readable(c->fd, timeout_us);
        if (w <= 0) {
            return w;
        }
        if (c->udp) {
            uint8_t       b[64];
            const ssize_t n = recv(c->fd, b, sizeof b, MSG_DONTWAIT);
            if (n < 0) {
                return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
            }
            if (n != UDP_LEN || b[0] != 'C' || b[1] != 'B' || b[8] > 8u) {
                continue;
            }
            const uint32_t tag = (uint32_t)b[2] | (uint32_t)b[3] << 8 | (uint32_t)b[4] << 16 | (uint32_t)b[5] << 24;
            if (tag == c->tag) {
                continue; /* öz çərçivəmiz */
            }
            f->id  = (uint16_t)(b[6] | b[7] << 8);
            f->len = b[8];
            memset(f->data, 0, sizeof f->data);
            memcpy(f->data, &b[9], f->len);
            return 1;
        }
        struct can_frame cf;
        const ssize_t    n = recv(c->fd, &cf, sizeof cf, MSG_DONTWAIT);
        if (n < 0) {
            return (errno == EAGAIN || errno == EINTR) ? 0 : -1;
        }
        if (n != (ssize_t)sizeof cf || (cf.can_id & (CAN_EFF_FLAG | CAN_RTR_FLAG | CAN_ERR_FLAG)) != 0u ||
            cf.can_dlc > 8u) {
            continue; /* 29-bit, RTR və error çərçivələri protokola aid deyil */
        }
        f->id  = (uint16_t)(cf.can_id & CAN_SFF_MASK);
        f->len = cf.can_dlc;
        memset(f->data, 0, sizeof f->data);
        memcpy(f->data, cf.data, f->len);
        return 1;
    }
}
