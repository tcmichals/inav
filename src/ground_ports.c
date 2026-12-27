/* SPDX-License-Identifier: GPL-3.0-or-later
 * @impl [SPEC-IR-28] docs/SPECIFICATION.md
 * INAV's serial ports are network ports without a password, open to every network. Here only programs on the same computer reach them; a ground
 * station comes in through ssh, which asks who it is. INAV_LISTEN=<IPv4 address of this computer> opens them on that one address. */
// @from inav drivers/serial_tcp.c: tcpReConfigure | same [SPEC-IR-28]: INAV's function runs, only the address in its bind() is ours
#include <arpa/inet.h>
#include <netinet/in.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <sys/socket.h>

int __real_bind(int fd, const struct sockaddr *address, socklen_t length);
int __wrap_bind(int fd, const struct sockaddr *address, socklen_t length)
{
    int type = 0;
    socklen_t size = sizeof(type);
    if (getsockopt(fd, SOL_SOCKET, SO_TYPE, &type, &size) != 0 || type != SOCK_STREAM) return __real_bind(fd, address, length);
    const char *text = getenv("INAV_LISTEN");
    struct in_addr where;
    if (inet_pton(AF_INET, text ? text : "127.0.0.1", &where) != 1) {
        fprintf(stderr, "INAV_LISTEN must be an IPv4 address of this computer, not \"%s\"\n", text);
        exit(1);
    }
    if (address->sa_family == AF_INET) {
        struct sockaddr_in a;
        memcpy(&a, address, sizeof(a));
        a.sin_addr = where;
        return __real_bind(fd, (const struct sockaddr *)&a, sizeof(a));
    }
    if (address->sa_family == AF_INET6) {                 /* the same address, written the IPv6 way */
        struct sockaddr_in6 a;
        memcpy(&a, address, sizeof(a));
        memset(&a.sin6_addr, 0, sizeof(a.sin6_addr));
        a.sin6_addr.s6_addr[10] = a.sin6_addr.s6_addr[11] = 0xFF;
        memcpy(&a.sin6_addr.s6_addr[12], &where, sizeof(where));
        return __real_bind(fd, (const struct sockaddr *)&a, sizeof(a));
    }
    return __real_bind(fd, address, length);
}
