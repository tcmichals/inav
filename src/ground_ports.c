/* SPDX-License-Identifier: GPL-3.0-or-later
 * @impl [SPEC-IR-12] [SPEC-IR-28] [SPEC-IR-36] docs/SPECIFICATION.md
 * INAV's serial ports on Linux are network ports. This file takes the place of drivers/serial_tcp.c: only this computer reaches the ports, the
 * flight thread shares no lock with the network threads, and a client that floods or never reads does not hold it up. */
// @from inav drivers/serial_tcp.c: tcpReConfigure, tcpOpen, tcpReceiveThread, tcpReceive | different [SPEC-IR-36]: a port that is taken ends the program; one address only
// @from inav drivers/serial_tcp.c: tcpReceiveBytes, tcpReceiveBytesEx, tcpRead, tcpTotalRxBytesWaiting, tcpRXBytesFree | different [SPEC-IR-36]: no lock; a full buffer waits instead of being overwritten
// @from inav drivers/serial_tcp.c: tcpWritBuf, tcpWrite | different [SPEC-IR-12]: never waits; what does not fit is lost
// @from inav drivers/serial_tcp.c: tcpTotalTxBytesFree, isTcpTransmitBufferEmpty, tcpIsConnected, getTcpPortIndex | same [SPEC-IR-12]: answers for INAV
// @from inav drivers/serial_tcp.c: tcpSetBaudRate, tcpSetMode, tcpSetOptions | same [SPEC-IR-12]: nothing to do on a network port
#define _GNU_SOURCE                                       /* accept4() */
#include <errno.h>
#include <netinet/tcp.h>
#include <pthread.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>
#include "platform.h"
#include "common/utils.h"
#include "drivers/serial.h"
#include "drivers/serial_tcp.h"
#include "target/SITL/serial_proxy.h"

/* One network thread writes rxBufferHead, the flight thread writes rxBufferTail. */
#define LOAD(x)     __atomic_load_n(&(x), __ATOMIC_ACQUIRE)
#define STORE(x, v) __atomic_store_n(&(x), (v), __ATOMIC_RELEASE)

uint16_t tcpBasePort = TCP_BASE_PORT_DEFAULT;
static tcpPort_t ports[SERIAL_PORT_COUNT];

static uint32_t waiting(const serialPort_t *s) { return (LOAD(s->rxBufferHead) + s->rxBufferSize - LOAD(s->rxBufferTail)) % s->rxBufferSize; }
static uint32_t room(const serialPort_t *s) { return s->rxBufferSize - 1 - waiting(s); }

static void deliver(tcpPort_t *port, const uint8_t *data, ssize_t size)
{
    serialPort_t *s = &port->serialPort;
    for (ssize_t i = 0; i < size; i++) {
        if (s->rxCallback) { s->rxCallback(data[i], s->rxCallbackData); continue; }
        while (room(s) == 0) usleep(1000);                /* the network waits, not the flight thread */
        const uint32_t head = s->rxBufferHead;
        s->rxBuffer[head] = data[i];
        STORE(s->rxBufferHead, (head + 1) % s->rxBufferSize);
    }
}
static void *network(void *arg)
{
    tcpPort_t *port = arg;
    uint8_t data[TCP_BUFFER_SIZE / 4];
    for (;;) {
        const int client = accept4(port->socketFd, NULL, NULL, SOCK_CLOEXEC);
        if (client < 0) { usleep(100000); continue; }
        const int one = 1;
        (void)setsockopt(client, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
        port->clientSocketFd = client;
        STORE(port->isClientConnected, true);
        ssize_t n;
        while ((n = recv(client, data, sizeof data, 0)) > 0 || (n < 0 && errno == EINTR)) {
            if (n > 0) deliver(port, data, n);
            usleep(1000);                                 /* at most 0.5 MB/s: INAV reads until its buffer is empty and must get there */
        }
        STORE(port->isClientConnected, false);
        usleep(10000);                                    /* the flight thread may be sending just now */
        close(client);
    }
    return NULL;
}
static void refuse(const char *what, int number)
{
    fprintf(stderr, "[SOCKET] %s TCP %d: %s. Is the flight program running already?\n", what, number, strerror(errno));
    exit(1);
}

static const struct serialPortVTable vtable[];
serialPort_t *tcpOpen(USART_TypeDef *USARTx, serialReceiveCallbackPtr callback, void *callbackData, uint32_t baudRate, portMode_t mode, portOptions_t options)
{
    const uint32_t id = (uintptr_t)USARTx;
    if (id < 1 || id > SERIAL_PORT_COUNT) return NULL;
    tcpPort_t *port = &ports[id - 1];
    serialPort_t *s = &port->serialPort;
    s->vTable = vtable;
    s->rxCallback = callback;
    s->rxCallbackData = callbackData;
    s->baudRate = baudRate;
    s->mode = mode;
    s->options = options;
    if (port->isInitalized) return s;
    s->rxBuffer = port->rxBuffer;
    s->rxBufferSize = TCP_BUFFER_SIZE;
    port->id = id;

    const char *text = getenv("INAV_LISTEN");
    struct sockaddr_in where = { .sin_family = AF_INET, .sin_port = htons(tcpBasePort + id - 1) };
    if (inet_pton(AF_INET, text ? text : "127.0.0.1", &where.sin_addr) != 1) {
        fprintf(stderr, "INAV_LISTEN must be an IPv4 address of this computer, not \"%s\"\n", text);
        exit(1);
    }
    const int number = ntohs(where.sin_port), one = 1;
    port->socketFd = socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
    if (port->socketFd < 0 || setsockopt(port->socketFd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof one) != 0) refuse("no socket for", number);
    if (bind(port->socketFd, (struct sockaddr *)&where, sizeof where) != 0 || listen(port->socketFd, 4) != 0) refuse("can not open", number);
    if (pthread_create(&port->receiveThread, NULL, network, port) != 0) refuse("no thread for", number);
    port->isInitalized = true;
    fprintf(stderr, "[SOCKET] Bind TCP %s:%d to UART%u\n", text ? text : "127.0.0.1", number, (unsigned)id);
    return s;
}

static uint8_t readByte(serialPort_t *s)
{
    if (waiting(s) == 0) return 0;
    const uint32_t tail = s->rxBufferTail;
    const uint8_t byte = s->rxBuffer[tail];
    STORE(s->rxBufferTail, (tail + 1) % s->rxBufferSize);
    return byte;
}
static void writeBytes(serialPort_t *s, const void *data, int count)
{
    tcpPort_t *port = (tcpPort_t *)s;
    if (LOAD(port->isClientConnected)) (void)!send(port->clientSocketFd, data, count, MSG_DONTWAIT | MSG_NOSIGNAL);
}
static void writeByte(serialPort_t *s, uint8_t byte)
{
    writeBytes(s, &byte, 1);
    if (!serialFCProxy && serialProxyIsConnected() && ((tcpPort_t *)s)->id == serialUartIndex) serialProxyWriteData(&byte, 1);
}
static uint32_t txFree(const serialPort_t *s) { UNUSED(s); return TCP_MAX_PACKET_SIZE; }
static bool txEmpty(const serialPort_t *s) { UNUSED(s); return true; }
static bool connected(const serialPort_t *s) { return LOAD(((const tcpPort_t *)s)->isClientConnected); }
static void setBaudRate(serialPort_t *s, uint32_t rate) { UNUSED(s); UNUSED(rate); }
static void setMode(serialPort_t *s, portMode_t mode) { UNUSED(s); UNUSED(mode); }
static void setOptions(serialPort_t *s, portOptions_t options) { UNUSED(s); UNUSED(options); }
static const struct serialPortVTable vtable[] = {{
    .serialWrite = writeByte, .serialTotalRxWaiting = waiting, .serialTotalTxFree = txFree, .serialRead = readByte, .serialSetBaudRate = setBaudRate,
    .isSerialTransmitBufferEmpty = txEmpty, .setMode = setMode, .setOptions = setOptions, .isConnected = connected, .writeBuf = writeBytes,
}};

/* INAV's serial proxy (--serialport) */
void tcpReceiveBytesEx(int index, const uint8_t *data, ssize_t size) { deliver(&ports[index], data, size); }
uint32_t tcpRXBytesFree(int index) { return ports[index].serialPort.rxBufferSize ? room(&ports[index].serialPort) : 0; }
