/* SPDX-License-Identifier: MIT */
/* Copyright (c) 2026 XP5-ORG */
/* udp_chat.c -- console chat over a modem GUI's UDP data port.  C89; POSIX sockets or Winsock.
 *
 * The GUIs (ne0k-pyqt6-gui, ne0k-c89nuklear_gui) carry no chat box: user data enters and leaves
 * through the UDP data port.  Each datagram sent to the modem's listen port goes on the air as one
 * message; each payload the modem decodes is sent to its destination port.  This program is the
 * console on both ends of that:
 *
 *   udp_chat [-h host] [-t tx_port] [-r rx_port] [-1 [-w secs]]
 *
 *     -h host     the modem's IPv4 address          (default 127.0.0.1)
 *     -t port     modem listen port: lines go there (default 5000, Settings udp.listen_port)
 *     -r port     local port the modem delivers to  (default 5001, Settings udp.dest_port)
 *     -1          one-shot: send each stdin line, wait up to -w seconds (default 5) for as many
 *                 replies, print them, exit 0 if every one came back (for smoke tests).
 *                 -t and -r on the same port make it talk to itself: a socket check with no modem.
 *
 * Interactive: type a line + Enter to send it; received payloads print as "RX: ...".  Ctrl+D
 * (Ctrl+Z Enter on Windows) quits.
 *
 * Build:  cc -std=c89 udp_chat.c -o udp_chat          (Linux, macOS, FreeBSD)
 *         gcc -std=c89 udp_chat.c -o udp_chat.exe -lws2_32   (Windows, MinGW)
 */
#if !defined(_WIN32)
#define _POSIX_C_SOURCE 200112L
#endif
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#if defined(_WIN32)
#include <winsock2.h>
#include <windows.h>
#define sock_close closesocket
typedef SOCKET sock_t;
#else
#include <unistd.h>
#include <sys/types.h>
#include <sys/socket.h>
#include <sys/select.h>
#include <sys/time.h>
#include <netinet/in.h>
#include <arpa/inet.h>
#define sock_close close
typedef int sock_t;
#endif

#ifndef INADDR_NONE                 /* macOS hides it under _POSIX_C_SOURCE */
#define INADDR_NONE 0xffffffffUL
#endif

#define MAXLINE 512

static sock_t fd;
static struct sockaddr_in to;

/* one stdin line -> one datagram; 1 sent, 0 empty line, -1 end of input */
static int send_line(void)
{
    char line[MAXLINE + 2];
    size_t n;
    if (!fgets(line, sizeof line, stdin)) return -1;
    n = strlen(line);
    while (n > 0 && (line[n - 1] == '\n' || line[n - 1] == '\r')) line[--n] = 0;
    if (n == 0) return 0;
    if ((long)sendto(fd, line, (int)n, 0, (struct sockaddr *)&to, sizeof to) == (long)n) return 1;
    perror("udp_chat: sendto");
    return 0;
}

static int rx_print(void)
{
    char d[MAXLINE + 1];
    long n = (long)recv(fd, d, MAXLINE, 0);
    if (n <= 0) return 0;
    d[n] = 0;
    printf("RX: %s\n", d);
    fflush(stdout);
    return 1;
}

#if defined(_WIN32)
/* Winsock select() takes sockets only, so stdin is read on its own thread there */
static volatile LONG w_sent, w_eof;
static DWORD WINAPI stdin_thread(LPVOID p)
{
    int k;
    (void)p;
    while ((k = send_line()) >= 0) if (k) InterlockedIncrement(&w_sent);
    InterlockedExchange(&w_eof, 1);
    return 0;
}
#endif

int main(int argc, char **argv)
{
    const char *host = "127.0.0.1";
    int tx_port = 5000, rx_port = 5001, once = 0, wait_s = 5, i, sent = 0, got = 0, eof = 0;
    time_t eof_t = 0;
    struct sockaddr_in me;

    for (i = 1; i < argc; i++) {
        if (!strcmp(argv[i], "-h") && i + 1 < argc) host = argv[++i];
        else if (!strcmp(argv[i], "-t") && i + 1 < argc) tx_port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-r") && i + 1 < argc) rx_port = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-w") && i + 1 < argc) wait_s = atoi(argv[++i]);
        else if (!strcmp(argv[i], "-1")) once = 1;
        else { fprintf(stderr, "usage: %s [-h host] [-t tx_port] [-r rx_port] [-1 [-w secs]]\n", argv[0]); return 2; }
    }
#if defined(_WIN32)
    {
        WSADATA w;
        if (WSAStartup(MAKEWORD(2, 2), &w) != 0) { fprintf(stderr, "udp_chat: WSAStartup failed\n"); return 1; }
    }
#endif
    memset(&to, 0, sizeof to); to.sin_family = AF_INET; to.sin_port = htons((unsigned short)tx_port);
    to.sin_addr.s_addr = inet_addr(host);
    if (to.sin_addr.s_addr == INADDR_NONE) { fprintf(stderr, "udp_chat: bad IPv4 host %s\n", host); return 2; }
    memset(&me, 0, sizeof me); me.sin_family = AF_INET; me.sin_port = htons((unsigned short)rx_port);
    me.sin_addr.s_addr = htonl(INADDR_ANY);
    fd = socket(AF_INET, SOCK_DGRAM, 0);
    if (bind(fd, (struct sockaddr *)&me, sizeof me) != 0) { perror("udp_chat: bind"); return 1; }
    if (!once) fprintf(stderr, "udp_chat: TX -> %s:%d, RX on :%d.  Type and press Enter; end of input quits.\n", host, tx_port, rx_port);
#if defined(_WIN32)
    if (!CreateThread(0, 0, stdin_thread, 0, 0, 0)) { fprintf(stderr, "udp_chat: no stdin thread\n"); return 1; }
#endif

    for (;;) {
        fd_set r;
        struct timeval tv;
        int n;
        FD_ZERO(&r); FD_SET(fd, &r);
#if !defined(_WIN32)
        if (!eof) FD_SET(0, &r);
#endif
        tv.tv_sec = 0; tv.tv_usec = 200000;
        n = select((int)fd + 1, &r, 0, 0, &tv);
        if (n > 0 && FD_ISSET(fd, &r)) got += rx_print();
#if defined(_WIN32)
        sent = (int)w_sent; eof = (int)w_eof;
#else
        if (n > 0 && !eof && FD_ISSET(0, &r)) {
            int k = send_line();
            if (k < 0) eof = 1; else sent += k;
        }
#endif
        if (eof) {
            if (!eof_t) eof_t = time(0);
            if (!once || got >= sent || time(0) - eof_t >= wait_s) break;
        }
    }
    sock_close(fd);
    if (once) { printf("udp_chat: sent %d, received %d\n", sent, got); return (sent > 0 && got >= sent) ? 0 : 1; }
    return 0;
}
