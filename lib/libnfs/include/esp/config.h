/* ESP32 configuration for libnfs (PlatformIO / Arduino-ESP32). */
#pragma once

#include <sys/socket.h>
#include <sys/poll.h>
#include <sys/uio.h>
#include <lwip/sockets.h>
#include <sys/types.h>
#include <stdint.h>

/* ESP-IDF newlib does not ship statvfs or the Linux device-number helpers. */
struct statvfs {
    unsigned long f_bsize;
    unsigned long f_frsize;
    uint64_t f_blocks;
    uint64_t f_bfree;
    uint64_t f_bavail;
    uint64_t f_files;
    uint64_t f_ffree;
    uint64_t f_favail;
    unsigned long f_fsid;
    unsigned long f_flag;
    unsigned long f_namemax;
};

#ifndef major
#define major(device) (((device) >> 8) & 0xff)
#endif
#ifndef minor
#define minor(device) ((device) & 0xff)
#endif

/* The Arduino-ESP32 / ESP-IDF toolchain supplies these POSIX and lwIP APIs. */
#define HAVE_ARPA_INET_H 1
#define HAVE_INTTYPES_H 1
#define HAVE_NETDB_H 1
#define HAVE_NETINET_IN_H 1
#define HAVE_NETINET_TCP_H 1
#define HAVE_STDINT_H 1
#define HAVE_STDLIB_H 1
#define HAVE_STRING_H 1
#define HAVE_STRINGS_H 1
#define HAVE_SYS_SOCKET_H 1
#define HAVE_SYS_STAT_H 1
#define HAVE_SYS_TIME_H 1
#define HAVE_SYS_TYPES_H 1
#define HAVE_SYS_UIO_H 1
#define HAVE_UNISTD_H 1
#define HAVE_UTIME_H 1
#define HAVE_SOCKADDR_STORAGE 1

/* Avoid desktop / optional facilities not provided by ESP32 builds. */
/* NFSv4.2 is intentionally omitted to keep embedded builds smaller. */
#define NO_SRV_AUTOSCAN 1
#define HAVE_CLOCK_MONOTONIC 1
#define NO_GETSERVBYPORT 1

#ifndef SOL_TCP
#define SOL_TCP IPPROTO_TCP
#endif
#ifndef IPPORT_RESERVED
#define IPPORT_RESERVED 1024
#endif

#ifndef _U_
#define _U_ __attribute__((unused))
#endif
