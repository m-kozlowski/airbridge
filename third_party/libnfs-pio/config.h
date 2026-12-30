#pragma once

#define LIBNFS_V3_ONLY 1

#define HAVE_ARPA_INET_H 1
#define HAVE_CLOCK_GETTIME 1
#define HAVE_INTTYPES_H 1
#define HAVE_MEMORY_H 1
#define HAVE_NETDB_H 1
#define HAVE_NETINET_IN_H 1
#define HAVE_NETINET_TCP_H 1
#define HAVE_NET_IF_H 1
#define HAVE_SOCKADDR_LEN 1
#define HAVE_SOCKADDR_STORAGE 1
#define HAVE_STDINT_H 1
#define HAVE_STDLIB_H 1
#define HAVE_STRINGS_H 1
#define HAVE_STRING_H 1
#define HAVE_SYS_IOCTL_H 1
#define HAVE_SYS_SOCKET_H 1
#define HAVE_SYS_STAT_H 1
#define HAVE_SYS_TIME_H 1
#define HAVE_SYS_TYPES_H 1
#define HAVE_SYS_UIO_H 1
#define HAVE_UNISTD_H 1
#define HAVE_UTIME_H 1

#include <errno.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <stdint.h>
#include <stdlib.h>
#include <string.h>
#include <sys/poll.h>
#include <sys/socket.h>
#include <sys/time.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <time.h>
#include <unistd.h>

#include <esp_heap_caps.h>
#include <lwip/sockets.h>

#define _U_ __attribute__((unused))
#undef CLOCK_MONOTONIC_COARSE
#define CLOCK_MONOTONIC_COARSE CLOCK_MONOTONIC
#ifndef IPPORT_RESERVED
#define IPPORT_RESERVED 1024
#endif
#ifndef SOL_TCP
#define SOL_TCP IPPROTO_TCP
#endif
#ifndef MSG_NOSIGNAL
#define MSG_NOSIGNAL 0
#endif

// lwIP has no services database. Keep libnfs's reserved port bind loop.
#define getservbyport(port, proto) NULL
#define getpid() 1
#define getuid() 65534
#define getgid() 65534
#define writev lwip_writev
#define readv lwip_readv

// Only these library translation units use the PSRAM allocator.
#define NFS_CAPS (MALLOC_CAP_SPIRAM | MALLOC_CAP_8BIT)
#define malloc(n) heap_caps_malloc((n), NFS_CAPS)
#define calloc(n, size) heap_caps_calloc((n), (size), NFS_CAPS)
#define realloc(ptr, n) heap_caps_realloc((ptr), (n), NFS_CAPS)

static inline char *nfs_psram_strdup(const char *text) {
    size_t size = strlen(text) + 1;
    char *copy = malloc(size);
    if (copy) memcpy(copy, text, size);
    return copy;
}

#define strdup nfs_psram_strdup
