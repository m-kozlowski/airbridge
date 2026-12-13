Import("env")
import os

lib_source_dir = os.path.join(env.subst("$PROJECT_DIR"), "lib", "libnfs")

# libnfs's generated configure header is replaced with the ESP32 feature set.
# Keep all protocol source directories on the include path because generated
# RPC headers include one another using their local names.
env.Append(CPPPATH=[
    os.path.join(lib_source_dir, "include"),
    os.path.join(lib_source_dir, "include/nfsc"),
    os.path.join(lib_source_dir, "include/esp"),
    os.path.join(lib_source_dir, "mount"),
    os.path.join(lib_source_dir, "nfs"),
    os.path.join(lib_source_dir, "nfs4"),
    os.path.join(lib_source_dir, "nlm"),
    os.path.join(lib_source_dir, "nsm"),
    os.path.join(lib_source_dir, "portmap"),
    os.path.join(lib_source_dir, "rquota"),
    os.path.join(lib_source_dir, "lib"),
])

env.Append(CPPDEFINES=[
    "HAVE_CONFIG_H",
    "HAVE_ARPA_INET_H",
    "HAVE_INTTYPES_H",
    "HAVE_NETDB_H",
    "HAVE_NETINET_IN_H",
    "HAVE_NETINET_TCP_H",
    "HAVE_STDINT_H",
    "HAVE_STDLIB_H",
    "HAVE_STRING_H",
    "HAVE_STRINGS_H",
    "HAVE_SYS_SOCKET_H",
    "HAVE_SYS_STAT_H",
    "HAVE_SYS_TIME_H",
    "HAVE_SYS_TYPES_H",
    "HAVE_SYS_UIO_H",
    "HAVE_UNISTD_H",
    "HAVE_UTIME_H",
    "HAVE_CLOCK_MONOTONIC",
    "HAVE_SOCKADDR_STORAGE",
    "ESP_PLATFORM",
    ("_U_", ""),
])
