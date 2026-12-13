/* ESP32 compatibility functions for APIs missing from newlib/lwIP. */
#include <errno.h>
#include <stddef.h>
#include <sys/types.h>
#include <sys/uio.h>
#include <lwip/sockets.h>
#include <unistd.h>
#include <time.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

uid_t getuid(void)
{
    return 0;
}

gid_t getgid(void)
{
    return 0;
}

int nanosleep(const struct timespec *request, struct timespec *remaining)
{
    if (!request || request->tv_sec < 0 || request->tv_nsec < 0) {
        errno = EINVAL;
        return -1;
    }
    uint64_t milliseconds = (uint64_t)request->tv_sec * 1000 +
        ((uint64_t)request->tv_nsec + 999999) / 1000000;
    if (milliseconds) vTaskDelay(pdMS_TO_TICKS(milliseconds));
    if (remaining) remaining->tv_sec = remaining->tv_nsec = 0;
    return 0;
}
