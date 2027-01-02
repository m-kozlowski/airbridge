#include "oxi_udp.h"
#include "oxi_arbiter.h"
#include "app_config.h"
#include "debug_log.h"
#include "board.h"
#if AB_STORAGE_HAS_SDCARD
#include "oxi_live.h"
#endif
#include <cstring>
#include <lwip/sockets.h>
#include <lwip/inet.h>

#define UDP_TASK_STACK  3072
#define UDP_TASK_PRIO   3

namespace {
using namespace OxiUdp;

struct __attribute__((packed)) V1 {
    uint8_t magic[2], flags;
    uint16_t oxygen, pulse;
};

struct __attribute__((packed)) V2 {
    uint8_t magic[2], version, supported, updated, valid;
    char id[IdBytes];
    uint8_t oxygen, motion;
    uint16_t pulse;
    uint32_t pi;
};
static_assert(sizeof(V1) == 7 && sizeof(V2) == 26 && __BYTE_ORDER__ == __ORDER_LITTLE_ENDIAN__);

bool decode(const V2 &packet, OxiUdp::Source &source, OxiMeasurement &sample) {
    using M = OxiMeasurement;
    if (packet.magic[0] != 0x55 || packet.magic[1] != 0xac || packet.version != 2 ||
        !packet.supported || (packet.supported & ~M::All) ||
        (packet.updated & ~packet.supported) || (packet.valid & ~packet.updated))
        return false;

    std::string_view id(packet.id, sizeof(packet.id));
    while (!id.empty() && !id.back()) id.remove_suffix(1);
    if (!valid_id(id)) return false;

    const auto valid = packet.valid;
    if ((valid & M::Oxygen) ? !packet.oxygen || packet.oxygen > 100 : packet.oxygen != 0) return false;
    if ((valid & M::Pulse) ? !packet.pulse || packet.pulse > 300 || packet.pulse == 255 : packet.pulse != 0)
        return false;
    if ((valid & M::Pi) ? packet.pi > 100000 : packet.pi != 0) return false;
    if (!(valid & M::Motion) && packet.motion) return false;

    memcpy(source, Prefix.data(), Prefix.size());
    memcpy(source + Prefix.size(), id.data(), id.size());
    source[Prefix.size() + id.size()] = 0;
    sample = {};
    sample.updated = packet.updated;
    if (valid & M::Oxygen) sample.oxygen = packet.oxygen;
    if (valid & M::Pulse) sample.pulse = packet.pulse;
    if (valid & M::Pi) sample.pi = packet.pi / 1000.0f;
    if (valid & M::Motion) sample.motion = packet.motion;
    return true;
}

void receive(const uint8_t *buf, size_t len, const in_addr &remote) {
    const uint32_t received = millis();
    OxiMeasurement sample;
    if (len == sizeof(V1)) {
        V1 packet;
        memcpy(&packet, buf, sizeof(packet));
        if (packet.magic[0] != 0x55 || packet.magic[1] != 0xab) {
            Log::logf(CAT_OXI, LOG_DEBUG, "UDP bad magic %02X %02X\n", packet.magic[0], packet.magic[1]);
            return;
        }
        if (packet.flags & 0xe0) {
            Log::logf(CAT_OXI, LOG_DEBUG, "UDP bad flags %02X\n", packet.flags);
            return;
        }

        sample.updated = OxiMeasurement::Vitals;
        const auto oxygen = parse_sfloat(packet.oxygen);
        const auto pulse = parse_sfloat(packet.pulse);
        if (oxygen >= 0 && oxygen <= 100) sample.oxygen = oxygen;
        if (pulse >= 0 && pulse <= 500) sample.pulse = pulse;
        const bool invalid = oxygen < 0 || pulse < 0;
        if (invalid) {
            Log::logf(CAT_OXI, LOG_DEBUG, "UDP invalid (raw=%04X,%04X)\n", packet.oxygen, packet.pulse);
        } else if (!sample.pair()) {
            Log::logf(CAT_OXI, LOG_WARN, "UDP out of range (spo2=%d hr=%d)\n", oxygen, pulse);
        } else {
            Log::logf(CAT_OXI, LOG_DEBUG, "UDP SpO2=%d HR=%d\n", oxygen, pulse);
        }

        char address[INET_ADDRSTRLEN];
        if ((invalid || sample.pair()) && inet_ntop(AF_INET, &remote, address, sizeof(address)))
            OxiArbiter::feed(OXI_SRC_UDP, sample, address, OxiMeasurement::Vitals, received);
#if AB_STORAGE_HAS_SDCARD
        if (sample.oxygen >= 0 || sample.pulse >= 0 || invalid)
            OxiLive::observe_udp(Legacy, sample, received);
#endif
        return;
    }

    if (len != sizeof(V2)) {
        Log::logf(CAT_OXI, LOG_DEBUG, "UDP bad length %u\n", unsigned(len));
        return;
    }
    V2 packet;
    memcpy(&packet, buf, sizeof(packet));
    OxiUdp::Source source;
    if (!decode(packet, source, sample)) {
        Log::logf(CAT_OXI, LOG_DEBUG, "UDP invalid v2 packet\n");
        return;
    }

    Log::logf(CAT_OXI, LOG_DEBUG, "UDP %s supported=%02X updated=%02X valid=%02X\n",
              source, packet.supported, packet.updated, packet.valid);
    OxiArbiter::feed(OXI_SRC_UDP, sample, source, packet.supported, received);
#if AB_STORAGE_HAS_SDCARD
    if (sample.updated) OxiLive::observe_udp(source, sample, received);
#endif
}

void udp_task(void *) {
    auto &cfg = Config::get();
    uint16_t port = cfg.udp_oxi_port;
    if (port == 0) {
        Log::logf(CAT_OXI, LOG_DEBUG, "UDP disabled (port=0)\n");
        vTaskDelete(NULL);
        return;
    }

    int fd = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    sockaddr_in local = {};
    local.sin_family = AF_INET;
    local.sin_port = htons(port);
    local.sin_addr.s_addr = htonl(INADDR_ANY);
    if (fd < 0 || bind(fd, (sockaddr *)&local, sizeof(local)) < 0) {
        if (fd >= 0) close(fd);
        Log::logf(CAT_OXI, LOG_ERROR, "UDP bind failed on port %u\n", port);
        vTaskDelete(NULL);
        return;
    }
    Log::logf(CAT_OXI, LOG_INFO, "UDP listening on port %u\n", port);

    while (true) {
        // One extra byte distinguishes oversized datagrams without retaining them.
        uint8_t buf[sizeof(V2) + 1];
        sockaddr_in remote = {};
        socklen_t remote_size = sizeof(remote);
        int len = recvfrom(fd, buf, sizeof(buf), MSG_DONTWAIT,
                           (sockaddr *)&remote, &remote_size);
        if (len < 0) {
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        receive(buf, len, remote.sin_addr);
        vTaskDelay(1);  // yield after each packet
    }
}
}

void OxiUdp::init() {
    xTaskCreatePinnedToCore(udp_task, "oxi_udp", UDP_TASK_STACK,
                            nullptr, UDP_TASK_PRIO, nullptr, 0);
}
