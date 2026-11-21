#pragma once

#include "wifi_setup.h"
#include "sd_storage.h"

// The native half of the pair is the EDF header second in file_prefix.
namespace EdfClockStamp {
constexpr size_t SIZE = 8;
inline int64_t first_second(const WiFiSetup::WallTime &esp) {
    return int64_t(esp.seconds) + (esp.milliseconds != 0);
}

inline void encode(const WiFiSetup::WallTime &t, uint8_t *out) {
    SdStorage::put_le32(out, t.seconds);
    SdStorage::put_le16(out + 4, t.milliseconds);
    out[6] = static_cast<uint8_t>(t.source);
    out[7] = 0;
}

inline bool decode(const uint8_t *in, WiFiSetup::WallTime &t) {
    using WiFiSetup::ClockSource;
    t = {SdStorage::get_le32(in), SdStorage::get_le16(in + 4), ClockSource(in[6])};
    return !in[7] && t.milliseconds < 1000 &&
        (t.source == ClockSource::Unknown ? !t.seconds && !t.milliseconds :
         (t.source == ClockSource::Ntp || t.source == ClockSource::ResMed) && t.seconds);
}
}
