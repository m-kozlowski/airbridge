#include "board.h"

#if AB_STORAGE_HAS_SDCARD
#include "sd_card_epoch.h"

#include <esp_random.h>
#include <nvs.h>
#include <cstring>

namespace SdStorage::CardEpoch {
namespace {
struct Record {
    Id card;
    uint64_t epoch;
};
static_assert(sizeof(Record) == 24);

bool save(nvs_handle_t handle, const Record &record) {
    return nvs_set_blob(handle, "card_v1", &record, sizeof(record)) == ESP_OK &&
           nvs_commit(handle) == ESP_OK;
}
}  // namespace

uint64_t mount(const Id &card, bool force) {
    const Id unknown = {};
    if (!memcmp(card, unknown, sizeof(card))) return 0;
    nvs_handle_t handle;
    if (nvs_open("sd_storage", NVS_READWRITE, &handle) != ESP_OK) return 0;
    Record record{};
    size_t size = sizeof(record);
    const esp_err_t result = nvs_get_blob(handle, "card_v1", &record, &size);
    if (result != ESP_OK && result != ESP_ERR_NVS_NOT_FOUND &&
        result != ESP_ERR_NVS_INVALID_LENGTH && result != ESP_ERR_NVS_TYPE_MISMATCH) {
        nvs_close(handle);
        return 0;
    }
    if (force || result != ESP_OK || size != sizeof(record) || !record.epoch ||
        memcmp(card, record.card, sizeof(card))) {
        memcpy(record.card, card, sizeof(card));
        const uint64_t old = record.epoch;
        do { esp_fill_random(&record.epoch, sizeof(record.epoch)); }
        while (!record.epoch || record.epoch == old);
        if (!save(handle, record)) record.epoch = 0;
    }
    nvs_close(handle);
    return record.epoch;
}

bool mark_uncertain() {
    nvs_handle_t handle;
    if (nvs_open("sd_storage", NVS_READWRITE, &handle) != ESP_OK) return false;
    const bool ok = save(handle, {});
    nvs_close(handle);
    return ok;
}
}  // namespace SdStorage::CardEpoch
#endif
