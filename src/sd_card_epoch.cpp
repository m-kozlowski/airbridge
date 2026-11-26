#include "board.h"

#if AB_STORAGE_HAS_SDCARD
#include "sd_card_epoch.h"

#include <esp_random.h>
#include <esp_memory_utils.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/semphr.h>
#include <nvs.h>
#include <cstring>

namespace SdStorage::CardEpoch {
namespace {
struct Record {
    Id card;
    uint64_t epoch;
};
static_assert(sizeof(Record) == 24);

// Even nvs_open can write flash to create the namespace. The SD worker's
// PSRAM stack is inaccessible with the flash cache disabled.
template<class F> void on_nvs_stack(F operation) {
    if (esp_ptr_internal(&operation)) { operation(); return; }
    StaticSemaphore_t storage;
    struct Work { F &call; SemaphoreHandle_t done; };
    Work work{operation, xSemaphoreCreateBinaryStatic(&storage)};
    if (xTaskCreate([](void *arg) {
        auto &w = *static_cast<Work *>(arg);
        w.call();
        xSemaphoreGive(w.done);
        vTaskDelete(nullptr);
    }, "sd_nvs", 4096, &work, uxTaskPriorityGet(nullptr), nullptr) == pdPASS)
        xSemaphoreTake(work.done, portMAX_DELAY);
}

bool save(nvs_handle_t handle, const Record &record) {
    return nvs_set_blob(handle, "card_v1", &record, sizeof(record)) == ESP_OK &&
           nvs_commit(handle) == ESP_OK;
}
uint64_t new_epoch(uint64_t old = 0) {
    uint64_t epoch;
    do { esp_fill_random(&epoch, sizeof(epoch)); } while (!epoch || epoch == old);
    return epoch;
}

Result persistent_epoch(const Id &card, bool force) {
    const Id unknown = {};
    if (!memcmp(card, unknown, sizeof(card))) return {};
    nvs_handle_t handle;
    if (nvs_open("sd_storage", NVS_READWRITE, &handle) != ESP_OK) return {};
    Record record{};
    size_t size = sizeof(record);
    const esp_err_t result = nvs_get_blob(handle, "card_v1", &record, &size);
    if (result != ESP_OK && result != ESP_ERR_NVS_NOT_FOUND &&
        result != ESP_ERR_NVS_INVALID_LENGTH && result != ESP_ERR_NVS_TYPE_MISMATCH) {
        nvs_close(handle);
        return {};
    }
    Source source = Source::Reused;
    if (force || result != ESP_OK || size != sizeof(record) || !record.epoch ||
        memcmp(card, record.card, sizeof(card))) {
        memcpy(record.card, card, sizeof(card));
        record.epoch = new_epoch(record.epoch);
        if (!save(handle, record)) record.epoch = 0;
        source = Source::Saved;
    }
    nvs_close(handle);
    return {record.epoch, source};
}
}  // namespace

Result mount(const Id &card, bool force) {
    Result result{};
    on_nvs_stack([&] { result = persistent_epoch(card, force); });
    return result.value ? result : Result{new_epoch(), Source::Temporary};
}

bool mark_uncertain() {
    bool ok = false;
    on_nvs_stack([&] {
        nvs_handle_t handle;
        if (nvs_open("sd_storage", NVS_READWRITE, &handle) == ESP_OK) {
            ok = save(handle, {});
            nvs_close(handle);
        }
    });
    return ok;
}

bool mark_usb_write() {
    bool ok = false;
    on_nvs_stack([&] {
        nvs_handle_t handle;
        if (nvs_open("sd_storage", NVS_READWRITE, &handle) != ESP_OK) return;
        const uint8_t pending = 1;
        ok = nvs_set_blob(handle, "oxi_usb_v1", &pending, sizeof(pending)) == ESP_OK &&
             save(handle, {});
        nvs_close(handle);
    });
    return ok;
}

bool usb_write_pending() {
    bool pending = true;
    on_nvs_stack([&] {
        nvs_handle_t handle;
        if (nvs_open("sd_storage", NVS_READWRITE, &handle) != ESP_OK) return;
        uint8_t value = 1;
        size_t size = sizeof(value);
        const auto result = nvs_get_blob(handle, "oxi_usb_v1", &value, &size);
        pending = result != ESP_ERR_NVS_NOT_FOUND &&
            (result != ESP_OK || size != sizeof(value) || value);
        nvs_close(handle);
    });
    return pending;
}

bool clear_usb_write() {
    bool ok = false;
    on_nvs_stack([&] {
        nvs_handle_t handle;
        if (nvs_open("sd_storage", NVS_READWRITE, &handle) != ESP_OK) return;
        const uint8_t clean = 0;
        ok = nvs_set_blob(handle, "oxi_usb_v1", &clean, sizeof(clean)) == ESP_OK &&
             nvs_commit(handle) == ESP_OK;
        nvs_close(handle);
    });
    return ok;
}
}  // namespace SdStorage::CardEpoch
#endif
