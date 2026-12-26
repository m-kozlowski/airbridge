#pragma once
#include <Arduino.h>
#include <memory>
#include "ota_image_writer.h"

namespace OtaManager {
    constexpr uint32_t UploadIdleSeconds = 60;
    enum class State : uint8_t {
        Disabled, Idle, Checking, Current, Available, Installing, Rebooting,
        Busy, Error,
    };

    struct Upload {
        uint32_t id;
        char partition[17];
        size_t size, wire_size;
        OtaImage::Encoding encoding;
        bool ready;
    };

    struct Status {
        uint32_t revision;
        uint32_t boot_id;
        const char *running_partition;
        Upload upload;
        bool upload_preparing;
        bool upload_prepared;
        bool waiting_for_export;
        State state;
        const char *blocked;
        const char *check_blocked;
        const char *upload_blocked;
        uint8_t progress;
        size_t bytes;
        size_t total_size;
        uint32_t last_check_age_ms;
        char update_version[48];
        char error[64];
        bool version_comparable;
        bool release_installable;
        uint32_t release_notes_id;
    };

    struct ReleaseNotes {
        ReleaseNotes() = default;
        ~ReleaseNotes();
        ReleaseNotes(const ReleaseNotes &) = delete;
        ReleaseNotes &operator=(const ReleaseNotes &) = delete;
        uint32_t id = 0;
        uint8_t *text = nullptr;
        size_t size = 0;
    };

    void init();
    void handle();
    // Normal requests retain reboot/coalescing behavior during OTA. Prepared
    // requests require an idle lease and the running image selected for boot.
    // Preparation runs in handle(); it cannot replace any pending reboot.
    bool request_reboot(bool (*prepare)() = nullptr);

    bool request_check(const char **error = nullptr);
    // No URL installs the checked release; a URL is a one-time image source.
    bool request_install(const char **error = nullptr, const char *url = nullptr);
    void config_changed();
    uint32_t revision();
    bool get_status(Status &status);
    const char *state_name(State state);
    // Pins the exact published description; never fetches or reads storage.
    std::shared_ptr<const ReleaseNotes> release_notes(uint32_t id);

    bool request_upload_prepare(size_t wire_size, size_t image_size,
                                OtaImage::Encoding encoding, const char **error = nullptr);
    bool claim_prepared_upload(uint32_t &lease, const char **error = nullptr,
                               uint32_t expected = 0);
    bool owns_upload(uint32_t lease);
    bool begin_manual_upload(const char **error = nullptr, bool resmed_staging = false);
    void end_manual_upload(bool success, const char *error = nullptr);

    // URL installs begin after worker preparation; HTTP uses claim_prepared_upload.
    bool begin_image(size_t wire_size = 0, size_t image_size = 0,
                     OtaImage::Encoding encoding = OtaImage::Encoding::Auto);
    bool write_image(size_t index, const uint8_t *data, size_t len);
    bool finish_image();
    void abort_image();
    const OtaImage::Status &image_status();

    // Only the ResMed owner/claimed upload source may use these. Promotion
    // transfers OP_MANUAL atomically; no gap in the update/USB reservation.
    const char *resmed_flash_blocked(bool from_manual_upload = false);
    bool begin_resmed_flash(const char **error = nullptr,
                            bool from_manual_upload = false);
    void end_resmed_flash();
    void cancel_resmed_flash_claim();
    bool busy();
}
