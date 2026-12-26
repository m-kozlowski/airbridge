#pragma once

#include "edf_catalog.h"
#include "export_records.h"

namespace ExportRecords {
// Derived proof for one endpoint. A partial write cannot match the expected
// SHA. The receipt and catalog banks remain the authority for every miss.
struct MonthProof {
    EdfCatalog::MonthSpan span;
    uint8_t expected[32]{};
    bool candidate = false;

    bool inspect(const SdStorage::Session &sd, ExportSync::Engine id, uint32_t account,
                 uint32_t ordinal, uint32_t catalog_generation,
                 SessionReceipts *receipts = nullptr) {
        candidate = false;
        span.first = ordinal;
        span.end = ordinal + 1;
        uint8_t cid[16];
        if (!sd.run([&](fs::FS &) {
                return EdfCatalog::month_span(ordinal, catalog_generation, ExportSync::destination_keys[unsigned(id)].therapy_dates, span) &&
                    SdStorage::card_identity(cid);
            })) return false;

        char legacy[64], month[160], path[192];
        if (!paths(id, account, legacy, month, path)) return false;
        StorageMonths::Owned<Table> work;
        {
            if (!work.value || !prepare(sd, legacy, *work.value) ||
                Table::select_on(sd, month, *work.value) != State::Ready ||
                !Table::certain(*work.value)) return false;
            const auto &engine = work.value->engine;
            const auto &bank = engine.banks[engine.newest];
            // Version 3 could skip closed sessions without an Identification bit.
            const uint32_t versions[] = {4, span.generation, bank.generation};
            StorageBanks::Digest hash;
            if (!hash.add(reinterpret_cast<const uint8_t *>(month), strlen(month)) ||
                !hash.add(cid, sizeof(cid)) ||
                !hash.add(reinterpret_cast<const uint8_t *>(versions), sizeof(versions)) ||
                !hash.add(span.digest, sizeof(span.digest)) || !hash.add(bank.digest, sizeof(bank.digest)) ||
                !hash.finish(expected)) return false;
        }
        bool complete = false;
        SdStorage::Reader reader;
        uint8_t saved[sizeof(expected)];
        if (reader.open(sd, path)) {
            if (reader.size() == sizeof(saved)) {
                if (reader.read(saved, sizeof(saved)) != sizeof(saved)) return false;
                complete = !memcmp(saved, expected, sizeof(saved));
            }
        } else if (!reader.missing()) return false;
        candidate = !complete && sd.valid();
        reader.close();
        if (candidate && receipts) receipts->load(sd, month, *work.value, true);
        return complete && sd.valid();
    }

    void save(const SdStorage::Session &sd, ExportSync::Engine id, uint32_t account) const {
        char legacy[64], month[160], path[192];
        if (!paths(id, account, legacy, month, path)) return;
        SdStorage::Writer writer;
        if (writer.open(sd, path) && writer.write(expected, sizeof(expected))) writer.finish(sizeof(expected));
    }

private:
    bool paths(ExportSync::Engine id, uint32_t account, char (&legacy)[64], char (&month)[160], char (&path)[192]) const {
        snprintf(legacy, sizeof(legacy), "/airbridge/%s_%08lx/__import",
                 ExportSync::destination_keys[unsigned(id)].prefix, (unsigned long)account);
        Address where;
        if (!address(legacy, where) || !Table::path(where.account, span.date, month)) return false;
        snprintf(path, sizeof(path), "%s/ready.chk", month);
        return true;
    }
};
}
