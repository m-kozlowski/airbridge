#include "clinical_settings.h"
#include "clinical_field_rules.h"
#include "airsense_state.h"
#include "custom_settings_protocol.h"
#include "hex_util.h"
#include <limits.h>
#include "clinical_jobs.h"
#include "settings_defs.h"
#include "uart_arbiter.h"
#include "memory_manager.h"
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <string_view>

namespace ClinicalSettings {
namespace {
constexpr uint8_t VALID = 1, CUSTOM = 2, HAS_CONDITION = 4, HAS_PAIR = 8, UNREADABLE = 16;
const char *const GROUPS[] = {"therapy", "comfort", "accessories", "options", "configuration"};

enum Stage : uint8_t {
    ARRAY_START, ENTRY_START, LABEL, GROUP, GROUP_PATH_START, GROUP_PATH_ITEM,
    VALUE, EDITABLE, SOURCE, IVAPS_RESULT, IVAPS_INPUTS, HEIGHT_INPUTS_STAGE, SNAP_DOWN,
    VISIBLE_TAG, VISIBLE_OP, VISIBLE_VALUE, VISIBLE_END,
    PAIR_SWITCH, PAIR_MANUAL, PAIR_MIN, PAIR_MAX, PAIR_STEP,
    PAIR_PER_C, PAIR_ZERO_C, PAIR_END, TYPE,
    OPTIONS_START, OPTION_START, OPTION_VALUE, OPTION_LABEL, OPTION_END,
    SCALE, RAW_STEP, DECIMALS, RAW_MIN, RAW_MAX, UNITS, DISPLAY_VALUE, MINIMUM,
    MAXIMUM, STEP, ENTRY_END, PROFILE_FIELDS, PROFILE_START, PROFILE_TAG, DONE
};

static_assert(MODE_COUNT <= 16, "Stock mode mask must cover every supported layout");

// Only the ClinicalJobs worker reads or replaces this mask. HTTP cursors
// retain their own copy in the snapshot, never a reference to this cache.
struct {
    uint32_t device, metadata;
    uint16_t mask;
} stock_mode_cache{};

// Layout facts, not editable values. Replaced on each successful form open.
struct {
    uint32_t device, metadata;
    uint16_t modes, facts;
} profile_schema{};

uint16_t read_stock_modes(int first) {
    uint16_t modes = 0;
    int advertised = -1;
    // The active option usually gives the bound immediately. A denied
    // index (6033) tells us nothing about the indices after it.
    for (int i = -1; i < MODE_COUNT && (advertised < 0 || i < advertised); ++i) {
        if (i == first) continue;
        const int index = i < 0 ? first : i;
        char command[16], response[QFRAME_MAX_PAYLOAD + 1] = {};
        snprintf(command, sizeof(command), "G C #MOP %02X", unsigned(index));
        uint16_t length = sizeof(response);
        const uint16_t remaining = ClinicalJobs::remaining_ms();
        if (!remaining) return 0;
        const bool ok = Arbiter::send_cmd(command, CMD_SRC_TCP, CMD_PRIO_NORMAL,
                                          response, &length, 0, remaining);
        const char *value = length < sizeof(response) ? qframe_response_value(response) : nullptr;
        if (!ok && ((value && !strcmp(value, "6033")) ||
                    (length == 4 && !memcmp(response, "6033", 4)))) continue;
        CustomSettingsProtocol::enum_option_t option;
        if (!ok || !CustomSettingsProtocol::parse_enum_option(value, option) ||
            index >= option.count || (advertised >= 0 && advertised != option.count)) return 0;
        advertised = option.count;
        modes |= 1u << index;
    }
    return modes;
}

// Signed indices distinguish the custom registry from the stock catalog.
template <typename Visit>
void for_each_profile_field(const CustomSettings::MetadataLease &metadata, int mode,
                            uint16_t facts, Visit visit) {
    const bool known = mode >= 0 && mode < MODE_COUNT;
    const unsigned bit = known ? 1u << mode : 0;
    int cm_row = -1, inches_row = -1;
    auto stock = [&](const char *tag, uint8_t group, int *placed = nullptr) {
        const uint8_t rule = field_rule_index(tag);
        if (!FIELD_RULES[rule].available(bit, facts)) return;
        const int index = known ? metadata.find(tag) : -1;
        if (index < 0) {
            if (const auto *v = var_lookup(tag)) visit(tag, ~(v - VAR_CATALOG), group, rule);
        } else if (placed) {
            CustomSettings::entry_view_t entry;
            metadata.entry(index, entry);
            if (entry.category == group && (entry.mop_mask & bit)) {
                visit(tag, index, group, rule);
                *placed = index;
            }
        }
    };
    auto list = [&](const char *const *tags, uint8_t group) {
        for (; *tags; ++tags) {
            const bool height = !strcmp(*tags, "PHT");
            stock(*tags, group, height ? &cm_row : nullptr);
            if (height) stock("PHI", group, &inches_row);
        }
    };
    if (!known) { stock("MOP", 0); return; }
    for (uint8_t group = 0; group < 5; ++group) {
        switch (group) {
            case 0: stock("MOP", 0); list(MODE_LAYOUT[mode], 0); break;
            case 1: list(COMFORT_LAYOUT[mode], 1); list(EPR_VARS, 1); break;
            case 2: list(ACCESSORY_VARS, 2); break;
            case 3: list(OPTION_VARS, 3); break;
            case 4: list(CONFIGURATION_VARS, 4); break;
        }
        for (uint16_t i = 0; i < metadata.count(); ++i) {
            if (i == cm_row || i == inches_row) continue;
            CustomSettings::entry_view_t entry;
            metadata.entry(i, entry);
            if (entry.category != group || (!(entry.mop_mask & bit) && strcmp(entry.name, "MOP"))) continue;
            const uint8_t rule = field_rule_index(entry.name);
            if (FIELD_RULES[rule].available(bit, facts)) visit(entry.name, i, group, rule);
        }
    }
}

}

struct Snapshot::Layouts {
    uint16_t ends[MODE_COUNT];
    int16_t tags[];  // Custom metadata index, or bitwise complement of stock index.
};

Snapshot::~Snapshot() { reset(); }

void Snapshot::reset() {
    aircannect::Memory::free(values_);
    aircannect::Memory::free(layouts_);
    layouts_ = nullptr;
    values_ = nullptr;
    count_ = 0;
    stock_modes_ = 0;
    length_ = 0;
    error_ = nullptr;
    metadata_.reset();
}

static Arbiter::VarResult read_raw(const char *cmd, int &value) {
    uint16_t remaining = ClinicalJobs::remaining_ms();
    if (!remaining) return Arbiter::VarResult::Failed;
    uint32_t raw;
    auto result = Arbiter::read_var_hex(cmd, CMD_SRC_TCP, CMD_PRIO_NORMAL, raw, 0, nullptr, remaining);
    if (result != Arbiter::VarResult::Ok) return result;
    if (raw > INT_MAX) return Arbiter::VarResult::Failed;
    value = static_cast<int>(raw);
    return Arbiter::VarResult::Ok;
}

bool known_stock(const char *cmd) { return var_lookup(cmd) != nullptr; }

bool read_for_save(const CustomSettings::MetadataLease &metadata, const char *cmd, uint32_t &raw) {
    const int index = metadata.find(cmd);
    if (index >= 0) return metadata.read_raw(index, raw);
    int value = 0;
    if (!known_stock(cmd) || read_raw(cmd, value) != Arbiter::VarResult::Ok) return false;
    raw = value;
    return true;
}

void mode_label(int mode, char *out, size_t capacity) {
    if (capacity && !setting_enum_label(var_lookup("MOP"), mode, out, capacity)) out[0] = 0;
}

int collect(Snapshot &snapshot, int profile, const char *fields) {
    snapshot.reset();
    auto fail = [&](const char *error, int code = 503) {
        snapshot.reset();
        snapshot.error_ = error;
        return code;
    };
    const uint32_t device = AirSenseState::identity_generation();
    if (!snapshot.metadata_.acquire())
        return fail("{\"error\":\"settings_metadata_unavailable\"}");
    const uint32_t metadata = snapshot.metadata_.generation();
    const bool subset = profile >= 0;
    int mop = profile;
    if (subset && (profile >= MODE_COUNT || profile_schema.device != device ||
        profile_schema.metadata != metadata || !(profile_schema.modes & (1u << profile))))
        return fail("{\"error\":\"settings_profile_unavailable\"}", 409);
    if (!subset && read_raw("MOP", mop) != Arbiter::VarResult::Ok)
        return fail("{\"error\":\"settings_mode_unavailable\"}");
    snapshot.active_mode_ = mop;
    const bool known_mode = mop >= 0 && mop < MODE_COUNT;
    const uint16_t mode_bit = known_mode ? 1u << mop : 0;
    const int custom_mode = snapshot.metadata_.find("MOP");
    if (!subset && known_mode && custom_mode < 0) {
        snapshot.stock_modes_ = stock_mode_cache.mask && stock_mode_cache.device == device &&
            stock_mode_cache.metadata == metadata ? stock_mode_cache.mask :
            read_stock_modes(mop);
    }
    uint16_t modes = subset ? profile_schema.modes : snapshot.stock_modes_;
    if (profile == OpenProfiles && known_mode && custom_mode >= 0) {
        CustomSettings::entry_view_t entry;
        snapshot.metadata_.entry(custom_mode, entry);
        for (unsigned i = 0; i < entry.option_count; ++i) {
            CustomSettings::option_view_t option;
            if (snapshot.metadata_.option(custom_mode, i, option) && option.value < MODE_COUNT)
                modes |= 1u << option.value;
        }
    }

    int tmu = -1;
    int hum = -1, htb = -1;
    if (known_mode && !subset) {
        read_raw("TMU", tmu);
        read_raw("HUM", hum);
        read_raw("HTB", htb);
    }

    const bool need_height = !subset && (mode_bit == IVaps || (profile == OpenProfiles && (modes & IVaps)));
    int ihu = -1;
    if (need_height && read_raw("IHU", ihu) == Arbiter::VarResult::Missing &&
        snapshot.metadata_.find("IHU") < 0) ihu = 0; // Stock without a unit selector: PHT only.

    int aoa = -1;
    if (known_mode && !subset) read_raw("AOA", aoa);
    bool leak_alert_active = false;
    if (aoa == 0) {
        char response[32] = {};
        uint16_t length = sizeof(response);
        const uint16_t remaining = ClinicalJobs::remaining_ms();
        uint8_t flags = 0;
        const bool ok = remaining && Arbiter::send_cmd("G C #ALR", CMD_SRC_TCP,
            CMD_PRIO_NORMAL, response, &length, 0, remaining);
        // ACT describes availability; the value of ALR only enables/disables it.
        leak_alert_active = ok && length < sizeof(response) &&
            CustomSettingsProtocol::parse_enum_flags(qframe_response_value(response), flags) &&
            (flags & 0x01);
    }
    uint16_t facts = 0;
    if (ihu == 0) facts |= HeightCm;
    if (ihu == 1) facts |= HeightInches;
    if (facts & (HeightCm | HeightInches)) {
        CustomSettings::entry_view_t units;
        const int index = snapshot.metadata_.find("IHU");
        if (index >= 0 && snapshot.metadata_.entry(index, units) && (units.mop_mask & IVaps) &&
            units.kind == CustomSettings::KIND_ENUM && (units.flags & CustomSettings::FLAG_EDITABLE))
            facts |= HeightSelector | HeightCm | HeightInches;
    }
    if (hum == 1) facts |= InternalHumidifier;
    if (htb >= 0) facts |= TubeKnown | (htb ? HeatedTube : UnheatedTube);
    if (aoa == 0) {
        facts |= NoAlarmAccessory;
        if (!leak_alert_active) facts |= LocalAlertWithoutAct;
    }
    if (aoa == 1) facts |= ExternalAlarm;
    if (subset) facts = profile_schema.facts;

    const std::string_view requested(fields ? fields : "");
    auto include = [&](const char *name) {
        if (!subset) return true;
        for (size_t i = 0; i < requested.size(); i += 4)
            if (requested.substr(i, 3) == name) return true;
        return false;
    };
    auto layout = [&](int mode, bool read, int16_t *tags = nullptr) {
        uint16_t count = 0;
        for_each_profile_field(snapshot.metadata_, mode, facts,
            [&](const char *tag, int16_t index, uint8_t group, uint8_t rule_id) {
                if (!include(tag)) return;
                const uint16_t row = count++;
                if (tags) tags[row] = index;
                if (!read) return;

                const bool custom = index >= 0;
                int scalar = 0;
                uint32_t raw = 0;
                bool ok = true;
                if (!strcmp(tag, "MOP")) raw = mop;
                else if (need_height && !strcmp(tag, "IHU")) { raw = ihu; ok = ihu >= 0; }
                else if (!subset && !strcmp(tag, "TMU")) { raw = tmu; ok = tmu >= 0; }
                else if (custom) ok = snapshot.metadata_.read_raw(index, raw);
                else { ok = read_raw(tag, scalar) == Arbiter::VarResult::Ok; raw = scalar; }

                uint8_t flags = custom ? CUSTOM : 0;
                if (ok) flags |= VALID;
                else if (profile != CurrentFields) flags |= UNREADABLE;
                const auto &rule = FIELD_RULES[rule_id];
                if (rule.when && (facts & rule.when->required_facts) == rule.when->required_facts)
                    flags |= HAS_CONDITION;
                if (!custom && rule.pair.selector && snapshot.metadata_.find(rule.pair.selector) < 0)
                    flags |= HAS_PAIR;
                snapshot.values_[row] = {raw, uint16_t(custom ? index : ~index), group, flags, rule_id};
            });
        return count;
    };
    snapshot.count_ = layout(mop, false);
    if (subset && (!snapshot.count_ || requested.size() != size_t(snapshot.count_) * 4 - 1 ||
        include("MOP"))) return fail("{\"error\":\"invalid_profile_fields\"}", 400);
    if (profile == OpenProfiles) {
        uint16_t total = 0, ends[MODE_COUNT];
        for (int i = 0; i < MODE_COUNT; ++i) {
            if ((modes | mode_bit) & (1u << i)) total += layout(i, false);
            ends[i] = total;
        }
        const size_t bytes = sizeof(Snapshot::Layouts) + total * sizeof(int16_t);
        auto *layouts = static_cast<Snapshot::Layouts *>(aircannect::Memory::alloc_large(bytes, bytes <= 4096));
        if (!layouts) return fail("{\"error\":\"settings_allocation_failed\"}");
        memcpy(layouts->ends, ends, sizeof(ends));
        for (int i = 0; i < MODE_COUNT; ++i) {
            if ((modes | mode_bit) & (1u << i))
                layout(i, false, layouts->tags + (i ? ends[i-1] : 0));
        }
        snapshot.layouts_ = layouts;
    }
    size_t bytes = snapshot.storage_bytes();
    if (bytes) {
        snapshot.values_ = static_cast<Value *>(aircannect::Memory::alloc_large(bytes));
        if (!snapshot.values_) return fail("{\"error\":\"settings_allocation_failed\"}");
    }
    layout(mop, true);
    if (device != AirSenseState::identity_generation() || metadata != CustomSettings::generation())
        return fail("{\"error\":\"settings_invalidated\"}");
    if (snapshot.stock_modes_) stock_mode_cache = {device, metadata, snapshot.stock_modes_};
    if (profile == OpenProfiles) profile_schema = {device, metadata, modes, facts};

    Cursor counter;
    size_t count;
    while ((count = counter.read(snapshot, nullptr, 512))) snapshot.length_ += count;
    return 200;
}

bool Cursor::next(const Snapshot &snapshot) {
    if (stage_ == ARRAY_START) {
        if (snapshot.layouts_) { integer("{\"active_mode\":", snapshot.active_mode_); stage_ = PROFILE_FIELDS; return true; }
        stage_ = ENTRY_START; token("["); return true;
    }
    if (stage_ == PROFILE_FIELDS) { stage_ = ENTRY_START; token(",\"fields\":["); return true; }
    if (row_ == snapshot.count_) {
        if (stage_ == DONE) return false;
        if (snapshot.layouts_) {
            if (stage_ == ENTRY_START) { stage_ = PROFILE_START; token("],\"layouts\":["); return true; }
            if (profile_ == MODE_COUNT) { stage_ = DONE; token("]}"); return true; }
            if (stage_ == PROFILE_START) { stage_ = PROFILE_TAG; token(profile_ ? ",[" : "["); return true; }
            if (layout_tag_ == snapshot.layouts_->ends[profile_]) {
                ++profile_; stage_ = PROFILE_START; token("]"); return true;
            }
            bool first = layout_tag_ == (profile_ ? snapshot.layouts_->ends[profile_-1] : 0);
            const int index = snapshot.layouts_->tags[layout_tag_++];
            CustomSettings::entry_view_t entry;
            if (index >= 0) snapshot.metadata_.entry(index, entry);
            field(first ? "" : ",", index < 0 ? VAR_CATALOG[~index].cmd : entry.name); return true;
        }
        stage_ = DONE; token("]"); return true;
    }

    const Value &value = snapshot.values_[row_];
    const FieldRule &rule = FIELD_RULES[value.rule];
    bool custom = value.flags & CUSTOM, valid = value.flags & VALID;
    CustomSettings::entry_view_t entry = {};
    const var_def_t *stock = nullptr;
    if (custom) snapshot.metadata_.entry(value.descriptor, entry);
    else stock = &VAR_CATALOG[value.descriptor];
    const bool stock_mode = stock && !strcmp(stock->cmd, "MOP");
    const bool indexed = custom || stock_mode;
    bool enumerated = custom ? entry.kind == CustomSettings::KIND_ENUM : stock->type == SET_ENUM;
    bool scaled = !custom && stock->type == SET_SCALED && stock->scale_div > 1;
    uint8_t decimals = custom ? entry.decimals : stock->decimals;

    while (true) {
        switch (stage_++) {
            case ENTRY_START:
                field(row_ ? ",{\"cmd\":" : "{\"cmd\":", custom ? entry.name : stock->cmd); return true;
            case LABEL: field(",\"label\":", custom ? entry.label : stock->label); return true;
            case GROUP: field(",\"group\":", GROUPS[value.group]); return true;
            case GROUP_PATH_START:
                if (!custom || !entry.group_count) { stage_ = VALUE; break; }
                option_ = 0;
                option_offset_ = 0;
                token(",\"groups\":["); return true;
            case GROUP_PATH_ITEM:
                if (option_ == entry.group_count) { token("]"); return true; }
                field(option_ ? "," : "", entry.groups + option_offset_);
                option_offset_ += strlen(entry.groups + option_offset_) + 1;
                option_++;
                stage_ = GROUP_PATH_ITEM;
                return true;
            case VALUE: integer(",\"value\":", valid ? (int64_t)value.raw : -1); return true;
            case EDITABLE: {
                bool editable = custom ? (entry.flags & CustomSettings::FLAG_EDITABLE) != 0 :
                    !stock_mode || snapshot.stock_modes_ != 0;
                field(",\"editable\":", editable && !rule.ivaps_result && !(value.flags & UNREADABLE) ? "true" : "false", false); return true;
            }
            case SOURCE: if (custom) { field(",\"source\":", "custom"); return true; } break;
            case IVAPS_RESULT:
                if (rule.ivaps_result) { field(",\"ivaps\":{\"result\":", rule.ivaps_result); return true; }
                if (custom && !strcmp(entry.name, "IHU")) {
                    token(",\"height_units\":{"); stage_ = HEIGHT_INPUTS_STAGE; return true;
                }
                stage_ = SNAP_DOWN; break;
            case IVAPS_INPUTS: token(IVAPS_CALCULATION); return true;
            case HEIGHT_INPUTS_STAGE: token(HEIGHT_INPUTS); return true;
            case SNAP_DOWN: if (rule.floor_step) { token(",\"snap_down\":true"); return true; } break;
            case VISIBLE_TAG:
                if (!(value.flags & HAS_CONDITION)) { stage_ = PAIR_SWITCH; break; }
                field(",\"visible_if\":[", rule.when->tag); return true;
            case VISIBLE_OP: field(",", rule.when->op == Comparison::Equal ? "=" : "!="); return true;
            case VISIBLE_VALUE: integer(",", rule.when->value); return true;
            case VISIBLE_END:
                if (rule.when->order == WriteOrder::SwitchFirst) field("],\"write_after\":", rule.when->tag);
                else token("]");
                return true;
            case PAIR_SWITCH:
                if (!(value.flags & HAS_PAIR)) { stage_ = TYPE; break; }
                field(",\"combine\":{\"switch\":", rule.pair.selector); return true;
            case PAIR_MANUAL: integer(",\"manual\":", rule.pair.manual); return true;
            case PAIR_MIN: integer(",\"min\":", rule.pair.min); return true;
            case PAIR_MAX: integer(",\"max\":", rule.pair.max); return true;
            case PAIR_STEP: integer(",\"step\":", rule.pair.step); return true;
            case PAIR_PER_C:
                if (!rule.pair.per_c) { stage_ = PAIR_END; break; }
                integer(",\"per_c\":", rule.pair.per_c); return true;
            case PAIR_ZERO_C: integer(",\"zero_c\":", rule.pair.zero_c); return true;
            case PAIR_END: token("}"); return true;
            case TYPE:
                field(",\"type\":", enumerated ? "enum" : custom ? "numeric" : scaled ? "scaled" : "int"); return true;
            case OPTIONS_START:
                if (enumerated) {
                    if (!custom && !stock->enum_options) { stage_ = ENTRY_END; break; }
                    option_ = 0;
                    option_offset_ = 0;
                    token(",\"options\":["); return true;
                }
                stage_ = custom || scaled ? SCALE : rule.floor_step ? STEP : ENTRY_END;
                break;
            case OPTION_START:
                if (stock_mode) {
                    while (option_ < MODE_COUNT && !(snapshot.stock_modes_ & (1u << option_))) ++option_;
                    if (option_ == MODE_COUNT) { stage_ = ENTRY_END; token("]"); return true; }
                }
                if ((custom && option_ == entry.option_count) ||
                    (!indexed && option_offset_ == SIZE_MAX)) {
                    stage_ = ENTRY_END; token("]"); return true;
                }
                if (indexed) token(option_offset_++ ? ",{" : "{");
                else token(option_ ? "," : "");
                return true;
            case OPTION_VALUE:
                if (stock_mode) {
                    integer("\"value\":", option_); return true;
                } else if (custom) {
                    CustomSettings::option_view_t option;
                    snapshot.metadata_.option(value.descriptor, option_, option);
                    integer("\"value\":", option.value); return true;
                } else {
                    const char *start = stock->enum_options + option_offset_;
                    size_t length = strcspn(start, ",");
                    option_offset_ = start[length] ? option_offset_ + length + 1 : SIZE_MAX;
                    token(start, true, length); stage_ = OPTION_END; return true;
                }
            case OPTION_LABEL: {
                if (stock_mode) {
                    mode_label(option_, number_, sizeof(number_));
                    field(",\"label\":", number_); return true;
                }
                CustomSettings::option_view_t option;
                snapshot.metadata_.option(value.descriptor, option_, option);
                field(",\"label\":", option.label); return true;
            }
            case OPTION_END:
                option_++; stage_ = OPTION_START;
                if (indexed) { token("}"); return true; }
                break;
            case SCALE: integer(custom ? ",\"scale\":" : ",\"scale_div\":", custom ? entry.scale : stock->scale_div); return true;
            case RAW_STEP: if (custom) { integer(",\"raw_step\":", entry.step); return true; } break;
            case DECIMALS: integer(",\"decimals\":", decimals); return true;
            case RAW_MIN: if (custom) { integer(",\"raw_min\":", entry.minimum); return true; } break;
            case RAW_MAX: if (custom) { integer(",\"raw_max\":", entry.maximum); return true; } break;
            case UNITS: if (custom) { field(",\"units\":", entry.units); return true; } break;
            case DISPLAY_VALUE:
                if (valid) {
                    decimal(",\"display\":", value.raw,
                            custom ? entry.scale : stock->scale_div, decimals); return true;
                }
                break;
            case MINIMUM:
                if (custom) { decimal(",\"min\":", entry.minimum, entry.scale, decimals); return true; } break;
            case MAXIMUM:
                if (custom) { decimal(",\"max\":", entry.maximum, entry.scale, decimals); return true; } break;
            case STEP:
                if (rule.floor_step) { integer(",\"step\":", rule.floor_step); return true; }
                if (custom) {
                    decimal(",\"step\":", entry.step, entry.scale, decimals); return true;
                }
                if (valid) {
                    // Stock precision is 0, 1 or 2 decimal places.
                    snprintf(number_, sizeof(number_), "%s",
                             decimals == 0 ? "1" : decimals == 1 ? "0.1" : "0.01");
                    field(",\"step\":", number_); return true;
                }
                break;
            case ENTRY_END:
                row_++; stage_ = ENTRY_START; token("}"); return true;
            default: return false;
        }
    }
}

size_t Cursor::read(const Snapshot &snapshot, char *out, size_t capacity) {
    return read_tokens(out, capacity, [&] { return next(snapshot); });
}

}  // namespace ClinicalSettings
