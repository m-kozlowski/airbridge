#pragma once

#include <stdint.h>
#include <string.h>

namespace ClinicalSettings {

enum DeviceFact : uint16_t {
    HeightCm = 1 << 0, HeightInches = 1 << 1,
    InternalHumidifier = 1 << 2, TubeKnown = 1 << 3,
    HeatedTube = 1 << 4, UnheatedTube = 1 << 5,
    NoAlarmAccessory = 1 << 6, ExternalAlarm = 1 << 7, LocalAlertWithoutAct = 1 << 8,
    HeightSelector = 1 << 9,
};

constexpr uint16_t AnyMode = 0xffff;
constexpr uint16_t AutoSet = 1 << 1;
constexpr uint16_t EprModes = (1 << 0) | AutoSet | (1 << 2) | (1 << 11);
constexpr uint16_t IVaps = 1 << 9;

enum class Comparison : uint8_t { Equal, NotEqual };
enum class WriteOrder : uint8_t { Independent, SwitchFirst };

struct DraftCondition {
    const char *tag;
    Comparison op;
    uint8_t value;
    WriteOrder order = WriteOrder::Independent;
    uint16_t required_facts = 0; // Without these facts, omit the draft condition.
};

constexpr DraftCondition RampOn{"RMA", Comparison::NotEqual, 0, WriteOrder::SwitchFirst};
constexpr DraftCondition EprOn{"EPA", Comparison::NotEqual, 0, WriteOrder::SwitchFirst};
constexpr DraftCondition ManualClimate{"CCO", Comparison::Equal, 1, WriteOrder::SwitchFirst, HeatedTube};
constexpr DraftCondition Celsius{"TMU", Comparison::Equal, 0};
constexpr DraftCondition Fahrenheit{"TMU", Comparison::Equal, 1};
constexpr DraftCondition Centimetres{"IHU", Comparison::Equal, 0, WriteOrder::SwitchFirst, HeightSelector};
constexpr DraftCondition Inches{"IHU", Comparison::Equal, 1, WriteOrder::SwitchFirst, HeightSelector};

struct CombinedControl {
    const char *selector;
    uint8_t manual;
    uint16_t min, max, step;
    uint16_t per_c = 0, zero_c = 0; // Raw units per Celsius degree and raw value at 0 C.
};

struct FieldRule {
    char tag[4];
    uint16_t modes = AnyMode;
    struct { uint16_t required = 0, excluded = 0; } facts = {};
    const DraftCondition *when = nullptr;
    CombinedControl pair = {};
    const char *ivaps_result = nullptr;
    uint8_t floor_step = 0;

    bool available(uint16_t mode_bit, uint16_t observed) const {
        return (modes == AnyMode || (modes & mode_bit)) &&
               (observed & facts.required) == facts.required && !(observed & facts.excluded);
    }
};

// Unlisted fields use row zero. Mode/facts govern collection; 'when' governs the draft.
constexpr FieldRule FIELD_RULES[] = {
    {""},
    {"PHT", IVaps, {HeightCm}, &Centimetres, {}, nullptr, 5},
    {"PHI", IVaps, {HeightInches}, &Inches, {}, nullptr, 2},
    {"ZMV", IVaps, {}, nullptr, {}, "mv"},
    {"ZTV", IVaps, {}, nullptr, {}, "vt"},
    {"ZVK", IVaps, {}, nullptr, {}, "vt_per_kg"},
    {"AFC", AutoSet},
    {"EPA", EprModes},
    {"EPR", EprModes, {}, &EprOn},
    {"EPT", EprModes, {}, &EprOn},
    {"EPX", EprModes, {}, &EprOn},
    {"STP", AnyMode, {}, &RampOn},
    {"STU", AnyMode, {}, &RampOn},
    {"IVS", AnyMode, {}, &RampOn},
    {"EPS", AnyMode, {}, &RampOn},
    {"STV", AnyMode, {}, &RampOn},
    {"STE", AnyMode, {}, &RampOn},
    {"EAS", AnyMode, {}, &RampOn},
    {"RMT", AnyMode, {}, nullptr, {"RMA", 1, 5, 45, 5}},
    {"TBT", AnyMode, {UnheatedTube}},
    {"CCO", AnyMode, {InternalHumidifier | HeatedTube}},
    {"HMX", AnyMode, {InternalHumidifier | TubeKnown}, &ManualClimate},
    {"HMS", AnyMode, {InternalHumidifier | TubeKnown}, &ManualClimate, {"HMX", 1, 1, 8, 1}},
    {"HTX", AnyMode, {HeatedTube}},
    {"HTS", AnyMode, {HeatedTube}, &Celsius,    {"HTX", 1, 160, 300, 10, 10, 0}},
    {"HTF", AnyMode, {HeatedTube}, &Fahrenheit, {"HTX", 1, 600, 860, 10, 18, 320}},
    {"ALR", AnyMode, {0, ExternalAlarm | LocalAlertWithoutAct}},
    {"ALV", AnyMode, {0, NoAlarmAccessory}},
    {"HLE", AnyMode, {0, NoAlarmAccessory}},
    {"NMF", AnyMode, {0, NoAlarmAccessory}},
    {"LMA", AnyMode, {0, NoAlarmAccessory}},
    {"APX", AnyMode, {0, NoAlarmAccessory}},
    {"SPX", AnyMode, {0, NoAlarmAccessory}},
};

// SX567 callback 13: dead space in mL, ideal body weight in grams.
constexpr char IVAPS_CALCULATION[] =
    R"(,"va":"WMV","rate":"IBR")"
    R"(,"ref_cm":175,"ref_ml":120,"exponent":2.363,"vd_step_ml":2)"
    R"(,"ibw_g_per_cm":910,"ibw_offset_g":90684,)";
constexpr char HEIGHT_INPUTS[] = R"("cm":"PHT","inches":"PHI","cm_per_inch":2.5})";

inline uint8_t field_rule_index(const char *tag) {
    constexpr size_t count = sizeof(FIELD_RULES) / sizeof(FIELD_RULES[0]);
    static_assert(count <= UINT8_MAX, "Clinical snapshot stores an 8-bit field rule index");
    for (uint8_t i = 1; i < count; ++i)
        if (strcmp(tag, FIELD_RULES[i].tag) == 0) return i;
    return 0;
}

}  // namespace ClinicalSettings
