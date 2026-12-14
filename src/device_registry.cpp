/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/device_registry.hpp"

#include <algorithm>
#include <cctype>
#include <cstdio>
#include <cstring>

namespace phon {

CustomEqConfig CustomEqConfig::neutral_s40() {
    CustomEqConfig cfg;
    cfg.name = "Neutral";
    cfg.left_gain_db = 0.0f;
    cfg.right_gain_db = 0.0f;
    cfg.preamp_offset_db = 0;
    for (size_t i = 0; i < kS40EqBandFrequenciesHz.size(); ++i) {
        cfg.bands[i] = EqBand{
            EqFilterType::Peak,
            kS40EqBandFrequenciesHz[i],
            0.0f,
            1.0f,
        };
    }
    return cfg;
}

namespace {

DeviceCapabilities make_s40_capabilities() {
    DeviceCapabilities c{};
    c.supports_single_battery = true;
    c.supports_tws_battery = false;
    c.supports_anc = true;
    c.supports_transparency = true;
    c.supports_adaptive_anc = true;
    c.supports_anc_depth = true;
    c.supports_wind_noise_reduction = true;
    c.supports_eq_presets = true;
    c.supports_custom_eq_10band = true;
    c.supports_sound_market = true;
    c.supports_ldac = true;
    c.supports_spatial_audio = true;
    c.supports_game_mode = true;
    c.supports_multipoint = true;
    c.supports_bluetooth_rename = true;
    c.supports_find_device = true;
    c.supports_factory_reset = true;
    c.supports_touch_gestures = false;
    c.supports_touch_sleep_mode = false;
    c.supports_wear_detection = true;
    c.supports_auto_off_timer = true;
    c.supports_jieli_ufw_ota = true;
    c.eq_band_count = 10;
    return c;
}

DeviceCapabilities make_over_ear_capabilities(bool anc_depth, bool ldac, bool spatial, OtaFamily ota) {
    DeviceCapabilities c{};
    c.supports_single_battery = true;
    c.supports_anc = true;
    c.supports_transparency = true;
    c.supports_anc_depth = anc_depth;
    c.supports_eq_presets = true;
    c.supports_custom_eq_10band = true;
    c.supports_ldac = ldac;
    c.supports_spatial_audio = spatial;
    c.supports_game_mode = true;
    c.supports_multipoint = true;
    c.supports_bluetooth_rename = true;
    c.supports_find_device = true;
    c.supports_factory_reset = true;
    c.supports_touch_gestures = false;
    c.supports_touch_sleep_mode = false;
    c.supports_auto_off_timer = true;
    c.supports_jieli_ufw_ota = (ota == OtaFamily::JieliRcsp);
    c.eq_band_count = 10;
    return c;
}

DeviceCapabilities make_flagship_tws_capabilities(bool ldac_and_spatial, bool adaptive_anc) {
    DeviceCapabilities c{};
    c.supports_tws_battery = true;
    c.supports_anc = true;
    c.supports_transparency = true;
    c.supports_adaptive_anc = adaptive_anc;
    c.supports_anc_depth = true;
    c.supports_eq_presets = true;
    c.supports_custom_eq_10band = true;
    c.supports_ldac = ldac_and_spatial;
    c.supports_spatial_audio = ldac_and_spatial;
    c.supports_game_mode = true;
    c.supports_multipoint = true;
    c.supports_wear_detection = true;
    c.supports_bluetooth_rename = true;
    c.supports_find_device = true;
    c.supports_factory_reset = true;
    c.supports_touch_gestures = true;
    c.supports_touch_sleep_mode = false;
    c.supports_jieli_ufw_ota = true;
    c.eq_band_count = 10;
    return c;
}

DeviceCapabilities make_standard_tws_capabilities(bool has_anc, bool has_multipoint, bool has_wear, OtaFamily ota, bool has_touch_sleep = false) {
    DeviceCapabilities c{};
    c.supports_tws_battery = true;
    c.supports_anc = has_anc;
    c.supports_transparency = has_anc;
    c.supports_eq_presets = true;
    c.supports_custom_eq_10band = false;
    c.supports_game_mode = true;
    c.supports_multipoint = has_multipoint;
    c.supports_wear_detection = has_wear;
    c.supports_bluetooth_rename = true;
    c.supports_find_device = true;
    c.supports_factory_reset = true;
    c.supports_touch_gestures = true;
    c.supports_touch_sleep_mode = has_touch_sleep;
    c.supports_jieli_ufw_ota = (ota == OtaFamily::JieliRcsp);
    c.eq_band_count = 0;
    return c;
}

DeviceCapabilities make_open_ear_capabilities(bool single_battery, bool spatial_audio, OtaFamily ota, bool has_touch_sleep = false) {
    DeviceCapabilities c{};
    c.supports_single_battery = single_battery;
    c.supports_tws_battery = !single_battery;
    c.supports_anc = false;
    c.supports_transparency = false;
    c.supports_eq_presets = true;
    c.supports_custom_eq_10band = false;
    c.supports_spatial_audio = spatial_audio;
    c.supports_game_mode = true;
    c.supports_multipoint = true;
    c.supports_bluetooth_rename = true;
    c.supports_find_device = true;
    c.supports_factory_reset = true;
    c.supports_touch_gestures = true;
    c.supports_touch_sleep_mode = has_touch_sleep;
    c.supports_jieli_ufw_ota = (ota == OtaFamily::JieliRcsp);
    c.eq_band_count = 0;
    return c;
}

std::string normalize_name(std::string_view s) {
    std::string out;
    out.reserve(s.size());
    for (const char ch : s) {
        const unsigned char u = static_cast<unsigned char>(ch);
        if (std::isalnum(u)) {
            out.push_back(static_cast<char>(std::tolower(u)));
        }
    }
    return out;
}

bool iequals(std::string_view a, std::string_view b) noexcept {
    if (a.size() != b.size()) {
        return false;
    }
    for (size_t i = 0; i < a.size(); ++i) {
        if (std::tolower(static_cast<unsigned char>(a[i])) !=
            std::tolower(static_cast<unsigned char>(b[i]))) {
            return false;
        }
    }
    return true;
}

std::vector<EqPreset> default_s40_presets() {
    return {
        EqPreset::Default,
        EqPreset::Subwoofer,
        EqPreset::Rock,
        EqPreset::Soft,
        EqPreset::Classical,
        EqPreset::Custom,
    };
}

std::vector<EqPreset> generic_tws_presets() {
    return {
        EqPreset::Default,
        EqPreset::Pop,
        EqPreset::Bass,
        EqPreset::Rock,
        EqPreset::Soft,
        EqPreset::Classical,
    };
}

} // namespace

const std::vector<DeviceProfile>& DeviceRegistry::all_profiles() {
    static const std::vector<DeviceProfile> kProfiles = [] {
        const std::string haylou_uuid(kHaylouRfcommUuid);
        const std::string google_uuid(kT021FallbackRfcommUuid);
        const std::string rcsp_ble(kJieliRcspBleServiceUuid);
        const std::string legacy_ble(kLegacyHaylouBleServiceUuid);
        const auto s40_presets = default_s40_presets();
        const auto tws_presets = generic_tws_presets();

        // Rows 0..21 reproduce exact com.liesheng.module_tws.bean.EarbudModel enum order from APK V1.5.8
        return std::vector<DeviceProfile>{
            // 0..21: Official module_tws EarbudModel catalog (APK V1.5.6 + V1.5.8)
            {ModelId::S35, 1, 0x10, 0x10, "S35", "Haylou S35 ANC", "S35", DeviceGroup::Headset, DeviceFormFactor::OverEarHeadphone, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::Bes, {"S35 ANC"}, s40_presets, make_over_ear_capabilities(true, false, false, OtaFamily::Bes), ""},
            {ModelId::S35Jl, 1, 0x10, 0x17, "S35_JL", "Haylou S35 ANC", "S35", DeviceGroup::Headset, DeviceFormFactor::OverEarHeadphone, false, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"S35 ANC"}, s40_presets, make_over_ear_capabilities(true, false, false, OtaFamily::JieliRcsp), ""},
            {ModelId::X1_2023, 1, 0x11, 0x11, "X1", "Haylou X1 2023", "T003", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"X1 2023"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::W1Anc, 1, 0x12, 0x12, "X2", "Haylou W1 ANC", "T007", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"W1 ANC"}, tws_presets, make_standard_tws_capabilities(true, false, true, OtaFamily::JieliRcsp, true), ""},
            {ModelId::PurfreeLite, 1, 0x13, 0x13, "BC04", "Haylou PurFree Lite", "BC04", DeviceGroup::OpenBack, DeviceFormFactor::OpenEarBoneConduction, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"Haylou Purfree Lite", "PurFree Lite"}, tws_presets, make_open_ear_capabilities(true, false, OtaFamily::OtherVendor, true), ""},
            {ModelId::S30, 1, 0x14, 0x14, "S30", "Haylou S30", "S30", DeviceGroup::Headset, DeviceFormFactor::OverEarHeadphone, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"S30 ANC"}, s40_presets, make_over_ear_capabilities(false, false, true, OtaFamily::JieliRcsp), ""},
            {ModelId::X1Plus, 1, 0x15, 0x15, "T013", "Haylou X1 Plus", "T013", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Haylou X1 PLUS", "X1 Plus"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::X1PlusJl, 1, 0x15, 0x18, "T013_JL", "Haylou X1 Plus", "T013", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, false, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Haylou X1 PLUS"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::MoriPro, 1, 0x16, 0x16, "T016", "Haylou Mori Pro", "T016", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Mori Pro"}, tws_presets, make_standard_tws_capabilities(true, true, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::MoriProPlus, 1, 0x16, 0x23, "T016_PLUS", "Haylou Mori Pro", "T016", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, false, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Mori Pro"}, tws_presets, make_standard_tws_capabilities(true, true, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::MoriPlus, 1, 0x24, 0x24, "T016_PLUS_NEW", "Haylou Mori Plus", "T016P", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Mori Plus"}, tws_presets, make_standard_tws_capabilities(true, true, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::FlowbudsN55, 1, 0x25, 0x25, "T021", "Haylou Flowbuds N55", "T021", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, google_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"HAYLOU Flowbuds N55", "Flowbuds N55"}, s40_presets, make_flagship_tws_capabilities(true, true), ""},
            {ModelId::FlowbudsN50, 1, 0x26, 0x26, "HT02", "Haylou Flowbuds N50", "HT02", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"HAYLOU Flowbuds N50", "Flowbuds N50"}, s40_presets, make_flagship_tws_capabilities(false, false), ""},
            {ModelId::FlowbudsN10, 1, 0x28, 0x28, "HT06", "Haylou Flowbuds N10", "HT06", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Flowbuds N10"}, tws_presets, make_standard_tws_capabilities(true, false, false, OtaFamily::JieliRcsp, false), ""},
            {ModelId::FlowbudsN70, 1, 0x29, 0x29, "HT03", "Haylou Flowbuds N70", "HT03", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Flowbuds N70"}, s40_presets, make_flagship_tws_capabilities(true, true), ""},
            {ModelId::Earhook1, 1, 0x20, 0x20, "OW02", "Haylou Earhook 1", "OW02", DeviceGroup::Tws, DeviceFormFactor::OpenEarHookOrClip, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Earhook 1"}, tws_presets, make_open_ear_capabilities(false, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::Airfree, 1, 0x19, 0x19, "OW03", "Haylou Airfree", "OW03", DeviceGroup::Tws, DeviceFormFactor::OpenEarHookOrClip, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Airfree"}, tws_presets, make_open_ear_capabilities(false, true, OtaFamily::JieliRcsp, true), ""},
            {ModelId::X1Ace, 1, 0x21, 0x21, "X1L", "Haylou X1 Ace", "X1L", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Haylou X1 ACE", "X1 Ace"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::JieliRcsp, true), ""},
            {ModelId::S40, 1, 0x22, 0x22, "S40", "Haylou S40", "S40", DeviceGroup::Headset, DeviceFormFactor::OverEarHeadphone, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"HAYLOU S40", "S40 ANC"}, s40_presets, make_s40_capabilities(), "s40"},
            {ModelId::FlowLoopS33, 1, 0x27, 0x27, "HD01", "Haylou FlowLoop S33", "HD01", DeviceGroup::Headset, DeviceFormFactor::OverEarHeadphone, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"HAYLOU FlowLoop S33", "FlowLoop S33"}, s40_presets, make_over_ear_capabilities(true, false, false, OtaFamily::JieliRcsp), ""},
            {ModelId::Flowbuds10, 1, 0x30, 0x30, "TW01", "Haylou Flowbuds 10", "TW01", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Flowbuds 10"}, tws_presets, make_standard_tws_capabilities(true, false, false, OtaFamily::JieliRcsp, false), ""},
            {ModelId::FlowclipC50, 1, 0x31, 0x31, "OW06", "Haylou Flowclip C50", "OW06", DeviceGroup::Tws, DeviceFormFactor::OpenEarHookOrClip, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"Flowclip C50"}, tws_presets, make_open_ear_capabilities(false, false, OtaFamily::JieliRcsp, true), ""},

            // 22..25: Official APK EarbudLeControl / EarbudsBleUUIDs BLE GATT (0000c010-...) family
            {ModelId::T19, 1, 0x01, 0x01, "T19", "Haylou T19", "T19", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, legacy_ble, OtaFamily::OtherVendor, {"HAYLOU T19"}, tws_presets, make_standard_tws_capabilities(false, false, true, OtaFamily::OtherVendor), ""},
            {ModelId::T16, 1, 0x02, 0x02, "T16", "Haylou T16", "T16", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, legacy_ble, OtaFamily::OtherVendor, {"HAYLOU T16"}, tws_presets, make_standard_tws_capabilities(true, false, true, OtaFamily::OtherVendor), ""},
            {ModelId::T17, 1, 0x03, 0x03, "T17", "Haylou T17", "T17", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, legacy_ble, OtaFamily::OtherVendor, {"HAYLOU T17"}, tws_presets, make_standard_tws_capabilities(false, false, true, OtaFamily::OtherVendor), ""},
            {ModelId::Gt1Xr, 1, 0x04, 0x04, "GT1XR", "Haylou GT1 XR", "GT1XR", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, legacy_ble, OtaFamily::OtherVendor, {"GT1 XR", "Haylou GT1XR"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::OtherVendor), ""},

            // 100..110: Complete Official Haylou Audio Product Lineup
            {ModelId::MoriPodsAnc, 1, 0x40, 0x40, "MORIPODS_ANC", "Haylou MoriPods ANC", "T78", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"MoriPods ANC", "Haylou MoriPods"}, tws_presets, make_standard_tws_capabilities(true, false, false, OtaFamily::OtherVendor), ""},
            {ModelId::Gt1_2023, 1, 0x41, 0x41, "GT1_2023", "Haylou GT1 2023", "GT1_23", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"GT1 2023"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::OtherVendor), ""},
            {ModelId::Gt7Neo, 1, 0x42, 0x42, "GT7_NEO", "Haylou GT7 Neo", "GT7N", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"GT7 Neo"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::OtherVendor), ""},
            {ModelId::S30Pro, 1, 0x43, 0x43, "S30_PRO", "Haylou S30 Pro", "S30P", DeviceGroup::Headset, DeviceFormFactor::OverEarHeadphone, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::JieliRcsp, {"S30 Pro", "Haylou S30 Pro ANC"}, s40_presets, make_over_ear_capabilities(false, true, true, OtaFamily::JieliRcsp), ""},
            {ModelId::W1, 1, 0x44, 0x44, "W1", "Haylou W1", "T60", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"HAYLOU W1"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::OtherVendor), ""},
            {ModelId::X1Pro, 1, 0x45, 0x45, "X1_PRO", "Haylou X1 Pro", "X1P", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"X1 Pro"}, tws_presets, make_standard_tws_capabilities(true, false, true, OtaFamily::OtherVendor), ""},
            {ModelId::X1Neo, 1, 0x46, 0x46, "X1_NEO", "Haylou X1 Neo", "X1N", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"X1 Neo"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::OtherVendor), ""},
            {ModelId::Gt1_2022, 1, 0x47, 0x47, "GT1_2022", "Haylou GT1 2022", "GT1_22", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"GT1 2022"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::OtherVendor), ""},
            {ModelId::Gt7, 1, 0x48, 0x48, "GT7", "Haylou GT7", "GT7", DeviceGroup::Tws, DeviceFormFactor::TwsInEar, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"HAYLOU GT7"}, tws_presets, make_standard_tws_capabilities(false, false, false, OtaFamily::OtherVendor), ""},
            {ModelId::PurFreeBc01, 1, 0x49, 0x49, "BC01", "Haylou PurFree BC01", "BC01", DeviceGroup::OpenBack, DeviceFormFactor::OpenEarBoneConduction, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"PurFree BC01", "Haylou BC01"}, tws_presets, make_open_ear_capabilities(true, false, OtaFamily::OtherVendor), ""},
            {ModelId::PurFreeBudsOw01, 1, 0x4A, 0x4A, "OW01", "Haylou PurFree Buds", "OW01", DeviceGroup::Tws, DeviceFormFactor::OpenEarHookOrClip, true, haylou_uuid, haylou_uuid, rcsp_ble, OtaFamily::OtherVendor, {"PurFree Buds", "Haylou OW01", "PurFree OW01"}, tws_presets, make_open_ear_capabilities(false, false, OtaFamily::OtherVendor), ""},
        };
    }();
    return kProfiles;
}

std::vector<DeviceProfile> DeviceRegistry::release_catalog_profiles() {
    std::vector<DeviceProfile> out;
    const auto& all = all_profiles();
    out.reserve(all.size());
    for (const auto& p : all) {
        if (p.in_release_catalog) {
            out.push_back(p);
        }
    }
    return out;
}

const DeviceProfile* DeviceRegistry::find_by_model(ModelId model) noexcept {
    for (const auto& p : all_profiles()) {
        if (p.model_id == model) {
            return &p;
        }
    }
    return nullptr;
}

const DeviceProfile* DeviceRegistry::find_by_pid(uint16_t pid_or_ble_pid) noexcept {
    for (const auto& p : all_profiles()) {
        if (p.pid == pid_or_ble_pid || p.ble_pid == pid_or_ble_pid) {
            return &p;
        }
    }
    return nullptr;
}

const DeviceProfile* DeviceRegistry::identify_device(
    std::optional<uint16_t> pid,
    std::string_view advertised_name) noexcept {
    if (pid.has_value()) {
        if (const auto* by_pid = find_by_pid(*pid)) {
            return by_pid;
        }
    }
    if (advertised_name.empty()) {
        return nullptr;
    }

    // 1. Exact case-insensitive match against display_name, aliases, enum_name, or project_name
    for (const auto& p : all_profiles()) {
        if (iequals(advertised_name, p.display_name) ||
            iequals(advertised_name, p.enum_name) ||
            iequals(advertised_name, p.project_name)) {
            return &p;
        }
        for (const auto& alias : p.name_aliases) {
            if (iequals(advertised_name, alias)) {
                return &p;
            }
        }
    }

    // 2. Normalized longest-substring match (so "Haylou S30 Pro" matches S30Pro before S30,
    // and "Haylou W1 ANC" matches W1Anc before W1!)
    // Never allow name-only stock heuristics to hijack Phon GATT ("Phon-S40") or
    // LE Audio Unicast ("Phon-S40 LE") endpoints that lack stock Haylou PIDs.
    const std::string norm_adv = normalize_name(advertised_name);
    if (norm_adv.size() < 2u || norm_adv.find("phon") != std::string::npos) {
        return nullptr;
    }

    const DeviceProfile* best = nullptr;
    size_t best_len = 0;

    auto consider = [&](const DeviceProfile& p, std::string_view candidate) {
        const std::string norm_cand = normalize_name(candidate);
        if (norm_cand.size() >= 3u && norm_adv.find(norm_cand) != std::string::npos) {
            if (norm_cand.size() > best_len) {
                best = &p;
                best_len = norm_cand.size();
            }
        }
    };

    for (const auto& p : all_profiles()) {
        if (!p.in_release_catalog) {
            continue;
        }
        consider(p, p.display_name);
        for (const auto& alias : p.name_aliases) {
            consider(p, alias);
        }
    }
    return best;
}

Result<BleAdvertisementInfo> DeviceRegistry::parse_ble_manufacturer_data(
    std::span<const uint8_t> payload,
    std::string_view local_name) {
    if (payload.size() < 24) {
        return Result<BleAdvertisementInfo>::failure(
            ErrorCode::InvalidArgument,
            "Haylou BLE manufacturer payload requires at least 24 bytes");
    }

    BleAdvertisementInfo info{};
    info.p_type = payload[1];
    info.pid = payload[2];
    info.device_color = ((payload[4] & 0x02u) != 0) ? 1u : 0u;
    info.raw_box_battery = payload[7];
    info.raw_right_byte = payload[8];
    info.raw_left_byte = payload[15];

    if (info.p_type == 0x01u) {
        if (const auto* profile = identify_device(info.pid, local_name)) {
            info.matched_model = profile->model_id;
        }
    }
    return Result<BleAdvertisementInfo>::success(info);
}

std::string DeviceRegistry::derive_project_no(
    const DeviceProfile& profile,
    std::string_view firmware_version) {
    std::string_view s = firmware_version;
    if (!s.empty() && (s.front() == 'v' || s.front() == 'V')) {
        s.remove_prefix(1);
    }
    int major = 0;
    for (const char ch : s) {
        if (ch == '.') {
            break;
        }
        if (ch >= '0' && ch <= '9') {
            major = major * 10 + (ch - '0');
        } else {
            break;
        }
    }
    char buf[64]{};
    std::snprintf(buf, sizeof(buf), "%s%02d", profile.project_name.c_str(), major);
    return std::string(buf);
}

std::string DeviceRegistry::derive_device_code(const DeviceProfile& profile) {
    char buf[32]{};
    std::snprintf(buf, sizeof(buf), "%02u_%02x",
                  static_cast<unsigned>(profile.device_type),
                  static_cast<unsigned>(profile.pid));
    return std::string(buf);
}

const char* DeviceRegistry::phon_board_slug_for_model(ModelId model) noexcept {
    return phon::phon_board_slug_for_model(model);
}

const char* DeviceRegistry::phon_board_slug_for_name(const char* model_name) noexcept {
    return phon::phon_board_slug_for_name(model_name);
}

const char* phon_board_slug_for_model(ModelId model) noexcept {
    if (const auto* prof = DeviceRegistry::find_by_model(model)) {
        return prof->phon_board_slug.empty() ? "" : prof->phon_board_slug.c_str();
    }
    return "";
}

const char* phon_board_slug_for_name(const char* model_name) noexcept {
    if (!model_name || model_name[0] == '\0') {
        return "";
    }

    std::string raw(model_name);
    while (!raw.empty() && std::isspace(static_cast<unsigned char>(raw.front()))) {
        raw.erase(raw.begin());
    }
    while (!raw.empty() && std::isspace(static_cast<unsigned char>(raw.back()))) {
        raw.pop_back();
    }
    if (raw.empty()) {
        return "";
    }

    std::string lower;
    lower.reserve(raw.size());
    for (char ch : raw) {
        lower.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(ch))));
    }

    if (lower == "s40" || lower == "s40 anc" ||
        lower == "haylou s40" || lower == "haylou-s40" ||
        lower == "phon-s40" || lower == "phon_s40" || lower == "phon s40") {
        return "s40";
    }

    // If it matches a known Haylou catalog model, honor its explicit phon_board_slug
    // (empty for stock-only models, "s40" for Haylou S40).
    if (const auto* prof = DeviceRegistry::identify_device(std::nullopt, raw)) {
        return prof->phon_board_slug.empty() ? "" : prof->phon_board_slug.c_str();
    }

    const bool looks_like_phon_board =
        (lower.rfind("phon", 0) == 0 && lower.size() > 4u &&
         (lower[4] == '-' || lower[4] == '_' || lower[4] == ' ')) ||
        (lower.rfind("generic-", 0) == 0) ||
        (lower.rfind("generic_", 0) == 0);
    if (!looks_like_phon_board) {
        return "";
    }

    std::string_view rest(lower);
    if (rest.rfind("phon", 0) == 0) {
        rest.remove_prefix(4);
        while (!rest.empty() && (rest.front() == '-' || rest.front() == '_' || rest.front() == ' ')) {
            rest.remove_prefix(1);
        }
    }

    std::string slug;
    slug.reserve(rest.size());
    bool prev_dash = true;
    for (char ch : rest) {
        const unsigned char u = static_cast<unsigned char>(ch);
        if (std::isalnum(u)) {
            slug.push_back(ch);
            prev_dash = false;
        } else if ((ch == '-' || ch == '_' || ch == ' ') && !prev_dash) {
            slug.push_back('-');
            prev_dash = true;
        }
    }
    while (!slug.empty() && slug.back() == '-') {
        slug.pop_back();
    }
    if (slug.empty() || slug == "phon" || slug == "unknown") {
        return "";
    }
    if (slug == "s40") {
        return "s40";
    }

    thread_local char tls_slug[64]{};
    const size_t n = std::min(slug.size(), sizeof(tls_slug) - 1u);
    std::memcpy(tls_slug, slug.data(), n);
    tls_slug[n] = '\0';
    return tls_slug;
}

} // namespace phon
