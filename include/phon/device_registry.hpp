/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#pragma once
#ifdef __cplusplus

#include "phon/types.hpp"

#include <cstdint>
#include <optional>
#include <span>
#include <string>
#include <string_view>
#include <vector>

namespace phon {

// Exact enum order 0..21 from com.liesheng.module_tws.bean.EarbudModel (APK V1.5.6 & V1.5.8),
// 22..25 from EarbudLeControl / EarbudsBleUUIDs (GATT C010 family),
// plus 100..110 covering the full official Haylou audio lineup.
enum class ModelId : uint16_t {
    S35 = 0,               // pid=0x10, blePid=0x10, "Haylou S35 ANC"
    S35Jl = 1,             // pid=0x10, blePid=0x17, "Haylou S35 ANC" (JieLi variant)
    X1_2023 = 2,           // pid=0x11, blePid=0x11, "Haylou X1 2023" (T003)
    W1Anc = 3,             // pid=0x12, blePid=0x12, "Haylou W1 ANC" (X2 / T007)
    PurfreeLite = 4,       // pid=0x13, blePid=0x13, "Haylou PurFree Lite" (BC04)
    S30 = 5,               // pid=0x14, blePid=0x14, "Haylou S30"
    X1Plus = 6,            // pid=0x15, blePid=0x15, "Haylou X1 Plus" (T013)
    X1PlusJl = 7,          // pid=0x15, blePid=0x18, "Haylou X1 Plus" (T013_JL)
    MoriPro = 8,           // pid=0x16, blePid=0x16, "Haylou Mori Pro" (T016)
    MoriProPlus = 9,       // pid=0x16, blePid=0x23, "Haylou Mori Pro" (T016_PLUS)
    MoriPlus = 10,         // pid=0x24, blePid=0x24, "Haylou Mori Plus" (T016P)
    FlowbudsN55 = 11,      // pid=0x25, blePid=0x25, "Haylou Flowbuds N55" (T021)
    FlowbudsN50 = 12,      // pid=0x26, blePid=0x26, "Haylou Flowbuds N50" (HT02)
    FlowbudsN10 = 13,      // pid=0x28, blePid=0x28, "Haylou Flowbuds N10" (HT06)
    FlowbudsN70 = 14,      // pid=0x29, blePid=0x29, "Haylou Flowbuds N70" (HT03)
    Earhook1 = 15,         // pid=0x20, blePid=0x20, "Haylou Earhook 1" (OW02)
    Airfree = 16,          // pid=0x19, blePid=0x19, "Haylou Airfree" (OW03)
    X1Ace = 17,            // pid=0x21, blePid=0x21, "Haylou X1 Ace" (X1L)
    S40 = 18,              // pid=0x22, blePid=0x22, "Haylou S40"
    FlowLoopS33 = 19,      // pid=0x27, blePid=0x27, "Haylou FlowLoop S33" (HD01)
    Flowbuds10 = 20,       // pid=0x30, blePid=0x30, "Haylou Flowbuds 10" (TW01, APK V1.5.8)
    FlowclipC50 = 21,      // pid=0x31, blePid=0x31, "Haylou Flowclip C50" (OW06, APK V1.5.8)

    // Official APK EarbudLeControl / EarbudsBleUUIDs BLE GATT (0000c010-...) family
    T19 = 22,              // pid=0x01, "Haylou T19"
    T16 = 23,              // pid=0x02, "Haylou T16"
    T17 = 24,              // pid=0x03, "Haylou T17"
    Gt1Xr = 25,            // pid=0x04, "Haylou GT1 XR"

    // Extended official Haylou lineup
    MoriPodsAnc = 100,     // pid=0x40, "Haylou MoriPods ANC"
    Gt1_2023 = 101,        // pid=0x41, "Haylou GT1 2023"
    Gt7Neo = 102,          // pid=0x42, "Haylou GT7 Neo"
    S30Pro = 103,          // pid=0x43, "Haylou S30 Pro"
    W1 = 104,              // pid=0x44, "Haylou W1"
    X1Pro = 105,           // pid=0x45, "Haylou X1 Pro"
    X1Neo = 106,           // pid=0x46, "Haylou X1 Neo"
    Gt1_2022 = 107,        // pid=0x47, "Haylou GT1 2022"
    Gt7 = 108,             // pid=0x48, "Haylou GT7"
    PurFreeBc01 = 109,     // pid=0x49, "Haylou PurFree BC01"
    PurFreeBudsOw01 = 110, // pid=0x4A, "Haylou PurFree Buds"
    Generic = 0x0100,      // Platform-neutral Phon board (matches PHON_MODEL_ID_GENERIC)
    Unknown = 0xFFFF,
};

enum class DeviceGroup : uint8_t {
    Headset = 0,  // Over-ear single-battery headphone (S40, S35, S30, S30 Pro, HD01)
    Tws = 1,      // Left/Right + Charging Case earbuds
    OpenBack = 2, // Bone-conduction neckband (PurFree Lite BC04, PurFree BC01)
};

enum class DeviceFormFactor : uint8_t {
    OverEarHeadphone = 0,      // S40, S35 ANC, S30, S30 Pro, FlowLoop S33
    TwsInEar = 1,              // Mori, Flowbuds, W1, X1, GT1, GT7, T16/T17/T19
    OpenEarBoneConduction = 2, // PurFree Lite BC04, PurFree BC01
    OpenEarHookOrClip = 3,     // Earhook 1 OW02, Airfree OW03, Flowclip C50 OW06, PurFree Buds OW01
};

enum class OtaFamily : uint8_t {
    None = 0,
    JieliRcsp = 1, // JieLi RCSP over SPP 00001101 / BLE AE00
    Bes = 2,       // BES OTA (S35)
    OtherVendor = 3,
};

struct DeviceCapabilities {
    bool supports_single_battery = false;
    bool supports_tws_battery = false;
    bool supports_anc = false;
    bool supports_transparency = false;
    bool supports_adaptive_anc = false;
    bool supports_anc_depth = false;
    bool supports_wind_noise_reduction = false;
    bool supports_eq_presets = false;
    bool supports_custom_eq_10band = false;
    bool supports_sound_market = false;
    bool supports_ldac = false;
    bool supports_spatial_audio = false;
    bool supports_game_mode = false;
    bool supports_multipoint = false;
    bool supports_bluetooth_rename = false;
    bool supports_find_device = false;
    bool supports_factory_reset = false;
    bool supports_touch_gestures = false;
    bool supports_touch_sleep_mode = false;
    bool supports_wear_detection = false;
    bool supports_auto_off_timer = false;
    bool supports_jieli_ufw_ota = false;
    uint8_t eq_band_count = 0;
};

struct DeviceProfile {
    ModelId model_id = ModelId::Unknown;
    uint8_t device_type = 1;
    uint16_t pid = 0;
    uint16_t ble_pid = 0;
    std::string enum_name;
    std::string display_name;
    std::string project_name;
    DeviceGroup group = DeviceGroup::Tws;
    DeviceFormFactor form_factor = DeviceFormFactor::TwsInEar;
    bool in_release_catalog = true;
    std::string primary_rfcomm_uuid = std::string(kHaylouRfcommUuid);
    std::string fallback_rfcomm_uuid = std::string(kHaylouRfcommUuid);
    std::string ble_service_uuid = std::string(kJieliRcspBleServiceUuid);
    OtaFamily ota_family = OtaFamily::None;
    std::vector<std::string> name_aliases;
    std::vector<EqPreset> supported_eq_presets;
    DeviceCapabilities capabilities{};
    std::string phon_board_slug;
};

struct BleAdvertisementInfo {
    uint8_t p_type = 0;
    uint8_t pid = 0;
    uint8_t device_color = 0;
    uint8_t raw_box_battery = 0;
    uint8_t raw_right_byte = 0;
    uint8_t raw_left_byte = 0;
    std::optional<ModelId> matched_model;
};

class DeviceRegistry {
public:
    [[nodiscard]] static const std::vector<DeviceProfile>& all_profiles();

    // Returns deduplicated user-facing catalog models (omits internal _JL/_PLUS chip variants)
    [[nodiscard]] static std::vector<DeviceProfile> release_catalog_profiles();

    [[nodiscard]] static const DeviceProfile* find_by_model(ModelId model) noexcept;

    // Matches APK EarbudModelKt#findEarbudModelByPid(int): iterates enum order, checks pid || ble_pid
    [[nodiscard]] static const DeviceProfile* find_by_pid(uint16_t pid_or_ble_pid) noexcept;

    // Targeted discovery: checks PID first, then case-insensitive exact & substring advertised name matching
    [[nodiscard]] static const DeviceProfile* identify_device(
        std::optional<uint16_t> pid,
        std::string_view advertised_name) noexcept;

    // Parses Haylou manufacturer-specific payload (excluding 0x534C company ID; >= 24 bytes)
    [[nodiscard]] static Result<BleAdvertisementInfo> parse_ble_manufacturer_data(
        std::span<const uint8_t> payload,
        std::string_view local_name = {});

    // Builds server projectNo (e.g. "S40" + major "1" -> "S4001") per g6.c#e
    [[nodiscard]] static std::string derive_project_no(
        const DeviceProfile& profile,
        std::string_view firmware_version);

    // Builds sound-market deviceCode (e.g. "01_22") per g6.c#b
    [[nodiscard]] static std::string derive_device_code(const DeviceProfile& profile);

    // Maps Phon-capable boards to their OTA release slug (e.g. "s40" -> phon-s40-<ver>.phonota);
    // returns "" for stock-only Haylou models or unknown non-Phon boards.
    [[nodiscard]] static const char* phon_board_slug_for_model(ModelId model) noexcept;
    [[nodiscard]] static const char* phon_board_slug_for_name(const char* model_name) noexcept;
};

[[nodiscard]] const char* phon_board_slug_for_model(ModelId model) noexcept;
[[nodiscard]] const char* phon_board_slug_for_name(const char* model_name) noexcept;

} // namespace phon

#endif // __cplusplus
