/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "cphon/c_api.h"
#include "phon/phon.hpp"

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <memory>
#include <mutex>
#include <string>

struct phon_transport {
    std::shared_ptr<phon::ITransport> ptr;
    std::shared_ptr<phon::CallbackTransport> cb_ptr;
    std::shared_ptr<phon::SimulatedS40Transport> sim_ptr;
};

struct phon_openhaylou_client {
    phon::OpenHaylouClient impl;
    mutable std::mutex err_mutex;
    char last_error[256]{};

    explicit phon_openhaylou_client(std::shared_ptr<phon::ITransport> tp)
        : impl(std::move(tp)) {}

    int32_t record(const phon::Error& err) {
        std::lock_guard<std::mutex> lock(err_mutex);
        const size_t n = std::min(err.message.size(), sizeof(last_error) - 1u);
        if (n > 0) {
            std::memcpy(last_error, err.message.data(), n);
        }
        last_error[n] = '\0';
        return static_cast<int32_t>(err.code);
    }
};

struct phon_gatt_client {
    phon::PhonGattClient impl;
    explicit phon_gatt_client(std::shared_ptr<phon::ITransport> transport)
        : impl(std::move(transport)) {}
};

struct phon_peq_studio {
    phon::PeqStudioSession impl;
    explicit phon_peq_studio(uint8_t max_bands)
        : impl(max_bands) {}
};

namespace {

void copy_cstr(char* dst, size_t dst_cap, std::string_view src) noexcept {
    if (!dst || dst_cap == 0) {
        return;
    }
    const size_t n = std::min(src.size(), dst_cap - 1u);
    if (n > 0) {
        std::memcpy(dst, src.data(), n);
    }
    dst[n] = '\0';
}

template <typename Fn>
int32_t ffi_guard_rc(Fn&& fn) noexcept {
    try {
        return fn();
    } catch (...) {
        return PHON_ERR_PROTOCOL;
    }
}

template <typename PtrFn>
auto ffi_guard_ptr(PtrFn&& fn) noexcept -> decltype(fn()) {
    try {
        return fn();
    } catch (...) {
        return nullptr;
    }
}

void fill_c_capabilities(const phon::DeviceCapabilities& src, phon_device_capabilities_t* dst) noexcept {
    if (!dst) {
        return;
    }
    dst->supports_single_battery = src.supports_single_battery;
    dst->supports_tws_battery = src.supports_tws_battery;
    dst->supports_anc = src.supports_anc;
    dst->supports_transparency = src.supports_transparency;
    dst->supports_adaptive_anc = src.supports_adaptive_anc;
    dst->supports_anc_depth = src.supports_anc_depth;
    dst->supports_wind_noise_reduction = src.supports_wind_noise_reduction;
    dst->supports_eq_presets = src.supports_eq_presets;
    dst->supports_custom_eq_10band = src.supports_custom_eq_10band;
    dst->supports_sound_market = src.supports_sound_market;
    dst->supports_ldac = src.supports_ldac;
    dst->supports_spatial_audio = src.supports_spatial_audio;
    dst->supports_game_mode = src.supports_game_mode;
    dst->supports_multipoint = src.supports_multipoint;
    dst->supports_bluetooth_rename = src.supports_bluetooth_rename;
    dst->supports_find_device = src.supports_find_device;
    dst->supports_factory_reset = src.supports_factory_reset;
    dst->supports_touch_gestures = src.supports_touch_gestures;
    dst->supports_touch_sleep_mode = src.supports_touch_sleep_mode;
    dst->supports_wear_detection = src.supports_wear_detection;
    dst->supports_auto_off_timer = src.supports_auto_off_timer;
    dst->supports_jieli_ufw_ota = src.supports_jieli_ufw_ota;
    dst->eq_band_count = src.eq_band_count;
}

void fill_c_profile(const phon::DeviceProfile& src, phon_device_profile_t* dst) noexcept {
    if (!dst) {
        return;
    }
    std::memset(dst, 0, sizeof(*dst));
    dst->model_id = static_cast<uint16_t>(src.model_id);
    dst->pid = src.pid;
    dst->ble_pid = src.ble_pid;
    dst->group_type = static_cast<uint8_t>(src.group);
    dst->form_factor = static_cast<uint8_t>(src.form_factor);
    dst->in_release_catalog = src.in_release_catalog;
    copy_cstr(dst->enum_name, sizeof(dst->enum_name), src.enum_name);
    copy_cstr(dst->display_name, sizeof(dst->display_name), src.display_name);
    copy_cstr(dst->project_name, sizeof(dst->project_name), src.project_name);
    copy_cstr(dst->primary_rfcomm_uuid, sizeof(dst->primary_rfcomm_uuid), src.primary_rfcomm_uuid);
    copy_cstr(dst->fallback_rfcomm_uuid, sizeof(dst->fallback_rfcomm_uuid), src.fallback_rfcomm_uuid);
    copy_cstr(dst->ble_service_uuid, sizeof(dst->ble_service_uuid), src.ble_service_uuid);
    fill_c_capabilities(src.capabilities, &dst->capabilities);
    const size_t n_eq = std::min<size_t>(src.supported_eq_presets.size(), sizeof(dst->supported_eq_presets));
    dst->supported_eq_preset_count = static_cast<uint8_t>(n_eq);
    for (size_t i = 0; i < n_eq; ++i) {
        dst->supported_eq_presets[i] = static_cast<uint8_t>(src.supported_eq_presets[i]);
    }
}

void fill_c_state(const phon::DeviceState& src, phon_openhaylou_state_t* dst) noexcept {
    if (!dst) {
        return;
    }
    std::memset(dst, 0, sizeof(*dst));
    dst->connected = (src.connection == phon::ConnectionState::Connected);
    dst->pid = src.pid;
    copy_cstr(dst->bluetooth_name, sizeof(dst->bluetooth_name), src.bluetooth_name);
    copy_cstr(dst->hardware_version, sizeof(dst->hardware_version), src.hardware_version);
    copy_cstr(dst->firmware_version, sizeof(dst->firmware_version), src.firmware_version);
    dst->comm_protocol_version = src.comm_protocol_version;

    dst->single_battery_pct = src.battery.single_percent.has_value()
        ? static_cast<int16_t>(*src.battery.single_percent) : -1;
    dst->left_battery_pct = src.battery.left_percent.has_value()
        ? static_cast<int16_t>(*src.battery.left_percent) : -1;
    dst->right_battery_pct = src.battery.right_percent.has_value()
        ? static_cast<int16_t>(*src.battery.right_percent) : -1;
    dst->case_battery_pct = src.battery.case_percent.has_value()
        ? static_cast<int16_t>(*src.battery.case_percent) : -1;
    dst->left_charging = src.battery.left_charging;
    dst->right_charging = src.battery.right_charging;
    dst->case_charging = src.battery.case_charging;

    dst->anc_mode = static_cast<uint8_t>(src.anc_mode);
    dst->anc_depth = static_cast<uint8_t>(src.anc_depth);
    dst->wind_noise_reduction = src.wind_noise_reduction;

    dst->eq_preset = static_cast<uint8_t>(src.eq_preset);
    dst->sound_market_preset = static_cast<uint8_t>(src.sound_market_preset);
    copy_cstr(dst->custom_eq.name, sizeof(dst->custom_eq.name), src.custom_eq.name);
    dst->custom_eq.preamp_offset_db = src.custom_eq.preamp_offset_db;
    for (size_t i = 0; i < PHON_EQ_BAND_COUNT; ++i) {
        dst->custom_eq.frequencies_hz[i] = src.custom_eq.bands[i].frequency_hz;
        dst->custom_eq.gains_db[i] = src.custom_eq.bands[i].gain_db;
        dst->custom_eq.q_factors[i] = src.custom_eq.bands[i].q;
    }

    dst->ldac_enabled = src.ldac_enabled;
    dst->game_mode_enabled = src.game_mode_enabled;
    dst->spatial_mode = static_cast<uint8_t>(src.spatial_mode);
    dst->spatial_scene = static_cast<uint8_t>(src.spatial_scene);

    dst->multipoint_enabled = src.multipoint_enabled;
    const size_t n_peers = std::min<size_t>(src.connected_peers.size(), 2u);
    dst->connected_peer_count = static_cast<uint8_t>(n_peers);
    for (size_t i = 0; i < n_peers; ++i) {
        copy_cstr(dst->connected_peers[i].redacted_address,
                  sizeof(dst->connected_peers[i].redacted_address),
                  src.connected_peers[i].redacted_address);
        copy_cstr(dst->connected_peers[i].name,
                  sizeof(dst->connected_peers[i].name),
                  src.connected_peers[i].name);
    }

    dst->wear_detection_enabled = src.wear_detection_enabled;
    dst->wearing_active = src.wearing_active;
    dst->auto_off_minutes = src.auto_off_minutes;
    dst->find_my_ringing = src.find_my_ringing_left || src.find_my_ringing_right;
    dst->ldac_reboot_pending = src.ldac_reboot_pending;

    const size_t n_gest = std::min<size_t>(src.gestures.size(), 8u);
    dst->gesture_count = static_cast<uint8_t>(n_gest);
    for (size_t i = 0; i < n_gest; ++i) {
        dst->gestures[i].right_side = src.gestures[i].right_side;
        dst->gestures[i].trigger = static_cast<uint8_t>(src.gestures[i].trigger);
        dst->gestures[i].action = static_cast<uint8_t>(src.gestures[i].action);
    }
    dst->touch_sleep_mode_enabled = src.touch_sleep_mode_enabled;

    dst->connection_state = static_cast<uint8_t>(src.connection);
    dst->state_revision = src.state_revision;
    dst->pending_optimistic_ops = src.pending_optimistic_ops;
    dst->last_optimistic_rolled_back = src.last_optimistic_rolled_back;
    dst->reconnect_attempt = src.reconnect_attempt;
}

void fill_c_ufw_report(const phon::UfwVerificationReport& src, phon_ufw_report_t* dst) noexcept {
    if (!dst) {
        return;
    }
    std::memset(dst, 0, sizeof(*dst));
    dst->valid = src.valid;
    dst->file_size = src.file_size;
    copy_cstr(dst->sha256, sizeof(dst->sha256), src.sha256);
    copy_cstr(dst->md5, sizeof(dst->md5), src.md5);
    copy_cstr(dst->chip_name, sizeof(dst->chip_name), src.chip_name);
    dst->ufw_version = src.ufw_version;
    dst->derived_chip_key = src.derived_chip_key;
    dst->entry_count = static_cast<uint16_t>(src.entries.size());
    dst->has_jlufw_trailer = src.has_jlufw_trailer;
    dst->preserves_ancif = src.preserves_ancif;
    dst->flash_banks_identical = src.flash_banks_identical;
    if (!src.flash_banks.empty()) {
        const auto& h = src.flash_banks.front().h1000;
        dst->h1000_valid = h.header_crc_valid && h.plaintext_crc_valid && h.ciphertext_crc_valid;
        dst->h1000_header_crc16 = h.header_crc16;
        dst->h1000_plaintext_crc16 = h.plaintext_crc16;
        dst->h1000_ciphertext_crc16 = h.ciphertext_crc16;
        dst->h1000_bank_length = h.bank_length;
    }
    copy_cstr(dst->summary, sizeof(dst->summary), src.summary);
}

void fill_c_ota_progress(const phon::OtaProgress& src, phon_rcsp_ota_progress_t* dst) noexcept {
    if (!dst) {
        return;
    }
    std::memset(dst, 0, sizeof(*dst));
    dst->phase = static_cast<uint8_t>(src.phase);
    dst->bytes_transferred = src.bytes_transferred;
    dst->total_bytes = src.total_bytes;
    dst->percent = src.percent;
    dst->last_e6_result = src.last_e6_result;
    copy_cstr(dst->message, sizeof(dst->message), src.message);
}

void fill_c_crash_dump(const phon::PhonCrashDump& src, phon_crash_dump_t* dst) noexcept {
    if (!dst) {
        return;
    }
    std::memset(dst, 0, sizeof(*dst));
    dst->present = src.present;
    dst->total_bytes = src.total_bytes;
    dst->crc_valid = src.crc_valid;
    dst->active_bank_base = src.active_bank_base;
    dst->uptime_ms = src.uptime_ms;
    std::memcpy(dst->regs, src.regs.data(), sizeof(dst->regs));
    dst->reti = src.reti;
    dst->rets = src.rets;
    dst->psr = src.psr;
    copy_cstr(dst->last_log, sizeof(dst->last_log), src.last_log);
    if (src.raw_bytes.size() >= phon::kCrashRecordSize) {
        const auto slots = phon::decode_crash_slots(src.raw_bytes);
        if (!slots.empty()) {
            const phon::CrashSlotRecord* chosen = &slots.back();
            for (auto it = slots.rbegin(); it != slots.rend(); ++it) {
                if (it->crc_valid) {
                    chosen = &(*it);
                    break;
                }
            }
            std::memcpy(dst->raw_bytes, chosen->raw_bytes.data(), sizeof(dst->raw_bytes));
            return;
        }
    }
    const size_t n = std::min<size_t>(src.raw_bytes.size(), sizeof(dst->raw_bytes));
    if (n > 0u) {
        std::memcpy(dst->raw_bytes, src.raw_bytes.data(), n);
    }
}

void fill_c_build_info(const phon::PhonBuildInfo& src, phon_build_info_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->major = src.major;
    dst->minor = src.minor;
    dst->patch = src.patch;
    dst->is_release = src.is_release;
    dst->is_dirty = src.is_dirty;
    dst->active_bank = src.active_bank;
    dst->bank1_valid = src.bank1_valid;
    dst->bank2_valid = src.bank2_valid;
    dst->bank1_seq = src.bank1_seq;
    dst->bank2_seq = src.bank2_seq;
    copy_cstr(dst->version_string, sizeof(dst->version_string), src.version_string);
    copy_cstr(dst->model_name, sizeof(dst->model_name), src.model_name);
}

void fill_c_crash_slot(const phon::PhonCrashSlotInfo& src, phon_crash_slot_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->slot_index = src.slot_index;
    dst->bank = src.bank;
    dst->uptime_ms = src.uptime_ms;
    dst->reti = src.reti;
    dst->rets = src.rets;
    dst->psr = src.psr;
    dst->sp = src.sp;
    dst->crc16 = src.crc16;
    dst->crc_valid = src.crc_valid;
    copy_cstr(dst->reason, sizeof(dst->reason), src.reason);
    copy_cstr(dst->log_tail, sizeof(dst->log_tail), src.log_tail);
    copy_cstr(dst->formatted, sizeof(dst->formatted), src.formatted);
}

void fill_c_phon_capabilities(const phon::PhonCapabilities& src, phon_capabilities_t* dst) noexcept {
    if (!dst) {
        return;
    }
    std::memset(dst, 0, sizeof(*dst));
    dst->model_id = src.model_id;
    dst->hw_rev = src.hw_rev;
    dst->max_peq_bands = src.max_peq_bands;
    dst->factory_peq_bands = src.factory_peq_bands;
    dst->anc_depth_levels = src.anc_depth_levels;
    dst->supported_codecs_mask = src.supported_codecs_mask;
    dst->reserved = src.reserved;
    dst->feature_flags = src.feature_flags.raw;
    dst->synthesized_fallback = src.synthesized_fallback;
}

void fill_c_smart_anc_config(const phon::PhonSmartAncConfig& src, phon_smart_anc_config_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->quiet_room_mode = static_cast<uint8_t>(src.quiet_room_mode);
    dst->manual_ff_q14 = src.manual_ff_q14;
    dst->manual_fb_q14 = src.manual_fb_q14;
    dst->quiet_min_fb_pct = src.quiet_min_fb_pct;
    dst->wind_mode = static_cast<uint8_t>(src.wind_mode);
    dst->wind_sens = src.wind_sens;
    dst->hood_mode = static_cast<uint8_t>(src.hood_mode);
    dst->hood_sens = src.hood_sens;
    dst->anti_shock_en = src.anti_shock_en;
    dst->anti_shock_sens = src.anti_shock_sens;
    dst->hum_en = src.hum_en;
    dst->hum_interval_ms = src.hum_interval_ms;
    dst->hum_max_boost_db_x10 = src.hum_max_boost_db_x10;
    dst->hum_q_x10 = src.hum_q_x10;
    dst->trans_profile = static_cast<uint8_t>(src.trans_profile);
    dst->trans_gain_q14 = src.trans_gain_q14;
    dst->speak_to_chat_en = src.speak_to_chat_en;
    dst->speak_sens = src.speak_sens;
    dst->speak_hold_s = src.speak_hold_s;
    dst->speak_duck_pct = src.speak_duck_pct;
}

phon::PhonSmartAncConfig to_cpp_smart_anc_config(const phon_smart_anc_config_t& src) noexcept {
    phon::PhonSmartAncConfig dst{};
    dst.quiet_room_mode = static_cast<phon::PhonQuietRoomMode>(src.quiet_room_mode);
    dst.manual_ff_q14 = src.manual_ff_q14;
    dst.manual_fb_q14 = src.manual_fb_q14;
    dst.quiet_min_fb_pct = src.quiet_min_fb_pct;
    dst.wind_mode = static_cast<phon::PhonWindMode>(src.wind_mode);
    dst.wind_sens = src.wind_sens;
    dst.hood_mode = static_cast<phon::PhonHoodMode>(src.hood_mode);
    dst.hood_sens = src.hood_sens;
    dst.anti_shock_en = src.anti_shock_en;
    dst.anti_shock_sens = src.anti_shock_sens;
    dst.hum_en = src.hum_en;
    dst.hum_interval_ms = src.hum_interval_ms;
    dst.hum_max_boost_db_x10 = src.hum_max_boost_db_x10;
    dst.hum_q_x10 = src.hum_q_x10;
    dst.trans_profile = static_cast<phon::PhonTransProfile>(src.trans_profile);
    dst.trans_gain_q14 = src.trans_gain_q14;
    dst.speak_to_chat_en = src.speak_to_chat_en;
    dst.speak_sens = src.speak_sens;
    dst.speak_hold_s = src.speak_hold_s;
    dst.speak_duck_pct = src.speak_duck_pct;
    return dst;
}

void fill_c_smart_anc_telemetry(const phon::PhonSmartAncTelemetry& src,
                                phon_smart_anc_telemetry_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->eff_ff_q14 = src.eff_ff_q14;
    dst->eff_fb_q14 = src.eff_fb_q14;
    dst->ambient_lf_db = src.ambient_lf_db;
    dst->ambient_hf_db = src.ambient_hf_db;
    dst->wind_level_pct = src.wind_level_pct;
    dst->hood_level_pct = src.hood_level_pct;
    dst->hum_freq_hz = src.hum_freq_hz;
    dst->hum_prominence_db_x10 = src.hum_prominence_db_x10;
    dst->state_flags = src.state_flags;
    dst->seal_score_l_pct = src.seal_score_l_pct;
    dst->seal_score_r_pct = src.seal_score_r_pct;
    dst->leak_l_db_x10 = src.leak_l_db_x10;
    dst->leak_r_db_x10 = src.leak_r_db_x10;
    dst->fit_comp_l_db_x10 = src.fit_comp_l_db_x10;
    dst->fit_comp_r_db_x10 = src.fit_comp_r_db_x10;
    dst->dma_frames = src.dma_frames;
}

void fill_c_fit_calib_result(const phon::PhonFitCalibResult& src,
                             phon_fit_calib_result_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->fit_state = static_cast<uint8_t>(src.fit_state);
    dst->flags = src.flags;
    dst->max_boost_db_x10 = src.max_boost_db_x10;
    dst->seal_score_l_pct = src.seal_score_l_pct;
    dst->seal_score_r_pct = src.seal_score_r_pct;
    dst->reserved = src.reserved;
    dst->leak_l_db_x10 = src.leak_l_db_x10;
    dst->leak_r_db_x10 = src.leak_r_db_x10;
    dst->applied_comp_l_db_x10 = src.applied_comp_l_db_x10;
    dst->applied_comp_r_db_x10 = src.applied_comp_r_db_x10;
}

} // namespace

extern "C" {

#ifndef PHON_VERSION_STRING
#define PHON_VERSION_STRING "0.1.2"
#endif

const char* phon_version_string(void) {
    return PHON_VERSION_STRING;
}

const char* phon_model_ota_board_slug(phon_model_id_t model) {
    return phon::phon_board_slug_for_model(static_cast<phon::ModelId>(model));
}

const char* phon_model_ota_board_slug_for_name(const char* model_name) {
    return phon::phon_board_slug_for_name(model_name);
}

const char* phon_error_string(int32_t error_code) {
    switch (static_cast<phon_error_code_t>(error_code)) {
        case PHON_OK: return "OK";
        case PHON_ERR_INVALID_ARG: return "Invalid argument";
        case PHON_ERR_NOT_CONNECTED: return "Device not connected";
        case PHON_ERR_TRANSPORT: return "Bluetooth transport error";
        case PHON_ERR_TIMEOUT: return "Command timed out";
        case PHON_ERR_PROTOCOL: return "Wire protocol decode error";
        case PHON_ERR_DEVICE_REJECTED: return "Device rejected command";
        case PHON_ERR_UNSUPPORTED: return "Unsupported feature for model";
        case PHON_ERR_UFW_INVALID: return "Invalid or corrupted JLUFW firmware container";
        case PHON_ERR_OTA_AUTH: return "JieLi RcspAuth handshake failed";
        case PHON_ERR_OTA_PRECONDITION: return "OTA precondition failed (check battery >= 50% and single host)";
        case PHON_ERR_OTA_TRANSFER: return "RCSP OTA block transfer failed";
        case PHON_ERR_OTA_VERIFICATION: return "Device E6 bank CRC verification failed";
        case PHON_ERR_CANCELLED: return "Operation cancelled";
        case PHON_ERR_PENDING: return "Operation pending";
    }
    return "Unknown error";
}

void phon_eq_band_frequencies(uint16_t out_hz[PHON_EQ_BAND_COUNT]) {
    phon_s40_band_frequencies(out_hz);
}

void phon_s40_band_frequencies(uint16_t out_hz[PHON_EQ_BAND_COUNT]) {
    if (!out_hz) {
        return;
    }
    for (size_t i = 0; i < PHON_EQ_BAND_COUNT; ++i) {
        out_hz[i] = phon::kS40EqBandFrequenciesHz[i];
    }
}

void phon_eq_config_init_neutral(phon_eq_config_t* out_cfg) {
    phon_eq_config_init_s40_neutral(out_cfg);
}

void phon_eq_config_init_s40_neutral(phon_eq_config_t* out_cfg) {
    if (!out_cfg) {
        return;
    }
    std::memset(out_cfg, 0, sizeof(*out_cfg));
    copy_cstr(out_cfg->name, sizeof(out_cfg->name), "Neutral");
    out_cfg->preamp_offset_db = 0;
    for (size_t i = 0; i < PHON_EQ_BAND_COUNT; ++i) {
        out_cfg->frequencies_hz[i] = phon::kS40EqBandFrequenciesHz[i];
        out_cfg->gains_db[i] = 0.0f;
        out_cfg->q_factors[i] = 1.0f;
    }
}

size_t phon_registry_count(void) {
    return phon::DeviceRegistry::all_profiles().size();
}

int32_t phon_registry_get_at(size_t index, phon_device_profile_t* out_profile) {
    const auto& all = phon::DeviceRegistry::all_profiles();
    if (!out_profile || index >= all.size()) {
        return PHON_ERR_INVALID_ARG;
    }
    fill_c_profile(all[index], out_profile);
    return PHON_OK;
}

int32_t phon_registry_find_by_model(uint16_t model_id, phon_device_profile_t* out_profile) {
    if (!out_profile) {
        return PHON_ERR_INVALID_ARG;
    }
    const auto* p = phon::DeviceRegistry::find_by_model(static_cast<phon::ModelId>(model_id));
    if (!p) {
        return PHON_ERR_UNSUPPORTED;
    }
    fill_c_profile(*p, out_profile);
    return PHON_OK;
}

int32_t phon_registry_find_by_pid(uint16_t pid, phon_device_profile_t* out_profile) {
    if (!out_profile) {
        return PHON_ERR_INVALID_ARG;
    }
    const auto* p = phon::DeviceRegistry::find_by_pid(pid);
    if (!p) {
        return PHON_ERR_UNSUPPORTED;
    }
    fill_c_profile(*p, out_profile);
    return PHON_OK;
}

int32_t phon_registry_identify(int32_t optional_pid, const char* advertised_name, phon_device_profile_t* out_profile) {
    if (!out_profile) {
        return PHON_ERR_INVALID_ARG;
    }
    const std::optional<uint16_t> pid = (optional_pid >= 0)
        ? std::optional<uint16_t>(static_cast<uint16_t>(optional_pid))
        : std::nullopt;
    const std::string_view name_sv = advertised_name ? std::string_view(advertised_name) : std::string_view{};
    const auto* p = phon::DeviceRegistry::identify_device(pid, name_sv);
    if (!p) {
        return PHON_ERR_UNSUPPORTED;
    }
    fill_c_profile(*p, out_profile);
    return PHON_OK;
}

int32_t phon_parse_ble_advertisement(
    const uint8_t* manufacturer_payload,
    size_t payload_len,
    const char* local_name,
    uint16_t* out_matched_model_id,
    uint8_t* out_pid) {
    if (!manufacturer_payload) {
        return PHON_ERR_INVALID_ARG;
    }
    auto res = phon::DeviceRegistry::parse_ble_manufacturer_data(
        std::span<const uint8_t>(manufacturer_payload, payload_len),
        local_name ? std::string_view(local_name) : std::string_view{});
    if (!res.ok()) {
        return static_cast<int32_t>(res.error.code);
    }
    if (out_pid) {
        *out_pid = res.value->pid;
    }
    if (out_matched_model_id) {
        *out_matched_model_id = res.value->matched_model.has_value()
            ? static_cast<uint16_t>(*res.value->matched_model)
            : static_cast<uint16_t>(PHON_MODEL_UNKNOWN);
    }
    return PHON_OK;
}

bool phon_is_service_uuid(const char* uuid) {
    return uuid != nullptr && phon::is_phon_service_uuid(uuid);
}

int32_t phon_parse_advertisement(
    const uint8_t* manufacturer_0x464f_payload,
    size_t payload_len,
    bool has_phon_service_uuid,
    const char* local_name,
    phon_beacon_info_t* out_info) {
    if (!out_info || (!manufacturer_0x464f_payload && payload_len != 0)) {
        return PHON_ERR_INVALID_ARG;
    }
    std::memset(out_info, 0, sizeof(*out_info));
    out_info->battery_percent = -1;
    const auto span = payload_len == 0
        ? std::span<const uint8_t>{}
        : std::span<const uint8_t>{manufacturer_0x464f_payload, payload_len};
    auto res = phon::parse_phon_advertisement(
        span,
        has_phon_service_uuid,
        local_name ? std::string_view(local_name) : std::string_view{});
    if (!res.ok()) {
        return static_cast<int32_t>(res.error.code);
    }
    const auto& info = *res.value;
    out_info->beacon_version = info.beacon_version;
    out_info->model_id = info.model_id;
    out_info->proto_version = info.proto_version;
    out_info->beacon_flags = info.beacon_flags;
    out_info->battery_percent = info.battery_percent.has_value()
        ? static_cast<int16_t>(*info.battery_percent)
        : -1;
    out_info->feature_hint_lo16 = info.feature_hint_lo16;
    out_info->reserved = info.reserved;
    out_info->has_service_uuid = info.has_service_uuid;
    out_info->has_manufacturer_beacon = info.has_manufacturer_beacon;
    out_info->firmware_flavor = static_cast<uint8_t>(info.flavor);
    return PHON_OK;
}

phon_transport_t* phon_transport_create_simulated_phon(void) {
    return phon_transport_create_simulated_s40();
}

phon_transport_t* phon_transport_create_simulated_s40(void) {
    return ffi_guard_ptr([]() {
        auto sim = std::make_shared<phon::SimulatedS40Transport>();
        auto* handle = new phon_transport{};
        handle->ptr = sim;
        handle->sim_ptr = sim;
        return handle;
    });
}

phon_transport_t* phon_transport_create_simulated_model(uint16_t pid) {
    return ffi_guard_ptr([pid]() {
        auto sim = phon::SimulatedS40Transport::for_pid(pid);
        auto* handle = new phon_transport{};
        handle->ptr = sim;
        handle->sim_ptr = sim;
        return handle;
    });
}

phon_transport_t* phon_transport_create_simulated_by_model_id(uint16_t model_id) {
    return ffi_guard_ptr([model_id]() {
        auto sim = std::make_shared<phon::SimulatedS40Transport>(static_cast<phon::ModelId>(model_id));
        auto* handle = new phon_transport{};
        handle->ptr = sim;
        handle->sim_ptr = sim;
        return handle;
    });
}

phon_transport_t* phon_transport_create_platform_rfcomm(void) {
    return ffi_guard_ptr([]() {
        auto* handle = new phon_transport{};
        handle->ptr = std::shared_ptr<phon::ITransport>(phon::create_platform_rfcomm_transport());
        return handle;
    });
}

phon_transport_t* phon_transport_create_callbacks(const char* name, phon_transport_callbacks_t callbacks) {
    return ffi_guard_ptr([name, callbacks]() {
        phon::CallbackTransport::Hooks hooks{};
        hooks.name = name ? name : "C_CallbackTransport";
        if (callbacks.connect) {
            hooks.connect_fn = [callbacks](phon::TransportChannel ch, std::string_view addr, std::string_view uuid) {
                const std::string addr_s(addr);
                const std::string uuid_s(uuid);
                const int32_t rc = callbacks.connect(callbacks.user_data, static_cast<uint8_t>(ch), addr_s.c_str(), uuid_s.c_str());
                return rc == 0
                    ? phon::Result<void>::success()
                    : phon::Result<void>::failure(static_cast<phon::ErrorCode>(rc), "C callback connect failed");
            };
        }
        if (callbacks.disconnect) {
            hooks.disconnect_fn = [callbacks](phon::TransportChannel ch) {
                callbacks.disconnect(callbacks.user_data, static_cast<uint8_t>(ch));
            };
        }
        if (callbacks.is_connected) {
            hooks.is_connected_fn = [callbacks](phon::TransportChannel ch) {
                return callbacks.is_connected(callbacks.user_data, static_cast<uint8_t>(ch));
            };
        }
        if (callbacks.prime_spp) {
            hooks.prime_spp_fn = [callbacks](std::string_view addr) {
                const std::string addr_s(addr);
                const int32_t rc = callbacks.prime_spp(callbacks.user_data, addr_s.c_str());
                return rc == 0
                    ? phon::Result<void>::success()
                    : phon::Result<void>::failure(static_cast<phon::ErrorCode>(rc), "C callback prime_spp failed");
            };
        }
        if (callbacks.write) {
            hooks.write_fn = [callbacks](phon::TransportChannel ch, std::span<const uint8_t> bytes) {
                const int32_t rc = callbacks.write(callbacks.user_data, static_cast<uint8_t>(ch), bytes.data(), bytes.size());
                return rc == 0
                    ? phon::Result<void>::success()
                    : phon::Result<void>::failure(static_cast<phon::ErrorCode>(rc), "C callback write failed");
            };
        }

        auto cb_tp = std::make_shared<phon::CallbackTransport>(std::move(hooks));
        auto* handle = new phon_transport{};
        handle->ptr = cb_tp;
        handle->cb_ptr = cb_tp;
        return handle;
    });
}

void phon_transport_destroy(phon_transport_t* transport) {
    delete transport;
}

phon_gatt_client_t* phon_gatt_client_create(phon_transport_t* transport) {
    if (!transport || !transport->ptr) { return nullptr; }
    return ffi_guard_ptr([transport]() { return new phon_gatt_client(transport->ptr); });
}

void phon_gatt_client_destroy(phon_gatt_client_t* client) { delete client; }

int32_t phon_gatt_connect(phon_gatt_client_t* client, const char* address) {
    if (!client || !address) { return PHON_ERR_INVALID_ARG; }
    return ffi_guard_rc([client, address]() {
        return static_cast<int32_t>(client->impl.connect(address).error.code);
    });
}

void phon_gatt_disconnect(phon_gatt_client_t* client) {
    if (client) { client->impl.disconnect(); }
}

bool phon_gatt_is_connected(const phon_gatt_client_t* client) {
    return client && client->impl.is_connected();
}

int32_t phon_gatt_get_state(phon_gatt_client_t* client, phon_device_state_t* out,
                               uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.get_device_state(timeout_ms);
    if (!result.ok()) {
        if (device_status) { *device_status = result.error.device_status; }
        return static_cast<int32_t>(result.error.code);
    }
    const auto& state = *result.value;
    std::memcpy(out->firmware_version, state.firmware_version.data(), sizeof(out->firmware_version));
    out->active_bank = state.active_bank;
    out->battery_percent = state.battery_percent;
    out->battery_mv = state.battery_mv;
    out->charging_flags = state.charging_flags;
    out->audio_mode = static_cast<uint8_t>(state.audio_mode);
    out->codec = state.codec;
    out->sample_rate_hz = state.sample_rate_hz;
    out->anc_mode = static_cast<uint8_t>(state.anc_mode);
    out->anc_depth = static_cast<uint8_t>(state.anc_depth);
    out->wind_noise_cancel = state.wind_noise_cancel;
    out->sleep_tier = state.sleep_tier;
    out->imu_status = state.imu_status;
    out->auracast_state = state.auracast_state;
    out->broadcast_id = state.broadcast_id;
    return PHON_OK;
}

void phon_default_capabilities(uint16_t model_id, phon_capabilities_t* out) {
    fill_c_phon_capabilities(
        phon::default_phon_capabilities(static_cast<phon::ModelId>(model_id)), out);
}

int32_t phon_gatt_get_capabilities(phon_gatt_client_t* client, uint16_t fallback_model_id,
                                      bool force_refresh, uint32_t timeout_ms,
                                      phon_capabilities_t* out, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.get_capabilities(
        timeout_ms, static_cast<phon::ModelId>(fallback_model_id), force_refresh);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    fill_c_phon_capabilities(*result.value, out);
    return PHON_OK;
}

bool phon_gatt_get_cached_capabilities(const phon_gatt_client_t* client, const char* address,
                                          phon_capabilities_t* out) {
    if (!client || !out) { return false; }
    auto cached = client->impl.cached_capabilities(address ? std::string_view(address) : std::string_view{});
    if (!cached) { return false; }
    fill_c_phon_capabilities(*cached, out);
    return true;
}

void phon_gatt_clear_cached_capabilities(phon_gatt_client_t* client) {
    if (client) { client->impl.clear_cached_capabilities(); }
}

int32_t phon_gatt_get_device_name(phon_gatt_client_t* client,
                                  char* out_name, size_t out_cap,
                                  uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out_name || out_cap == 0) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.get_device_name(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    copy_cstr(out_name, out_cap, *result.value);
    return PHON_OK;
}

int32_t phon_gatt_get_build_info(phon_gatt_client_t* client,
                                 phon_build_info_t* out,
                                 uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_build_info(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_build_info(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_device_name(phon_gatt_client_t* client,
                                  const char* utf8_name,
                                  char* out_name, size_t out_cap,
                                  uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !utf8_name) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.set_device_name(utf8_name, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    if (out_name && out_cap > 0) {
        copy_cstr(out_name, out_cap, *result.value);
    }
    return PHON_OK;
}

void phon_gatt_set_cached_read_callback(phon_gatt_client_t* client,
                                           phon_cached_read_fn cb,
                                           void* user_data,
                                           uint32_t delay_ms) {
    if (!client) { return; }
    if (!cb) {
        client->impl.set_cached_read_fallback({}, delay_ms);
        return;
    }
    client->impl.set_cached_read_fallback([cb, user_data]() { cb(user_data); }, delay_ms);
}

int32_t phon_gatt_set_anc(phon_gatt_client_t* client, uint8_t mode, uint8_t depth, bool wind,
                             uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.set_anc(static_cast<phon::PhonAncMode>(mode),
                                       static_cast<phon::PhonAncDepth>(depth), wind, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    return static_cast<int32_t>(result.error.code);
}

int32_t phon_gatt_set_audio_mode(phon_gatt_client_t* client, uint8_t mode,
                                    uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.set_audio_mode(static_cast<phon::PhonAudioMode>(mode), timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    return static_cast<int32_t>(result.error.code);
}

int32_t phon_gatt_auracast_stop(phon_gatt_client_t* client, uint32_t timeout_ms,
                                   phon_auracast_status_t* out, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.auracast_stop(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    if (out) {
        out->state = result.value->state;
        out->broadcast_id = result.value->broadcast_id;
    }
    return PHON_OK;
}

int32_t phon_gatt_auracast_scan_start(phon_gatt_client_t* client, uint32_t timeout_ms,
                                         phon_auracast_status_t* out, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.auracast_scan_start(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    if (out) {
        out->state = result.value->state;
        out->broadcast_id = result.value->broadcast_id;
    }
    return PHON_OK;
}

int32_t phon_gatt_auracast_scan_stop(phon_gatt_client_t* client, uint32_t timeout_ms,
                                        phon_auracast_status_t* out, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.auracast_scan_stop(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    if (out) {
        out->state = result.value->state;
        out->broadcast_id = result.value->broadcast_id;
    }
    return PHON_OK;
}

int32_t phon_gatt_auracast_join(phon_gatt_client_t* client, uint32_t broadcast_id,
                                   const uint8_t* broadcast_code_16, bool encrypted,
                                   uint32_t timeout_ms, phon_auracast_status_t* out,
                                   uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || (encrypted && !broadcast_code_16)) { return PHON_ERR_INVALID_ARG; }
    std::optional<std::array<uint8_t, 16>> code;
    if (encrypted) {
        std::array<uint8_t, 16> arr{};
        std::memcpy(arr.data(), broadcast_code_16, 16);
        code = arr;
    }
    auto result = client->impl.auracast_join(broadcast_id, code, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    if (out) {
        out->state = result.value->state;
        out->broadcast_id = result.value->broadcast_id;
    }
    return PHON_OK;
}

int32_t phon_gatt_auracast_get_sources(phon_gatt_client_t* client,
                                          phon_auracast_source_t* out_sources,
                                          size_t max_sources, size_t* out_count,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (out_count) { *out_count = 0; }
    if (!client || (!out_sources && max_sources > 0)) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.auracast_get_sources(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    const size_t n = std::min(max_sources, result.value->size());
    for (size_t i = 0; i < n; ++i) {
        std::memset(&out_sources[i], 0, sizeof(out_sources[i]));
        out_sources[i].broadcast_id = (*result.value)[i].broadcast_id;
        out_sources[i].rssi_dbm = (*result.value)[i].rssi_dbm;
        out_sources[i].encrypted = (*result.value)[i].encrypted;
        copy_cstr(out_sources[i].broadcast_name, sizeof(out_sources[i].broadcast_name),
                  (*result.value)[i].broadcast_name);
    }
    if (out_count) { *out_count = n; }
    return PHON_OK;
}

int32_t phon_gatt_get_cue_config(phon_gatt_client_t* client, phon_cue_config_t* out,
                                    uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.get_cue_config(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    out->enabled = result.value->enabled;
    out->volume_percent = result.value->volume_percent;
    out->enabled_mask = result.value->enabled_mask;
    return PHON_OK;
}

int32_t phon_gatt_set_cue_config(phon_gatt_client_t* client, const phon_cue_config_t* config,
                                    phon_cue_config_t* out, uint32_t timeout_ms,
                                    uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !config) { return PHON_ERR_INVALID_ARG; }
    phon::PhonCueConfig req{config->enabled, config->volume_percent, config->enabled_mask};
    auto result = client->impl.set_cue_config(req, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    if (out) {
        out->enabled = result.value->enabled;
        out->volume_percent = result.value->volume_percent;
        out->enabled_mask = result.value->enabled_mask;
    }
    return PHON_OK;
}

int32_t phon_gatt_set_peq_preamp(phon_gatt_client_t* client, float left_db, float right_db,
                                    uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.set_peq_preamp(left_db, right_db, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    return static_cast<int32_t>(result.error.code);
}

int32_t phon_gatt_set_peq_bands(phon_gatt_client_t* client, const phon_peq_band_t* bands,
                                   size_t count, uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !bands || count == 0 || count > 31) { return PHON_ERR_INVALID_ARG; }
    std::vector<phon::PhonPeqBand> converted;
    converted.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        converted.push_back({bands[i].index, bands[i].channel_mask, bands[i].enabled,
                             static_cast<phon::PhonFilterType>(bands[i].type),
                             bands[i].frequency_hz, bands[i].q, bands[i].gain_db});
    }
    auto result = client->impl.set_peq_bands(converted, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    return static_cast<int32_t>(result.error.code);
}

int32_t phon_gatt_commit_peq(phon_gatt_client_t* client, uint32_t requested_rate_hz,
                                uint32_t timeout_ms, uint32_t* actual_rate_hz, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !actual_rate_hz) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.commit_peq(requested_rate_hz, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    *actual_rate_hz = *result.value;
    return PHON_OK;
}

int32_t phon_gatt_set_factory_compensation(phon_gatt_client_t* client, bool enabled,
                                              uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto result = client->impl.set_factory_compensation(enabled, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    return static_cast<int32_t>(result.error.code);
}

int32_t phon_gatt_set_sleep_and_gesture_config(phon_gatt_client_t* client,
                                                  const phon_sleep_gesture_config_t* config,
                                                  uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !config) { return PHON_ERR_INVALID_ARG; }
    phon::PhonSleepGestureConfig cpp_cfg{
        config->idle_to_standby_sec,
        config->layflat_to_deep_sec,
        config->wom_threshold_mg,
        config->gestures_mask,
    };
    auto result = client->impl.set_sleep_and_gesture_config(cpp_cfg, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    return static_cast<int32_t>(result.error.code);
}

void phon_smart_anc_config_defaults(phon_smart_anc_config_t* out) {
    if (!out) { return; }
    phon::PhonSmartAncConfig def{};
    fill_c_smart_anc_config(def, out);
}

int32_t phon_gatt_get_smart_anc_config(phon_gatt_client_t* client,
                                          phon_smart_anc_config_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto result = client->impl.get_smart_anc_config(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    fill_c_smart_anc_config(*result.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_smart_anc_config(phon_gatt_client_t* client,
                                          const phon_smart_anc_config_t* config,
                                          phon_smart_anc_config_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !config) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto result = client->impl.set_smart_anc_config(to_cpp_smart_anc_config(*config), timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    if (out) { fill_c_smart_anc_config(*result.value, out); }
    return PHON_OK;
}

int32_t phon_gatt_get_smart_anc_telemetry(phon_gatt_client_t* client,
                                             phon_smart_anc_telemetry_t* out,
                                             uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto result = client->impl.get_smart_anc_telemetry(timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    fill_c_smart_anc_telemetry(*result.value, out);
    return PHON_OK;
}

int32_t phon_decode_smart_anc_telemetry(const uint8_t* payload, size_t payload_len,
                                                phon_smart_anc_telemetry_t* out) {
    if (!out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    if (!payload || payload_len != 24u) { return PHON_ERR_PROTOCOL; }
    auto result = phon::decode_smart_anc_telemetry(std::span<const uint8_t>(payload, payload_len));
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    fill_c_smart_anc_telemetry(*result.value, out);
    return PHON_OK;
}

int32_t phon_gatt_run_fit_calibration(phon_gatt_client_t* client,
                                         const phon_fit_calib_command_t* cmd,
                                         phon_fit_calib_result_t* out,
                                         uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !cmd || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    const phon::PhonFitCalibCommand cpp_cmd{
        static_cast<phon::PhonFitCalibAction>(cmd->action),
        cmd->comp_enabled,
        cmd->max_boost_db_x10,
        cmd->reserved,
    };
    auto result = client->impl.run_fit_calibration(cpp_cmd, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    fill_c_fit_calib_result(*result.value, out);
    return PHON_OK;
}

int32_t phon_ota_verify_bytes(const uint8_t* data, size_t len, phon_ota_info_t* out_info) {
    if (!out_info) { return PHON_ERR_INVALID_ARG; }
    std::memset(out_info, 0, sizeof(*out_info));
    if (!data || len == 0) {
        copy_cstr(out_info->summary, sizeof(out_info->summary), "Empty PHONOTA buffer");
        return PHON_ERR_INVALID_ARG;
    }
    auto res = phon::verify_phonota_bytes(std::span<const uint8_t>(data, len));
    if (!res.ok()) {
        copy_cstr(out_info->summary, sizeof(out_info->summary), res.error.message);
        return static_cast<int32_t>(res.error.code);
    }
    const auto& info = *res.value;
    out_info->valid = true;
    out_info->image_size = info.image_size;
    out_info->encrypted_crc16 = info.encrypted_crc16;
    out_info->plaintext_crc16 = info.plaintext_crc16;
    out_info->chip_key = info.chip_key;
    std::memcpy(out_info->sha256, info.sha256.data(), 32);
    std::memcpy(out_info->ecdsa_signature, info.ecdsa_signature.data(), 64);
    out_info->has_signature = info.has_signature;
    std::snprintf(out_info->summary, sizeof(out_info->summary),
                  "Verified PHONOTA (%u B, ecrc=0x%04x)",
                  static_cast<unsigned>(info.image_size),
                  static_cast<unsigned>(info.encrypted_crc16));
    return PHON_OK;
}

void phon_ota_options_init(phon_ota_options_t* out) {
    if (!out) { return; }
    phon::PhonOtaOptions def{};
    out->max_att_write_limit = def.max_att_write_limit;
    out->pacing_ms = def.pacing_ms;
    out->pending_poll_ms = def.pending_poll_ms;
    out->job_timeout_ms = def.job_timeout_ms;
    out->command_timeout_ms = def.command_timeout_ms;
    out->cached_read_fallback_ms = def.cached_read_fallback_ms;
    out->prefer_ota_stream_channel = def.prefer_ota_stream_channel;
    out->verify_image = def.verify_image;
    out->include_signature = def.include_signature;
}

int32_t phon_gatt_ota_begin(phon_gatt_client_t* client, const uint8_t* phonota_bytes, size_t phonota_len,
                               bool include_signature, uint32_t command_timeout_ms, uint32_t job_timeout_ms,
                               uint32_t pending_poll_ms, phon_ota_limits_t* out_limits,
                               uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !phonota_bytes || phonota_len == 0) { return PHON_ERR_INVALID_ARG; }
    auto img = phon::verify_phonota_bytes(std::span<const uint8_t>(phonota_bytes, phonota_len));
    if (!img.ok()) { return static_cast<int32_t>(img.error.code); }
    auto res = client->impl.ota_begin(
        *img.value, include_signature, command_timeout_ms, job_timeout_ms, pending_poll_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_limits) {
        out_limits->window_bytes = res.value->window_bytes;
        out_limits->max_chunk_bytes = res.value->max_chunk_bytes;
    }
    return PHON_OK;
}

int32_t phon_gatt_ota_data(phon_gatt_client_t* client, uint32_t offset,
                              const uint8_t* chunk, size_t chunk_len, uint32_t timeout_ms,
                              uint32_t* out_next_offset, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !chunk || chunk_len == 0) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.ota_data(offset, std::span<const uint8_t>(chunk, chunk_len), timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_next_offset) { *out_next_offset = *res.value; }
    return PHON_OK;
}

int32_t phon_gatt_ota_finalize(phon_gatt_client_t* client, uint32_t command_timeout_ms,
                                  uint32_t job_timeout_ms, uint32_t pending_poll_ms,
                                  uint32_t* out_finalized_bytes, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.ota_finalize(command_timeout_ms, job_timeout_ms, pending_poll_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_finalized_bytes) { *out_finalized_bytes = *res.value; }
    return PHON_OK;
}

int32_t phon_gatt_ota_rollback(phon_gatt_client_t* client, uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.ota_rollback(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    return static_cast<int32_t>(res.error.code);
}

int32_t phon_gatt_reboot_maskrom_dfu(phon_gatt_client_t* client, uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.reboot_maskrom_dfu(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    return static_cast<int32_t>(res.error.code);
}

int32_t phon_gatt_switch_bank(phon_gatt_client_t* client, uint8_t target_bank,
                              uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.switch_bank(target_bank, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    return static_cast<int32_t>(res.error.code);
}

int32_t phon_gatt_read_device_logs(phon_gatt_client_t* client,
                                   char* out_buf, size_t out_cap, size_t* out_len,
                                   uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (out_len) { *out_len = 0; }
    if (out_buf && out_cap > 0) { out_buf[0] = '\0'; }
    if (!client || (!out_buf && !out_len) || (!out_buf && out_cap > 0)) {
        return PHON_ERR_INVALID_ARG;
    }
    auto res = client->impl.read_device_logs(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_len) { *out_len = res.value->size(); }
    if (out_buf && out_cap > 0) {
        copy_cstr(out_buf, out_cap, *res.value);
    }
    return PHON_OK;
}

int32_t phon_gatt_read_crash_dump(phon_gatt_client_t* client, phon_crash_dump_t* out,
                                     uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.read_crash_dump(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_crash_dump(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_read_all_crash_dumps(phon_gatt_client_t* client,
                                      phon_crash_slot_t* out_slots,
                                      size_t max_slots, size_t* out_count,
                                      uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (out_count) { *out_count = 0; }
    if (!client || (!out_slots && max_slots > 0)) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.read_all_crash_dumps(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_slots) {
        const size_t n = std::min(max_slots, res.value->size());
        for (size_t i = 0; i < n; ++i) {
            fill_c_crash_slot((*res.value)[i], &out_slots[i]);
        }
        if (out_count) { *out_count = n; }
    } else if (out_count) {
        *out_count = res.value->size();
    }
    return PHON_OK;
}

int32_t phon_gatt_run_ota(phon_gatt_client_t* client, const uint8_t* phonota_bytes, size_t phonota_len,
                             const phon_ota_options_t* options,
                             phon_ota_progress_fn progress_cb, void* user_data,
                             uint32_t* out_finalized_bytes, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !phonota_bytes || phonota_len == 0) { return PHON_ERR_INVALID_ARG; }
    phon::PhonOtaOptions cpp_opts{};
    if (options) {
        cpp_opts.max_att_write_limit = options->max_att_write_limit;
        cpp_opts.pacing_ms = options->pacing_ms;
        cpp_opts.pending_poll_ms = options->pending_poll_ms;
        cpp_opts.job_timeout_ms = options->job_timeout_ms;
        cpp_opts.command_timeout_ms = options->command_timeout_ms;
        cpp_opts.cached_read_fallback_ms = options->cached_read_fallback_ms;
        cpp_opts.prefer_ota_stream_channel = options->prefer_ota_stream_channel;
        cpp_opts.verify_image = options->verify_image;
        cpp_opts.include_signature = options->include_signature;
    }
    phon::PhonOtaProgressCallback cpp_cb;
    if (progress_cb) {
        cpp_cb = [progress_cb, user_data](const phon::PhonOtaProgress& p) {
            phon_ota_progress_t cp{};
            cp.phase = static_cast<uint8_t>(p.phase);
            cp.bytes_transferred = p.bytes_transferred;
            cp.total_bytes = p.total_bytes;
            cp.percent = p.percent;
            copy_cstr(cp.message, sizeof(cp.message), p.message);
            progress_cb(&cp, user_data);
        };
    }
    auto res = client->impl.run_ota(
        std::span<const uint8_t>(phonota_bytes, phonota_len), std::move(cpp_cb), cpp_opts);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_finalized_bytes) { *out_finalized_bytes = *res.value; }
    return PHON_OK;
}

void phon_gatt_cancel_ota(phon_gatt_client_t* client) {
    if (!client) { return; }
    client->impl.cancel_ota();
}

int32_t phon_gatt_command(phon_gatt_client_t* client, uint8_t opcode,
                             const uint8_t* payload, size_t payload_len,
                             uint32_t timeout_ms, phon_response_t* out,
                             uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (out) { out->payload_len = 0; }
    if (!client || !out || (!payload && payload_len != 0)) { return PHON_ERR_INVALID_ARG; }
    const auto input = payload_len == 0 ? std::span<const uint8_t>{}
                                         : std::span<const uint8_t>{payload, payload_len};
    auto result = client->impl.command(opcode, input, timeout_ms);
    if (device_status) { *device_status = result.error.device_status; }
    if (!result.ok()) { return static_cast<int32_t>(result.error.code); }
    out->payload_len = static_cast<uint16_t>(result.value->size());
    if (!result.value->empty()) { std::memcpy(out->payload, result.value->data(), result.value->size()); }
    return PHON_OK;
}

bool phon_gatt_pop_event(phon_gatt_client_t* client, phon_event_t* out) {
    if (!client || !out) { return false; }
    auto event = client->impl.pop_event();
    if (!event) { return false; }
    out->sequence = event->sequence;
    out->id = event->id;
    out->payload_len = static_cast<uint16_t>(event->payload.size());
    if (!event->payload.empty()) { std::memcpy(out->payload, event->payload.data(), event->payload.size()); }
    return true;
}

void phon_transport_deliver_rx(phon_transport_t* transport, uint8_t channel, const uint8_t* data, size_t len) {
    if (!transport || !transport->cb_ptr || !data || len == 0) {
        return;
    }
    transport->cb_ptr->deliver_rx(
        static_cast<phon::TransportChannel>(channel),
        std::span<const uint8_t>(data, len));
}

void phon_transport_deliver_state(phon_transport_t* transport, uint8_t channel, bool connected, const char* reason) {
    if (!transport || !transport->cb_ptr) {
        return;
    }
    transport->cb_ptr->deliver_state(
        static_cast<phon::TransportChannel>(channel),
        connected,
        reason ? std::string_view(reason) : std::string_view{});
}

void phon_simulated_press_anc_button(phon_transport_t* sim_transport) {
    phon_simulated_s40_press_anc_button(sim_transport);
}

void phon_simulated_s40_press_anc_button(phon_transport_t* sim_transport) {
    if (sim_transport && sim_transport->sim_ptr) {
        sim_transport->sim_ptr->simulate_hardware_anc_button_cycle();
    }
}

void phon_simulated_set_batteries(
    phon_transport_t* sim_transport,
    uint8_t single_pct,
    uint8_t left_pct,
    uint8_t right_pct,
    uint8_t case_pct) {
    phon_simulated_s40_set_batteries(sim_transport, single_pct, left_pct, right_pct, case_pct);
}

void phon_simulated_s40_set_batteries(
    phon_transport_t* sim_transport,
    uint8_t single_pct,
    uint8_t left_pct,
    uint8_t right_pct,
    uint8_t case_pct) {
    if (sim_transport && sim_transport->sim_ptr) {
        sim_transport->sim_ptr->set_battery_levels(single_pct, left_pct, right_pct, case_pct);
    }
}

void phon_simulated_set_wearing(phon_transport_t* sim_transport, bool wearing) {
    if (sim_transport && sim_transport->sim_ptr) {
        sim_transport->sim_ptr->set_wearing_state(wearing);
    }
}

phon_openhaylou_client_t* phon_openhaylou_client_create(phon_transport_t* optional_transport) {
    return ffi_guard_ptr([optional_transport]() {
        std::shared_ptr<phon::ITransport> tp = optional_transport ? optional_transport->ptr : nullptr;
        return new phon_openhaylou_client(std::move(tp));
    });
}

void phon_openhaylou_client_destroy(phon_openhaylou_client_t* client) {
    delete client;
}

const char* phon_openhaylou_client_last_error(const phon_openhaylou_client_t* client) {
    if (!client) {
        return "Null client handle";
    }
    thread_local char tls_err[sizeof(client->last_error)]{};
    std::lock_guard<std::mutex> lock(client->err_mutex);
    std::memcpy(tls_err, client->last_error, sizeof(tls_err));
    tls_err[sizeof(tls_err) - 1u] = '\0';
    return tls_err;
}

void phon_openhaylou_client_set_state_callback(phon_openhaylou_client_t* client, phon_openhaylou_state_callback_fn callback, void* user_data) {
    if (!client) {
        return;
    }
    if (!callback) {
        client->impl.set_state_changed_callback(nullptr);
        return;
    }
    client->impl.set_state_changed_callback([callback, user_data](const phon::DeviceState& st) {
        phon_openhaylou_state_t c_st{};
        fill_c_state(st, &c_st);
        callback(&c_st, user_data);
    });
}

int32_t phon_openhaylou_client_connect(
    phon_openhaylou_client_t* client,
    const char* device_address,
    uint16_t model_hint,
    bool auto_sync) {
    if (!client) {
        return PHON_ERR_INVALID_ARG;
    }
    const std::string_view addr = device_address ? std::string_view(device_address) : phon::kRedactedMacPlaceholder;
    auto r = client->impl.connect(addr, static_cast<phon::ModelId>(model_hint), auto_sync);
    return client->record(r.error);
}

int32_t phon_openhaylou_client_connect_simulated_phon(phon_openhaylou_client_t* client, bool auto_sync) {
    return phon_openhaylou_client_connect_simulated_s40(client, auto_sync);
}

int32_t phon_openhaylou_client_connect_simulated_s40(phon_openhaylou_client_t* client, bool auto_sync) {
    if (!client) {
        return PHON_ERR_INVALID_ARG;
    }
    auto r = client->impl.connect_simulated_s40(auto_sync);
    return client->record(r.error);
}

int32_t phon_openhaylou_client_connect_simulated_model(phon_openhaylou_client_t* client, uint16_t model_id, bool auto_sync) {
    if (!client) {
        return PHON_ERR_INVALID_ARG;
    }
    auto r = client->impl.connect_simulated_model(static_cast<phon::ModelId>(model_id), auto_sync);
    return client->record(r.error);
}

int32_t phon_openhaylou_client_connect_simulated_pid(phon_openhaylou_client_t* client, uint16_t pid, bool auto_sync) {
    if (!client) {
        return PHON_ERR_INVALID_ARG;
    }
    auto r = client->impl.connect_simulated_pid(pid, auto_sync);
    return client->record(r.error);
}

void phon_openhaylou_client_disconnect(phon_openhaylou_client_t* client) {
    if (client) {
        client->impl.disconnect();
    }
}

void phon_openhaylou_client_set_adapter_available(phon_openhaylou_client_t* client, bool available) {
    if (client) {
        client->impl.set_adapter_available(available);
    }
}

bool phon_openhaylou_client_is_adapter_available(const phon_openhaylou_client_t* client) {
    return client && client->impl.adapter_available();
}

bool phon_openhaylou_client_is_connected(const phon_openhaylou_client_t* client) {
    return client && client->impl.is_connected();
}

int32_t phon_openhaylou_client_get_state(const phon_openhaylou_client_t* client, phon_openhaylou_state_t* out_state) {
    if (!client || !out_state) {
        return PHON_ERR_INVALID_ARG;
    }
    fill_c_state(client->impl.state(), out_state);
    return PHON_OK;
}

int32_t phon_openhaylou_client_get_profile(const phon_openhaylou_client_t* client, phon_device_profile_t* out_profile) {
    if (!client || !out_profile) {
        return PHON_ERR_INVALID_ARG;
    }
    fill_c_profile(client->impl.profile(), out_profile);
    return PHON_OK;
}

int32_t phon_openhaylou_client_sync_full_state(phon_openhaylou_client_t* client, phon_openhaylou_state_t* out_state) {
    if (!client) {
        return PHON_ERR_INVALID_ARG;
    }
    auto r = client->impl.sync_full_state();
    if (r.ok() && out_state) {
        fill_c_state(*r.value, out_state);
    }
    return client->record(r.error);
}

int32_t phon_openhaylou_client_refresh_battery(phon_openhaylou_client_t* client) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.refresh_battery().error);
}

int32_t phon_openhaylou_client_set_bluetooth_name(phon_openhaylou_client_t* client, const char* utf8_name) {
    if (!client || !utf8_name) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_bluetooth_name(utf8_name).error);
}

int32_t phon_openhaylou_client_find_device(phon_openhaylou_client_t* client, bool ring) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.find_device(ring).error);
}

int32_t phon_openhaylou_client_set_auto_off_timer(phon_openhaylou_client_t* client, uint16_t minutes) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_auto_off_timer(minutes).error);
}

int32_t phon_openhaylou_client_set_wear_detection(phon_openhaylou_client_t* client, bool enabled) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_wear_detection(enabled).error);
}

int32_t phon_openhaylou_client_factory_reset(phon_openhaylou_client_t* client) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.factory_reset().error);
}

int32_t phon_openhaylou_client_set_anc_mode(phon_openhaylou_client_t* client, uint8_t anc_mode) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_anc_mode(static_cast<phon::AncMode>(anc_mode)).error);
}

int32_t phon_openhaylou_client_set_anc_depth(phon_openhaylou_client_t* client, uint8_t anc_depth) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_anc_depth(static_cast<phon::AncDepthLevel>(anc_depth)).error);
}

int32_t phon_openhaylou_client_set_wind_noise_reduction(phon_openhaylou_client_t* client, bool enabled) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_wind_noise_reduction(enabled).error);
}

int32_t phon_openhaylou_client_set_eq_preset(phon_openhaylou_client_t* client, uint8_t eq_preset) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_eq_preset(static_cast<phon::EqPreset>(eq_preset)).error);
}

int32_t phon_openhaylou_client_set_custom_eq(phon_openhaylou_client_t* client, const phon_eq_config_t* eq_config) {
    if (!client || !eq_config) return PHON_ERR_INVALID_ARG;
    phon::CustomEqConfig cfg = phon::CustomEqConfig::neutral_s40();
    cfg.name = eq_config->name;
    cfg.preamp_offset_db = eq_config->preamp_offset_db;
    for (size_t i = 0; i < PHON_EQ_BAND_COUNT; ++i) {
        if (eq_config->frequencies_hz[i] != 0) {
            cfg.bands[i].frequency_hz = eq_config->frequencies_hz[i];
        }
        cfg.bands[i].gain_db = eq_config->gains_db[i];
        cfg.bands[i].q = (eq_config->q_factors[i] > 0.0f) ? eq_config->q_factors[i] : 1.0f;
    }
    return client->record(client->impl.set_custom_eq(cfg).error);
}

int32_t phon_openhaylou_client_set_sound_market_preset(phon_openhaylou_client_t* client, uint8_t market_preset) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(
        client->impl.set_sound_market_preset(static_cast<phon::SoundMarketPreset>(market_preset)).error);
}

int32_t phon_openhaylou_client_set_ldac(phon_openhaylou_client_t* client, bool enabled) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_ldac(enabled).error);
}

int32_t phon_openhaylou_client_set_spatial_audio(phon_openhaylou_client_t* client, uint8_t spatial_mode, uint8_t spatial_scene) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_spatial_audio(
        static_cast<phon::SpatialAudioMode>(spatial_mode),
        static_cast<phon::SpatialAudioScene>(spatial_scene)).error);
}

int32_t phon_openhaylou_client_set_game_mode(phon_openhaylou_client_t* client, bool enabled) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_game_mode(enabled).error);
}

int32_t phon_openhaylou_client_set_multipoint(phon_openhaylou_client_t* client, bool enabled) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_multipoint(enabled).error);
}

int32_t phon_openhaylou_client_refresh_connected_peers(phon_openhaylou_client_t* client) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.refresh_connected_peers().error);
}

int32_t phon_openhaylou_client_set_touch_gesture(phon_openhaylou_client_t* client, phon_gesture_mapping_t mapping) {
    if (!client) return PHON_ERR_INVALID_ARG;
    phon::TouchGestureMapping m{
        mapping.right_side,
        static_cast<phon::TouchGestureTrigger>(mapping.trigger),
        static_cast<phon::TouchGestureAction>(mapping.action),
    };
    return client->record(client->impl.set_touch_gesture(m).error);
}

int32_t phon_openhaylou_client_set_touch_sleep_mode(phon_openhaylou_client_t* client, bool enabled) {
    if (!client) return PHON_ERR_INVALID_ARG;
    return client->record(client->impl.set_touch_sleep_mode(enabled).error);
}

int32_t phon_ufw_verify_bytes(const uint8_t* data, size_t len, phon_ufw_report_t* out_report) {
    if (!data || len == 0 || !out_report) {
        return PHON_ERR_INVALID_ARG;
    }
    auto res = phon::UfwVerifier::verify_bytes(std::span<const uint8_t>(data, len));
    if (!res.ok()) {
        std::memset(out_report, 0, sizeof(*out_report));
        out_report->valid = false;
        copy_cstr(out_report->summary, sizeof(out_report->summary), res.error.message);
        return static_cast<int32_t>(res.error.code);
    }
    fill_c_ufw_report(*res.value, out_report);
    return PHON_OK;
}

int32_t phon_ufw_verify_file(const char* file_path, phon_ufw_report_t* out_report) {
    if (!file_path || !out_report) {
        return PHON_ERR_INVALID_ARG;
    }
    auto res = phon::UfwVerifier::verify_file(file_path);
    if (!res.ok()) {
        std::memset(out_report, 0, sizeof(*out_report));
        out_report->valid = false;
        copy_cstr(out_report->summary, sizeof(out_report->summary), res.error.message);
        return static_cast<int32_t>(res.error.code);
    }
    fill_c_ufw_report(*res.value, out_report);
    return PHON_OK;
}

int32_t phon_openhaylou_client_run_rcsp_ota(
    phon_openhaylou_client_t* client,
    const uint8_t* ufw_data,
    size_t ufw_len,
    phon_rcsp_ota_progress_callback_fn progress_cb,
    void* user_data,
    phon_rcsp_ota_progress_t* out_final_progress) {
    if (!client || !ufw_data || ufw_len == 0) {
        return PHON_ERR_INVALID_ARG;
    }
    phon::OtaProgressCallback cpp_cb;
    if (progress_cb) {
        cpp_cb = [progress_cb, user_data](const phon::OtaProgress& prog) {
            phon_rcsp_ota_progress_t c_prog{};
            fill_c_ota_progress(prog, &c_prog);
            progress_cb(&c_prog, user_data);
        };
    }
    auto res = client->impl.run_rcsp_ota(std::span<const uint8_t>(ufw_data, ufw_len), std::move(cpp_cb), 300000u);
    if (res.ok() && out_final_progress) {
        fill_c_ota_progress(*res.value, out_final_progress);
    }
    return client->record(res.error);
}

} // extern "C"

namespace {

phon::ReconnectPolicy to_cpp_reconnect_policy(const phon_reconnect_policy_t& c) noexcept {
    phon::ReconnectPolicy p{};
    p.enabled = c.enabled;
    p.initial_delay_ms = c.initial_delay_ms;
    p.max_delay_ms = c.max_delay_ms;
    p.max_attempts = c.max_attempts;
    p.auto_sync_on_reconnect = c.auto_sync_on_reconnect;
    return p;
}

void fill_c_phon_state(const phon::PhonDeviceState& src, phon_device_state_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    std::memcpy(dst->firmware_version, src.firmware_version.data(), 3);
    dst->active_bank = src.active_bank;
    dst->battery_percent = src.battery_percent;
    dst->battery_mv = src.battery_mv;
    dst->charging_flags = src.charging_flags;
    dst->audio_mode = static_cast<uint8_t>(src.audio_mode);
    dst->codec = src.codec;
    dst->sample_rate_hz = src.sample_rate_hz;
    dst->anc_mode = static_cast<uint8_t>(src.anc_mode);
    dst->anc_depth = static_cast<uint8_t>(src.anc_depth);
    dst->wind_noise_cancel = src.wind_noise_cancel;
    dst->sleep_tier = src.sleep_tier;
    dst->imu_status = src.imu_status;
    dst->auracast_state = src.auracast_state;
    dst->broadcast_id = src.broadcast_id;
}

void fill_c_phon_snapshot(const phon::PhonSessionSnapshot& src,
                            phon_session_snapshot_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->connection = static_cast<uint8_t>(src.connection);
    copy_cstr(dst->address, sizeof(dst->address), src.address);
    dst->has_device_state = src.has_device_state;
    if (src.has_device_state) {
        fill_c_phon_state(src.device_state, &dst->device_state);
    }
    dst->has_smart_anc_config = src.has_smart_anc_config;
    if (src.has_smart_anc_config) {
        fill_c_smart_anc_config(src.smart_anc_config, &dst->smart_anc_config);
    }
    dst->has_smart_anc_telemetry = src.has_smart_anc_telemetry;
    if (src.has_smart_anc_telemetry) {
        fill_c_smart_anc_telemetry(src.smart_anc_telemetry, &dst->smart_anc_telemetry);
    }
    dst->has_cue_config = src.has_cue_config;
    if (src.has_cue_config) {
        dst->cue_config.enabled = src.cue_config.enabled;
        dst->cue_config.volume_percent = src.cue_config.volume_percent;
        dst->cue_config.enabled_mask = src.cue_config.enabled_mask;
    }
    dst->has_device_name = src.has_device_name;
    if (src.has_device_name) {
        copy_cstr(dst->device_name, sizeof(dst->device_name), src.device_name);
    }
    dst->has_build_info = src.has_build_info;
    if (src.has_build_info) {
        fill_c_build_info(src.build_info, &dst->build_info);
    }
    dst->state_revision = src.state_revision;
    dst->pending_mutations = src.pending_mutations;
    dst->last_mutation_rolled_back = src.last_mutation_rolled_back;
    dst->last_error_code = static_cast<int32_t>(src.last_error_code);
    copy_cstr(dst->last_error_message, sizeof(dst->last_error_message), src.last_error_message);
    dst->reconnect_attempt = src.reconnect_attempt;
}

phon::PhonPeqBand to_cpp_peq_band(const phon_peq_band_t& b) noexcept {
    phon::PhonPeqBand out{
        b.index,
        b.channel_mask,
        b.enabled,
        static_cast<phon::PhonFilterType>(b.type),
        b.frequency_hz,
        b.q,
        b.gain_db,
    };
    out.layer = b.layer;
    return out;
}

void fill_c_peq_band(const phon::PhonPeqBand& src, phon_peq_band_t* dst) noexcept {
    if (!dst) { return; }
    dst->index = src.index;
    dst->channel_mask = src.channel_mask;
    dst->enabled = src.enabled;
    dst->type = static_cast<uint8_t>(src.type);
    dst->frequency_hz = src.frequency_hz;
    dst->q = src.q;
    dst->gain_db = src.gain_db;
    dst->layer = src.layer;
}

phon::PsychoacousticsConfig to_cpp_psychoacoustics(const phon_psychoacoustics_config_t& c) noexcept {
    phon::PsychoacousticsConfig out{};
    out.loudness.enabled = c.loudness_enabled;
    out.loudness.reference_spl_db = c.loudness_reference_spl_db;
    out.loudness.listening_volume_pct = c.loudness_volume_pct;
    out.loudness.strength = c.loudness_strength;
    out.loudness.auto_headroom = c.loudness_auto_headroom;
    out.spatial.bs2b_preset = static_cast<phon::Bs2bPreset>(c.bs2b_preset);
    out.spatial.crossfeed_fcut_hz = c.crossfeed_fcut_hz;
    out.spatial.crossfeed_feed_db = c.crossfeed_feed_db;
    out.spatial.mid_side_enabled = c.mid_side_enabled;
    out.spatial.stereo_width = c.stereo_width;
    out.spatial.clip_protect = c.clip_protect;
    out.harmonics.tube_warmth_enabled = c.tube_warmth_enabled;
    out.harmonics.tube_drive = c.tube_drive;
    out.harmonics.tube_even_bias = c.tube_even_bias;
    out.harmonics.tube_blend = (c.tube_blend == 0.0f && !c.tube_warmth_enabled) ? 0.5f : c.tube_blend;
    out.harmonics.psycho_bass_enabled = c.psycho_bass_enabled;
    out.harmonics.psycho_bass_cutoff_hz = c.psycho_bass_cutoff_hz;
    out.harmonics.psycho_bass_blend = c.psycho_bass_blend;
    out.harmonics.psycho_bass_drive = (c.psycho_bass_drive == 0.0f) ? 1.0f : c.psycho_bass_drive;
    return out;
}

void fill_c_psychoacoustics(const phon::PsychoacousticsConfig& src,
                            phon_psychoacoustics_config_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->loudness_enabled = src.loudness.enabled;
    dst->loudness_reference_spl_db = src.loudness.reference_spl_db;
    dst->loudness_volume_pct = src.loudness.listening_volume_pct;
    dst->loudness_strength = src.loudness.strength;
    dst->loudness_auto_headroom = src.loudness.auto_headroom;
    dst->bs2b_preset = static_cast<uint8_t>(src.spatial.bs2b_preset);
    dst->crossfeed_fcut_hz = src.spatial.crossfeed_fcut_hz;
    dst->crossfeed_feed_db = src.spatial.crossfeed_feed_db;
    dst->mid_side_enabled = src.spatial.mid_side_enabled;
    dst->stereo_width = src.spatial.stereo_width;
    dst->clip_protect = src.spatial.clip_protect;
    dst->tube_warmth_enabled = src.harmonics.tube_warmth_enabled;
    dst->tube_drive = src.harmonics.tube_drive;
    dst->tube_even_bias = src.harmonics.tube_even_bias;
    dst->tube_blend = src.harmonics.tube_blend;
    dst->psycho_bass_enabled = src.harmonics.psycho_bass_enabled;
    dst->psycho_bass_cutoff_hz = src.harmonics.psycho_bass_cutoff_hz;
    dst->psycho_bass_blend = src.harmonics.psycho_bass_blend;
    dst->psycho_bass_drive = src.harmonics.psycho_bass_drive;
}

void fill_c_peq_studio_state(const phon::PhonPeqStudioState& src,
                             phon_peq_studio_state_t* dst) noexcept {
    if (!dst) { return; }
    dst->flags = src.flags;
    dst->solo_mode = static_cast<uint8_t>(src.solo_mode);
    dst->solo_slot = src.solo_slot;
    dst->active_band_count = src.active_band_count;
    dst->preamp_left_db = src.preamp_left_db;
    dst->preamp_right_db = src.preamp_right_db;
    dst->sample_rate_hz = src.sample_rate_hz;
}

void fill_c_peq_studio_ack(const phon::PhonPeqStudioAck& src,
                           phon_peq_studio_ack_t* dst) noexcept {
    if (!dst) { return; }
    dst->applied_count = src.applied_count;
    dst->active_band_count = src.active_band_count;
    dst->flags = src.flags;
    dst->sample_rate_hz = src.sample_rate_hz;
}

phon::PhonPeqDeltaRequest to_cpp_peq_delta(const phon_peq_delta_request_t& c) {
    phon::PhonPeqDeltaRequest req{};
    req.flags = c.flags;
    req.solo_mode = static_cast<phon::PhonPeqSoloMode>(c.solo_mode);
    req.solo_slot = c.solo_slot;
    req.preamp_left_db = c.preamp_left_db;
    req.preamp_right_db = c.preamp_right_db;
    if (c.bands && c.band_count > 0u) {
        const size_t n = std::min<size_t>(c.band_count, 64u);
        req.bands.reserve(n);
        for (size_t i = 0; i < n; ++i) {
            req.bands.push_back(to_cpp_peq_band(c.bands[i]));
        }
    }
    return req;
}

void fill_c_convolver_status(const phon::PhonConvolverStatus& src,
                             phon_convolver_status_t* dst) noexcept {
    if (!dst) { return; }
    dst->enabled = src.enabled;
    dst->channels = src.channels;
    dst->wet_pct = src.wet_pct;
    dst->gain_db_x10 = src.gain_db_x10;
    dst->loaded_taps = src.loaded_taps;
    dst->max_taps = src.max_taps;
    dst->sample_rate_hz = src.sample_rate_hz;
}

phon::PhonPeripheralConfig to_cpp_peripheral_cfg(const phon_peripheral_config_t& c) noexcept {
    phon::PhonPeripheralConfig out{};
    out.idle_to_standby_sec = c.idle_to_standby_sec;
    out.layflat_to_deep_sec = c.layflat_to_deep_sec;
    out.wom_threshold_mg = c.wom_threshold_mg;
    out.gestures_mask = c.gestures_mask;
    out.touch_flags = c.touch_flags;
    out.palm_hold_ms_x10 = c.palm_hold_ms_x10;
    out.palm_duck_pct = c.palm_duck_pct;
    out.led_mode = static_cast<phon::PhonLedMode>(c.led_mode);
    out.led_brightness_pct = c.led_brightness_pct;
    out.led_color_mask = c.led_color_mask;
    out.imu_flags = c.imu_flags;
    out.auto_off_minutes = c.auto_off_minutes;
    return out;
}

void fill_c_peripheral_cfg(const phon::PhonPeripheralConfig& src,
                           phon_peripheral_config_t* dst) noexcept {
    if (!dst) { return; }
    dst->idle_to_standby_sec = src.idle_to_standby_sec;
    dst->layflat_to_deep_sec = src.layflat_to_deep_sec;
    dst->wom_threshold_mg = src.wom_threshold_mg;
    dst->gestures_mask = src.gestures_mask;
    dst->touch_flags = src.touch_flags;
    dst->palm_hold_ms_x10 = src.palm_hold_ms_x10;
    dst->palm_duck_pct = src.palm_duck_pct;
    dst->led_mode = static_cast<uint8_t>(src.led_mode);
    dst->led_brightness_pct = src.led_brightness_pct;
    dst->led_color_mask = src.led_color_mask;
    dst->imu_flags = src.imu_flags;
    dst->auto_off_minutes = src.auto_off_minutes;
}

void fill_c_multipoint_state(const phon::PhonMultipointState& src,
                             phon_multipoint_state_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->enabled = src.enabled;
    dst->policy = static_cast<uint8_t>(src.policy);
    dst->active_slot = src.active_slot;
    const size_t n = std::min<size_t>(src.hosts.size(), 2u);
    dst->host_count = static_cast<uint8_t>(n);
    for (size_t i = 0; i < n; ++i) {
        std::memcpy(dst->hosts[i].mac, src.hosts[i].mac.data(), 6u);
        dst->hosts[i].flags = src.hosts[i].flags;
        dst->hosts[i].rssi_dbm = src.hosts[i].rssi_dbm;
        copy_cstr(dst->hosts[i].name, sizeof(dst->hosts[i].name), src.hosts[i].name);
    }
}

phon::PhonPairingProtoConfig to_cpp_pairing_proto(const phon_pairing_proto_config_t& c) {
    phon::PhonPairingProtoConfig out{};
    out.fast_pair_enabled = c.fast_pair_enabled;
    out.swift_pair_enabled = c.swift_pair_enabled;
    out.fast_pair_key_loaded = c.fast_pair_key_loaded;
    out.fast_pair_discoverable_only = c.fast_pair_discoverable_only;
    std::memcpy(out.fast_pair_model_id.data(), c.fast_pair_model_id, 3u);
    out.fast_pair_tx_power_dbm = c.fast_pair_tx_power_dbm;
    out.swift_pair_interval_ms = c.swift_pair_interval_ms;
    out.swift_pair_icon = static_cast<phon::PhonSwiftPairIcon>(c.swift_pair_icon);
    out.swift_pair_name.assign(c.swift_pair_name, ::strnlen(c.swift_pair_name, sizeof(c.swift_pair_name)));
    return out;
}

void fill_c_pairing_proto(const phon::PhonPairingProtoConfig& src,
                          phon_pairing_proto_config_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->fast_pair_enabled = src.fast_pair_enabled;
    dst->swift_pair_enabled = src.swift_pair_enabled;
    dst->fast_pair_key_loaded = src.fast_pair_key_loaded;
    dst->fast_pair_discoverable_only = src.fast_pair_discoverable_only;
    std::memcpy(dst->fast_pair_model_id, src.fast_pair_model_id.data(), 3u);
    dst->fast_pair_tx_power_dbm = src.fast_pair_tx_power_dbm;
    dst->swift_pair_interval_ms = src.swift_pair_interval_ms;
    dst->swift_pair_icon = static_cast<uint8_t>(src.swift_pair_icon);
    copy_cstr(dst->swift_pair_name, sizeof(dst->swift_pair_name), src.swift_pair_name);
}

phon::PhonFindMyBeaconConfig to_cpp_find_my_beacon(const phon_find_my_beacon_config_t& c) noexcept {
    phon::PhonFindMyBeaconConfig out{};
    out.apple_haystack_enabled = c.apple_haystack_enabled;
    out.google_fmdn_enabled = c.google_fmdn_enabled;
    out.periodic_wake_enabled = c.periodic_wake_enabled;
    out.wake_interval_s = c.wake_interval_s;
    out.burst_duration_s = c.burst_duration_s;
    out.beacon_tx_power_dbm = c.beacon_tx_power_dbm;
    out.key_rotation_min = c.key_rotation_min;
    return out;
}

void fill_c_find_my_state(const phon::PhonFindMyState& src,
                          phon_find_my_state_t* dst) noexcept {
    if (!dst) { return; }
    std::memset(dst, 0, sizeof(*dst));
    dst->siren_active = src.siren_active;
    dst->apple_haystack_enabled = src.apple_haystack_enabled;
    dst->google_fmdn_enabled = src.google_fmdn_enabled;
    dst->periodic_wake_enabled = src.periodic_wake_enabled;
    dst->apple_key_loaded = src.apple_key_loaded;
    dst->google_key_loaded = src.google_key_loaded;
    dst->siren_volume_pct = src.siren_volume_pct;
    dst->siren_remaining_s = src.siren_remaining_s;
    dst->wake_interval_s = src.wake_interval_s;
    dst->burst_duration_s = src.burst_duration_s;
    dst->beacon_tx_power_dbm = src.beacon_tx_power_dbm;
    dst->key_rotation_min = src.key_rotation_min;
}

} // namespace

extern "C" {

/* ==========================================================================
 * Phon v3: Reactive Sync, Background Reconnect & Optimistic Projection (F5)
 * ========================================================================== */

void phon_reconnect_policy_defaults(phon_reconnect_policy_t* out) {
    if (!out) { return; }
    phon::ReconnectPolicy def{};
    out->enabled = def.enabled;
    out->initial_delay_ms = def.initial_delay_ms;
    out->max_delay_ms = def.max_delay_ms;
    out->max_attempts = def.max_attempts;
    out->auto_sync_on_reconnect = def.auto_sync_on_reconnect;
}

void phon_gatt_connect_async(phon_gatt_client_t* client, const char* address, bool auto_sync) {
    if (!client || !address) { return; }
    client->impl.connect_async(address, auto_sync);
}

void phon_gatt_client_set_adapter_available(phon_gatt_client_t* client, bool available) {
    if (!client) { return; }
    client->impl.set_adapter_available(available);
}

bool phon_gatt_client_is_adapter_available(const phon_gatt_client_t* client) {
    return client && client->impl.adapter_available();
}

uint8_t phon_gatt_connection_phase(const phon_gatt_client_t* client) {
    return client ? static_cast<uint8_t>(client->impl.connection_phase()) : PHON_CONN_DISCONNECTED;
}

void phon_gatt_set_snapshot_callback(phon_gatt_client_t* client,
                                        phon_snapshot_fn cb,
                                        void* user_data) {
    if (!client) { return; }
    if (!cb) {
        client->impl.set_snapshot_callback({});
        return;
    }
    client->impl.set_snapshot_callback([cb, user_data](const phon::PhonSessionSnapshot& snap) {
        phon_session_snapshot_t c_snap{};
        fill_c_phon_snapshot(snap, &c_snap);
        cb(&c_snap, user_data);
    });
}

int32_t phon_gatt_get_snapshot(const phon_gatt_client_t* client,
                                  phon_session_snapshot_t* out) {
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    fill_c_phon_snapshot(client->impl.snapshot(), out);
    return PHON_OK;
}

int32_t phon_gatt_hydrate_full_session(phon_gatt_client_t* client,
                                          uint32_t timeout_ms,
                                          phon_session_snapshot_t* out_snapshot,
                                          uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.hydrate_full_session(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_snapshot) {
        fill_c_phon_snapshot(*res.value, out_snapshot);
    }
    return PHON_OK;
}

void phon_gatt_set_reconnect_policy(phon_gatt_client_t* client,
                                       const phon_reconnect_policy_t* policy) {
    if (!client || !policy) { return; }
    client->impl.set_reconnect_policy(to_cpp_reconnect_policy(*policy));
}

void phon_gatt_trigger_reconnect(phon_gatt_client_t* client) {
    if (!client) { return; }
    client->impl.trigger_reconnect();
}

void phon_gatt_set_optimistic_projection(phon_gatt_client_t* client, bool enabled) {
    if (!client) { return; }
    client->impl.set_optimistic_projection(enabled);
}

void phon_gatt_sync_state_async(phon_gatt_client_t* client, uint32_t timeout_ms) {
    if (!client) { return; }
    client->impl.sync_state_async(timeout_ms);
}

void phon_gatt_set_anc_optimistic(phon_gatt_client_t* client,
                                     uint8_t mode, uint8_t depth, bool wind,
                                     uint32_t timeout_ms) {
    if (!client) { return; }
    client->impl.set_anc_optimistic(
        static_cast<phon::PhonAncMode>(mode),
        static_cast<phon::PhonAncDepth>(depth),
        wind, timeout_ms);
}

void phon_gatt_set_audio_mode_optimistic(phon_gatt_client_t* client,
                                            uint8_t mode, uint32_t timeout_ms) {
    if (!client) { return; }
    client->impl.set_audio_mode_optimistic(static_cast<phon::PhonAudioMode>(mode), timeout_ms);
}

void phon_gatt_set_smart_anc_config_optimistic(phon_gatt_client_t* client,
                                                  const phon_smart_anc_config_t* config,
                                                  uint32_t timeout_ms) {
    if (!client || !config) { return; }
    client->impl.set_smart_anc_config_optimistic(to_cpp_smart_anc_config(*config), timeout_ms);
}

void phon_gatt_set_cue_config_optimistic(phon_gatt_client_t* client,
                                            const phon_cue_config_t* config,
                                            uint32_t timeout_ms) {
    if (!client || !config) { return; }
    client->impl.set_cue_config_optimistic(
        phon::PhonCueConfig{config->enabled, config->volume_percent, config->enabled_mask},
        timeout_ms);
}

void phon_openhaylou_client_set_reconnect_policy(phon_openhaylou_client_t* client, const phon_reconnect_policy_t* policy) {
    if (!client || !policy) { return; }
    client->impl.set_reconnect_policy(to_cpp_reconnect_policy(*policy));
}

void phon_openhaylou_client_set_optimistic_updates(phon_openhaylou_client_t* client, bool enabled) {
    if (!client) { return; }
    client->impl.set_optimistic_updates(enabled);
}

void phon_openhaylou_client_trigger_reconnect(phon_openhaylou_client_t* client) {
    if (!client) { return; }
    client->impl.trigger_reconnect();
}

void phon_openhaylou_client_connect_async(phon_openhaylou_client_t* client,
                                const char* device_address,
                                uint16_t model_hint,
                                bool auto_sync) {
    if (!client) { return; }
    client->impl.connect_async(
        device_address ? std::string_view(device_address) : phon::kRedactedMacPlaceholder,
        static_cast<phon::ModelId>(model_hint),
        auto_sync);
}

/* ==========================================================================
 * Phon v3: 64-Band Pro PEQ Studio, AutoEQ Parser & Psychoacoustics (B4/C1-C3)
 * ========================================================================== */

int32_t phon_autoeq_parse(const char* text, size_t text_len,
                           uint8_t max_sections, phon_autoeq_preset_t* out) {
    if (!text || text_len == 0u || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    const uint8_t limit = (max_sections == 0u) ? phon::kPeqStudioMaxBands : max_sections;
    auto res = phon::parse_autoeq_preset(std::string_view(text, text_len), limit);
    if (!res.ok()) {
        copy_cstr(out->warning_summary, sizeof(out->warning_summary), res.error.message);
        return static_cast<int32_t>(res.error.code);
    }
    const auto& p = *res.value;
    copy_cstr(out->name, sizeof(out->name), p.name);
    out->format = static_cast<uint8_t>(p.format);
    out->has_preamp = p.has_preamp;
    out->preamp_db = p.preamp_db;
    out->recommended_preamp_db = p.recommended_preamp_db;
    out->original_band_count = p.original_band_count;
    out->dropped_band_count = p.dropped_band_count;
    out->truncated_to_limit = p.truncated_to_limit;
    const size_t n = std::min<size_t>(p.bands.size(), PHON_PEQ_MAX_BANDS);
    out->band_count = static_cast<uint8_t>(n);
    for (size_t i = 0; i < n; ++i) {
        fill_c_peq_band(p.bands[i], &out->bands[i]);
    }
    if (!p.warnings.empty()) {
        copy_cstr(out->warning_summary, sizeof(out->warning_summary), p.warnings.front());
    }
    return PHON_OK;
}

float phon_peq_compute_auto_preamp(const phon_peq_band_t* bands,
                                    size_t count, float sample_rate_hz) {
    if (!bands || count == 0u) { return 0.0f; }
    std::vector<phon::PhonPeqBand> cpp_bands;
    cpp_bands.reserve(count);
    for (size_t i = 0; i < count; ++i) {
        cpp_bands.push_back(to_cpp_peq_band(bands[i]));
    }
    return phon::compute_auto_preamp_db(cpp_bands, sample_rate_hz > 0.0f ? sample_rate_hz : 48000.0f);
}

size_t phon_peq_evaluate_response(const phon_peq_band_t* bands, size_t band_count,
                                   float preamp_db,
                                   const float* frequencies_hz, size_t freq_count,
                                   float sample_rate_hz,
                                   phon_peq_response_point_t* out_points) {
    if (!frequencies_hz || freq_count == 0u || !out_points) { return 0u; }
    std::vector<phon::PhonPeqBand> cpp_bands;
    if (bands && band_count > 0u) {
        cpp_bands.reserve(band_count);
        for (size_t i = 0; i < band_count; ++i) {
            cpp_bands.push_back(to_cpp_peq_band(bands[i]));
        }
    }
    const auto pts = phon::evaluate_peq_response(
        cpp_bands, preamp_db, std::span<const float>(frequencies_hz, freq_count),
        sample_rate_hz > 0.0f ? sample_rate_hz : 48000.0f);
    for (size_t i = 0; i < pts.size(); ++i) {
        out_points[i].frequency_hz = pts[i].frequency_hz;
        out_points[i].magnitude_db = pts[i].magnitude_db;
        out_points[i].phase_deg = pts[i].phase_deg;
    }
    return pts.size();
}

phon_peq_studio_t* phon_peq_studio_create(uint8_t max_hardware_bands) {
    const uint8_t limit = (max_hardware_bands == 0u) ? phon::kPeqStudioMaxBands : max_hardware_bands;
    return new (std::nothrow) phon_peq_studio(limit);
}

void phon_peq_studio_destroy(phon_peq_studio_t* studio) {
    delete studio;
}

int32_t phon_peq_studio_add_layer(phon_peq_studio_t* studio, const char* name,
                                   uint8_t kind, uint32_t* out_layer_id) {
    if (!studio) { return PHON_ERR_INVALID_ARG; }
    auto res = studio->impl.add_layer(name ? std::string(name) : std::string(),
                                      static_cast<phon::PeqLayerKind>(kind));
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_layer_id) { *out_layer_id = *res.value; }
    return PHON_OK;
}

int32_t phon_peq_studio_remove_layer(phon_peq_studio_t* studio, uint32_t layer_id) {
    if (!studio) { return PHON_ERR_INVALID_ARG; }
    return static_cast<int32_t>(studio->impl.remove_layer(layer_id).error.code);
}

int32_t phon_peq_studio_set_layer_enabled(phon_peq_studio_t* studio, uint32_t layer_id, bool enabled) {
    if (!studio) { return PHON_ERR_INVALID_ARG; }
    return static_cast<int32_t>(studio->impl.set_layer_enabled(layer_id, enabled).error.code);
}

int32_t phon_peq_studio_set_layer_preamp(phon_peq_studio_t* studio, uint32_t layer_id, float preamp_db) {
    if (!studio) { return PHON_ERR_INVALID_ARG; }
    return static_cast<int32_t>(studio->impl.set_layer_preamp(layer_id, preamp_db).error.code);
}

size_t phon_peq_studio_get_layers(const phon_peq_studio_t* studio,
                                   phon_peq_layer_summary_t* out_layers, size_t max_layers) {
    if (!studio) { return 0u; }
    const auto& layers = studio->impl.layers();
    if (!out_layers || max_layers == 0u) { return layers.size(); }
    const size_t n = std::min(layers.size(), max_layers);
    for (size_t i = 0; i < n; ++i) {
        std::memset(&out_layers[i], 0, sizeof(out_layers[i]));
        out_layers[i].id = layers[i].id;
        copy_cstr(out_layers[i].name, sizeof(out_layers[i].name), layers[i].name);
        out_layers[i].kind = static_cast<uint8_t>(layers[i].kind);
        out_layers[i].enabled = layers[i].enabled;
        out_layers[i].preamp_db = layers[i].preamp_db;
        out_layers[i].band_count = static_cast<uint8_t>(std::min<size_t>(layers[i].bands.size(), 255u));
    }
    return n;
}

size_t phon_peq_studio_get_layer_bands(const phon_peq_studio_t* studio, uint32_t layer_id,
                                        phon_peq_studio_band_t* out_bands, size_t max_bands) {
    if (!studio) { return 0u; }
    const auto* layer = studio->impl.find_layer(layer_id);
    if (!layer) { return 0u; }
    if (!out_bands || max_bands == 0u) { return layer->bands.size(); }
    const size_t n = std::min(layer->bands.size(), max_bands);
    for (size_t i = 0; i < n; ++i) {
        const auto& b = layer->bands[i];
        out_bands[i].id = b.id;
        out_bands[i].channel_mask = b.channel_mask;
        out_bands[i].enabled = b.enabled;
        out_bands[i].type = static_cast<uint8_t>(b.type);
        out_bands[i].frequency_hz = b.frequency_hz;
        out_bands[i].q = b.q;
        out_bands[i].gain_db = b.gain_db;
    }
    return n;
}

int32_t phon_peq_studio_add_band(phon_peq_studio_t* studio, uint32_t layer_id,
                                  const phon_peq_band_t* band, uint32_t* out_band_id) {
    if (!studio || !band) { return PHON_ERR_INVALID_ARG; }
    auto res = studio->impl.add_band(layer_id, to_cpp_peq_band(*band));
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_band_id) { *out_band_id = *res.value; }
    return PHON_OK;
}

int32_t phon_peq_studio_update_band(phon_peq_studio_t* studio, uint32_t layer_id,
                                     uint32_t band_id, const phon_peq_band_t* band) {
    if (!studio || !band) { return PHON_ERR_INVALID_ARG; }
    return static_cast<int32_t>(studio->impl.update_band(layer_id, band_id, to_cpp_peq_band(*band)).error.code);
}

int32_t phon_peq_studio_remove_band(phon_peq_studio_t* studio, uint32_t layer_id, uint32_t band_id) {
    if (!studio) { return PHON_ERR_INVALID_ARG; }
    return static_cast<int32_t>(studio->impl.remove_band(layer_id, band_id).error.code);
}

int32_t phon_peq_studio_import_autoeq(phon_peq_studio_t* studio,
                                       const char* name,
                                       const char* preset_text, size_t preset_len,
                                       uint8_t kind, bool replace_existing_of_kind,
                                       uint32_t* out_layer_id) {
    if (!studio || !preset_text || preset_len == 0u) { return PHON_ERR_INVALID_ARG; }
    auto parsed = phon::parse_autoeq_preset(
        std::string_view(preset_text, preset_len), studio->impl.max_hardware_bands());
    if (!parsed.ok()) { return static_cast<int32_t>(parsed.error.code); }
    auto res = studio->impl.import_autoeq_layer(
        name ? std::string(name) : std::string(),
        *parsed.value,
        static_cast<phon::PeqLayerKind>(kind),
        replace_existing_of_kind);
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_layer_id) { *out_layer_id = *res.value; }
    return PHON_OK;
}

void phon_peq_studio_set_auto_preamp(phon_peq_studio_t* studio, bool enabled) {
    if (studio) { studio->impl.set_auto_preamp(enabled); }
}

void phon_peq_studio_set_manual_preamp(phon_peq_studio_t* studio, float left_db, float right_db) {
    if (studio) { studio->impl.set_manual_preamp(left_db, right_db); }
}

void phon_peq_studio_set_global_bypass(phon_peq_studio_t* studio, bool bypass) {
    if (studio) { studio->impl.set_global_bypass(bypass); }
}

int32_t phon_peq_studio_set_solo_band(phon_peq_studio_t* studio, uint32_t layer_id, uint32_t band_id) {
    if (!studio) { return PHON_ERR_INVALID_ARG; }
    return static_cast<int32_t>(studio->impl.set_solo_band(layer_id, band_id).error.code);
}

void phon_peq_studio_clear_solo(phon_peq_studio_t* studio) {
    if (studio) { studio->impl.clear_solo(); }
}

void phon_peq_studio_mark_saved(phon_peq_studio_t* studio) {
    if (studio) { studio->impl.mark_saved_to_flash(); }
}

void phon_peq_studio_revert(phon_peq_studio_t* studio) {
    if (studio) { studio->impl.revert_to_saved(); }
}

int32_t phon_peq_studio_get_status(const phon_peq_studio_t* studio,
                                    float sample_rate_hz,
                                    phon_peq_studio_status_t* out) {
    if (!studio || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    const float sr = (sample_rate_hz > 0.0f) ? sample_rate_hz : 48000.0f;
    out->max_hardware_bands = studio->impl.max_hardware_bands();
    out->total_allocated_bands = studio->impl.total_allocated_bands();
    out->active_band_count = studio->impl.active_band_count();
    out->remaining_band_budget = studio->impl.remaining_band_budget();
    out->auto_preamp_enabled = studio->impl.auto_preamp_enabled();
    out->manual_preamp_left_db = studio->impl.manual_preamp_left_db();
    out->manual_preamp_right_db = studio->impl.manual_preamp_right_db();
    out->auto_preamp_preview_db = studio->impl.auto_preamp_preview_db(sr);
    out->effective_preamp_left_db = studio->impl.effective_preamp_left_db(sr);
    out->effective_preamp_right_db = studio->impl.effective_preamp_right_db(sr);
    out->global_bypass = studio->impl.global_bypass();
    const auto solo = studio->impl.solo_target();
    out->solo_active = solo.has_value() && !out->global_bypass;
    if (solo.has_value()) {
        out->solo_layer_id = solo->layer_id;
        out->solo_band_id = solo->band_id;
    }
    out->is_dirty = studio->impl.is_dirty();
    out->layer_count = static_cast<uint8_t>(std::min<size_t>(studio->impl.layers().size(), 255u));
    return PHON_OK;
}

size_t phon_peq_studio_evaluate_response(const phon_peq_studio_t* studio,
                                          const float* frequencies_hz, size_t freq_count,
                                          float sample_rate_hz,
                                          phon_peq_response_point_t* out_points) {
    if (!studio || !frequencies_hz || freq_count == 0u || !out_points) { return 0u; }
    const auto pts = studio->impl.evaluate_response(
        std::span<const float>(frequencies_hz, freq_count),
        sample_rate_hz > 0.0f ? sample_rate_hz : 48000.0f);
    for (size_t i = 0; i < pts.size(); ++i) {
        out_points[i].frequency_hz = pts[i].frequency_hz;
        out_points[i].magnitude_db = pts[i].magnitude_db;
        out_points[i].phase_deg = pts[i].phase_deg;
    }
    return pts.size();
}

int32_t phon_peq_studio_apply_live(phon_peq_studio_t* studio,
                                    phon_gatt_client_t* client,
                                    uint32_t sample_rate_hz,
                                    uint32_t timeout_ms,
                                    uint32_t* out_actual_rate_hz,
                                    uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!studio || !client) { return PHON_ERR_INVALID_ARG; }
    auto res = studio->impl.apply_live_to_phon(client->impl, sample_rate_hz, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out_actual_rate_hz) { *out_actual_rate_hz = *res.value; }
    return PHON_OK;
}

void phon_psychoacoustics_defaults(phon_psychoacoustics_config_t* out) {
    if (!out) { return; }
    fill_c_psychoacoustics(phon::default_psychoacoustics_config(), out);
}

int32_t phon_psychoacoustics_validate(const phon_psychoacoustics_config_t* config) {
    if (!config) { return PHON_ERR_INVALID_ARG; }
    return static_cast<int32_t>(phon::validate_psychoacoustics_config(to_cpp_psychoacoustics(*config)).error.code);
}

void phon_psychoacoustics_apply_bs2b_preset(phon_psychoacoustics_config_t* config, uint8_t preset) {
    if (!config) { return; }
    auto cpp = to_cpp_psychoacoustics(*config);
    phon::apply_bs2b_preset(cpp.spatial, static_cast<phon::Bs2bPreset>(preset));
    fill_c_psychoacoustics(cpp, config);
}

size_t phon_psychoacoustics_synthesize_loudness_bands(
    const phon_psychoacoustics_config_t* config,
    phon_peq_band_t* out_bands,
    size_t max_bands) {
    if (!config) { return 0u; }
    const auto cpp = to_cpp_psychoacoustics(*config);
    const auto bands = phon::synthesize_fletcher_munson_bands(cpp.loudness);
    if (!out_bands || max_bands == 0u) { return bands.size(); }
    const size_t n = std::min(bands.size(), max_bands);
    for (size_t i = 0; i < n; ++i) {
        fill_c_peq_band(bands[i], &out_bands[i]);
    }
    return n;
}

/* ==========================================================================
 * Phon v3: Crash Store 0x35 Decoder & Zero-PII Export Formatter (F3)
 * ========================================================================== */

int32_t phon_decode_crash_dump(const uint8_t* raw_bytes, size_t raw_len,
                                       phon_crash_dump_t* out) {
    if (!out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    if (!raw_bytes || raw_len == 0u) {
        out->present = false;
        return PHON_OK;
    }
    const auto dump = phon::decode_crash_dump(std::span<const uint8_t>(raw_bytes, raw_len));
    fill_c_crash_dump(dump, out);
    return PHON_OK;
}

size_t phon_format_crash_report(const phon_crash_dump_t* dump,
                                        bool include_raw_hex,
                                        char* out_buf,
                                        size_t out_buf_size) {
    if (!dump) {
        if (out_buf && out_buf_size > 0u) { out_buf[0] = '\0'; }
        return 0u;
    }
    phon::PhonCrashDump cpp{};
    cpp.present = dump->present;
    cpp.total_bytes = dump->total_bytes;
    cpp.crc_valid = dump->crc_valid;
    cpp.active_bank_base = dump->active_bank_base;
    cpp.uptime_ms = dump->uptime_ms;
    std::memcpy(cpp.regs.data(), dump->regs, sizeof(dump->regs));
    cpp.reti = dump->reti;
    cpp.rets = dump->rets;
    cpp.psr = dump->psr;
    cpp.last_log.assign(dump->last_log, ::strnlen(dump->last_log, sizeof(dump->last_log)));
    if (dump->present) {
        const size_t raw_n = (dump->total_bytes > 0u && dump->total_bytes <= sizeof(dump->raw_bytes))
            ? dump->total_bytes
            : sizeof(dump->raw_bytes);
        cpp.raw_bytes.assign(dump->raw_bytes, dump->raw_bytes + raw_n);
    }
    const std::string report = phon::format_crash_dump_report(cpp, include_raw_hex);
    if (out_buf && out_buf_size > 0u) {
        copy_cstr(out_buf, out_buf_size, report);
    }
    return report.size();
}

void phon_simulated_set_crash_dump(phon_transport_t* sim_transport,
                                    const uint8_t* raw_bytes,
                                    size_t raw_len) {
    if (!sim_transport || !sim_transport->sim_ptr) { return; }
    if (!raw_bytes || raw_len == 0u) {
        sim_transport->sim_ptr->set_simulated_crash_dump({});
    } else {
        sim_transport->sim_ptr->set_simulated_crash_dump(std::span<const uint8_t>(raw_bytes, raw_len));
    }
}

/* ==========================================================================
 * Phon v3 Wave 2: 0x14 Fast PEQ Delta + Conflated TX, 0x15 Live Psycho,
 *                   0x16 48k Convolver (.wav/.irs), 0x20 Extended Peripherals
 * ========================================================================== */

int32_t phon_gatt_get_peq_studio_state(phon_gatt_client_t* client,
                                          phon_peq_studio_state_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_peq_studio_state(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_peq_studio_state(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_get_peq_studio_bands(phon_gatt_client_t* client,
                                          phon_peq_band_t* out_bands,
                                          size_t max_bands,
                                          size_t* out_count,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (out_count) { *out_count = 0; }
    if (!client || (!out_bands && max_bands > 0) || !out_count) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.get_peq_studio_bands(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    const size_t n = std::min(max_bands, res.value->size());
    for (size_t i = 0; i < n; ++i) {
        fill_c_peq_band((*res.value)[i], &out_bands[i]);
    }
    *out_count = n;
    return PHON_OK;
}

int32_t phon_gatt_apply_peq_studio_delta(phon_gatt_client_t* client,
                                            const phon_peq_delta_request_t* req,
                                            phon_peq_studio_ack_t* out,
                                            uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !req) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.apply_peq_studio_delta(to_cpp_peq_delta(*req), timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peq_studio_ack(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_submit_peq_delta_conflated(phon_gatt_client_t* client,
                                             const phon_peq_delta_request_t* req,
                                             uint32_t timeout_ms) {
    if (!client || !req) { return; }
    client->impl.submit_peq_delta_conflated(to_cpp_peq_delta(*req), timeout_ms);
}

uint64_t phon_gatt_peq_conflated_tx_count(const phon_gatt_client_t* client) {
    return client ? client->impl.peq_conflated_tx_count() : 0u;
}

int32_t phon_gatt_save_peq_studio_to_flash(phon_gatt_client_t* client,
                                              phon_peq_studio_ack_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.save_peq_studio_to_flash(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peq_studio_ack(*res.value, out); }
    return PHON_OK;
}

int32_t phon_gatt_revert_peq_studio(phon_gatt_client_t* client,
                                       phon_peq_studio_ack_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.revert_peq_studio(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peq_studio_ack(*res.value, out); }
    return PHON_OK;
}

int32_t phon_gatt_reset_peq_studio_flat(phon_gatt_client_t* client,
                                           phon_peq_studio_ack_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.reset_peq_studio_flat(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peq_studio_ack(*res.value, out); }
    return PHON_OK;
}

void phon_peq_studio_apply_live_conflated(phon_peq_studio_t* studio,
                                           phon_gatt_client_t* client,
                                           float sample_rate_hz,
                                           uint32_t timeout_ms) {
    if (!studio || !client) { return; }
    studio->impl.apply_live_conflated(client->impl, sample_rate_hz, timeout_ms);
}

int32_t phon_peq_studio_save_to_flash_device(phon_peq_studio_t* studio,
                                              phon_gatt_client_t* client,
                                              phon_peq_studio_ack_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!studio || !client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = studio->impl.save_to_flash_phon(client->impl, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peq_studio_ack(*res.value, out); }
    return PHON_OK;
}

int32_t phon_peq_studio_revert_device(phon_peq_studio_t* studio,
                                       phon_gatt_client_t* client,
                                       phon_peq_studio_ack_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!studio || !client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = studio->impl.revert_on_phon(client->impl, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peq_studio_ack(*res.value, out); }
    return PHON_OK;
}

int32_t phon_peq_studio_reset_flat_device(phon_peq_studio_t* studio,
                                           phon_gatt_client_t* client,
                                           phon_peq_studio_ack_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!studio || !client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = studio->impl.reset_flat_on_phon(client->impl, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peq_studio_ack(*res.value, out); }
    return PHON_OK;
}

int32_t phon_gatt_get_psychoacoustics(phon_gatt_client_t* client,
                                         phon_psychoacoustics_config_t* out,
                                         uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_psychoacoustics_config(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_psychoacoustics(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_psychoacoustics(phon_gatt_client_t* client,
                                         const phon_psychoacoustics_config_t* config,
                                         phon_psychoacoustics_config_t* out,
                                         uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !config) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.set_psychoacoustics_config(to_cpp_psychoacoustics(*config), timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_psychoacoustics(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_set_psychoacoustics_optimistic(phon_gatt_client_t* client,
                                                 const phon_psychoacoustics_config_t* config,
                                                 uint32_t timeout_ms) {
    if (!client || !config) { return; }
    client->impl.set_psychoacoustics_config_optimistic(to_cpp_psychoacoustics(*config), timeout_ms);
}

int32_t phon_convolver_parse_wav(const uint8_t* wav_bytes, size_t wav_len,
                                  uint16_t max_taps, phon_ir_info_t* out_info) {
    if (!wav_bytes || wav_len == 0u || !out_info) { return PHON_ERR_INVALID_ARG; }
    std::memset(out_info, 0, sizeof(*out_info));
    const uint16_t limit = (max_taps == 0u) ? phon::kConvolverMaxTaps : max_taps;
    auto res = phon::parse_impulse_response_wav(
        std::span<const uint8_t>(wav_bytes, wav_len), limit, phon::kConvolverTargetRateHz, true);
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    const auto& ir = *res.value;
    out_info->channels = ir.channels;
    out_info->taps = ir.taps;
    out_info->sample_rate_hz = ir.sample_rate_hz;
    out_info->source_sample_rate_hz = ir.source_sample_rate_hz;
    out_info->source_taps = ir.source_taps;
    out_info->resampled = ir.resampled;
    out_info->truncated = ir.truncated;
    out_info->normalized = ir.normalized;
    out_info->peak_linear = ir.peak_linear;
    out_info->pcm_crc16_xmodem = ir.pcm_crc16_xmodem;
    return PHON_OK;
}

int32_t phon_gatt_get_convolver_status(phon_gatt_client_t* client,
                                          phon_convolver_status_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_convolver_status(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_convolver_status(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_convolver_params(phon_gatt_client_t* client,
                                          bool enabled, uint8_t wet_pct, int8_t gain_db_x10,
                                          phon_convolver_status_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.set_convolver_params(enabled, wet_pct, gain_db_x10, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_convolver_status(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_set_convolver_params_optimistic(phon_gatt_client_t* client,
                                                  bool enabled, uint8_t wet_pct, int8_t gain_db_x10,
                                                  uint32_t timeout_ms) {
    if (!client) { return; }
    client->impl.set_convolver_params_optimistic(enabled, wet_pct, gain_db_x10, timeout_ms);
}

int32_t phon_gatt_upload_convolver_wav(phon_gatt_client_t* client,
                                          const uint8_t* wav_bytes, size_t wav_len,
                                          uint16_t max_taps,
                                          phon_convolver_status_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !wav_bytes || wav_len == 0u) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    const uint16_t limit = (max_taps == 0u) ? phon::kConvolverMaxTaps : max_taps;
    auto res = client->impl.upload_convolver_wav(
        std::span<const uint8_t>(wav_bytes, wav_len), limit, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_convolver_status(*res.value, out); }
    return PHON_OK;
}

int32_t phon_gatt_clear_convolver_ir(phon_gatt_client_t* client,
                                        phon_convolver_status_t* out,
                                        uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.clear_convolver_ir(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_convolver_status(*res.value, out); }
    return PHON_OK;
}

phon_status_t phon_gatt_load_convolver_builtin_preset(phon_gatt_client_t* client,
                                                          uint8_t preset_id,
                                                          uint32_t timeout_ms) {
    if (!client) { return PHON_ERR_INVALID_ARG; }
    auto res = client->impl.load_convolver_builtin_preset(preset_id, timeout_ms);
    if (!res.ok()) { return static_cast<phon_status_t>(res.error.code); }
    return PHON_OK;
}

void phon_peripheral_config_defaults(phon_peripheral_config_t* out) {
    if (!out) { return; }
    phon::PhonPeripheralConfig def{};
    fill_c_peripheral_cfg(def, out);
}

int32_t phon_gatt_get_peripheral_config(phon_gatt_client_t* client,
                                           phon_peripheral_config_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_peripheral_config(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_peripheral_cfg(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_peripheral_config(phon_gatt_client_t* client,
                                           const phon_peripheral_config_t* config,
                                           phon_peripheral_config_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !config) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.set_peripheral_config(to_cpp_peripheral_cfg(*config), timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_peripheral_cfg(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_set_peripheral_config_optimistic(phon_gatt_client_t* client,
                                                   const phon_peripheral_config_t* config,
                                                   uint32_t timeout_ms) {
    if (!client || !config) { return; }
    client->impl.set_peripheral_config_optimistic(to_cpp_peripheral_cfg(*config), timeout_ms);
}

int32_t phon_gatt_get_wave2_snapshot(const phon_gatt_client_t* client,
                                        phon_wave2_snapshot_t* out) {
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    const auto snap = client->impl.snapshot();
    out->has_peq_studio_state = snap.has_peq_studio_state;
    if (snap.has_peq_studio_state) {
        fill_c_peq_studio_state(snap.peq_studio_state, &out->peq_studio_state);
    }
    out->has_psychoacoustics = snap.has_psychoacoustics;
    if (snap.has_psychoacoustics) {
        fill_c_psychoacoustics(snap.psychoacoustics, &out->psychoacoustics);
    }
    out->has_convolver_status = snap.has_convolver_status;
    if (snap.has_convolver_status) {
        fill_c_convolver_status(snap.convolver_status, &out->convolver_status);
    }
    out->has_peripheral_config = snap.has_peripheral_config;
    if (snap.has_peripheral_config) {
        fill_c_peripheral_cfg(snap.peripheral_config, &out->peripheral_config);
    }
    out->state_revision = snap.state_revision;
    out->pending_mutations = snap.pending_mutations;
    out->last_mutation_rolled_back = snap.last_mutation_rolled_back;
    out->last_error_code = static_cast<int32_t>(snap.last_error_code);
    return PHON_OK;
}

/* ==========================================================================
 * Phon v3 Wave 3: 0x25 Multipoint, 0x26 Fast/Swift Pair, 0x27 Find-My (D1-D3)
 * ========================================================================== */

int32_t phon_decode_multipoint_state(const uint8_t* payload, size_t payload_len,
                                             phon_multipoint_state_t* out) {
    if (!out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    if (!payload || payload_len < 4u) { return PHON_ERR_PROTOCOL; }
    auto res = phon::decode_multipoint_state(std::span<const uint8_t>(payload, payload_len));
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_multipoint_state(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_get_multipoint_state(phon_gatt_client_t* client,
                                          phon_multipoint_state_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_multipoint_state(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_multipoint_state(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_multipoint_config(phon_gatt_client_t* client,
                                           bool enabled, uint8_t policy,
                                           phon_multipoint_state_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.set_multipoint_config(
        enabled, static_cast<phon::PhonMultipointPolicy>(policy), timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_multipoint_state(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_set_multipoint_config_optimistic(phon_gatt_client_t* client,
                                                   bool enabled, uint8_t policy,
                                                   uint32_t timeout_ms) {
    if (!client) { return; }
    client->impl.set_multipoint_config_optimistic(
        enabled, static_cast<phon::PhonMultipointPolicy>(policy), timeout_ms);
}

int32_t phon_gatt_switch_multipoint_active(phon_gatt_client_t* client,
                                              uint8_t slot_index,
                                              phon_multipoint_state_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.switch_multipoint_active_host(slot_index, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_multipoint_state(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_switch_multipoint_active_optimistic(phon_gatt_client_t* client,
                                                      uint8_t slot_index,
                                                      uint32_t timeout_ms) {
    if (!client) { return; }
    client->impl.switch_multipoint_active_host_optimistic(slot_index, timeout_ms);
}

int32_t phon_gatt_disconnect_multipoint_host(phon_gatt_client_t* client,
                                                uint8_t slot_index,
                                                phon_multipoint_state_t* out,
                                                uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.disconnect_multipoint_host(slot_index, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_multipoint_state(*res.value, out); }
    return PHON_OK;
}

void phon_pairing_proto_defaults(phon_pairing_proto_config_t* out) {
    if (!out) { return; }
    phon::PhonPairingProtoConfig def{};
    fill_c_pairing_proto(def, out);
}

int32_t phon_gatt_get_pairing_proto_config(phon_gatt_client_t* client,
                                              phon_pairing_proto_config_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_pairing_proto_config(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_pairing_proto(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_pairing_proto_config(phon_gatt_client_t* client,
                                              const phon_pairing_proto_config_t* config,
                                              phon_pairing_proto_config_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !config) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.set_pairing_proto_config(to_cpp_pairing_proto(*config), timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_pairing_proto(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_set_pairing_proto_config_optimistic(phon_gatt_client_t* client,
                                                      const phon_pairing_proto_config_t* config,
                                                      uint32_t timeout_ms) {
    if (!client || !config) { return; }
    client->impl.set_pairing_proto_config_optimistic(to_cpp_pairing_proto(*config), timeout_ms);
}

int32_t phon_gatt_set_fast_pair_key(phon_gatt_client_t* client,
                                       const uint8_t* key_32_or_null_to_clear,
                                       size_t key_len,
                                       phon_pairing_proto_config_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    std::span<const uint8_t> key_span{};
    if (key_32_or_null_to_clear && key_len > 0u) {
        key_span = std::span<const uint8_t>(key_32_or_null_to_clear, key_len);
    }
    auto res = client->impl.set_fast_pair_anti_spoofing_key(key_span, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_pairing_proto(*res.value, out); }
    return PHON_OK;
}

void phon_find_my_beacon_defaults(phon_find_my_beacon_config_t* out) {
    if (!out) { return; }
    phon::PhonFindMyBeaconConfig def{};
    out->apple_haystack_enabled = def.apple_haystack_enabled;
    out->google_fmdn_enabled = def.google_fmdn_enabled;
    out->periodic_wake_enabled = def.periodic_wake_enabled;
    out->wake_interval_s = def.wake_interval_s;
    out->burst_duration_s = def.burst_duration_s;
    out->beacon_tx_power_dbm = def.beacon_tx_power_dbm;
    out->key_rotation_min = def.key_rotation_min;
}

int32_t phon_gatt_get_find_my_state(phon_gatt_client_t* client,
                                       phon_find_my_state_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    auto res = client->impl.get_find_my_state(timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    fill_c_find_my_state(*res.value, out);
    return PHON_OK;
}

int32_t phon_gatt_set_find_my_siren(phon_gatt_client_t* client,
                                       bool active, uint8_t volume_pct, uint8_t timeout_s,
                                       phon_find_my_state_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.set_find_my_siren(active, volume_pct, timeout_s, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_find_my_state(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_set_find_my_siren_optimistic(phon_gatt_client_t* client,
                                               bool active, uint8_t volume_pct, uint8_t timeout_s,
                                               uint32_t timeout_ms) {
    if (!client) { return; }
    client->impl.set_find_my_siren_optimistic(active, volume_pct, timeout_s, timeout_ms);
}

int32_t phon_gatt_set_find_my_beacon_config(phon_gatt_client_t* client,
                                               const phon_find_my_beacon_config_t* config,
                                               phon_find_my_state_t* out,
                                               uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client || !config) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    auto res = client->impl.set_find_my_beacon_config(to_cpp_find_my_beacon(*config), timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_find_my_state(*res.value, out); }
    return PHON_OK;
}

void phon_gatt_set_find_my_beacon_config_optimistic(phon_gatt_client_t* client,
                                                       const phon_find_my_beacon_config_t* config,
                                                       uint32_t timeout_ms) {
    if (!client || !config) { return; }
    client->impl.set_find_my_beacon_config_optimistic(to_cpp_find_my_beacon(*config), timeout_ms);
}

int32_t phon_gatt_set_find_my_beacon_key(phon_gatt_client_t* client,
                                            uint8_t network,
                                            const uint8_t* key_bytes_or_null_to_clear,
                                            size_t key_len,
                                            phon_find_my_state_t* out,
                                            uint32_t timeout_ms, uint8_t* device_status) {
    if (device_status) { *device_status = 0; }
    if (!client) { return PHON_ERR_INVALID_ARG; }
    if (out) { std::memset(out, 0, sizeof(*out)); }
    std::span<const uint8_t> key_span{};
    if (key_bytes_or_null_to_clear && key_len > 0u) {
        key_span = std::span<const uint8_t>(key_bytes_or_null_to_clear, key_len);
    }
    auto res = client->impl.set_find_my_beacon_key(
        static_cast<phon::PhonFindMyNetwork>(network), key_span, timeout_ms);
    if (device_status) { *device_status = res.error.device_status; }
    if (!res.ok()) { return static_cast<int32_t>(res.error.code); }
    if (out) { fill_c_find_my_state(*res.value, out); }
    return PHON_OK;
}

int32_t phon_gatt_get_wave3_snapshot(const phon_gatt_client_t* client,
                                        phon_wave3_snapshot_t* out) {
    if (!client || !out) { return PHON_ERR_INVALID_ARG; }
    std::memset(out, 0, sizeof(*out));
    const auto snap = client->impl.snapshot();
    out->has_multipoint_state = snap.has_multipoint_state;
    if (snap.has_multipoint_state) {
        fill_c_multipoint_state(snap.multipoint_state, &out->multipoint_state);
    }
    out->has_pairing_proto_config = snap.has_pairing_proto_config;
    if (snap.has_pairing_proto_config) {
        fill_c_pairing_proto(snap.pairing_proto_config, &out->pairing_proto_config);
    }
    out->has_find_my_state = snap.has_find_my_state;
    if (snap.has_find_my_state) {
        fill_c_find_my_state(snap.find_my_state, &out->find_my_state);
    }
    out->state_revision = snap.state_revision;
    out->pending_mutations = snap.pending_mutations;
    out->last_mutation_rolled_back = snap.last_mutation_rolled_back;
    out->last_error_code = static_cast<int32_t>(snap.last_error_code);
    return PHON_OK;
}

} // extern "C"
