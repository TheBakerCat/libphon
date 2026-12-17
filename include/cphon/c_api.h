/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#ifndef CPHON_C_API_H
#define CPHON_C_API_H

#include "phon/proto/protocol.h"

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

#ifdef __cplusplus
extern "C" {
#endif

/* ==========================================================================
 * Constants & UUIDs
 * ========================================================================== */

#define PHON_UUID_HAYLOU_RFCOMM      "0000fd3d-0000-1000-8000-00805f9b34fb"
#define PHON_UUID_T021_FALLBACK      "df21fe2c-2515-4fdb-8886-f12c4d67927c"
#define PHON_UUID_JIELI_RCSP_SPP     "00001101-0000-1000-8000-00805f9b34fb"
#define PHON_UUID_JIELI_BLE_SERVICE  "0000ae00-0000-1000-8000-00805f9b34fb"
#define PHON_UUID_JIELI_BLE_WRITE    "0000ae01-0000-1000-8000-00805f9b34fb"
#define PHON_UUID_JIELI_BLE_NOTIFY   "0000ae02-0000-1000-8000-00805f9b34fb"
#define PHON_UUID_LEGACY_BLE_SERVICE "0000c010-0000-1000-8000-00805f9b34fb"
#define PHON_BLE_MFG_ID_HAYLOU     0x534Cu
#define PHON_REDACTED_MAC            "XX:XX:XX:XX:XX:XX"
#define PHON_EQ_BAND_COUNT           10

/* Wire constants (UUIDs, feature flags, events, Smart ANC/Fit flags, codecs, beacon flags)
 * are provided directly by <phon/proto/protocol.h>. */

/* ==========================================================================
 * Opaque Handles
 * ========================================================================== */

typedef struct phon_transport phon_transport_t;
typedef struct phon_openhaylou_client phon_openhaylou_client_t;
typedef struct phon_ota_session phon_ota_session_t;
typedef struct phon_gatt_client phon_gatt_client_t;
typedef struct phon_peq_studio phon_peq_studio_t;

/* ==========================================================================
 * Enums
 * ========================================================================== */

typedef enum phon_error_code {
    PHON_OK = 0,
    PHON_ERR_INVALID_ARG = 1,
    PHON_ERR_NOT_CONNECTED = 2,
    PHON_ERR_TRANSPORT = 3,
    PHON_ERR_TIMEOUT = 4,
    PHON_ERR_PROTOCOL = 5,
    PHON_ERR_DEVICE_REJECTED = 6,
    PHON_ERR_UNSUPPORTED = 7,
    PHON_ERR_UFW_INVALID = 8,
    PHON_ERR_OTA_AUTH = 9,
    PHON_ERR_OTA_PRECONDITION = 10,
    PHON_ERR_OTA_TRANSFER = 11,
    PHON_ERR_OTA_VERIFICATION = 12,
    PHON_ERR_CANCELLED = 13,
    PHON_ERR_PENDING = 14
} phon_error_code_t;

typedef int32_t phon_status_t;

typedef enum phon_channel {
    PHON_CHANNEL_OPENHAYLOU_RFCOMM = 0,
    PHON_CHANNEL_RCSP_SPP = 1,
    PHON_CHANNEL_RCSP_BLE = 2,
    PHON_CHANNEL_PHON_GATT = 3,
    PHON_CHANNEL_PHON_OTA = 4
} phon_channel_t;

typedef enum phon_firmware_flavor {
    PHON_FLAVOR_OPENHAYLOU = 0,
    PHON_FLAVOR_PHON = 1
} phon_firmware_flavor_t;

typedef enum phon_model_id {
    PHON_MODEL_S35 = 0,
    PHON_MODEL_S35_JL = 1,
    PHON_MODEL_X1_2023 = 2,
    PHON_MODEL_W1_ANC = 3,
    PHON_MODEL_PURFREE_LITE = 4,
    PHON_MODEL_S30 = 5,
    PHON_MODEL_X1_PLUS = 6,
    PHON_MODEL_X1_PLUS_JL = 7,
    PHON_MODEL_MORI_PRO = 8,
    PHON_MODEL_MORI_PRO_PLUS = 9,
    PHON_MODEL_MORI_PLUS = 10,
    PHON_MODEL_FLOWBUDS_N55 = 11,
    PHON_MODEL_FLOWBUDS_N50 = 12,
    PHON_MODEL_FLOWBUDS_N10 = 13,
    PHON_MODEL_FLOWBUDS_N70 = 14,
    PHON_MODEL_EARHOOK_1 = 15,
    PHON_MODEL_AIRFREE = 16,
    PHON_MODEL_X1_ACE = 17,
    PHON_MODEL_S40 = 18,
    PHON_MODEL_FLOWLOOP_S33 = 19,
    PHON_MODEL_FLOWBUDS_10 = 20,
    PHON_MODEL_FLOWCLIP_C50 = 21,
    PHON_MODEL_T19 = 22,
    PHON_MODEL_T16 = 23,
    PHON_MODEL_T17 = 24,
    PHON_MODEL_GT1_XR = 25,
    PHON_MODEL_MORIPODS_ANC = 100,
    PHON_MODEL_GT1_2023 = 101,
    PHON_MODEL_GT7_NEO = 102,
    PHON_MODEL_S30_PRO = 103,
    PHON_MODEL_W1 = 104,
    PHON_MODEL_X1_PRO = 105,
    PHON_MODEL_X1_NEO = 106,
    PHON_MODEL_GT1_2022 = 107,
    PHON_MODEL_GT7 = 108,
    PHON_MODEL_PURFREE_BC01 = 109,
    PHON_MODEL_PURFREE_BUDS_OW01 = 110,
    PHON_MODEL_GENERIC = 0x0100,
    PHON_MODEL_UNKNOWN = 0xFFFF
} phon_model_id_t;

typedef enum phon_form_factor {
    PHON_FORM_OVER_EAR = 0,
    PHON_FORM_TWS_IN_EAR = 1,
    PHON_FORM_OPEN_EAR_BONE = 2,
    PHON_FORM_OPEN_EAR_CLIP = 3
} phon_form_factor_t;

typedef enum phon_openhaylou_anc_mode {
    PHON_OH_ANC_OFF = 0x00,
    PHON_OH_ANC_ON = 0x01,
    PHON_OH_ANC_TRANSPARENCY = 0x02,
    PHON_OH_ANC_WIND_RESISTANT = 0x03,
    PHON_OH_ANC_ADAPTIVE = 0x04
} phon_openhaylou_anc_mode_t;

typedef enum phon_openhaylou_anc_depth {
    PHON_OH_ANC_DEPTH_HIGH = 0x00,   /* Visible level 3 */
    PHON_OH_ANC_DEPTH_MEDIUM = 0x01, /* Visible level 2 */
    PHON_OH_ANC_DEPTH_LOW = 0x02     /* Visible level 1 */
} phon_openhaylou_anc_depth_t;

typedef enum phon_eq_preset {
    PHON_EQ_DEFAULT = 0x00,
    PHON_EQ_VOCAL = 0x01,
    PHON_EQ_ROCK = 0x02,
    PHON_EQ_CLASSICAL = 0x03,
    PHON_EQ_POP = 0x04,
    PHON_EQ_BASS = 0x05,
    PHON_EQ_SUBWOOFER = 0x06,
    PHON_EQ_SOFT = 0x07,
    PHON_EQ_OUTDOOR = 0x08,
    PHON_EQ_CUSTOM = 0xF0
} phon_eq_preset_t;

typedef enum phon_sound_market_preset {
    PHON_MARKET_NONE = 0,
    PHON_MARKET_MODE_6 = 6, /* N=219 */
    PHON_MARKET_MODE_7 = 7, /* N=242 */
    PHON_MARKET_MODE_8 = 8, /* N=279 */
    PHON_MARKET_MODE_9 = 9  /* N=174 */
} phon_sound_market_preset_t;

typedef enum phon_spatial_mode {
    PHON_SPATIAL_DYNAMIC = 0x00,
    PHON_SPATIAL_STATIC = 0x01,
    PHON_SPATIAL_OFF = 0x02
} phon_spatial_mode_t;

typedef enum phon_spatial_scene {
    PHON_SCENE_MUSIC = 0x00,
    PHON_SCENE_CINEMA = 0x01,
    PHON_SCENE_GAME = 0x02
} phon_spatial_scene_t;

typedef enum phon_gesture_trigger {
    PHON_OH_GESTURE_SINGLE_TAP = 0,
    PHON_OH_GESTURE_DOUBLE_TAP = 1,
    PHON_OH_GESTURE_TRIPLE_TAP = 2,
    PHON_OH_GESTURE_LONG_PRESS = 3
} phon_gesture_trigger_t;

typedef enum phon_gesture_action {
    PHON_ACTION_VOICE_ASSISTANT = 0x00,
    PHON_ACTION_PLAY_PAUSE = 0x01,
    PHON_ACTION_PREV_TRACK = 0x02,
    PHON_ACTION_NEXT_TRACK = 0x03,
    PHON_ACTION_VOL_UP = 0x04,
    PHON_ACTION_VOL_DOWN = 0x05,
    PHON_ACTION_CYCLE_ANC = 0x06,
    PHON_ACTION_TOGGLE_GAME_MODE = 0x07,
    PHON_ACTION_NONE = 0xFF
} phon_gesture_action_t;

typedef enum phon_rcsp_ota_phase {
    PHON_RCSP_OTA_IDLE = 0,
    PHON_RCSP_OTA_VALIDATING_UFW = 1,
    PHON_RCSP_OTA_PRIMING_SPP_SLOT = 2,
    PHON_RCSP_OTA_AUTHENTICATING = 3,
    PHON_RCSP_OTA_QUERYING_TARGET_INFO = 4,
    PHON_RCSP_OTA_READING_FILE_OFFSET = 5,
    PHON_RCSP_OTA_INQUIRING_CAN_UPDATE = 6,
    PHON_RCSP_OTA_ENTERING_UPDATE_MODE = 7,
    PHON_RCSP_OTA_TRANSFERRING_BLOCKS = 8,
    PHON_RCSP_OTA_VERIFYING_ON_DEVICE = 9,
    PHON_RCSP_OTA_REBOOTING = 10,
    PHON_RCSP_OTA_SUCCEEDED = 11,
    PHON_RCSP_OTA_FAILED = 12,
    PHON_RCSP_OTA_CANCELLED = 13
} phon_rcsp_ota_phase_t;

/* ==========================================================================
 * Plain Value Structs (ABI-stable)
 * ========================================================================== */

typedef struct phon_device_capabilities {
    bool supports_single_battery;
    bool supports_tws_battery;
    bool supports_anc;
    bool supports_transparency;
    bool supports_adaptive_anc;
    bool supports_anc_depth;
    bool supports_wind_noise_reduction;
    bool supports_eq_presets;
    bool supports_custom_eq_10band;
    bool supports_sound_market;
    bool supports_ldac;
    bool supports_spatial_audio;
    bool supports_game_mode;
    bool supports_multipoint;
    bool supports_bluetooth_rename;
    bool supports_find_device;
    bool supports_factory_reset;
    bool supports_touch_gestures;
    bool supports_touch_sleep_mode;
    bool supports_wear_detection;
    bool supports_auto_off_timer;
    bool supports_jieli_ufw_ota;
    uint8_t eq_band_count;
} phon_device_capabilities_t;

typedef struct phon_device_profile {
    uint16_t model_id;
    uint16_t pid;
    uint16_t ble_pid;
    uint8_t group_type;  /* 0 = Headset, 1 = TWS, 2 = OpenBack */
    uint8_t form_factor; /* phon_form_factor_t */
    bool in_release_catalog;
    char enum_name[32];
    char display_name[64];
    char project_name[32];
    char primary_rfcomm_uuid[40];
    char fallback_rfcomm_uuid[40];
    char ble_service_uuid[40];
    phon_device_capabilities_t capabilities;
    uint8_t supported_eq_preset_count;
    uint8_t supported_eq_presets[16]; /* phon_eq_preset_t wire values */
} phon_device_profile_t;

typedef struct phon_eq_config {
    char name[64];
    int8_t preamp_offset_db;
    uint16_t frequencies_hz[PHON_EQ_BAND_COUNT];
    float gains_db[PHON_EQ_BAND_COUNT];
    float q_factors[PHON_EQ_BAND_COUNT];
} phon_eq_config_t;

typedef struct phon_peer_info {
    char redacted_address[24];
    char name[64];
} phon_peer_info_t;

typedef struct phon_gesture_mapping {
    bool right_side;
    uint8_t trigger; /* phon_gesture_trigger_t */
    uint8_t action;  /* phon_gesture_action_t */
} phon_gesture_mapping_t;

/* Phon wire values are independent of the stock ANC and audio enums. */
typedef struct phon_device_state {
    uint8_t firmware_version[3];
    uint8_t active_bank;
    uint8_t battery_percent;
    uint16_t battery_mv;
    uint8_t charging_flags;
    uint8_t audio_mode;
    uint8_t codec;
    uint32_t sample_rate_hz;
    uint8_t anc_mode;
    uint8_t anc_depth;
    bool wind_noise_cancel;
    uint8_t sleep_tier;
    uint8_t imu_status;
    uint8_t auracast_state;
    uint32_t broadcast_id;
} phon_device_state_t;

typedef struct phon_event {
    uint8_t sequence;
    uint8_t id;
    uint16_t payload_len;
    uint8_t payload[502];
} phon_event_t;

typedef struct phon_response {
    uint16_t payload_len;
    uint8_t payload[502];
} phon_response_t;

typedef struct phon_peq_band {
    uint8_t index;
    uint8_t channel_mask; /* left = 1, right = 2, both = 3 */
    bool enabled;
    uint8_t type; /* PEAKING, LOW_SHELF, HIGH_SHELF, LPF, HPF, NOTCH, BPF, ALLPASS */
    float frequency_hz;
    float q;
    float gain_db;
    uint8_t layer; /* 0 = unspecified/base, 1 = user, 2 = autoeq, 3 = emulation */
} phon_peq_band_t;

typedef struct phon_beacon_info {
    uint8_t beacon_version;
    uint16_t model_id;
    uint8_t proto_version;
    uint8_t beacon_flags;
    int16_t battery_percent; /* -1 = unknown, 0..100 */
    uint16_t feature_hint_lo16;
    uint8_t reserved;
    bool has_service_uuid;
    bool has_manufacturer_beacon;
    uint8_t firmware_flavor; /* phon_firmware_flavor_t */
} phon_beacon_info_t;

typedef struct phon_capabilities {
    uint16_t model_id;
    uint8_t hw_rev;
    uint8_t max_peq_bands;
    uint8_t factory_peq_bands;
    uint8_t anc_depth_levels;
    uint8_t supported_codecs_mask;
    uint8_t reserved;
    uint64_t feature_flags;
    bool synthesized_fallback;
} phon_capabilities_t;

typedef struct phon_cue_config {
    bool enabled;
    uint8_t volume_percent;
    uint32_t enabled_mask;
} phon_cue_config_t;

typedef struct phon_auracast_status {
    uint8_t state;
    uint32_t broadcast_id;
} phon_auracast_status_t;

typedef struct phon_auracast_source {
    uint32_t broadcast_id;
    int8_t rssi_dbm;
    bool encrypted;
    char broadcast_name[28];
} phon_auracast_source_t;

typedef struct phon_sleep_gesture_config {
    uint16_t idle_to_standby_sec;
    uint16_t layflat_to_deep_sec;
    uint8_t wom_threshold_mg;
    uint8_t gestures_mask;
} phon_sleep_gesture_config_t;

/* Smart ANC & Fit Calibration enums (phon_quiet_room_mode_t, phon_wind_mode_t,
 * phon_hood_mode_t, phon_trans_profile_t, phon_fit_action_t, phon_fit_state_t)
 * are provided by <phon/proto/smart_anc_wire.h>. */

typedef struct phon_smart_anc_config {
    uint8_t quiet_room_mode;
    uint16_t manual_ff_q14;
    uint16_t manual_fb_q14;
    uint8_t quiet_min_fb_pct;
    uint8_t wind_mode;
    uint8_t wind_sens;
    uint8_t hood_mode;
    uint8_t hood_sens;
    bool anti_shock_en;
    uint8_t anti_shock_sens;
    bool hum_en;
    uint16_t hum_interval_ms;
    uint8_t hum_max_boost_db_x10;
    uint8_t hum_q_x10;
    uint8_t trans_profile;
    uint16_t trans_gain_q14;
    bool speak_to_chat_en;
    uint8_t speak_sens;
    uint8_t speak_hold_s;
    uint8_t speak_duck_pct;
} phon_smart_anc_config_t;

typedef struct phon_smart_anc_telemetry {
    uint16_t eff_ff_q14;
    uint16_t eff_fb_q14;
    int8_t ambient_lf_db;
    int8_t ambient_hf_db;
    uint8_t wind_level_pct;
    uint8_t hood_level_pct;
    uint16_t hum_freq_hz;
    uint8_t hum_prominence_db_x10;
    uint8_t state_flags;
    uint8_t seal_score_l_pct;
    uint8_t seal_score_r_pct;
    int16_t leak_l_db_x10;
    int16_t leak_r_db_x10;
    uint8_t fit_comp_l_db_x10;
    uint8_t fit_comp_r_db_x10;
    uint32_t dma_frames;
} phon_smart_anc_telemetry_t;

typedef struct phon_fit_calib_command {
    uint8_t action;
    bool comp_enabled;
    uint8_t max_boost_db_x10;
    uint8_t reserved;
} phon_fit_calib_command_t;

typedef struct phon_fit_calib_result {
    uint8_t fit_state;
    uint8_t flags;
    uint8_t max_boost_db_x10;
    uint8_t seal_score_l_pct;
    uint8_t seal_score_r_pct;
    uint8_t reserved;
    int16_t leak_l_db_x10;
    int16_t leak_r_db_x10;
    uint8_t applied_comp_l_db_x10;
    uint8_t applied_comp_r_db_x10;
} phon_fit_calib_result_t;

typedef struct phon_ota_info {
    bool valid;
    uint32_t image_size;
    uint16_t encrypted_crc16;
    uint16_t plaintext_crc16;
    uint16_t chip_key;
    uint8_t sha256[32];
    uint8_t ecdsa_signature[64];
    bool has_signature;
    char summary[160];
} phon_ota_info_t;

typedef struct phon_ota_limits {
    uint16_t window_bytes;
    uint16_t max_chunk_bytes;
} phon_ota_limits_t;

typedef struct phon_ota_progress {
    uint8_t phase;
    uint32_t bytes_transferred;
    uint32_t total_bytes;
    float percent;
    char message[160];
} phon_ota_progress_t;

typedef struct phon_ota_options {
    uint16_t max_att_write_limit;
    uint32_t pacing_ms;
    uint32_t pending_poll_ms;
    uint32_t job_timeout_ms;
    uint32_t command_timeout_ms;
    uint32_t cached_read_fallback_ms;
    bool prefer_ota_stream_channel;
    bool verify_image;
    bool include_signature;
} phon_ota_options_t;

typedef struct phon_crash_dump {
    bool present;
    uint16_t total_bytes;
    bool crc_valid;
    uint32_t active_bank_base;
    uint32_t uptime_ms;
    uint32_t regs[16];
    uint32_t reti;
    uint32_t rets;
    uint32_t psr;
    char last_log[40];
    uint8_t raw_bytes[128];
} phon_crash_dump_t;

typedef struct phon_build_info {
    uint8_t major;
    uint8_t minor;
    uint8_t patch;
    bool is_release;
    bool is_dirty;
    uint8_t active_bank;
    bool bank1_valid;
    bool bank2_valid;
    uint16_t bank1_seq;
    uint16_t bank2_seq;
    char version_string[33];
    char model_name[33];
} phon_build_info_t;

typedef struct phon_crash_slot {
    uint8_t slot_index;
    uint8_t bank;
    uint32_t uptime_ms;
    uint32_t reti;
    uint32_t rets;
    uint32_t psr;
    uint32_t sp;
    uint16_t crc16;
    bool crc_valid;
    char reason[32];
    char log_tail[40];
    char formatted[768];
} phon_crash_slot_t;

typedef struct phon_openhaylou_state {
    bool connected;
    uint16_t pid;
    char bluetooth_name[64];
    char hardware_version[32];
    char firmware_version[32];
    uint8_t comm_protocol_version;

    /* Battery: -1 means unavailable */
    int16_t single_battery_pct;
    int16_t left_battery_pct;
    int16_t right_battery_pct;
    int16_t case_battery_pct;
    bool left_charging;
    bool right_charging;
    bool case_charging;

    uint8_t anc_mode;  /* phon_openhaylou_anc_mode_t */
    uint8_t anc_depth; /* phon_openhaylou_anc_depth_t */
    bool wind_noise_reduction;

    uint8_t eq_preset;           /* phon_eq_preset_t */
    uint8_t sound_market_preset; /* phon_sound_market_preset_t */
    phon_eq_config_t custom_eq;

    bool ldac_enabled;
    bool game_mode_enabled;
    uint8_t spatial_mode;  /* phon_spatial_mode_t */
    uint8_t spatial_scene; /* phon_spatial_scene_t */

    bool multipoint_enabled;
    uint8_t connected_peer_count;
    phon_peer_info_t connected_peers[2];

    bool wear_detection_enabled;
    bool wearing_active;
    uint16_t auto_off_minutes;
    bool find_my_ringing;
    bool ldac_reboot_pending;

    uint8_t gesture_count;
    phon_gesture_mapping_t gestures[8];
    bool touch_sleep_mode_enabled;

    uint8_t connection_state;
    uint64_t state_revision;
    uint32_t pending_optimistic_ops;
    bool last_optimistic_rolled_back;
    uint32_t reconnect_attempt;
} phon_openhaylou_state_t;

typedef struct phon_ufw_report {
    bool valid;
    size_t file_size;
    char sha256[65];
    char md5[33];
    char chip_name[32];
    uint16_t ufw_version;
    uint16_t derived_chip_key;
    uint16_t entry_count;
    bool has_jlufw_trailer;
    bool preserves_ancif;
    bool flash_banks_identical;
    bool h1000_valid;
    uint16_t h1000_header_crc16;
    uint16_t h1000_plaintext_crc16;
    uint16_t h1000_ciphertext_crc16;
    uint32_t h1000_bank_length;
    char summary[256];
} phon_ufw_report_t;

typedef struct phon_rcsp_ota_progress {
    uint8_t phase; /* phon_rcsp_ota_phase_t */
    uint32_t bytes_transferred;
    uint32_t total_bytes;
    float percent;
    uint8_t last_e6_result;
    char message[192];
} phon_rcsp_ota_progress_t;

/* ==========================================================================
 * Callback Typedefs
 * ========================================================================== */

typedef int32_t (*phon_transport_connect_fn)(
    void* user_data,
    uint8_t channel,
    const char* device_address,
    const char* service_uuid);

typedef void (*phon_transport_disconnect_fn)(
    void* user_data,
    uint8_t channel);

typedef bool (*phon_transport_is_connected_fn)(
    void* user_data,
    uint8_t channel);

typedef int32_t (*phon_transport_prime_spp_fn)(
    void* user_data,
    const char* device_address);

typedef int32_t (*phon_transport_write_fn)(
    void* user_data,
    uint8_t channel,
    const uint8_t* data,
    size_t len);

typedef struct phon_transport_callbacks {
    void* user_data;
    phon_transport_connect_fn connect;
    phon_transport_disconnect_fn disconnect;
    phon_transport_is_connected_fn is_connected;
    phon_transport_prime_spp_fn prime_spp;
    phon_transport_write_fn write;
} phon_transport_callbacks_t;

typedef void (*phon_openhaylou_state_callback_fn)(const phon_openhaylou_state_t* state, void* user_data);
typedef void (*phon_rcsp_ota_progress_callback_fn)(const phon_rcsp_ota_progress_t* progress, void* user_data);
typedef void (*phon_ota_progress_fn)(const phon_ota_progress_t* progress, void* user_data);
typedef void (*phon_cached_read_fn)(void* user_data);

/* ==========================================================================
 * Version, Error & Registry Functions
 * ========================================================================== */

const char* phon_version_string(void);
const char* phon_error_string(int32_t error_code);
const char* phon_model_ota_board_slug(phon_model_id_t model);
const char* phon_model_ota_board_slug_for_name(const char* model_name);
void phon_eq_band_frequencies(uint16_t out_hz[PHON_EQ_BAND_COUNT]);
void phon_s40_band_frequencies(uint16_t out_hz[PHON_EQ_BAND_COUNT]);
void phon_eq_config_init_neutral(phon_eq_config_t* out_cfg);
void phon_eq_config_init_s40_neutral(phon_eq_config_t* out_cfg);

size_t phon_registry_count(void);
int32_t phon_registry_get_at(size_t index, phon_device_profile_t* out_profile);
int32_t phon_registry_find_by_model(uint16_t model_id, phon_device_profile_t* out_profile);
int32_t phon_registry_find_by_pid(uint16_t pid, phon_device_profile_t* out_profile);
int32_t phon_registry_identify(int32_t optional_pid, const char* advertised_name, phon_device_profile_t* out_profile);
int32_t phon_parse_ble_advertisement(
    const uint8_t* manufacturer_payload,
    size_t payload_len,
    const char* local_name,
    uint16_t* out_matched_model_id,
    uint8_t* out_pid);
bool phon_is_service_uuid(const char* uuid);
int32_t phon_parse_advertisement(
    const uint8_t* manufacturer_0x464f_payload,
    size_t payload_len,
    bool has_phon_service_uuid,
    const char* local_name,
    phon_beacon_info_t* out_info);

/* ==========================================================================
 * Transport Lifecycle & Simulation
 * ========================================================================== */

phon_transport_t* phon_transport_create_simulated_phon(void);
phon_transport_t* phon_transport_create_simulated_s40(void);
/* Creates a simulated Haylou device by PID (e.g. 0x22 S40, 0x25 Flowbuds N55, 0x12 W1 ANC, 0x13 PurFree Lite) */
phon_transport_t* phon_transport_create_simulated_model(uint16_t pid);
/* Creates a simulated Haylou device by phon_model_id_t enum value */
phon_transport_t* phon_transport_create_simulated_by_model_id(uint16_t model_id);
phon_transport_t* phon_transport_create_platform_rfcomm(void);
phon_transport_t* phon_transport_create_callbacks(const char* name, phon_transport_callbacks_t callbacks);
void phon_transport_destroy(phon_transport_t* transport);

/* The transport callback for channel 3 must subscribe to command notifications
 * during connect and deliver complete characteristic values. Calls that wait
 * for responses must run off the BLE notification delivery thread. */
phon_gatt_client_t* phon_gatt_client_create(phon_transport_t* transport);
void phon_gatt_client_destroy(phon_gatt_client_t* client);
int32_t phon_gatt_connect(phon_gatt_client_t* client, const char* address);
void phon_gatt_disconnect(phon_gatt_client_t* client);
bool phon_gatt_is_connected(const phon_gatt_client_t* client);
int32_t phon_gatt_get_state(phon_gatt_client_t* client, phon_device_state_t* out,
                               uint32_t timeout_ms, uint8_t* device_status);
void phon_default_capabilities(uint16_t model_id, phon_capabilities_t* out);
int32_t phon_gatt_get_capabilities(phon_gatt_client_t* client, uint16_t fallback_model_id,
                                      bool force_refresh, uint32_t timeout_ms,
                                      phon_capabilities_t* out, uint8_t* device_status);
bool phon_gatt_get_cached_capabilities(const phon_gatt_client_t* client, const char* address,
                                          phon_capabilities_t* out);
void phon_gatt_clear_cached_capabilities(phon_gatt_client_t* client);
int32_t phon_gatt_get_device_name(phon_gatt_client_t* client,
                                  char* out_name, size_t out_cap,
                                  uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_device_name(phon_gatt_client_t* client,
                                  const char* utf8_name,
                                  char* out_name, size_t out_cap,
                                  uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_get_build_info(phon_gatt_client_t* client,
                                 phon_build_info_t* out,
                                 uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_cached_read_callback(phon_gatt_client_t* client,
                                           phon_cached_read_fn cb,
                                           void* user_data,
                                           uint32_t delay_ms);
int32_t phon_gatt_set_anc(phon_gatt_client_t* client, uint8_t mode, uint8_t depth, bool wind,
                             uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_audio_mode(phon_gatt_client_t* client, uint8_t mode,
                                    uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_auracast_stop(phon_gatt_client_t* client, uint32_t timeout_ms,
                                   phon_auracast_status_t* out, uint8_t* device_status);
int32_t phon_gatt_auracast_scan_start(phon_gatt_client_t* client, uint32_t timeout_ms,
                                         phon_auracast_status_t* out, uint8_t* device_status);
int32_t phon_gatt_auracast_scan_stop(phon_gatt_client_t* client, uint32_t timeout_ms,
                                        phon_auracast_status_t* out, uint8_t* device_status);
int32_t phon_gatt_auracast_join(phon_gatt_client_t* client, uint32_t broadcast_id,
                                   const uint8_t* broadcast_code_16, bool encrypted,
                                   uint32_t timeout_ms, phon_auracast_status_t* out,
                                   uint8_t* device_status);
int32_t phon_gatt_auracast_get_sources(phon_gatt_client_t* client,
                                          phon_auracast_source_t* out_sources,
                                          size_t max_sources, size_t* out_count,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_get_cue_config(phon_gatt_client_t* client, phon_cue_config_t* out,
                                    uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_cue_config(phon_gatt_client_t* client, const phon_cue_config_t* config,
                                    phon_cue_config_t* out, uint32_t timeout_ms,
                                    uint8_t* device_status);
int32_t phon_gatt_set_peq_preamp(phon_gatt_client_t* client, float left_db, float right_db,
                                    uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_peq_bands(phon_gatt_client_t* client, const phon_peq_band_t* bands,
                                   size_t count, uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_commit_peq(phon_gatt_client_t* client, uint32_t requested_rate_hz,
                                uint32_t timeout_ms, uint32_t* actual_rate_hz, uint8_t* device_status);
int32_t phon_gatt_set_factory_compensation(phon_gatt_client_t* client, bool enabled,
                                              uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_sleep_and_gesture_config(phon_gatt_client_t* client,
                                                  const phon_sleep_gesture_config_t* config,
                                                  uint32_t timeout_ms, uint8_t* device_status);
void phon_smart_anc_config_defaults(phon_smart_anc_config_t* out);
int32_t phon_gatt_get_smart_anc_config(phon_gatt_client_t* client,
                                          phon_smart_anc_config_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_smart_anc_config(phon_gatt_client_t* client,
                                          const phon_smart_anc_config_t* config,
                                          phon_smart_anc_config_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_get_smart_anc_telemetry(phon_gatt_client_t* client,
                                             phon_smart_anc_telemetry_t* out,
                                             uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_decode_smart_anc_telemetry(const uint8_t* payload, size_t payload_len,
                                                phon_smart_anc_telemetry_t* out);
int32_t phon_gatt_run_fit_calibration(phon_gatt_client_t* client,
                                         const phon_fit_calib_command_t* cmd,
                                         phon_fit_calib_result_t* out,
                                         uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_ota_verify_bytes(const uint8_t* data, size_t len, phon_ota_info_t* out_info);
void phon_ota_options_init(phon_ota_options_t* out);
int32_t phon_gatt_ota_begin(phon_gatt_client_t* client, const uint8_t* phonota_bytes, size_t phonota_len,
                               bool include_signature, uint32_t command_timeout_ms, uint32_t job_timeout_ms,
                               uint32_t pending_poll_ms, phon_ota_limits_t* out_limits,
                               uint8_t* device_status);
int32_t phon_gatt_ota_data(phon_gatt_client_t* client, uint32_t offset,
                              const uint8_t* chunk, size_t chunk_len, uint32_t timeout_ms,
                              uint32_t* out_next_offset, uint8_t* device_status);
int32_t phon_gatt_ota_finalize(phon_gatt_client_t* client, uint32_t command_timeout_ms,
                                  uint32_t job_timeout_ms, uint32_t pending_poll_ms,
                                  uint32_t* out_finalized_bytes, uint8_t* device_status);
int32_t phon_gatt_ota_rollback(phon_gatt_client_t* client, uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_reboot_maskrom_dfu(phon_gatt_client_t* client, uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_switch_bank(phon_gatt_client_t* client, uint8_t target_bank,
                              uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_read_device_logs(phon_gatt_client_t* client,
                                   char* out_buf, size_t out_cap, size_t* out_len,
                                   uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_read_crash_dump(phon_gatt_client_t* client, phon_crash_dump_t* out,
                                     uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_read_all_crash_dumps(phon_gatt_client_t* client,
                                      phon_crash_slot_t* out_slots,
                                      size_t max_slots, size_t* out_count,
                                      uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_run_ota(phon_gatt_client_t* client, const uint8_t* phonota_bytes, size_t phonota_len,
                             const phon_ota_options_t* options,
                             phon_ota_progress_fn progress_cb, void* user_data,
                             uint32_t* out_finalized_bytes, uint8_t* device_status);
void phon_gatt_cancel_ota(phon_gatt_client_t* client);
/* The response status is returned separately. The payload excludes that byte. */
int32_t phon_gatt_command(phon_gatt_client_t* client, uint8_t opcode,
                             const uint8_t* payload, size_t payload_len,
                             uint32_t timeout_ms, phon_response_t* out,
                             uint8_t* device_status);
/* Events are bounded to 64. The oldest is discarded on overflow. */
bool phon_gatt_pop_event(phon_gatt_client_t* client, phon_event_t* out);

/* Push inbound bytes / connection state from JNI / Swift CoreBluetooth / ExternalAccessory */
void phon_transport_deliver_rx(phon_transport_t* transport, uint8_t channel, const uint8_t* data, size_t len);
void phon_transport_deliver_state(phon_transport_t* transport, uint8_t channel, bool connected, const char* reason);

/* Simulated hardware triggers for live interactive testing */
void phon_simulated_press_anc_button(phon_transport_t* sim_transport);
void phon_simulated_s40_press_anc_button(phon_transport_t* sim_transport);
void phon_simulated_set_batteries(
    phon_transport_t* sim_transport,
    uint8_t single_pct,
    uint8_t left_pct,
    uint8_t right_pct,
    uint8_t case_pct);
void phon_simulated_s40_set_batteries(
    phon_transport_t* sim_transport,
    uint8_t single_pct,
    uint8_t left_pct,
    uint8_t right_pct,
    uint8_t case_pct);
void phon_simulated_set_wearing(phon_transport_t* sim_transport, bool wearing);

/* ==========================================================================
 * Client Session & S40 / Multi-Model Controls
 * ========================================================================== */

phon_openhaylou_client_t* phon_openhaylou_client_create(phon_transport_t* optional_transport);
void phon_openhaylou_client_destroy(phon_openhaylou_client_t* client);
const char* phon_openhaylou_client_last_error(const phon_openhaylou_client_t* client);

void phon_openhaylou_client_set_state_callback(phon_openhaylou_client_t* client, phon_openhaylou_state_callback_fn callback, void* user_data);

int32_t phon_openhaylou_client_connect(
    phon_openhaylou_client_t* client,
    const char* device_address,
    uint16_t model_hint,
    bool auto_sync);

int32_t phon_openhaylou_client_connect_simulated_phon(phon_openhaylou_client_t* client, bool auto_sync);
int32_t phon_openhaylou_client_connect_simulated_s40(phon_openhaylou_client_t* client, bool auto_sync);
int32_t phon_openhaylou_client_connect_simulated_model(phon_openhaylou_client_t* client, uint16_t model_id, bool auto_sync);
int32_t phon_openhaylou_client_connect_simulated_pid(phon_openhaylou_client_t* client, uint16_t pid, bool auto_sync);
void phon_openhaylou_client_disconnect(phon_openhaylou_client_t* client);
void phon_openhaylou_client_set_adapter_available(phon_openhaylou_client_t* client, bool available);
bool phon_openhaylou_client_is_adapter_available(const phon_openhaylou_client_t* client);
bool phon_openhaylou_client_is_connected(const phon_openhaylou_client_t* client);

int32_t phon_openhaylou_client_get_state(const phon_openhaylou_client_t* client, phon_openhaylou_state_t* out_state);
int32_t phon_openhaylou_client_get_profile(const phon_openhaylou_client_t* client, phon_device_profile_t* out_profile);
int32_t phon_openhaylou_client_sync_full_state(phon_openhaylou_client_t* client, phon_openhaylou_state_t* out_state);

int32_t phon_openhaylou_client_refresh_battery(phon_openhaylou_client_t* client);
int32_t phon_openhaylou_client_set_bluetooth_name(phon_openhaylou_client_t* client, const char* utf8_name);
int32_t phon_openhaylou_client_find_device(phon_openhaylou_client_t* client, bool ring);
int32_t phon_openhaylou_client_set_auto_off_timer(phon_openhaylou_client_t* client, uint16_t minutes);
int32_t phon_openhaylou_client_set_wear_detection(phon_openhaylou_client_t* client, bool enabled);
int32_t phon_openhaylou_client_factory_reset(phon_openhaylou_client_t* client);

int32_t phon_openhaylou_client_set_anc_mode(phon_openhaylou_client_t* client, uint8_t anc_mode);
int32_t phon_openhaylou_client_set_anc_depth(phon_openhaylou_client_t* client, uint8_t anc_depth);
int32_t phon_openhaylou_client_set_wind_noise_reduction(phon_openhaylou_client_t* client, bool enabled);

int32_t phon_openhaylou_client_set_eq_preset(phon_openhaylou_client_t* client, uint8_t eq_preset);
int32_t phon_openhaylou_client_set_custom_eq(phon_openhaylou_client_t* client, const phon_eq_config_t* eq_config);
int32_t phon_openhaylou_client_set_sound_market_preset(phon_openhaylou_client_t* client, uint8_t market_preset);

int32_t phon_openhaylou_client_set_ldac(phon_openhaylou_client_t* client, bool enabled);
int32_t phon_openhaylou_client_set_spatial_audio(phon_openhaylou_client_t* client, uint8_t spatial_mode, uint8_t spatial_scene);
int32_t phon_openhaylou_client_set_game_mode(phon_openhaylou_client_t* client, bool enabled);
int32_t phon_openhaylou_client_set_multipoint(phon_openhaylou_client_t* client, bool enabled);
int32_t phon_openhaylou_client_refresh_connected_peers(phon_openhaylou_client_t* client);
int32_t phon_openhaylou_client_set_touch_gesture(phon_openhaylou_client_t* client, phon_gesture_mapping_t mapping);
int32_t phon_openhaylou_client_set_touch_sleep_mode(phon_openhaylou_client_t* client, bool enabled);

/* ==========================================================================
 * Firmware .ufw Verification & JieLi RCSP OTA
 * ========================================================================== */

int32_t phon_ufw_verify_bytes(const uint8_t* data, size_t len, phon_ufw_report_t* out_report);
int32_t phon_ufw_verify_file(const char* file_path, phon_ufw_report_t* out_report);

int32_t phon_openhaylou_client_run_rcsp_ota(
    phon_openhaylou_client_t* client,
    const uint8_t* ufw_data,
    size_t ufw_len,
    phon_rcsp_ota_progress_callback_fn progress_cb,
    void* user_data,
    phon_rcsp_ota_progress_t* out_final_progress);

/* ==========================================================================
 * Phon v3: Reactive Sync, Background Reconnect & Optimistic Projection (F5)
 * ========================================================================== */

#define PHON_PEQ_STUDIO_MAX_LAYERS  16u

typedef enum phon_connection_phase {
    PHON_CONN_DISCONNECTED = 0,
    PHON_CONN_CONNECTING = 1,
    PHON_CONN_CONNECTED = 2,
    PHON_CONN_RECONNECTING = 3
} phon_connection_phase_t;

typedef struct phon_reconnect_policy {
    bool enabled;
    uint32_t initial_delay_ms;
    uint32_t max_delay_ms;
    uint32_t max_attempts;
    bool auto_sync_on_reconnect;
} phon_reconnect_policy_t;

typedef struct phon_session_snapshot {
    uint8_t connection; /* phon_connection_phase_t */
    char address[64];
    bool has_device_state;
    phon_device_state_t device_state;
    bool has_smart_anc_config;
    phon_smart_anc_config_t smart_anc_config;
    bool has_smart_anc_telemetry;
    phon_smart_anc_telemetry_t smart_anc_telemetry;
    bool has_cue_config;
    phon_cue_config_t cue_config;
    bool has_device_name;
    char device_name[64];
    bool has_build_info;
    phon_build_info_t build_info;
    uint64_t state_revision;
    uint32_t pending_mutations;
    bool last_mutation_rolled_back;
    int32_t last_error_code;
    char last_error_message[128];
    uint32_t reconnect_attempt;
} phon_session_snapshot_t;

typedef void (*phon_snapshot_fn)(
    const phon_session_snapshot_t* snapshot,
    void* user_data);

void phon_reconnect_policy_defaults(phon_reconnect_policy_t* out);

void phon_gatt_connect_async(phon_gatt_client_t* client, const char* address, bool auto_sync);
void phon_gatt_client_set_adapter_available(phon_gatt_client_t* client, bool available);
bool phon_gatt_client_is_adapter_available(const phon_gatt_client_t* client);
uint8_t phon_gatt_connection_phase(const phon_gatt_client_t* client);
void phon_gatt_set_snapshot_callback(phon_gatt_client_t* client,
                                        phon_snapshot_fn cb,
                                        void* user_data);
int32_t phon_gatt_get_snapshot(const phon_gatt_client_t* client,
                                  phon_session_snapshot_t* out);
int32_t phon_gatt_hydrate_full_session(phon_gatt_client_t* client,
                                          uint32_t timeout_ms,
                                          phon_session_snapshot_t* out_snapshot,
                                          uint8_t* device_status);
void phon_gatt_set_reconnect_policy(phon_gatt_client_t* client,
                                       const phon_reconnect_policy_t* policy);
void phon_gatt_trigger_reconnect(phon_gatt_client_t* client);
void phon_gatt_set_optimistic_projection(phon_gatt_client_t* client, bool enabled);
void phon_gatt_sync_state_async(phon_gatt_client_t* client, uint32_t timeout_ms);
void phon_gatt_set_anc_optimistic(phon_gatt_client_t* client,
                                     uint8_t mode, uint8_t depth, bool wind,
                                     uint32_t timeout_ms);
void phon_gatt_set_audio_mode_optimistic(phon_gatt_client_t* client,
                                            uint8_t mode, uint32_t timeout_ms);
void phon_gatt_set_smart_anc_config_optimistic(phon_gatt_client_t* client,
                                                  const phon_smart_anc_config_t* config,
                                                  uint32_t timeout_ms);
void phon_gatt_set_cue_config_optimistic(phon_gatt_client_t* client,
                                            const phon_cue_config_t* config,
                                            uint32_t timeout_ms);

void phon_openhaylou_client_set_reconnect_policy(phon_openhaylou_client_t* client, const phon_reconnect_policy_t* policy);
void phon_openhaylou_client_set_optimistic_updates(phon_openhaylou_client_t* client, bool enabled);
void phon_openhaylou_client_trigger_reconnect(phon_openhaylou_client_t* client);
void phon_openhaylou_client_connect_async(phon_openhaylou_client_t* client,
                                const char* device_address,
                                uint16_t model_hint,
                                bool auto_sync);

/* ==========================================================================
 * Phon v3: 64-Band Pro PEQ Studio, AutoEQ Parser & Psychoacoustics (B4/C1-C3)
 * ========================================================================== */

typedef enum phon_autoeq_format {
    PHON_AUTOEQ_FMT_UNKNOWN = 0,
    PHON_AUTOEQ_FMT_PARAMETRIC_TXT = 1,
    PHON_AUTOEQ_FMT_JSON = 2
} phon_autoeq_format_t;

typedef enum phon_peq_layer_kind {
    PHON_PEQ_LAYER_BASE_PRESET = 0,
    PHON_PEQ_LAYER_USER_CUSTOM = 1,
    PHON_PEQ_LAYER_AUTOEQ_IMPORT = 2,
    PHON_PEQ_LAYER_TARGET_EMULATION = 3,
    PHON_PEQ_LAYER_PSYCHOACOUSTIC = 4
} phon_peq_layer_kind_t;

typedef struct phon_autoeq_preset {
    char name[96];
    uint8_t format; /* phon_autoeq_format_t */
    bool has_preamp;
    float preamp_db;
    float recommended_preamp_db;
    uint32_t original_band_count;
    uint32_t dropped_band_count;
    bool truncated_to_limit;
    uint8_t band_count;
    phon_peq_band_t bands[PHON_PEQ_MAX_BANDS];
    char warning_summary[160];
} phon_autoeq_preset_t;

typedef struct phon_peq_response_point {
    float frequency_hz;
    float magnitude_db;
    float phase_deg;
} phon_peq_response_point_t;

typedef struct phon_peq_studio_band {
    uint32_t id;
    uint8_t channel_mask;
    bool enabled;
    uint8_t type;
    float frequency_hz;
    float q;
    float gain_db;
} phon_peq_studio_band_t;

typedef struct phon_peq_layer_summary {
    uint32_t id;
    char name[64];
    uint8_t kind; /* phon_peq_layer_kind_t */
    bool enabled;
    float preamp_db;
    uint8_t band_count;
} phon_peq_layer_summary_t;

typedef struct phon_peq_studio_status {
    uint8_t max_hardware_bands;
    uint8_t total_allocated_bands;
    uint8_t active_band_count;
    uint8_t remaining_band_budget;
    bool auto_preamp_enabled;
    float manual_preamp_left_db;
    float manual_preamp_right_db;
    float auto_preamp_preview_db;
    float effective_preamp_left_db;
    float effective_preamp_right_db;
    bool global_bypass;
    bool solo_active;
    uint32_t solo_layer_id;
    uint32_t solo_band_id;
    bool is_dirty;
    uint8_t layer_count;
} phon_peq_studio_status_t;

typedef struct phon_psychoacoustics_config {
    bool loudness_enabled;
    uint8_t loudness_reference_spl_db;
    uint8_t loudness_volume_pct;
    float loudness_strength;
    uint8_t bs2b_preset; /* phon_bs2b_preset_t */
    uint16_t crossfeed_fcut_hz;
    float crossfeed_feed_db;
    bool mid_side_enabled;
    float stereo_width;
    bool tube_warmth_enabled;
    float tube_drive;
    float tube_even_bias;
    bool psycho_bass_enabled;
    uint16_t psycho_bass_cutoff_hz;
    float psycho_bass_blend;
    bool loudness_auto_headroom;
    bool clip_protect;
    float tube_blend;
    float psycho_bass_drive;
} phon_psychoacoustics_config_t;

int32_t phon_autoeq_parse(const char* text, size_t text_len,
                           uint8_t max_sections, phon_autoeq_preset_t* out);
float phon_peq_compute_auto_preamp(const phon_peq_band_t* bands,
                                    size_t count, float sample_rate_hz);
size_t phon_peq_evaluate_response(const phon_peq_band_t* bands, size_t band_count,
                                   float preamp_db,
                                   const float* frequencies_hz, size_t freq_count,
                                   float sample_rate_hz,
                                   phon_peq_response_point_t* out_points);

phon_peq_studio_t* phon_peq_studio_create(uint8_t max_hardware_bands);
void phon_peq_studio_destroy(phon_peq_studio_t* studio);
int32_t phon_peq_studio_add_layer(phon_peq_studio_t* studio, const char* name,
                                   uint8_t kind, uint32_t* out_layer_id);
int32_t phon_peq_studio_remove_layer(phon_peq_studio_t* studio, uint32_t layer_id);
int32_t phon_peq_studio_set_layer_enabled(phon_peq_studio_t* studio, uint32_t layer_id, bool enabled);
int32_t phon_peq_studio_set_layer_preamp(phon_peq_studio_t* studio, uint32_t layer_id, float preamp_db);
size_t phon_peq_studio_get_layers(const phon_peq_studio_t* studio,
                                   phon_peq_layer_summary_t* out_layers, size_t max_layers);
size_t phon_peq_studio_get_layer_bands(const phon_peq_studio_t* studio, uint32_t layer_id,
                                        phon_peq_studio_band_t* out_bands, size_t max_bands);
int32_t phon_peq_studio_add_band(phon_peq_studio_t* studio, uint32_t layer_id,
                                  const phon_peq_band_t* band, uint32_t* out_band_id);
int32_t phon_peq_studio_update_band(phon_peq_studio_t* studio, uint32_t layer_id,
                                     uint32_t band_id, const phon_peq_band_t* band);
int32_t phon_peq_studio_remove_band(phon_peq_studio_t* studio, uint32_t layer_id, uint32_t band_id);
int32_t phon_peq_studio_import_autoeq(phon_peq_studio_t* studio,
                                       const char* name,
                                       const char* preset_text, size_t preset_len,
                                       uint8_t kind, bool replace_existing_of_kind,
                                       uint32_t* out_layer_id);
void phon_peq_studio_set_auto_preamp(phon_peq_studio_t* studio, bool enabled);
void phon_peq_studio_set_manual_preamp(phon_peq_studio_t* studio, float left_db, float right_db);
void phon_peq_studio_set_global_bypass(phon_peq_studio_t* studio, bool bypass);
int32_t phon_peq_studio_set_solo_band(phon_peq_studio_t* studio, uint32_t layer_id, uint32_t band_id);
void phon_peq_studio_clear_solo(phon_peq_studio_t* studio);
void phon_peq_studio_mark_saved(phon_peq_studio_t* studio);
void phon_peq_studio_revert(phon_peq_studio_t* studio);
int32_t phon_peq_studio_get_status(const phon_peq_studio_t* studio,
                                    float sample_rate_hz,
                                    phon_peq_studio_status_t* out);
size_t phon_peq_studio_evaluate_response(const phon_peq_studio_t* studio,
                                          const float* frequencies_hz, size_t freq_count,
                                          float sample_rate_hz,
                                          phon_peq_response_point_t* out_points);
int32_t phon_peq_studio_apply_live(phon_peq_studio_t* studio,
                                    phon_gatt_client_t* client,
                                    uint32_t sample_rate_hz,
                                    uint32_t timeout_ms,
                                    uint32_t* out_actual_rate_hz,
                                    uint8_t* device_status);

void phon_psychoacoustics_defaults(phon_psychoacoustics_config_t* out);
int32_t phon_psychoacoustics_validate(const phon_psychoacoustics_config_t* config);
void phon_psychoacoustics_apply_bs2b_preset(phon_psychoacoustics_config_t* config, uint8_t preset);
size_t phon_psychoacoustics_synthesize_loudness_bands(
    const phon_psychoacoustics_config_t* config,
    phon_peq_band_t* out_bands,
    size_t max_bands);

/* ==========================================================================
 * Phon v3: Crash Store 0x35 Decoder & Zero-PII Export Formatter (F3)
 * ========================================================================== */

int32_t phon_decode_crash_dump(const uint8_t* raw_bytes, size_t raw_len,
                                       phon_crash_dump_t* out);
size_t phon_format_crash_report(const phon_crash_dump_t* dump,
                                        bool include_raw_hex,
                                        char* out_buf,
                                        size_t out_buf_size);
void phon_simulated_set_crash_dump(phon_transport_t* sim_transport,
                                    const uint8_t* raw_bytes,
                                    size_t raw_len);

/* ==========================================================================
 * Phon v3 Wave 2: 0x14 Fast PEQ Delta + Conflated TX, 0x15 Live Psycho,
 *                   0x16 48k Convolver (.wav/.irs), 0x20 Extended Peripherals
 * ========================================================================== */

#define PHON_CONVOLVER_MAX_TAPS            1024u

typedef struct phon_peq_studio_state {
    uint8_t flags;
    uint8_t solo_mode; /* 0=Off, 1=Bandpass, 2=Isolate */
    uint8_t solo_slot;
    uint8_t active_band_count;
    float preamp_left_db;
    float preamp_right_db;
    uint32_t sample_rate_hz;
} phon_peq_studio_state_t;

typedef struct phon_peq_studio_ack {
    uint8_t applied_count;
    uint8_t active_band_count;
    uint8_t flags;
    uint32_t sample_rate_hz;
} phon_peq_studio_ack_t;

typedef struct phon_peq_delta_request {
    uint8_t flags;
    uint8_t solo_mode;
    uint8_t solo_slot;
    float preamp_left_db;
    float preamp_right_db;
    const phon_peq_band_t* bands;
    size_t band_count;
} phon_peq_delta_request_t;

typedef struct phon_convolver_status {
    bool enabled;
    uint8_t channels;
    uint8_t wet_pct;
    int8_t gain_db_x10;
    uint16_t loaded_taps;
    uint16_t max_taps;
    uint32_t sample_rate_hz;
} phon_convolver_status_t;

typedef struct phon_ir_info {
    uint8_t channels;
    uint16_t taps;
    uint32_t sample_rate_hz;
    uint32_t source_sample_rate_hz;
    uint32_t source_taps;
    bool resampled;
    bool truncated;
    bool normalized;
    float peak_linear;
    uint16_t pcm_crc16_xmodem;
} phon_ir_info_t;

typedef struct phon_peripheral_config {
    uint16_t idle_to_standby_sec;
    uint16_t layflat_to_deep_sec;
    uint8_t wom_threshold_mg;
    uint8_t gestures_mask;
    uint8_t touch_flags;
    uint8_t palm_hold_ms_x10;
    uint8_t palm_duck_pct;
    uint8_t led_mode;
    uint8_t led_brightness_pct;
    uint8_t led_color_mask;
    uint8_t imu_flags;
    uint8_t auto_off_minutes;
} phon_peripheral_config_t;

/* 0x14 Fast PEQ Studio & Latest-Wins Conflated Transmitter */
int32_t phon_gatt_get_peq_studio_state(phon_gatt_client_t* client,
                                          phon_peq_studio_state_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_get_peq_studio_bands(phon_gatt_client_t* client,
                                          phon_peq_band_t* out_bands,
                                          size_t max_bands,
                                          size_t* out_count,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_apply_peq_studio_delta(phon_gatt_client_t* client,
                                            const phon_peq_delta_request_t* req,
                                            phon_peq_studio_ack_t* out,
                                            uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_submit_peq_delta_conflated(phon_gatt_client_t* client,
                                             const phon_peq_delta_request_t* req,
                                             uint32_t timeout_ms);
uint64_t phon_gatt_peq_conflated_tx_count(const phon_gatt_client_t* client);
int32_t phon_gatt_save_peq_studio_to_flash(phon_gatt_client_t* client,
                                              phon_peq_studio_ack_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_revert_peq_studio(phon_gatt_client_t* client,
                                       phon_peq_studio_ack_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_reset_peq_studio_flat(phon_gatt_client_t* client,
                                           phon_peq_studio_ack_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status);

void phon_peq_studio_apply_live_conflated(phon_peq_studio_t* studio,
                                           phon_gatt_client_t* client,
                                           float sample_rate_hz,
                                           uint32_t timeout_ms);
int32_t phon_peq_studio_save_to_flash_device(phon_peq_studio_t* studio,
                                              phon_gatt_client_t* client,
                                              phon_peq_studio_ack_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_peq_studio_revert_device(phon_peq_studio_t* studio,
                                       phon_gatt_client_t* client,
                                       phon_peq_studio_ack_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_peq_studio_reset_flat_device(phon_peq_studio_t* studio,
                                           phon_gatt_client_t* client,
                                           phon_peq_studio_ack_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status);

/* 0x15 Live Psychoacoustics */
int32_t phon_gatt_get_psychoacoustics(phon_gatt_client_t* client,
                                         phon_psychoacoustics_config_t* out,
                                         uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_psychoacoustics(phon_gatt_client_t* client,
                                         const phon_psychoacoustics_config_t* config,
                                         phon_psychoacoustics_config_t* out,
                                         uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_psychoacoustics_optimistic(phon_gatt_client_t* client,
                                                 const phon_psychoacoustics_config_t* config,
                                                 uint32_t timeout_ms);

/* 0x16 Short 48 kHz Convolver (.wav / .irs) */
int32_t phon_convolver_parse_wav(const uint8_t* wav_bytes, size_t wav_len,
                                  uint16_t max_taps, phon_ir_info_t* out_info);
int32_t phon_gatt_get_convolver_status(phon_gatt_client_t* client,
                                          phon_convolver_status_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_convolver_params(phon_gatt_client_t* client,
                                          bool enabled, uint8_t wet_pct, int8_t gain_db_x10,
                                          phon_convolver_status_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_convolver_params_optimistic(phon_gatt_client_t* client,
                                                  bool enabled, uint8_t wet_pct, int8_t gain_db_x10,
                                                  uint32_t timeout_ms);
int32_t phon_gatt_upload_convolver_wav(phon_gatt_client_t* client,
                                          const uint8_t* wav_bytes, size_t wav_len,
                                          uint16_t max_taps,
                                          phon_convolver_status_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_clear_convolver_ir(phon_gatt_client_t* client,
                                        phon_convolver_status_t* out,
                                        uint32_t timeout_ms, uint8_t* device_status);
phon_status_t phon_gatt_load_convolver_builtin_preset(phon_gatt_client_t* client,
                                                          uint8_t preset_id,
                                                          uint32_t timeout_ms);

/* 0x20 Extended Peripherals (Touch Palm-to-Transparency, 2-Color LED, IMU, Auto-Sleep) */
void phon_peripheral_config_defaults(phon_peripheral_config_t* out);
int32_t phon_gatt_get_peripheral_config(phon_gatt_client_t* client,
                                           phon_peripheral_config_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_peripheral_config(phon_gatt_client_t* client,
                                           const phon_peripheral_config_t* config,
                                           phon_peripheral_config_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_peripheral_config_optimistic(phon_gatt_client_t* client,
                                                   const phon_peripheral_config_t* config,
                                                   uint32_t timeout_ms);

typedef struct phon_wave2_snapshot {
    bool has_peq_studio_state;
    phon_peq_studio_state_t peq_studio_state;
    bool has_psychoacoustics;
    phon_psychoacoustics_config_t psychoacoustics;
    bool has_convolver_status;
    phon_convolver_status_t convolver_status;
    bool has_peripheral_config;
    phon_peripheral_config_t peripheral_config;
    uint64_t state_revision;
    uint32_t pending_mutations;
    bool last_mutation_rolled_back;
    int32_t last_error_code;
} phon_wave2_snapshot_t;

int32_t phon_gatt_get_wave2_snapshot(const phon_gatt_client_t* client,
                                        phon_wave2_snapshot_t* out);

/* ==========================================================================
 * Phon v3 Wave 3: 0x25 Multipoint, 0x26 Fast/Swift Pair, 0x27 Find-My (D1-D3)
 * ========================================================================== */

/* Multipoint, Swift Pair, and Find-My constants (PHON_MP_*, PHON_SWIFT_PAIR_*,
 * PHON_FINDMY_*) are provided by <phon/proto/gatt_wire.h>. */

typedef struct phon_multipoint_host {
    uint8_t mac[6];
    uint8_t flags;
    int8_t rssi_dbm;
    char name[29];
} phon_multipoint_host_t;

typedef struct phon_multipoint_state {
    bool enabled;
    uint8_t policy;      /* PHON_MP_POLICY_* */
    uint8_t active_slot; /* 0, 1, or 0xFF = none */
    uint8_t host_count;  /* 0..2 */
    phon_multipoint_host_t hosts[2];
} phon_multipoint_state_t;

typedef struct phon_pairing_proto_config {
    bool fast_pair_enabled;
    bool swift_pair_enabled;
    bool fast_pair_key_loaded;
    bool fast_pair_discoverable_only;
    uint8_t fast_pair_model_id[3];
    int8_t fast_pair_tx_power_dbm;
    uint16_t swift_pair_interval_ms;
    uint8_t swift_pair_icon;
    char swift_pair_name[33];
} phon_pairing_proto_config_t;

typedef struct phon_find_my_beacon_config {
    bool apple_haystack_enabled;
    bool google_fmdn_enabled;
    bool periodic_wake_enabled;
    uint16_t wake_interval_s;
    uint8_t burst_duration_s;
    int8_t beacon_tx_power_dbm;
    uint8_t key_rotation_min;
} phon_find_my_beacon_config_t;

typedef struct phon_find_my_state {
    bool siren_active;
    bool apple_haystack_enabled;
    bool google_fmdn_enabled;
    bool periodic_wake_enabled;
    bool apple_key_loaded;
    bool google_key_loaded;
    uint8_t siren_volume_pct;
    uint16_t siren_remaining_s;
    uint16_t wake_interval_s;
    uint8_t burst_duration_s;
    int8_t beacon_tx_power_dbm;
    uint8_t key_rotation_min;
} phon_find_my_state_t;

typedef struct phon_wave3_snapshot {
    bool has_multipoint_state;
    phon_multipoint_state_t multipoint_state;
    bool has_pairing_proto_config;
    phon_pairing_proto_config_t pairing_proto_config;
    bool has_find_my_state;
    phon_find_my_state_t find_my_state;
    uint64_t state_revision;
    uint32_t pending_mutations;
    bool last_mutation_rolled_back;
    int32_t last_error_code;
} phon_wave3_snapshot_t;

/* 0x25 Dual-Mode Multipoint (D1) */
int32_t phon_decode_multipoint_state(const uint8_t* payload, size_t payload_len,
                                             phon_multipoint_state_t* out);
int32_t phon_gatt_get_multipoint_state(phon_gatt_client_t* client,
                                          phon_multipoint_state_t* out,
                                          uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_multipoint_config(phon_gatt_client_t* client,
                                           bool enabled, uint8_t policy,
                                           phon_multipoint_state_t* out,
                                           uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_multipoint_config_optimistic(phon_gatt_client_t* client,
                                                   bool enabled, uint8_t policy,
                                                   uint32_t timeout_ms);
int32_t phon_gatt_switch_multipoint_active(phon_gatt_client_t* client,
                                              uint8_t slot_index,
                                              phon_multipoint_state_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_switch_multipoint_active_optimistic(phon_gatt_client_t* client,
                                                      uint8_t slot_index,
                                                      uint32_t timeout_ms);
int32_t phon_gatt_disconnect_multipoint_host(phon_gatt_client_t* client,
                                                uint8_t slot_index,
                                                phon_multipoint_state_t* out,
                                                uint32_t timeout_ms, uint8_t* device_status);

/* 0x26 Google Fast Pair & Microsoft Swift Pair (D2) */
void phon_pairing_proto_defaults(phon_pairing_proto_config_t* out);
int32_t phon_gatt_get_pairing_proto_config(phon_gatt_client_t* client,
                                              phon_pairing_proto_config_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_pairing_proto_config(phon_gatt_client_t* client,
                                              const phon_pairing_proto_config_t* config,
                                              phon_pairing_proto_config_t* out,
                                              uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_pairing_proto_config_optimistic(phon_gatt_client_t* client,
                                                      const phon_pairing_proto_config_t* config,
                                                      uint32_t timeout_ms);
int32_t phon_gatt_set_fast_pair_key(phon_gatt_client_t* client,
                                       const uint8_t* key_32_or_null_to_clear,
                                       size_t key_len,
                                       phon_pairing_proto_config_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status);

/* 0x27 Find-My Siren & Offline Beacons (D3) */
void phon_find_my_beacon_defaults(phon_find_my_beacon_config_t* out);
int32_t phon_gatt_get_find_my_state(phon_gatt_client_t* client,
                                       phon_find_my_state_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status);
int32_t phon_gatt_set_find_my_siren(phon_gatt_client_t* client,
                                       bool active, uint8_t volume_pct, uint8_t timeout_s,
                                       phon_find_my_state_t* out,
                                       uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_find_my_siren_optimistic(phon_gatt_client_t* client,
                                               bool active, uint8_t volume_pct, uint8_t timeout_s,
                                               uint32_t timeout_ms);
int32_t phon_gatt_set_find_my_beacon_config(phon_gatt_client_t* client,
                                               const phon_find_my_beacon_config_t* config,
                                               phon_find_my_state_t* out,
                                               uint32_t timeout_ms, uint8_t* device_status);
void phon_gatt_set_find_my_beacon_config_optimistic(phon_gatt_client_t* client,
                                                       const phon_find_my_beacon_config_t* config,
                                                       uint32_t timeout_ms);
int32_t phon_gatt_set_find_my_beacon_key(phon_gatt_client_t* client,
                                            uint8_t network,
                                            const uint8_t* key_bytes_or_null_to_clear,
                                            size_t key_len,
                                            phon_find_my_state_t* out,
                                            uint32_t timeout_ms, uint8_t* device_status);

int32_t phon_gatt_get_wave3_snapshot(const phon_gatt_client_t* client,
                                        phon_wave3_snapshot_t* out);

#ifdef __cplusplus
} /* extern "C" */
#endif

#endif /* CPHON_C_API_H */
