/*
 * Copyright (c) 2026 Oleg Mishlanov
 * SPDX-License-Identifier: BSD-3-Clause
 */

#include "phon/peq_studio.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <complex>
#include <cstdlib>
#include <cstring>
#include <limits>
#include <numeric>
#include <sstream>

namespace phon {

namespace {

constexpr double kPi = 3.14159265358979323846;

std::string_view trim_sv(std::string_view sv) noexcept {
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.front()))) {
        sv.remove_prefix(1);
    }
    while (!sv.empty() && std::isspace(static_cast<unsigned char>(sv.back()))) {
        sv.remove_suffix(1);
    }
    return sv;
}

std::string to_lower_ascii(std::string_view sv) {
    std::string out(sv.size(), '\0');
    for (size_t i = 0; i < sv.size(); ++i) {
        out[i] = static_cast<char>(std::tolower(static_cast<unsigned char>(sv[i])));
    }
    return out;
}

bool parse_float_token(std::string_view sv, float& out) noexcept {
    sv = trim_sv(sv);
    if (sv.empty()) {
        return false;
    }
    std::string cleaned;
    cleaned.reserve(sv.size());
    for (char c : sv) {
        if (c == ',') {
            cleaned.push_back('.');
        } else {
            cleaned.push_back(c);
        }
    }
    char* end = nullptr;
    const float val = std::strtof(cleaned.c_str(), &end);
    if (end == cleaned.c_str() || !std::isfinite(val)) {
        return false;
    }
    // Allow trailing unit suffixes like "Hz" or "dB" or "%" only if non-numeric punctuation isn't mid-number
    while (*end != '\0' && std::isspace(static_cast<unsigned char>(*end))) {
        ++end;
    }
    if (*end != '\0') {
        const std::string tail = to_lower_ascii(end);
        if (tail != "hz" && tail != "db" && tail != "oct") {
            return false;
        }
    }
    out = val;
    return true;
}

std::optional<PhonFilterType> parse_filter_type_name(std::string_view raw) noexcept {
    const std::string t = to_lower_ascii(trim_sv(raw));
    if (t == "pk" || t == "peq" || t == "peak" || t == "peaking" || t == "bell" || t == "0") {
        return PhonFilterType::Peaking;
    }
    if (t == "ls" || t == "lsc" || t == "lsq" || t == "lowshelf" || t == "low_shelf" || t == "low-shelf" || t == "1") {
        return PhonFilterType::LowShelf;
    }
    if (t == "hs" || t == "hsc" || t == "hsq" || t == "highshelf" || t == "high_shelf" || t == "high-shelf" || t == "2") {
        return PhonFilterType::HighShelf;
    }
    if (t == "lp" || t == "lpq" || t == "lpf" || t == "lowpass" || t == "low_pass" || t == "low-pass" || t == "3") {
        return PhonFilterType::LowPass;
    }
    if (t == "hp" || t == "hpq" || t == "hpf" || t == "highpass" || t == "high_pass" || t == "high-pass" || t == "4") {
        return PhonFilterType::HighPass;
    }
    if (t == "no" || t == "notch" || t == "5") {
        return PhonFilterType::Notch;
    }
    if (t == "bp" || t == "bpf" || t == "bandpass" || t == "band_pass" || t == "band-pass" || t == "6") {
        return PhonFilterType::BandPass;
    }
    if (t == "ap" || t == "apf" || t == "allpass" || t == "all_pass" || t == "all-pass" || t == "7") {
        return PhonFilterType::AllPass;
    }
    return std::nullopt;
}

float bw_oct_to_q(float bw_oct) noexcept {
    if (!std::isfinite(bw_oct) || bw_oct <= 0.001f) {
        return 1.0f;
    }
    const double two_bw = std::pow(2.0, static_cast<double>(bw_oct));
    const double q = std::sqrt(two_bw) / (two_bw - 1.0);
    return static_cast<float>(std::clamp(q, static_cast<double>(kPeqMinQ), static_cast<double>(kPeqMaxQ)));
}

float default_q_for_type(PhonFilterType type) noexcept {
    switch (type) {
        case PhonFilterType::LowShelf:
        case PhonFilterType::HighShelf:
        case PhonFilterType::LowPass:
        case PhonFilterType::HighPass:
            return 0.7071f;
        case PhonFilterType::Peaking:
        case PhonFilterType::Notch:
        case PhonFilterType::BandPass:
        case PhonFilterType::AllPass:
            return 1.0f;
    }
    return 1.0f;
}

bool type_uses_gain(PhonFilterType type) noexcept {
    return type == PhonFilterType::Peaking ||
           type == PhonFilterType::LowShelf ||
           type == PhonFilterType::HighShelf;
}

struct BiquadCoeffs {
    double b0 = 1.0;
    double b1 = 0.0;
    double b2 = 0.0;
    double a0 = 1.0;
    double a1 = 0.0;
    double a2 = 0.0;
};

BiquadCoeffs design_rbj_biquad(const PhonPeqBand& band, double fs) noexcept {
    BiquadCoeffs c{};
    if (!band.enabled || fs <= 0.0 ||
        !std::isfinite(band.frequency_hz) || !std::isfinite(band.q) || !std::isfinite(band.gain_db) ||
        band.frequency_hz <= 0.0f || band.q <= 0.0f || band.frequency_hz > static_cast<float>(0.48 * fs)) {
        return c;
    }

    const double w0 = (2.0 * kPi * static_cast<double>(band.frequency_hz)) / fs;
    const double sn = std::sin(w0);
    const double cs = std::cos(w0);
    const double alpha = sn / (2.0 * static_cast<double>(band.q));

    switch (band.type) {
        case PhonFilterType::Peaking: {
            if (std::fabs(band.gain_db) < 1.0e-6f) {
                return c;
            }
            const double A = std::pow(10.0, static_cast<double>(band.gain_db) / 40.0);
            c.b0 = 1.0 + alpha * A;
            c.b1 = -2.0 * cs;
            c.b2 = 1.0 - alpha * A;
            c.a0 = 1.0 + alpha / A;
            c.a1 = -2.0 * cs;
            c.a2 = 1.0 - alpha / A;
            break;
        }
        case PhonFilterType::LowShelf:
        case PhonFilterType::HighShelf: {
            if (std::fabs(band.gain_db) < 1.0e-6f) {
                return c;
            }
            const double A = std::pow(10.0, static_cast<double>(band.gain_db) / 40.0);
            const double beta = 2.0 * std::sqrt(A) * alpha;
            const double sg = (band.type == PhonFilterType::HighShelf) ? -1.0 : 1.0;
            c.b0 = A * ((A + 1.0) - sg * (A - 1.0) * cs + beta);
            c.b1 = 2.0 * sg * A * ((A - 1.0) - sg * (A + 1.0) * cs);
            c.b2 = A * ((A + 1.0) - sg * (A - 1.0) * cs - beta);
            c.a0 = (A + 1.0) + sg * (A - 1.0) * cs + beta;
            c.a1 = -2.0 * sg * ((A - 1.0) + sg * (A + 1.0) * cs);
            c.a2 = (A + 1.0) + sg * (A - 1.0) * cs - beta;
            break;
        }
        case PhonFilterType::LowPass:
            c.b0 = 0.5 * (1.0 - cs);
            c.b1 = 1.0 - cs;
            c.b2 = c.b0;
            c.a0 = 1.0 + alpha;
            c.a1 = -2.0 * cs;
            c.a2 = 1.0 - alpha;
            break;
        case PhonFilterType::HighPass:
            c.b0 = 0.5 * (1.0 + cs);
            c.b1 = -(1.0 + cs);
            c.b2 = c.b0;
            c.a0 = 1.0 + alpha;
            c.a1 = -2.0 * cs;
            c.a2 = 1.0 - alpha;
            break;
        case PhonFilterType::Notch:
            c.b0 = 1.0;
            c.b1 = -2.0 * cs;
            c.b2 = 1.0;
            c.a0 = 1.0 + alpha;
            c.a1 = -2.0 * cs;
            c.a2 = 1.0 - alpha;
            break;
        case PhonFilterType::BandPass:
            c.b0 = alpha;
            c.b1 = 0.0;
            c.b2 = -alpha;
            c.a0 = 1.0 + alpha;
            c.a1 = -2.0 * cs;
            c.a2 = 1.0 - alpha;
            break;
        case PhonFilterType::AllPass:
            c.b0 = 1.0 - alpha;
            c.b1 = -2.0 * cs;
            c.b2 = 1.0 + alpha;
            c.a0 = 1.0 + alpha;
            c.a1 = -2.0 * cs;
            c.a2 = 1.0 - alpha;
            break;
    }
    if (std::fabs(c.a0) < 1.0e-20) {
        return BiquadCoeffs{};
    }
    return c;
}

std::complex<double> eval_biquad_z(const BiquadCoeffs& c, double w) noexcept {
    const std::complex<double> z1(std::cos(-w), std::sin(-w));
    const std::complex<double> z2(std::cos(-2.0 * w), std::sin(-2.0 * w));
    const std::complex<double> num = c.b0 + c.b1 * z1 + c.b2 * z2;
    const std::complex<double> den = c.a0 + c.a1 * z1 + c.a2 * z2;
    if (std::abs(den) < 1.0e-20) {
        return std::complex<double>(1.0, 0.0);
    }
    return num / den;
}

// ============================================================================
// Minimal zero-dependency JSON parser for AutoEQ / Squiglink presets
// ============================================================================

struct JsonValue {
    enum class Kind : uint8_t { Null, Bool, Number, String, Array, Object };
    Kind kind = Kind::Null;
    bool bool_val = false;
    double num_val = 0.0;
    std::string str_val;
    std::vector<JsonValue> arr_val;
    std::vector<std::pair<std::string, JsonValue>> obj_val;

    const JsonValue* find(std::string_view key) const noexcept {
        if (kind != Kind::Object) {
            return nullptr;
        }
        for (const auto& [k, v] : obj_val) {
            if (k == key) {
                return &v;
            }
        }
        return nullptr;
    }

    const JsonValue* find_icase(std::string_view key) const noexcept {
        if (kind != Kind::Object) {
            return nullptr;
        }
        const std::string target = to_lower_ascii(key);
        for (const auto& [k, v] : obj_val) {
            if (to_lower_ascii(k) == target) {
                return &v;
            }
        }
        return nullptr;
    }
};

class MiniJsonParser {
public:
    explicit MiniJsonParser(std::string_view src) : src_(src) {}

    Result<JsonValue> parse() {
        skip_ws();
        auto val = parse_value(0);
        if (!val.ok()) {
            return val;
        }
        skip_ws();
        if (pos_ != src_.size()) {
            return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Unexpected trailing characters in JSON");
        }
        return val;
    }

private:
    static constexpr int kMaxDepth = 32;

    void skip_ws() noexcept {
        while (pos_ < src_.size() && std::isspace(static_cast<unsigned char>(src_[pos_]))) {
            ++pos_;
        }
    }

    bool consume(char ch) noexcept {
        skip_ws();
        if (pos_ < src_.size() && src_[pos_] == ch) {
            ++pos_;
            return true;
        }
        return false;
    }

    Result<JsonValue> parse_value(int depth) {
        if (depth > kMaxDepth) {
            return Result<JsonValue>::failure(ErrorCode::ProtocolError, "JSON nesting too deep");
        }
        skip_ws();
        if (pos_ >= src_.size()) {
            return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Unexpected end of JSON");
        }
        const char ch = src_[pos_];
        if (ch == '{') {
            return parse_object(depth + 1);
        }
        if (ch == '[') {
            return parse_array(depth + 1);
        }
        if (ch == '"') {
            auto s = parse_string();
            if (!s.ok()) {
                return Result<JsonValue>::failure(s.error.code, s.error.message);
            }
            JsonValue v;
            v.kind = JsonValue::Kind::String;
            v.str_val = std::move(*s.value);
            return Result<JsonValue>::success(std::move(v));
        }
        if (ch == 't' && src_.substr(pos_, 4) == "true") {
            pos_ += 4;
            JsonValue v;
            v.kind = JsonValue::Kind::Bool;
            v.bool_val = true;
            return Result<JsonValue>::success(std::move(v));
        }
        if (ch == 'f' && src_.substr(pos_, 5) == "false") {
            pos_ += 5;
            JsonValue v;
            v.kind = JsonValue::Kind::Bool;
            v.bool_val = false;
            return Result<JsonValue>::success(std::move(v));
        }
        if (ch == 'n' && src_.substr(pos_, 4) == "null") {
            pos_ += 4;
            return Result<JsonValue>::success(JsonValue{});
        }
        if (ch == '-' || std::isdigit(static_cast<unsigned char>(ch))) {
            return parse_number();
        }
        return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Invalid JSON token");
    }

    Result<std::string> parse_string() {
        if (pos_ >= src_.size() || src_[pos_] != '"') {
            return Result<std::string>::failure(ErrorCode::ProtocolError, "Expected JSON string");
        }
        ++pos_;
        std::string out;
        while (pos_ < src_.size()) {
            const char c = src_[pos_++];
            if (c == '"') {
                return Result<std::string>::success(std::move(out));
            }
            if (c == '\\') {
                if (pos_ >= src_.size()) {
                    return Result<std::string>::failure(ErrorCode::ProtocolError, "Unterminated JSON escape");
                }
                const char esc = src_[pos_++];
                switch (esc) {
                    case '"': out.push_back('"'); break;
                    case '\\': out.push_back('\\'); break;
                    case '/': out.push_back('/'); break;
                    case 'b': out.push_back('\b'); break;
                    case 'f': out.push_back('\f'); break;
                    case 'n': out.push_back('\n'); break;
                    case 'r': out.push_back('\r'); break;
                    case 't': out.push_back('\t'); break;
                    case 'u': {
                        if (pos_ + 4 > src_.size()) {
                            return Result<std::string>::failure(ErrorCode::ProtocolError, "Truncated \\u escape");
                        }
                        unsigned code = 0;
                        for (int i = 0; i < 4; ++i) {
                            const char h = src_[pos_++];
                            code <<= 4u;
                            if (h >= '0' && h <= '9') { code |= static_cast<unsigned>(h - '0'); }
                            else if (h >= 'a' && h <= 'f') { code |= static_cast<unsigned>(10 + h - 'a'); }
                            else if (h >= 'A' && h <= 'F') { code |= static_cast<unsigned>(10 + h - 'A'); }
                            else {
                                return Result<std::string>::failure(ErrorCode::ProtocolError, "Invalid \\u hex");
                            }
                        }
                        out.push_back((code >= 0x20u && code <= 0x7Eu) ? static_cast<char>(code) : '?');
                        break;
                    }
                    default:
                        return Result<std::string>::failure(ErrorCode::ProtocolError, "Unsupported JSON escape");
                }
            } else if (static_cast<unsigned char>(c) < 0x20u) {
                return Result<std::string>::failure(ErrorCode::ProtocolError, "Unescaped control char in JSON string");
            } else {
                out.push_back(c);
            }
        }
        return Result<std::string>::failure(ErrorCode::ProtocolError, "Unterminated JSON string");
    }

    Result<JsonValue> parse_number() {
        const size_t start = pos_;
        if (src_[pos_] == '-') {
            ++pos_;
        }
        if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
            return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Invalid JSON number");
        }
        while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
            ++pos_;
        }
        if (pos_ < src_.size() && src_[pos_] == '.') {
            ++pos_;
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Invalid JSON decimal");
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        if (pos_ < src_.size() && (src_[pos_] == 'e' || src_[pos_] == 'E')) {
            ++pos_;
            if (pos_ < src_.size() && (src_[pos_] == '+' || src_[pos_] == '-')) {
                ++pos_;
            }
            if (pos_ >= src_.size() || !std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Invalid JSON exponent");
            }
            while (pos_ < src_.size() && std::isdigit(static_cast<unsigned char>(src_[pos_]))) {
                ++pos_;
            }
        }
        const std::string num_str(src_.substr(start, pos_ - start));
        char* end = nullptr;
        const double val = std::strtod(num_str.c_str(), &end);
        if (end == num_str.c_str() || !std::isfinite(val)) {
            return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Non-finite JSON number");
        }
        JsonValue v;
        v.kind = JsonValue::Kind::Number;
        v.num_val = val;
        return Result<JsonValue>::success(std::move(v));
    }

    Result<JsonValue> parse_array(int depth) {
        ++pos_; // '['
        JsonValue v;
        v.kind = JsonValue::Kind::Array;
        if (consume(']')) {
            return Result<JsonValue>::success(std::move(v));
        }
        while (true) {
            auto elem = parse_value(depth);
            if (!elem.ok()) {
                return elem;
            }
            v.arr_val.push_back(std::move(*elem.value));
            if (consume(']')) {
                return Result<JsonValue>::success(std::move(v));
            }
            if (!consume(',')) {
                return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Expected ',' or ']' in JSON array");
            }
        }
    }

    Result<JsonValue> parse_object(int depth) {
        ++pos_; // '{'
        JsonValue v;
        v.kind = JsonValue::Kind::Object;
        if (consume('}')) {
            return Result<JsonValue>::success(std::move(v));
        }
        while (true) {
            skip_ws();
            auto key = parse_string();
            if (!key.ok()) {
                return Result<JsonValue>::failure(key.error.code, key.error.message);
            }
            if (!consume(':')) {
                return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Expected ':' in JSON object");
            }
            auto elem = parse_value(depth);
            if (!elem.ok()) {
                return elem;
            }
            v.obj_val.emplace_back(std::move(*key.value), std::move(*elem.value));
            if (consume('}')) {
                return Result<JsonValue>::success(std::move(v));
            }
            if (!consume(',')) {
                return Result<JsonValue>::failure(ErrorCode::ProtocolError, "Expected ',' or '}' in JSON object");
            }
        }
    }

    std::string_view src_;
    size_t pos_ = 0;
};

bool json_as_float(const JsonValue* v, float& out) noexcept {
    if (!v) {
        return false;
    }
    if (v->kind == JsonValue::Kind::Number && std::isfinite(v->num_val)) {
        out = static_cast<float>(v->num_val);
        return true;
    }
    if (v->kind == JsonValue::Kind::String) {
        return parse_float_token(v->str_val, out);
    }
    return false;
}

bool json_as_bool(const JsonValue* v, bool& out) noexcept {
    if (!v) {
        return false;
    }
    if (v->kind == JsonValue::Kind::Bool) {
        out = v->bool_val;
        return true;
    }
    if (v->kind == JsonValue::Kind::Number) {
        out = (v->num_val != 0.0);
        return true;
    }
    if (v->kind == JsonValue::Kind::String) {
        const std::string low = to_lower_ascii(trim_sv(v->str_val));
        if (low == "on" || low == "true" || low == "1") {
            out = true;
            return true;
        }
        if (low == "off" || low == "false" || low == "0") {
            out = false;
            return true;
        }
    }
    return false;
}

void finalize_autoeq_preset(AutoEqPreset& preset, std::vector<PhonPeqBand>& raw_bands, uint8_t max_sections) {
    const uint8_t limit = std::clamp<uint8_t>(max_sections, 1u, kPeqStudioMaxBands);
    preset.original_band_count = static_cast<uint32_t>(raw_bands.size());
    uint32_t dropped = 0;
    preset.bands = fit_peq_bands_to_limit(raw_bands, limit, &dropped);
    preset.dropped_band_count = dropped;
    preset.truncated_to_limit = (dropped > 0u);
    if (preset.truncated_to_limit) {
        preset.warnings.push_back(
            "Auto-fitted " + std::to_string(preset.original_band_count) +
            " bands into " + std::to_string(preset.bands.size()) + " sections");
    }
    preset.recommended_preamp_db = compute_auto_preamp_db(preset.bands, 48000.0f);
    if (!preset.has_preamp) {
        preset.preamp_db = preset.recommended_preamp_db;
    } else {
        preset.preamp_db = std::clamp(preset.preamp_db, kPeqMinPreampDb, kPeqMaxPreampDb);
    }
}

} // namespace

Result<void> validate_peq_band(const PhonPeqBand& band) {
    if (band.channel_mask < 1u || band.channel_mask > 3u) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ channel_mask must be 1 (L), 2 (R), or 3 (L+R)");
    }
    if (static_cast<uint8_t>(band.type) > static_cast<uint8_t>(PhonFilterType::AllPass)) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Unsupported PEQ filter type");
    }
    if (!std::isfinite(band.frequency_hz) || band.frequency_hz < kPeqMinFreqHz || band.frequency_hz > kPeqMaxFreqHz) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ frequency out of range (5..48000 Hz)");
    }
    if (!std::isfinite(band.q) || band.q < kPeqMinQ || band.q > kPeqMaxQ) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ Q out of range (0.05..40.0)");
    }
    if (!std::isfinite(band.gain_db) || band.gain_db < kPeqMinGainDb || band.gain_db > kPeqMaxGainDb) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ gain out of range (-40..+40 dB)");
    }
    return Result<void>::success();
}

std::vector<PhonPeqBand> fit_peq_bands_to_limit(
    std::span<const PhonPeqBand> bands,
    uint8_t max_sections,
    uint32_t* out_dropped) {
    const size_t limit = std::min<size_t>(max_sections, kPeqStudioMaxBands);
    if (limit == 0u || bands.empty()) {
        if (out_dropped) {
            *out_dropped = static_cast<uint32_t>(bands.size());
        }
        return {};
    }

    if (bands.size() <= limit) {
        std::vector<PhonPeqBand> out(bands.begin(), bands.end());
        for (size_t i = 0; i < out.size(); ++i) {
            out[i].index = static_cast<uint8_t>(i);
        }
        if (out_dropped) {
            *out_dropped = 0u;
        }
        return out;
    }

    // Score every band so disabled and near-zero gain bands drop first,
    // while structural filters (LP/HP/Notch/BP) and high-|gain| bands are retained.
    struct Scored {
        size_t orig_idx;
        double score;
    };
    std::vector<Scored> scored;
    scored.reserve(bands.size());
    for (size_t i = 0; i < bands.size(); ++i) {
        const auto& b = bands[i];
        double score = 0.0;
        if (!b.enabled) {
            score = -1000.0;
        } else if (!type_uses_gain(b.type)) {
            score = 50.0; // Always prioritize structural LP/HP/Notch/BP/AP over small peaking tweaks
        } else {
            const double abs_gain = std::fabs(static_cast<double>(b.gain_db));
            if (abs_gain < 0.05) {
                score = -100.0 + abs_gain;
            } else {
                // Slightly prefer shelves and broader impactful curves when gain magnitudes tie
                const double shelf_bonus =
                    (b.type == PhonFilterType::LowShelf || b.type == PhonFilterType::HighShelf) ? 0.5 : 0.0;
                score = abs_gain + shelf_bonus;
            }
        }
        scored.push_back({i, score});
    }

    std::stable_sort(scored.begin(), scored.end(), [](const Scored& a, const Scored& b) {
        return a.score > b.score;
    });
    scored.resize(limit);
    std::sort(scored.begin(), scored.end(), [](const Scored& a, const Scored& b) {
        return a.orig_idx < b.orig_idx;
    });

    std::vector<PhonPeqBand> out;
    out.reserve(limit);
    for (size_t i = 0; i < scored.size(); ++i) {
        PhonPeqBand b = bands[scored[i].orig_idx];
        b.index = static_cast<uint8_t>(i);
        out.push_back(b);
    }
    if (out_dropped) {
        *out_dropped = static_cast<uint32_t>(bands.size() - out.size());
    }
    return out;
}

Result<AutoEqPreset> parse_autoeq_parametric_txt(std::string_view text, uint8_t max_sections) {
    if (max_sections == 0u || max_sections > kPeqStudioMaxBands) {
        return Result<AutoEqPreset>::failure(ErrorCode::InvalidArgument, "max_sections must be 1..64");
    }

    AutoEqPreset preset{};
    preset.format = AutoEqFormat::ParametricTxt;
    std::vector<PhonPeqBand> raw_bands;

    std::istringstream iss{std::string(text)};
    std::string line;
    size_t line_no = 0;
    while (std::getline(iss, line)) {
        ++line_no;
        std::string_view sv = trim_sv(line);
        if (sv.empty() || sv.starts_with('#') || sv.starts_with("//") || sv.starts_with(';')) {
            continue;
        }

        const std::string low_line = to_lower_ascii(sv);
        if (low_line.starts_with("name:")) {
            preset.name = std::string(trim_sv(sv.substr(5)));
            continue;
        }
        if (low_line.starts_with("preamp:")) {
            float db = 0.0f;
            if (parse_float_token(sv.substr(7), db)) {
                preset.has_preamp = true;
                preset.preamp_db = db;
            } else {
                preset.warnings.push_back("Line " + std::to_string(line_no) + ": invalid Preamp value");
            }
            continue;
        }
        if (!low_line.starts_with("filter")) {
            continue;
        }

        const size_t colon = sv.find(':');
        if (colon == std::string_view::npos) {
            preset.warnings.push_back("Line " + std::to_string(line_no) + ": missing ':' in Filter line");
            continue;
        }
        std::string_view rest = trim_sv(sv.substr(colon + 1));
        std::istringstream tok_stream{std::string(rest)};
        std::vector<std::string> tokens;
        for (std::string tok; tok_stream >> tok;) {
            tokens.push_back(std::move(tok));
        }
        if (tokens.size() == 1u && to_lower_ascii(tokens[0]) == "none") {
            continue;
        }
        if (tokens.size() < 2u) {
            preset.warnings.push_back("Line " + std::to_string(line_no) + ": incomplete Filter line");
            continue;
        }

        size_t idx = 0;
        bool enabled = true;
        const std::string first_low = to_lower_ascii(tokens[0]);
        if (first_low == "on" || first_low == "true") {
            enabled = true;
            ++idx;
        } else if (first_low == "off" || first_low == "false") {
            enabled = false;
            ++idx;
        }

        if (idx >= tokens.size()) {
            continue;
        }
        const std::string type_tok = to_lower_ascii(tokens[idx]);
        if (type_tok == "none") {
            continue;
        }
        auto parsed_type = parse_filter_type_name(tokens[idx]);
        size_t type_tokens = 1u;
        if (!parsed_type.has_value() && idx + 1u < tokens.size()) {
            parsed_type = parse_filter_type_name(tokens[idx] + "_" + tokens[idx + 1u]);
            if (parsed_type.has_value()) {
                type_tokens = 2u;
            }
        }
        if (!parsed_type.has_value()) {
            preset.warnings.push_back("Line " + std::to_string(line_no) + ": unsupported filter type '" + tokens[idx] + "'");
            continue;
        }
        idx += type_tokens;

        PhonPeqBand band{};
        band.channel_mask = 3u;
        band.enabled = enabled;
        band.type = *parsed_type;
        band.q = default_q_for_type(band.type);
        band.gain_db = 0.0f;

        bool has_fc = false;
        while (idx < tokens.size()) {
            const std::string key = to_lower_ascii(tokens[idx]);
            if (key == "fc" && idx + 1 < tokens.size()) {
                float hz = 0.0f;
                if (parse_float_token(tokens[idx + 1], hz)) {
                    band.frequency_hz = hz;
                    has_fc = true;
                }
                idx += 2;
                if (idx < tokens.size() && to_lower_ascii(tokens[idx]) == "hz") {
                    ++idx;
                }
            } else if (key == "gain" && idx + 1 < tokens.size()) {
                float db = 0.0f;
                if (parse_float_token(tokens[idx + 1], db)) {
                    band.gain_db = db;
                }
                idx += 2;
                if (idx < tokens.size() && to_lower_ascii(tokens[idx]) == "db") {
                    ++idx;
                }
            } else if (key == "q" && idx + 1 < tokens.size()) {
                float qv = 0.0f;
                if (parse_float_token(tokens[idx + 1], qv)) {
                    band.q = qv;
                }
                idx += 2;
            } else if (key == "bw" && idx + 1 < tokens.size()) {
                size_t val_idx = idx + 1;
                if (to_lower_ascii(tokens[val_idx]) == "oct" && val_idx + 1 < tokens.size()) {
                    ++val_idx;
                }
                float bw = 0.0f;
                if (parse_float_token(tokens[val_idx], bw)) {
                    band.q = bw_oct_to_q(bw);
                }
                idx = val_idx + 1;
            } else {
                ++idx;
            }
        }

        if (!has_fc || band.frequency_hz <= 0.0f) {
            if (enabled) {
                preset.warnings.push_back("Line " + std::to_string(line_no) + ": missing or zero Fc frequency");
            }
            continue;
        }
        band.frequency_hz = std::clamp(band.frequency_hz, kPeqMinFreqHz, kPeqMaxFreqHz);
        band.q = std::clamp(band.q, kPeqMinQ, kPeqMaxQ);
        band.gain_db = std::clamp(band.gain_db, kPeqMinGainDb, kPeqMaxGainDb);
        if (!type_uses_gain(band.type)) {
            band.gain_db = 0.0f;
        }
        if (validate_peq_band(band).ok()) {
            raw_bands.push_back(band);
        }
    }

    if (raw_bands.empty()) {
        return Result<AutoEqPreset>::failure(
            ErrorCode::ProtocolError, "No valid ParametricEQ filter bands found");
    }

    finalize_autoeq_preset(preset, raw_bands, max_sections);
    return Result<AutoEqPreset>::success(std::move(preset));
}

Result<AutoEqPreset> parse_autoeq_json(std::string_view json_text, uint8_t max_sections) {
    if (max_sections == 0u || max_sections > kPeqStudioMaxBands) {
        return Result<AutoEqPreset>::failure(ErrorCode::InvalidArgument, "max_sections must be 1..64");
    }

    MiniJsonParser parser(json_text);
    auto root_res = parser.parse();
    if (!root_res.ok()) {
        return Result<AutoEqPreset>::failure(root_res.error.code, root_res.error.message);
    }

    AutoEqPreset preset{};
    preset.format = AutoEqFormat::Json;
    const JsonValue& root = *root_res.value;
    const JsonValue* filters_arr = nullptr;

    if (root.kind == JsonValue::Kind::Array) {
        filters_arr = &root;
    } else if (root.kind == JsonValue::Kind::Object) {
        if (const auto* n = root.find_icase("name"); n && n->kind == JsonValue::Kind::String) {
            preset.name = n->str_val;
        } else if (const auto* t = root.find_icase("title"); t && t->kind == JsonValue::Kind::String) {
            preset.name = t->str_val;
        }
        float preamp = 0.0f;
        if (json_as_float(root.find_icase("preamp"), preamp) ||
            json_as_float(root.find_icase("preamp_db"), preamp) ||
            json_as_float(root.find_icase("preampDb"), preamp)) {
            preset.has_preamp = true;
            preset.preamp_db = preamp;
        }
        filters_arr = root.find_icase("filters");
        if (!filters_arr) { filters_arr = root.find_icase("bands"); }
        if (!filters_arr) { filters_arr = root.find_icase("eq"); }
        if (!filters_arr) { filters_arr = root.find_icase("parametric"); }
    }

    if (!filters_arr || filters_arr->kind != JsonValue::Kind::Array) {
        return Result<AutoEqPreset>::failure(
            ErrorCode::ProtocolError, "JSON preset missing 'filters'/'bands' array");
    }

    std::vector<PhonPeqBand> raw_bands;
    raw_bands.reserve(filters_arr->arr_val.size());

    for (size_t i = 0; i < filters_arr->arr_val.size(); ++i) {
        const JsonValue& item = filters_arr->arr_val[i];
        if (item.kind != JsonValue::Kind::Object) {
            preset.warnings.push_back("Filter[" + std::to_string(i) + "]: expected JSON object");
            continue;
        }

        PhonPeqBand band{};
        band.channel_mask = 3u;
        band.enabled = true;
        band.type = PhonFilterType::Peaking;

        if (const auto* en = item.find_icase("enabled")) {
            (void)json_as_bool(en, band.enabled);
        } else if (const auto* active = item.find_icase("active")) {
            (void)json_as_bool(active, band.enabled);
        } else if (const auto* state = item.find_icase("state")) {
            (void)json_as_bool(state, band.enabled);
        }

        if (const auto* ty = item.find_icase("type")) {
            if (ty->kind == JsonValue::Kind::String) {
                if (to_lower_ascii(trim_sv(ty->str_val)) == "none") {
                    continue;
                }
                auto parsed = parse_filter_type_name(ty->str_val);
                if (!parsed.has_value()) {
                    preset.warnings.push_back(
                        "Filter[" + std::to_string(i) + "]: unsupported type '" + ty->str_val + "'");
                    continue;
                }
                band.type = *parsed;
            } else if (ty->kind == JsonValue::Kind::Number) {
                const int code = static_cast<int>(ty->num_val);
                if (code < 0 || code > 7) {
                    preset.warnings.push_back("Filter[" + std::to_string(i) + "]: invalid numeric filter type");
                    continue;
                }
                band.type = static_cast<PhonFilterType>(code);
            }
        }

        float freq = 0.0f;
        const bool has_freq =
            json_as_float(item.find_icase("fc"), freq) ||
            json_as_float(item.find_icase("freq"), freq) ||
            json_as_float(item.find_icase("frequency"), freq) ||
            json_as_float(item.find_icase("frequency_hz"), freq);
        if (!has_freq || freq <= 0.0f) {
            preset.warnings.push_back("Filter[" + std::to_string(i) + "]: missing or invalid frequency");
            continue;
        }
        band.frequency_hz = std::clamp(freq, kPeqMinFreqHz, kPeqMaxFreqHz);

        float gain = 0.0f;
        if (json_as_float(item.find_icase("gain"), gain) ||
            json_as_float(item.find_icase("gain_db"), gain) ||
            json_as_float(item.find_icase("gainDb"), gain)) {
            band.gain_db = std::clamp(gain, kPeqMinGainDb, kPeqMaxGainDb);
        }
        if (!type_uses_gain(band.type)) {
            band.gain_db = 0.0f;
        }

        float qv = default_q_for_type(band.type);
        float bw = 0.0f;
        if (json_as_float(item.find_icase("q"), qv) ||
            json_as_float(item.find_icase("q_factor"), qv)) {
            band.q = std::clamp(qv, kPeqMinQ, kPeqMaxQ);
        } else if (json_as_float(item.find_icase("bw"), bw) ||
                   json_as_float(item.find_icase("bandwidth"), bw)) {
            band.q = bw_oct_to_q(bw);
        } else {
            band.q = default_q_for_type(band.type);
        }

        float ch_mask = 3.0f;
        if (json_as_float(item.find_icase("channel_mask"), ch_mask)) {
            const int cm = static_cast<int>(ch_mask);
            if (cm >= 1 && cm <= 3) {
                band.channel_mask = static_cast<uint8_t>(cm);
            }
        }

        if (validate_peq_band(band).ok()) {
            raw_bands.push_back(band);
        }
    }

    if (raw_bands.empty()) {
        return Result<AutoEqPreset>::failure(
            ErrorCode::ProtocolError, "No valid filter bands found in JSON preset");
    }

    finalize_autoeq_preset(preset, raw_bands, max_sections);
    return Result<AutoEqPreset>::success(std::move(preset));
}

Result<AutoEqPreset> parse_autoeq_preset(std::string_view text, uint8_t max_sections) {
    const std::string_view trimmed = trim_sv(text);
    if (trimmed.empty()) {
        return Result<AutoEqPreset>::failure(ErrorCode::InvalidArgument, "Empty AutoEQ preset");
    }
    if (trimmed.front() == '{' || trimmed.front() == '[') {
        return parse_autoeq_json(trimmed, max_sections);
    }
    return parse_autoeq_parametric_txt(trimmed, max_sections);
}

std::vector<float> make_log_frequency_grid(size_t count, float min_hz, float max_hz) {
    if (count == 0u) {
        return {};
    }
    min_hz = std::clamp(min_hz, kPeqMinFreqHz, kPeqMaxFreqHz);
    max_hz = std::clamp(max_hz, min_hz, kPeqMaxFreqHz);
    if (count == 1u) {
        return {min_hz};
    }
    std::vector<float> freqs(count);
    const double log_min = std::log10(static_cast<double>(min_hz));
    const double log_max = std::log10(static_cast<double>(max_hz));
    for (size_t i = 0; i < count; ++i) {
        const double t = static_cast<double>(i) / static_cast<double>(count - 1u);
        freqs[i] = static_cast<float>(std::pow(10.0, log_min + t * (log_max - log_min)));
    }
    return freqs;
}

PeqResponsePoint evaluate_peq_band_response(
    const PhonPeqBand& band,
    float frequency_hz,
    float sample_rate_hz) noexcept {
    PeqResponsePoint pt{};
    pt.frequency_hz = frequency_hz;
    const double fs = std::clamp(static_cast<double>(sample_rate_hz), 8000.0, 192000.0);
    if (!band.enabled || !std::isfinite(frequency_hz) || frequency_hz <= 0.0f ||
        static_cast<double>(frequency_hz) >= fs * 0.5) {
        return pt;
    }
    const BiquadCoeffs coeffs = design_rbj_biquad(band, fs);
    const double w = (2.0 * kPi * static_cast<double>(frequency_hz)) / fs;
    const std::complex<double> h = eval_biquad_z(coeffs, w);
    const double mag = std::max(std::abs(h), 1.0e-12);
    pt.magnitude_db = static_cast<float>(20.0 * std::log10(mag));
    pt.phase_deg = static_cast<float>(std::arg(h) * (180.0 / kPi));
    return pt;
}

std::vector<PeqResponsePoint> evaluate_peq_response(
    std::span<const PhonPeqBand> bands,
    float preamp_db,
    std::span<const float> frequencies_hz,
    float sample_rate_hz) {
    const double fs = std::clamp(static_cast<double>(sample_rate_hz), 8000.0, 192000.0);
    const double clamped_preamp = std::isfinite(preamp_db) ? static_cast<double>(preamp_db) : 0.0;

    std::vector<BiquadCoeffs> active_coeffs;
    active_coeffs.reserve(bands.size());
    for (const auto& b : bands) {
        if (b.enabled) {
            active_coeffs.push_back(design_rbj_biquad(b, fs));
        }
    }

    std::vector<PeqResponsePoint> out;
    out.reserve(frequencies_hz.size());
    for (float f : frequencies_hz) {
        PeqResponsePoint pt{};
        pt.frequency_hz = f;
        if (!std::isfinite(f) || f <= 0.0f || static_cast<double>(f) >= fs * 0.5) {
            pt.magnitude_db = static_cast<float>(clamped_preamp);
            out.push_back(pt);
            continue;
        }
        const double w = (2.0 * kPi * static_cast<double>(f)) / fs;
        std::complex<double> total(1.0, 0.0);
        for (const auto& c : active_coeffs) {
            total *= eval_biquad_z(c, w);
        }
        const double mag = std::max(std::abs(total), 1.0e-12);
        pt.magnitude_db = static_cast<float>(clamped_preamp + 20.0 * std::log10(mag));
        pt.phase_deg = static_cast<float>(std::arg(total) * (180.0 / kPi));
        out.push_back(pt);
    }
    return out;
}

float compute_auto_preamp_db(std::span<const PhonPeqBand> bands, float sample_rate_hz) noexcept {
    if (bands.empty()) {
        return 0.0f;
    }
    const double fs = std::clamp(static_cast<double>(sample_rate_hz), 8000.0, 192000.0);
    const double max_f = std::min(20000.0, fs * 0.48);
    std::vector<BiquadCoeffs> active;
    active.reserve(bands.size());
    std::vector<double> probes;
    probes.reserve(240u + bands.size() * 3u);

    const double log_min = std::log10(20.0);
    const double log_max = std::log10(max_f);
    for (size_t i = 0; i < 240u; ++i) {
        const double t = static_cast<double>(i) / 239.0;
        probes.push_back(std::pow(10.0, log_min + t * (log_max - log_min)));
    }
    for (const auto& b : bands) {
        if (!b.enabled) {
            continue;
        }
        active.push_back(design_rbj_biquad(b, fs));
        if (std::isfinite(b.frequency_hz) && b.frequency_hz >= 5.0f &&
            static_cast<double>(b.frequency_hz) < fs * 0.48) {
            const double fc = static_cast<double>(b.frequency_hz);
            probes.push_back(fc);
            const double f_lo = fc * 0.98;
            const double f_hi = fc * 1.02;
            if (f_lo >= 5.0) { probes.push_back(f_lo); }
            if (f_hi < fs * 0.48) { probes.push_back(f_hi); }
        }
    }
    if (active.empty()) {
        return 0.0f;
    }

    double peak_db = 0.0;
    for (double f : probes) {
        const double w = (2.0 * kPi * f) / fs;
        std::complex<double> total(1.0, 0.0);
        for (const auto& c : active) {
            total *= eval_biquad_z(c, w);
        }
        const double db = 20.0 * std::log10(std::max(std::abs(total), 1.0e-12));
        if (db > peak_db) {
            peak_db = db;
        }
    }
    if (peak_db <= 0.0) {
        return 0.0f;
    }
    return static_cast<float>(std::clamp(-peak_db, static_cast<double>(kPeqMinPreampDb), 0.0));
}

// ============================================================================
// PeqStudioSession Implementation
// ============================================================================

PeqStudioSession::PeqStudioSession(uint8_t max_hardware_bands)
    : max_hardware_bands_(std::clamp<uint8_t>(max_hardware_bands, 1u, kPeqStudioMaxBands)) {
    saved_ = live_;
}

PeqLayer* PeqStudioSession::find_layer_mut(uint32_t layer_id) noexcept {
    for (auto& layer : live_.layers) {
        if (layer.id == layer_id) {
            return &layer;
        }
    }
    return nullptr;
}

const PeqLayer* PeqStudioSession::find_layer(uint32_t layer_id) const noexcept {
    for (const auto& layer : live_.layers) {
        if (layer.id == layer_id) {
            return &layer;
        }
    }
    return nullptr;
}

Result<uint32_t> PeqStudioSession::add_layer(std::string name, PeqLayerKind kind) {
    if (live_.layers.size() >= kPeqStudioMaxLayers) {
        return Result<uint32_t>::failure(ErrorCode::InvalidArgument, "Maximum PEQ layer count reached");
    }
    if (name.empty()) {
        name = "Layer " + std::to_string(next_layer_id_);
    }
    PeqLayer layer{};
    layer.id = next_layer_id_++;
    layer.name = std::move(name);
    layer.kind = kind;
    layer.enabled = true;
    live_.layers.push_back(std::move(layer));
    dirty_ = true;
    return Result<uint32_t>::success(live_.layers.back().id);
}

Result<void> PeqStudioSession::remove_layer(uint32_t layer_id) {
    const auto it = std::find_if(live_.layers.begin(), live_.layers.end(),
                                 [layer_id](const PeqLayer& l) { return l.id == layer_id; });
    if (it == live_.layers.end()) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ layer not found");
    }
    if (solo_target_.has_value() && solo_target_->layer_id == layer_id) {
        solo_target_.reset();
    }
    live_.layers.erase(it);
    dirty_ = true;
    return Result<void>::success();
}

Result<void> PeqStudioSession::rename_layer(uint32_t layer_id, std::string name) {
    auto* layer = find_layer_mut(layer_id);
    if (!layer) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ layer not found");
    }
    if (name.empty()) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Layer name cannot be empty");
    }
    layer->name = std::move(name);
    dirty_ = true;
    return Result<void>::success();
}

Result<void> PeqStudioSession::set_layer_enabled(uint32_t layer_id, bool enabled) {
    auto* layer = find_layer_mut(layer_id);
    if (!layer) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ layer not found");
    }
    if (layer->enabled != enabled) {
        layer->enabled = enabled;
        dirty_ = true;
    }
    return Result<void>::success();
}

Result<void> PeqStudioSession::set_layer_preamp(uint32_t layer_id, float preamp_db) {
    auto* layer = find_layer_mut(layer_id);
    if (!layer) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ layer not found");
    }
    if (!std::isfinite(preamp_db) || preamp_db < kPeqMinPreampDb || preamp_db > kPeqMaxPreampDb) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Layer preamp out of range (-36..+18 dB)");
    }
    layer->preamp_db = preamp_db;
    dirty_ = true;
    return Result<void>::success();
}

Result<uint32_t> PeqStudioSession::add_band(uint32_t layer_id, const PhonPeqBand& band) {
    auto* layer = find_layer_mut(layer_id);
    if (!layer) {
        return Result<uint32_t>::failure(ErrorCode::InvalidArgument, "PEQ layer not found");
    }
    if (auto valid = validate_peq_band(band); !valid.ok()) {
        return Result<uint32_t>::failure(valid.error.code, valid.error.message);
    }
    if (total_allocated_bands() >= max_hardware_bands_) {
        return Result<uint32_t>::failure(
            ErrorCode::InvalidArgument, "Shared 64-band PEQ hardware budget exhausted");
    }
    PeqStudioBand sb{};
    sb.id = next_band_id_++;
    sb.channel_mask = band.channel_mask;
    sb.enabled = band.enabled;
    sb.type = band.type;
    sb.frequency_hz = band.frequency_hz;
    sb.q = band.q;
    sb.gain_db = type_uses_gain(band.type) ? band.gain_db : 0.0f;
    layer->bands.push_back(sb);
    dirty_ = true;
    return Result<uint32_t>::success(sb.id);
}

Result<void> PeqStudioSession::update_band(uint32_t layer_id, uint32_t band_id, const PhonPeqBand& band) {
    auto* layer = find_layer_mut(layer_id);
    if (!layer) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ layer not found");
    }
    if (auto valid = validate_peq_band(band); !valid.ok()) {
        return valid;
    }
    for (auto& sb : layer->bands) {
        if (sb.id == band_id) {
            sb.channel_mask = band.channel_mask;
            sb.enabled = band.enabled;
            sb.type = band.type;
            sb.frequency_hz = band.frequency_hz;
            sb.q = band.q;
            sb.gain_db = type_uses_gain(band.type) ? band.gain_db : 0.0f;
            dirty_ = true;
            return Result<void>::success();
        }
    }
    return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ band not found");
}

Result<void> PeqStudioSession::remove_band(uint32_t layer_id, uint32_t band_id) {
    auto* layer = find_layer_mut(layer_id);
    if (!layer) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ layer not found");
    }
    const auto it = std::find_if(layer->bands.begin(), layer->bands.end(),
                                 [band_id](const PeqStudioBand& b) { return b.id == band_id; });
    if (it == layer->bands.end()) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "PEQ band not found");
    }
    if (solo_target_.has_value() && solo_target_->layer_id == layer_id && solo_target_->band_id == band_id) {
        solo_target_.reset();
    }
    layer->bands.erase(it);
    dirty_ = true;
    return Result<void>::success();
}

Result<uint32_t> PeqStudioSession::import_autoeq_layer(
    std::string name,
    const AutoEqPreset& preset,
    PeqLayerKind kind,
    bool replace_existing_of_kind) {
    if (preset.bands.empty()) {
        return Result<uint32_t>::failure(ErrorCode::InvalidArgument, "AutoEQ preset has no bands");
    }
    if (replace_existing_of_kind) {
        live_.layers.erase(
            std::remove_if(live_.layers.begin(), live_.layers.end(),
                           [&](const PeqLayer& l) {
                               if (l.kind == kind) {
                                   if (solo_target_.has_value() && solo_target_->layer_id == l.id) {
                                       solo_target_.reset();
                                   }
                                   return true;
                               }
                               return false;
                           }),
            live_.layers.end());
    }

    const uint8_t budget = remaining_band_budget();
    if (budget == 0u) {
        return Result<uint32_t>::failure(
            ErrorCode::InvalidArgument, "No remaining PEQ band budget to import layer");
    }

    std::string layer_name = !name.empty() ? std::move(name) : (!preset.name.empty() ? preset.name : "AutoEQ Import");
    auto layer_res = add_layer(std::move(layer_name), kind);
    if (!layer_res.ok()) {
        return layer_res;
    }
    const uint32_t layer_id = *layer_res.value;
    auto* layer = find_layer_mut(layer_id);
    if (!layer) {
        return Result<uint32_t>::failure(ErrorCode::ProtocolError, "Internal layer lookup error");
    }
    layer->preamp_db = std::clamp(preset.preamp_db, kPeqMinPreampDb, kPeqMaxPreampDb);

    const auto fitted = fit_peq_bands_to_limit(preset.bands, budget);
    for (const auto& b : fitted) {
        PeqStudioBand sb{};
        sb.id = next_band_id_++;
        sb.channel_mask = b.channel_mask;
        sb.enabled = b.enabled;
        sb.type = b.type;
        sb.frequency_hz = b.frequency_hz;
        sb.q = b.q;
        sb.gain_db = type_uses_gain(b.type) ? b.gain_db : 0.0f;
        layer->bands.push_back(sb);
    }
    dirty_ = true;
    return Result<uint32_t>::success(layer_id);
}

void PeqStudioSession::set_auto_preamp(bool enabled) noexcept {
    if (live_.auto_preamp_enabled != enabled) {
        live_.auto_preamp_enabled = enabled;
        dirty_ = true;
    }
}

void PeqStudioSession::set_manual_preamp(float left_db, float right_db) noexcept {
    if (std::isfinite(left_db)) {
        live_.manual_preamp_left_db = std::clamp(left_db, kPeqMinPreampDb, kPeqMaxPreampDb);
    }
    if (std::isfinite(right_db)) {
        live_.manual_preamp_right_db = std::clamp(right_db, kPeqMinPreampDb, kPeqMaxPreampDb);
    }
    dirty_ = true;
}

void PeqStudioSession::set_global_bypass(bool bypass) noexcept {
    if (live_.global_bypass != bypass) {
        live_.global_bypass = bypass;
        dirty_ = true;
    }
}

Result<void> PeqStudioSession::set_solo_band(uint32_t layer_id, uint32_t band_id) {
    const auto* layer = find_layer(layer_id);
    if (!layer) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Solo layer not found");
    }
    const bool found = std::any_of(layer->bands.begin(), layer->bands.end(),
                                   [band_id](const PeqStudioBand& b) { return b.id == band_id; });
    if (!found) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Solo band not found");
    }
    solo_target_ = PeqSoloTarget{layer_id, band_id};
    return Result<void>::success();
}

uint8_t PeqStudioSession::total_allocated_bands() const noexcept {
    size_t total = 0;
    for (const auto& layer : live_.layers) {
        total += layer.bands.size();
    }
    return static_cast<uint8_t>(std::min<size_t>(total, 255u));
}

uint8_t PeqStudioSession::active_band_count() const noexcept {
    if (live_.global_bypass) {
        return 0u;
    }
    return static_cast<uint8_t>(collect_effective_active_bands().size());
}

uint8_t PeqStudioSession::remaining_band_budget() const noexcept {
    const uint8_t used = total_allocated_bands();
    return (used >= max_hardware_bands_) ? 0u : static_cast<uint8_t>(max_hardware_bands_ - used);
}

void PeqStudioSession::mark_saved_to_flash() {
    saved_ = live_;
    dirty_ = false;
}

void PeqStudioSession::revert_to_saved() {
    live_ = saved_;
    solo_target_.reset();
    dirty_ = false;
}

std::vector<PhonPeqBand> PeqStudioSession::collect_effective_active_bands() const {
    std::vector<PhonPeqBand> out;
    if (live_.global_bypass) {
        return out;
    }
    out.reserve(max_hardware_bands_);

    if (solo_target_.has_value()) {
        for (const auto& layer : live_.layers) {
            if (layer.id != solo_target_->layer_id) {
                continue;
            }
            for (const auto& sb : layer.bands) {
                if (sb.id == solo_target_->band_id) {
                    PhonPeqBand hw{};
                    hw.index = 0;
                    hw.channel_mask = sb.channel_mask;
                    hw.enabled = true;
                    hw.type = sb.type;
                    hw.frequency_hz = sb.frequency_hz;
                    hw.q = sb.q;
                    hw.gain_db = sb.gain_db;
                    out.push_back(hw);
                    return out;
                }
            }
        }
    }

    for (const auto& layer : live_.layers) {
        if (!layer.enabled) {
            continue;
        }
        for (const auto& sb : layer.bands) {
            if (!sb.enabled) {
                continue;
            }
            if (out.size() >= max_hardware_bands_) {
                return out;
            }
            PhonPeqBand hw{};
            hw.index = static_cast<uint8_t>(out.size());
            hw.channel_mask = sb.channel_mask;
            hw.enabled = true;
            hw.type = sb.type;
            hw.frequency_hz = sb.frequency_hz;
            hw.q = sb.q;
            hw.gain_db = sb.gain_db;
            out.push_back(hw);
        }
    }
    return out;
}

float PeqStudioSession::auto_preamp_preview_db(float sample_rate_hz) const noexcept {
    if (live_.global_bypass) {
        return 0.0f;
    }
    const auto active = collect_effective_active_bands();
    return compute_auto_preamp_db(active, sample_rate_hz);
}

float PeqStudioSession::effective_preamp_left_db(float sample_rate_hz) const noexcept {
    if (live_.global_bypass) {
        return 0.0f;
    }
    if (live_.auto_preamp_enabled) {
        return auto_preamp_preview_db(sample_rate_hz);
    }
    float layer_sum = 0.0f;
    if (!solo_target_.has_value()) {
        for (const auto& layer : live_.layers) {
            if (layer.enabled) {
                layer_sum += layer.preamp_db;
            }
        }
    }
    return std::clamp(live_.manual_preamp_left_db + layer_sum, kPeqMinPreampDb, kPeqMaxPreampDb);
}

float PeqStudioSession::effective_preamp_right_db(float sample_rate_hz) const noexcept {
    if (live_.global_bypass) {
        return 0.0f;
    }
    if (live_.auto_preamp_enabled) {
        return auto_preamp_preview_db(sample_rate_hz);
    }
    float layer_sum = 0.0f;
    if (!solo_target_.has_value()) {
        for (const auto& layer : live_.layers) {
            if (layer.enabled) {
                layer_sum += layer.preamp_db;
            }
        }
    }
    return std::clamp(live_.manual_preamp_right_db + layer_sum, kPeqMinPreampDb, kPeqMaxPreampDb);
}

PeqCompiledPlan PeqStudioSession::compile(float sample_rate_hz) const {
    PeqCompiledPlan plan{};
    plan.bypassed = live_.global_bypass;
    plan.solo_active = solo_target_.has_value() && !live_.global_bypass;

    auto active = collect_effective_active_bands();
    plan.active_band_count = static_cast<uint8_t>(active.size());
    plan.preamp_left_db = effective_preamp_left_db(sample_rate_hz);
    plan.preamp_right_db = effective_preamp_right_db(sample_rate_hz);
    plan.bands = std::move(active);

    // Disable any trailing hardware slots that were previously populated
    const uint8_t clear_up_to = std::min<uint8_t>(last_pushed_hw_slots_, max_hardware_bands_);
    for (uint8_t idx = plan.active_band_count; idx < clear_up_to; ++idx) {
        PhonPeqBand off{};
        off.index = idx;
        off.channel_mask = 3u;
        off.enabled = false;
        off.type = PhonFilterType::Peaking;
        off.frequency_hz = 1000.0f;
        off.q = 1.0f;
        off.gain_db = 0.0f;
        plan.bands.push_back(off);
    }
    return plan;
}

std::vector<PeqResponsePoint> PeqStudioSession::evaluate_response(
    std::span<const float> frequencies_hz,
    float sample_rate_hz) const {
    const auto plan = compile(sample_rate_hz);
    return evaluate_peq_response(plan.bands, plan.preamp_left_db, frequencies_hz, sample_rate_hz);
}

namespace {

bool peq_band_equal(const PhonPeqBand& a, const PhonPeqBand& b) noexcept {
    return a.index == b.index &&
           a.channel_mask == b.channel_mask &&
           a.enabled == b.enabled &&
           a.type == b.type &&
           std::fabs(a.frequency_hz - b.frequency_hz) < 1.0e-3f &&
           std::fabs(a.q - b.q) < 1.0e-4f &&
           std::fabs(a.gain_db - b.gain_db) < 1.0e-3f;
}

} // namespace

void PeqStudioSession::record_pushed_plan(const PeqCompiledPlan& plan) {
    last_pushed_hw_slots_ = plan.active_band_count;
    has_last_pushed_ = true;
    for (uint8_t i = 0; i < kPeqStudioMaxBands; ++i) {
        PhonPeqBand off{};
        off.index = i;
        off.channel_mask = 3u;
        off.enabled = false;
        last_pushed_bands_[i] = off;
    }
    for (const auto& b : plan.bands) {
        if (b.index < kPeqStudioMaxBands) {
            last_pushed_bands_[b.index] = b;
        }
    }
}

PhonPeqDeltaRequest PeqStudioSession::build_delta_request(float sample_rate_hz, bool force_full) const {
    const PeqCompiledPlan plan = compile(sample_rate_hz);
    PhonPeqDeltaRequest req{};
    req.flags = 0u;
    if (plan.bypassed) { req.flags |= PhonPeqStudioFlags::GlobalBypass; }
    if (live_.auto_preamp_enabled) {
        // Firmware computes Auto-Preamp once on-device; omit ApplyPreamp and zero manual fields
        // so -auto_db is never double-counted into manual_preamp.
        req.flags |= PhonPeqStudioFlags::AutoPreamp;
        req.preamp_left_db = 0.0f;
        req.preamp_right_db = 0.0f;
    } else {
        req.flags |= PhonPeqStudioFlags::ApplyPreamp;
        req.preamp_left_db = plan.preamp_left_db;
        req.preamp_right_db = plan.preamp_right_db;
    }
    if (force_full || !has_last_pushed_) { req.flags |= PhonPeqStudioFlags::ReplaceAll; }
    req.solo_mode = plan.solo_active ? PhonPeqSoloMode::Isolate : PhonPeqSoloMode::Off;
    req.solo_slot = 0;

    std::array<PhonPeqBand, kPeqStudioMaxBands> desired{};
    for (uint8_t i = 0; i < kPeqStudioMaxBands; ++i) {
        desired[i].index = i;
        desired[i].channel_mask = 3u;
        desired[i].enabled = false;
    }
    for (const auto& b : plan.bands) {
        if (b.index < kPeqStudioMaxBands) {
            desired[b.index] = b;
        }
    }

    if (force_full || !has_last_pushed_) {
        req.bands = plan.bands;
    } else {
        const uint8_t scan_limit = std::max<uint8_t>(
            plan.active_band_count,
            std::min<uint8_t>(last_pushed_hw_slots_, max_hardware_bands_));
        for (uint8_t i = 0; i < scan_limit; ++i) {
            if (!peq_band_equal(desired[i], last_pushed_bands_[i])) {
                req.bands.push_back(desired[i]);
            }
        }
    }
    return req;
}

Result<uint32_t> PeqStudioSession::apply_live_to_phon(
    PhonGattClient& client,
    uint32_t sample_rate_hz,
    uint32_t timeout_ms) {
    const float eval_sr = (sample_rate_hz > 0u) ? static_cast<float>(sample_rate_hz) : 48000.0f;
    const PeqCompiledPlan plan = compile(eval_sr);

    // Fast path: use single-packet 0x14 when supported (or not known unsupported) and diff <= 30 bands
    const auto caps = client.cached_capabilities();
    const bool allow_fast_0x14 = (!caps.has_value()) || caps->has_feature(PhonFeatureFlags::PeqStudioFastDelta);
    if (allow_fast_0x14 && sample_rate_hz == 0u) {
        auto delta = build_delta_request(eval_sr, false);
        if (delta.bands.size() <= 30u) {
            auto fast_res = client.apply_peq_studio_delta(delta, timeout_ms);
            if (fast_res.ok()) {
                record_pushed_plan(plan);
                return Result<uint32_t>::success(fast_res.value->sample_rate_hz);
            }
            if (fast_res.error.code != ErrorCode::DeviceRejected || fast_res.error.device_status != 0x05u) {
                return Result<uint32_t>::failure(
                    fast_res.error.code, fast_res.error.message, fast_res.error.device_status);
            }
            // Firmware returned ERR_UNKNOWN_OP (0x05): fall back seamlessly to legacy 0x10..0x12
        }
    }

    auto pre_res = client.set_peq_preamp(plan.preamp_left_db, plan.preamp_right_db, timeout_ms);
    if (!pre_res.ok()) {
        return Result<uint32_t>::failure(pre_res.error.code, pre_res.error.message, pre_res.error.device_status);
    }

    constexpr size_t kMaxBatch = 31u;
    for (size_t off = 0; off < plan.bands.size(); off += kMaxBatch) {
        const size_t n = std::min(kMaxBatch, plan.bands.size() - off);
        auto batch_res = client.set_peq_bands(
            std::span<const PhonPeqBand>(plan.bands.data() + off, n), timeout_ms);
        if (!batch_res.ok()) {
            return Result<uint32_t>::failure(
                batch_res.error.code, batch_res.error.message, batch_res.error.device_status);
        }
    }

    auto commit_res = client.commit_peq(sample_rate_hz, timeout_ms);
    if (commit_res.ok()) {
        record_pushed_plan(plan);
    }
    return commit_res;
}

void PeqStudioSession::apply_live_conflated(
    PhonGattClient& client,
    float sample_rate_hz,
    uint32_t timeout_ms) {
    const float eval_sr = (sample_rate_hz > 0.0f) ? sample_rate_hz : 48000.0f;
    const PeqCompiledPlan plan = compile(eval_sr);
    auto delta = build_delta_request(eval_sr, false);
    record_pushed_plan(plan);
    client.submit_peq_delta_conflated(std::move(delta), timeout_ms);
}

Result<PhonPeqStudioAck> PeqStudioSession::save_to_flash_phon(
    PhonGattClient& client, uint32_t timeout_ms) {
    auto res = client.save_peq_studio_to_flash(timeout_ms);
    if (res.ok()) {
        mark_saved_to_flash();
    }
    return res;
}

Result<PhonPeqStudioAck> PeqStudioSession::revert_on_phon(
    PhonGattClient& client, uint32_t timeout_ms) {
    auto res = client.revert_peq_studio(timeout_ms);
    if (res.ok()) {
        revert_to_saved();
        has_last_pushed_ = false;
    }
    return res;
}

Result<PhonPeqStudioAck> PeqStudioSession::reset_flat_on_phon(
    PhonGattClient& client, uint32_t timeout_ms) {
    auto res = client.reset_peq_studio_flat(timeout_ms);
    if (res.ok()) {
        live_.layers.clear();
        live_.global_bypass = false;
        solo_target_.reset();
        dirty_ = true;
        has_last_pushed_ = false;
        last_pushed_hw_slots_ = 0u;
    }
    return res;
}

// ============================================================================
// Psychoacoustics Model (C1–C3)
// ============================================================================

PsychoacousticsConfig default_psychoacoustics_config() noexcept {
    return PsychoacousticsConfig{};
}

Result<void> validate_psychoacoustics_config(const PsychoacousticsConfig& cfg) {
    if (cfg.loudness.reference_spl_db < 60u || cfg.loudness.reference_spl_db > 95u) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Fletcher-Munson reference_spl_db must be 60..95");
    }
    if (cfg.loudness.listening_volume_pct > 100u && cfg.loudness.listening_volume_pct != 0xFFu) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Fletcher-Munson listening_volume_pct must be 0..100 or 255");
    }
    if (!std::isfinite(cfg.loudness.strength) || cfg.loudness.strength < 0.0f || cfg.loudness.strength > 1.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Fletcher-Munson strength must be 0.0..1.0");
    }
    if (static_cast<uint8_t>(cfg.spatial.bs2b_preset) > static_cast<uint8_t>(Bs2bPreset::Custom)) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Invalid BS2B preset");
    }
    if (cfg.spatial.crossfeed_fcut_hz < 300u || cfg.spatial.crossfeed_fcut_hz > 2000u) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "BS2B crossfeed_fcut_hz must be 300..2000 Hz");
    }
    if (!std::isfinite(cfg.spatial.crossfeed_feed_db) ||
        cfg.spatial.crossfeed_feed_db < 1.0f || cfg.spatial.crossfeed_feed_db > 15.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "BS2B crossfeed_feed_db must be 1.0..15.0 dB");
    }
    if (!std::isfinite(cfg.spatial.stereo_width) ||
        cfg.spatial.stereo_width < 0.0f || cfg.spatial.stereo_width > 2.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Mid/Side stereo_width must be 0.0..2.0");
    }
    if (!std::isfinite(cfg.harmonics.tube_drive) ||
        cfg.harmonics.tube_drive < 0.0f || cfg.harmonics.tube_drive > 1.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Tube drive must be 0.0..1.0");
    }
    if (!std::isfinite(cfg.harmonics.tube_even_bias) ||
        cfg.harmonics.tube_even_bias < 0.0f || cfg.harmonics.tube_even_bias > 1.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Tube even bias must be 0.0..1.0");
    }
    if (!std::isfinite(cfg.harmonics.tube_blend) ||
        cfg.harmonics.tube_blend < 0.0f || cfg.harmonics.tube_blend > 1.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Tube blend must be 0.0..1.0");
    }
    if (cfg.harmonics.psycho_bass_cutoff_hz < 40u || cfg.harmonics.psycho_bass_cutoff_hz > 160u) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Psycho-bass cutoff must be 40..160 Hz");
    }
    if (!std::isfinite(cfg.harmonics.psycho_bass_blend) ||
        cfg.harmonics.psycho_bass_blend < 0.0f || cfg.harmonics.psycho_bass_blend > 1.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Psycho-bass blend must be 0.0..1.0");
    }
    if (!std::isfinite(cfg.harmonics.psycho_bass_drive) ||
        cfg.harmonics.psycho_bass_drive < 0.5f || cfg.harmonics.psycho_bass_drive > 2.0f) {
        return Result<void>::failure(ErrorCode::InvalidArgument, "Psycho-bass drive must be 0.5..2.0");
    }
    return Result<void>::success();
}

void apply_bs2b_preset(SpatialCrossfeedConfig& spatial, Bs2bPreset preset) noexcept {
    spatial.bs2b_preset = preset;
    switch (preset) {
        case Bs2bPreset::Off:
            break;
        case Bs2bPreset::Default700Hz:
            spatial.crossfeed_fcut_hz = 700u;
            spatial.crossfeed_feed_db = 4.5f;
            break;
        case Bs2bPreset::Cmoy:
            spatial.crossfeed_fcut_hz = 700u;
            spatial.crossfeed_feed_db = 6.0f;
            break;
        case Bs2bPreset::JMeier:
            spatial.crossfeed_fcut_hz = 650u;
            spatial.crossfeed_feed_db = 9.5f;
            break;
        case Bs2bPreset::Custom:
            spatial.crossfeed_fcut_hz = std::clamp<uint16_t>(spatial.crossfeed_fcut_hz, 300u, 2000u);
            spatial.crossfeed_feed_db = std::clamp(spatial.crossfeed_feed_db, 1.0f, 15.0f);
            break;
    }
}

std::vector<PhonPeqBand> synthesize_fletcher_munson_bands(const FletcherMunsonConfig& config) {
    if (!config.enabled || config.strength <= 0.001f || config.listening_volume_pct >= 90u) {
        return {};
    }
    const float vol_norm = std::clamp(static_cast<float>(config.listening_volume_pct) / 100.0f, 0.0f, 1.0f);
    // Reference listening level around ~85% volume (~reference_spl_db); quieter levels need progressive LF/HF boost
    const float deficit = std::clamp((0.88f - vol_norm) / 0.88f, 0.0f, 1.0f);
    const float ref_scale = std::clamp(static_cast<float>(config.reference_spl_db) / 80.0f, 0.75f, 1.2f);
    const float amount = deficit * std::clamp(config.strength, 0.0f, 1.0f) * ref_scale;

    const float bass_boost_db = std::clamp(amount * 9.0f, 0.0f, 12.0f);
    const float treble_boost_db = std::clamp(amount * 4.5f, 0.0f, 6.0f);
    if (bass_boost_db < 0.1f && treble_boost_db < 0.1f) {
        return {};
    }

    std::vector<PhonPeqBand> bands;
    bands.reserve(2);
    PhonPeqBand low_shelf{};
    low_shelf.index = 0;
    low_shelf.channel_mask = 3u;
    low_shelf.enabled = true;
    low_shelf.type = PhonFilterType::LowShelf;
    low_shelf.frequency_hz = 85.0f;
    low_shelf.q = 0.65f;
    low_shelf.gain_db = bass_boost_db;
    bands.push_back(low_shelf);

    PhonPeqBand high_shelf{};
    high_shelf.index = 1;
    high_shelf.channel_mask = 3u;
    high_shelf.enabled = true;
    high_shelf.type = PhonFilterType::HighShelf;
    high_shelf.frequency_hz = 9500.0f;
    high_shelf.q = 0.707f;
    high_shelf.gain_db = treble_boost_db;
    bands.push_back(high_shelf);
    return bands;
}

// ============================================================================
// Short Partitioned Stereo Convolver IR Parser & Normalizer (.wav / .irs, C4)
// ============================================================================

namespace {

uint16_t wav_rd_le16(std::span<const uint8_t> d, size_t off) noexcept {
    return static_cast<uint16_t>(d[off]) | static_cast<uint16_t>(d[off + 1] << 8u);
}

uint32_t wav_rd_le32(std::span<const uint8_t> d, size_t off) noexcept {
    return static_cast<uint32_t>(d[off]) |
           (static_cast<uint32_t>(d[off + 1]) << 8u) |
           (static_cast<uint32_t>(d[off + 2]) << 16u) |
           (static_cast<uint32_t>(d[off + 3]) << 24u);
}

uint64_t wav_rd_le64(std::span<const uint8_t> d, size_t off) noexcept {
    return static_cast<uint64_t>(wav_rd_le32(d, off)) |
           (static_cast<uint64_t>(wav_rd_le32(d, off + 4u)) << 32u);
}

uint16_t ir_crc16_xmodem(std::span<const uint8_t> data) noexcept {
    uint16_t crc = 0x0000u;
    for (uint8_t byte : data) {
        crc ^= static_cast<uint16_t>(byte) << 8u;
        for (int bit = 0; bit < 8; ++bit) {
            crc = static_cast<uint16_t>((crc & 0x8000u) ? ((crc << 1u) ^ 0x1021u) : (crc << 1u));
        }
    }
    return crc;
}

float catmull_rom(float y0, float y1, float y2, float y3, float t) noexcept {
    const float t2 = t * t;
    const float t3 = t2 * t;
    return 0.5f * ((2.0f * y1) +
                   (-y0 + y2) * t +
                   (2.0f * y0 - 5.0f * y1 + 4.0f * y2 - y3) * t2 +
                   (-y0 + 3.0f * y1 - 3.0f * y2 + y3) * t3);
}

} // namespace

std::vector<uint8_t> encode_impulse_response_pcm_le16(const ImpulseResponse& ir) {
    std::vector<uint8_t> out;
    out.reserve(ir.pcm_i16.size() * 2u);
    for (int16_t s : ir.pcm_i16) {
        const uint16_t u = static_cast<uint16_t>(s);
        out.push_back(static_cast<uint8_t>(u & 0xFFu));
        out.push_back(static_cast<uint8_t>((u >> 8u) & 0xFFu));
    }
    return out;
}

Result<ImpulseResponse> parse_impulse_response_wav(
    std::span<const uint8_t> wav_or_irs_bytes,
    uint16_t max_taps,
    uint32_t target_sample_rate_hz,
    bool normalize) {
    if (wav_or_irs_bytes.size() < 44u) {
        return Result<ImpulseResponse>::failure(ErrorCode::InvalidArgument, "WAV/IRS file too short");
    }
    if (max_taps == 0u || max_taps > kConvolverMaxTaps) {
        return Result<ImpulseResponse>::failure(ErrorCode::InvalidArgument, "max_taps must be 1..1024");
    }
    if (target_sample_rate_hz < 8000u || target_sample_rate_hz > 192000u) {
        return Result<ImpulseResponse>::failure(ErrorCode::InvalidArgument, "target_sample_rate_hz out of range");
    }
    if (wav_or_irs_bytes[0] != 'R' || wav_or_irs_bytes[1] != 'I' ||
        wav_or_irs_bytes[2] != 'F' || wav_or_irs_bytes[3] != 'F' ||
        wav_or_irs_bytes[8] != 'W' || wav_or_irs_bytes[9] != 'A' ||
        wav_or_irs_bytes[10] != 'V' || wav_or_irs_bytes[11] != 'E') {
        return Result<ImpulseResponse>::failure(ErrorCode::ProtocolError, "Not a RIFF WAVE (.wav/.irs) container");
    }

    bool has_fmt = false;
    uint16_t audio_format = 0;
    uint16_t num_channels = 0;
    uint32_t src_rate = 0;
    uint16_t bits_per_sample = 0;
    uint16_t block_align = 0;

    bool has_data = false;
    size_t data_offset = 0;
    size_t data_size = 0;

    size_t pos = 12u;
    while (pos + 8u <= wav_or_irs_bytes.size()) {
        const uint32_t chunk_id = wav_rd_le32(wav_or_irs_bytes, pos);
        const uint32_t chunk_sz = wav_rd_le32(wav_or_irs_bytes, pos + 4u);
        pos += 8u;
        const size_t avail = wav_or_irs_bytes.size() - pos;
        const size_t bounded_sz = std::min<size_t>(chunk_sz, avail);

        // "fmt " = 0x20746D66 LE
        if (chunk_id == 0x20746D66u && bounded_sz >= 16u) {
            audio_format = wav_rd_le16(wav_or_irs_bytes, pos + 0u);
            num_channels = wav_rd_le16(wav_or_irs_bytes, pos + 2u);
            src_rate = wav_rd_le32(wav_or_irs_bytes, pos + 4u);
            block_align = wav_rd_le16(wav_or_irs_bytes, pos + 12u);
            bits_per_sample = wav_rd_le16(wav_or_irs_bytes, pos + 14u);
            if (audio_format == 0xFFFEu && bounded_sz >= 40u) {
                audio_format = wav_rd_le16(wav_or_irs_bytes, pos + 24u);
            }
            has_fmt = true;
        } else if (chunk_id == 0x61746164u) { // "data"
            data_offset = pos;
            data_size = bounded_sz;
            has_data = true;
        }

        const size_t step = static_cast<size_t>(chunk_sz) + (chunk_sz & 1u);
        if (step > avail) {
            break;
        }
        pos += step;
    }

    if (!has_fmt || !has_data || data_size == 0u) {
        return Result<ImpulseResponse>::failure(ErrorCode::ProtocolError, "WAV/IRS missing fmt or data chunk");
    }
    if (num_channels == 0u || num_channels > 8u || src_rate < 8000u || src_rate > 192000u) {
        return Result<ImpulseResponse>::failure(ErrorCode::ProtocolError, "Unsupported WAV/IRS channel count or sample rate");
    }
    const bool is_pcm = (audio_format == 1u) &&
                        (bits_per_sample == 8u || bits_per_sample == 16u ||
                         bits_per_sample == 24u || bits_per_sample == 32u);
    const bool is_float = (audio_format == 3u) && (bits_per_sample == 32u || bits_per_sample == 64u);
    if (!is_pcm && !is_float) {
        return Result<ImpulseResponse>::failure(ErrorCode::ProtocolError, "Unsupported WAV/IRS sample format");
    }

    const size_t bytes_per_sample = bits_per_sample / 8u;
    const size_t frame_bytes = (block_align >= bytes_per_sample * num_channels)
        ? static_cast<size_t>(block_align)
        : (bytes_per_sample * num_channels);
    if (frame_bytes == 0u) {
        return Result<ImpulseResponse>::failure(ErrorCode::ProtocolError, "Invalid WAV/IRS frame alignment");
    }

    const size_t src_frames = data_size / frame_bytes;
    if (src_frames == 0u) {
        return Result<ImpulseResponse>::failure(ErrorCode::ProtocolError, "WAV/IRS contains zero audio frames");
    }

    // Cap decode window before resampling so huge files don't blow memory
    const double ratio = static_cast<double>(target_sample_rate_hz) / static_cast<double>(src_rate);
    const size_t max_src_needed = static_cast<size_t>(
        std::ceil(static_cast<double>(max_taps + 16u) / std::max(ratio, 0.05)));
    const size_t decode_frames = std::min(src_frames, std::max<size_t>(max_src_needed, 64u));
    const uint8_t out_channels = (num_channels >= 2u) ? 2u : 1u;

    std::vector<float> decoded(decode_frames * out_channels, 0.0f);
    for (size_t f = 0; f < decode_frames; ++f) {
        const size_t fbase = data_offset + f * frame_bytes;
        for (uint8_t ch = 0; ch < out_channels; ++ch) {
            const size_t off = fbase + static_cast<size_t>(ch) * bytes_per_sample;
            float sample = 0.0f;
            if (is_pcm) {
                if (bits_per_sample == 8u) {
                    sample = (static_cast<float>(wav_or_irs_bytes[off]) - 128.0f) / 128.0f;
                } else if (bits_per_sample == 16u) {
                    const int16_t v = static_cast<int16_t>(wav_rd_le16(wav_or_irs_bytes, off));
                    sample = static_cast<float>(v) / 32768.0f;
                } else if (bits_per_sample == 24u) {
                    int32_t v = static_cast<int32_t>(wav_or_irs_bytes[off]) |
                                (static_cast<int32_t>(wav_or_irs_bytes[off + 1u]) << 8) |
                                (static_cast<int32_t>(wav_or_irs_bytes[off + 2u]) << 16);
                    if ((v & 0x00800000) != 0) { v |= static_cast<int32_t>(0xFF000000u); }
                    sample = static_cast<float>(v) / 8388608.0f;
                } else {
                    const int32_t v = static_cast<int32_t>(wav_rd_le32(wav_or_irs_bytes, off));
                    sample = static_cast<float>(static_cast<double>(v) / 2147483648.0);
                }
            } else if (bits_per_sample == 32u) {
                const uint32_t bits = wav_rd_le32(wav_or_irs_bytes, off);
                float v = 0.0f;
                static_assert(sizeof(v) == sizeof(bits));
                std::memcpy(&v, &bits, sizeof(v));
                sample = std::isfinite(v) ? v : 0.0f;
            } else {
                const uint64_t bits = wav_rd_le64(wav_or_irs_bytes, off);
                double v = 0.0;
                static_assert(sizeof(v) == sizeof(bits));
                std::memcpy(&v, &bits, sizeof(v));
                sample = std::isfinite(v) ? static_cast<float>(v) : 0.0f;
            }
            decoded[f * out_channels + ch] = sample;
        }
    }

    ImpulseResponse ir{};
    ir.channels = out_channels;
    ir.sample_rate_hz = target_sample_rate_hz;
    ir.source_sample_rate_hz = src_rate;
    ir.source_taps = static_cast<uint32_t>(std::min<size_t>(src_frames, 0xFFFFFFFFu));

    std::vector<float> resampled;
    const size_t full_resampled_frames = std::max<size_t>(
        1u, static_cast<size_t>(std::llround(static_cast<double>(src_frames) * ratio)));
    const size_t target_frames = std::min<size_t>(full_resampled_frames, max_taps);
    ir.truncated = (full_resampled_frames > max_taps);

    if (src_rate == target_sample_rate_hz) {
        ir.resampled = false;
        resampled.assign(decoded.begin(), decoded.begin() + static_cast<std::ptrdiff_t>(target_frames * out_channels));
    } else {
        ir.resampled = true;
        resampled.resize(target_frames * out_channels, 0.0f);
        const double inv_ratio = static_cast<double>(src_rate) / static_cast<double>(target_sample_rate_hz);
        // Scale energy proportionally to rate change so impulse response gain stays consistent
        const float rate_gain = static_cast<float>(std::min(1.0, inv_ratio));
        for (size_t i = 0; i < target_frames; ++i) {
            const double src_pos = static_cast<double>(i) * inv_ratio;
            const int64_t idx = static_cast<int64_t>(std::floor(src_pos));
            const float frac = static_cast<float>(src_pos - static_cast<double>(idx));
            auto sample_at = [&](int64_t k, uint8_t ch) -> float {
                if (k < 0 || static_cast<size_t>(k) >= decode_frames) { return 0.0f; }
                return decoded[static_cast<size_t>(k) * out_channels + ch];
            };
            for (uint8_t ch = 0; ch < out_channels; ++ch) {
                const float v = catmull_rom(
                    sample_at(idx - 1, ch), sample_at(idx, ch),
                    sample_at(idx + 1, ch), sample_at(idx + 2, ch), frac);
                resampled[i * out_channels + ch] = v * rate_gain;
            }
        }
    }

    // Apply short 32-sample half-Hann fade-out when truncated to prevent truncation ringing
    if (ir.truncated && target_frames > 32u) {
        constexpr size_t kFade = 32u;
        const size_t start = target_frames - kFade;
        for (size_t i = 0; i < kFade; ++i) {
            const float w = 0.5f * (1.0f + std::cos(static_cast<float>(kPi * static_cast<double>(i + 1u) / static_cast<double>(kFade))));
            for (uint8_t ch = 0; ch < out_channels; ++ch) {
                resampled[(start + i) * out_channels + ch] *= w;
            }
        }
    }

    // Compute per-channel L2 energy and global peak
    double max_energy = 0.0;
    float max_abs = 0.0f;
    for (uint8_t ch = 0; ch < out_channels; ++ch) {
        double sum_sq = 0.0;
        for (size_t i = 0; i < target_frames; ++i) {
            const float v = resampled[i * out_channels + ch];
            sum_sq += static_cast<double>(v) * static_cast<double>(v);
            max_abs = std::max(max_abs, std::fabs(v));
        }
        max_energy = std::max(max_energy, std::sqrt(sum_sq));
    }

    if (max_abs < 1.0e-7f) {
        return Result<ImpulseResponse>::failure(ErrorCode::ProtocolError, "WAV/IRS impulse is completely silent");
    }

    if (normalize) {
        double scale = 1.0;
        if (max_energy > 1.0e-6) {
            scale = 1.0 / max_energy;
        }
        if (static_cast<double>(max_abs) * scale > 0.98) {
            scale = 0.98 / static_cast<double>(max_abs);
        }
        for (float& s : resampled) {
            s = std::clamp(static_cast<float>(static_cast<double>(s) * scale), -1.0f, 1.0f);
        }
        ir.normalized = true;
        max_abs = static_cast<float>(static_cast<double>(max_abs) * scale);
    } else {
        for (float& s : resampled) {
            s = std::clamp(s, -1.0f, 1.0f);
        }
    }

    ir.taps = static_cast<uint16_t>(target_frames);
    ir.peak_linear = max_abs;
    ir.samples_f32 = std::move(resampled);
    ir.pcm_i16.resize(ir.samples_f32.size());
    for (size_t i = 0; i < ir.samples_f32.size(); ++i) {
        const long q = std::lround(static_cast<double>(ir.samples_f32[i]) * 32767.0);
        ir.pcm_i16[i] = static_cast<int16_t>(std::clamp<long>(q, -32768L, 32767L));
    }
    const auto raw_le = encode_impulse_response_pcm_le16(ir);
    ir.pcm_crc16_xmodem = ir_crc16_xmodem(raw_le);
    return Result<ImpulseResponse>::success(std::move(ir));
}

} // namespace phon
