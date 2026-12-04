/**
 * @file profile.cpp
 * @brief Profile JSON loading with key-and-index error messages, and the periodic quintic
 *        Hermite elevation interpolant.
 */
#include "trackgen/profile.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <set>
#include <stdexcept>
#include <string>

#include "coaster/hermite.hpp"
#include "nlohmann/json.hpp"

namespace coaster::trackgen {

namespace {

using nlohmann::json;

[[noreturn]] void reject(const std::string &path, const std::string &what) {
    throw std::runtime_error("profile: " + path + " " + what);
}

std::string index_path(const std::string &key, std::size_t idx) {
    return key + "[" + std::to_string(idx) + "]";
}

/// A finite number at @p path.
double number(const json &val, const std::string &path) {
    if (!val.is_number()) {
        reject(path, "must be a number");
    }
    const auto out = val.get<double>();
    if (!std::isfinite(out)) {
        reject(path, "must be finite");
    }
    return out;
}

/// Member @p key of @p obj as a finite number; required.
double member(const json &obj, const std::string &key, const std::string &path) {
    if (!obj.contains(key)) {
        reject(path + "." + key, "is missing");
    }
    return number(obj.at(key), path + "." + key);
}

/// Throw if @p obj (an object at @p path) has a key not in @p allowed.
void only_keys(const json &obj, const std::set<std::string> &allowed, const std::string &path) {
    if (!obj.is_object()) {
        reject(path, "must be an object");
    }
    for (const auto &item : obj.items()) {
        if (!allowed.contains(item.key())) {
            reject(path.empty() ? item.key() : path + "." + item.key(), "is not a known key");
        }
    }
}

/// The array at @p obj[@p key], or an empty array if absent.
const json &array_of(const json &obj, const std::string &key) {
    static const json empty = json::array();
    if (!obj.contains(key)) {
        return empty;
    }
    const json &val = obj.at(key);
    if (!val.is_array()) {
        reject(key, "must be an array");
    }
    return val;
}

/// Throw unless @p val lies in [0, @p length).
void check_sh(double val, double length, const std::string &path) {
    if (val < 0.0 || val >= length) {
        reject(path, "(" + std::to_string(val) + ") must be inside [0, plan length " +
                         std::to_string(length) + ")");
    }
}

std::vector<ElevationKnot> parse_knots(const json &doc, double length) {
    if (!doc.contains("knots")) {
        reject("knots", "is missing");
    }
    const json &arr = array_of(doc, "knots");
    if (arr.size() < 2) {
        reject("knots", "needs at least 2 knots");
    }
    std::vector<ElevationKnot> out;
    for (std::size_t i = 0; i < arr.size(); ++i) {
        const std::string path = index_path("knots", i);
        const json &row = arr[i];
        if (!row.is_array() || row.size() < 3 || row.size() > 4) {
            reject(path, "must be [sh, z, slope] or [sh, z, slope, z2]");
        }
        ElevationKnot knot{.sh = number(row[0], path + ".sh"),
                           .z = number(row[1], path + ".z"),
                           .slope = number(row[2], path + ".slope"),
                           .z2 = row.size() == 4 ? number(row[3], path + ".z2") : 0.0};
        check_sh(knot.sh, length, path + ".sh");
        if (!out.empty() && knot.sh <= out.back().sh) {
            reject(path + ".sh", "(" + std::to_string(knot.sh) + ") must be greater than " +
                                     index_path("knots", i - 1) + ".sh (" +
                                     std::to_string(out.back().sh) + ")");
        }
        out.push_back(knot);
    }
    return out;
}

ZoneKind parse_kind(const json &val, const std::string &path) {
    if (!val.is_string()) {
        reject(path, "must be a string");
    }
    const auto name = val.get<std::string>();
    if (name == "TireDrive") {
        return ZoneKind::TireDrive;
    }
    if (name == "Chain") {
        return ZoneKind::Chain;
    }
    if (name == "Brake") {
        return ZoneKind::Brake;
    }
    if (name == "Station") {
        return ZoneKind::Station;
    }
    reject(path, "'" + name + "' is not one of TireDrive, Chain, Brake, Station");
}

std::vector<ZoneSpec> parse_zones(const json &doc, double length) {
    const json &arr = array_of(doc, "zones");
    std::vector<ZoneSpec> out;
    for (std::size_t i = 0; i < arr.size(); ++i) {
        const std::string path = index_path("zones", i);
        const json &obj = arr[i];
        only_keys(obj, {"kind", "sh_begin", "sh_end", "target_speed", "max_force", "gain"}, path);
        if (!obj.contains("kind")) {
            reject(path + ".kind", "is missing");
        }
        const ZoneSpec zone{.kind = parse_kind(obj.at("kind"), path + ".kind"),
                            .sh_begin = member(obj, "sh_begin", path),
                            .sh_end = member(obj, "sh_end", path),
                            .target_speed = member(obj, "target_speed", path),
                            .max_force = member(obj, "max_force", path),
                            .gain = member(obj, "gain", path)};
        check_sh(zone.sh_begin, length, path + ".sh_begin");
        check_sh(zone.sh_end, length, path + ".sh_end");
        if (zone.sh_begin >= zone.sh_end) {
            reject(path + ".sh_begin", "must be less than sh_end");
        }
        // Same force-law checks the core applies to baked zones.
        try {
            validate_zone({.kind = zone.kind,
                           .s_begin = zone.sh_begin,
                           .s_end = zone.sh_end,
                           .target_speed = zone.target_speed,
                           .max_force = zone.max_force,
                           .gain = zone.gain},
                          length);
        } catch (const std::invalid_argument &err) {
            reject(path, err.what());
        }
        out.push_back(zone);
    }
    return out;
}

std::vector<MarkerSpec> parse_markers(const json &doc, double length) {
    const json &arr = array_of(doc, "markers");
    std::vector<MarkerSpec> out;
    std::set<std::string> names;
    for (std::size_t i = 0; i < arr.size(); ++i) {
        const std::string path = index_path("markers", i);
        const json &obj = arr[i];
        only_keys(obj, {"name", "sh", "t_crest"}, path);
        if (!obj.contains("name") || !obj.at("name").is_string() ||
            obj.at("name").get<std::string>().empty()) {
            reject(path + ".name", "must be a non-empty string");
        }
        MarkerSpec mark{.name = obj.at("name").get<std::string>(),
                        .sh = member(obj, "sh", path),
                        .target_t_crest = std::numeric_limits<double>::quiet_NaN()};
        if (!names.insert(mark.name).second) {
            reject(path + ".name", "'" + mark.name + "' is a duplicate");
        }
        check_sh(mark.sh, length, path + ".sh");
        if (obj.contains("t_crest") && !obj.at("t_crest").is_null()) {
            mark.target_t_crest = number(obj.at("t_crest"), path + ".t_crest");
        }
        out.push_back(std::move(mark));
    }
    return out;
}

std::vector<BankOverride> parse_bank_overrides(const json &doc, double length) {
    const json &arr = array_of(doc, "bank_overrides");
    std::vector<BankOverride> out;
    for (std::size_t i = 0; i < arr.size(); ++i) {
        const std::string path = index_path("bank_overrides", i);
        const json &obj = arr[i];
        only_keys(obj, {"sh_begin", "sh_end", "sh_bank_deg"}, path);
        BankOverride bank{.sh_begin = member(obj, "sh_begin", path),
                          .sh_end = member(obj, "sh_end", path),
                          .sh_bank_deg = {}};
        check_sh(bank.sh_begin, length, path + ".sh_begin");
        check_sh(bank.sh_end, length, path + ".sh_end");
        if (bank.sh_begin >= bank.sh_end) {
            reject(path + ".sh_begin", "must be less than sh_end");
        }
        if (!obj.contains("sh_bank_deg") || !obj.at("sh_bank_deg").is_array() ||
            obj.at("sh_bank_deg").empty()) {
            reject(path + ".sh_bank_deg", "must be a non-empty array of [sh, degrees]");
        }
        const json &pts = obj.at("sh_bank_deg");
        for (std::size_t j = 0; j < pts.size(); ++j) {
            const std::string ppath = path + "." + index_path("sh_bank_deg", j);
            if (!pts[j].is_array() || pts[j].size() != 2) {
                reject(ppath, "must be [sh, degrees]");
            }
            const double arc = number(pts[j][0], ppath + ".sh");
            const double deg = number(pts[j][1], ppath + ".degrees");
            if (arc < bank.sh_begin || arc > bank.sh_end) {
                reject(ppath + ".sh", "must be inside [sh_begin, sh_end]");
            }
            if (!bank.sh_bank_deg.empty() && arc <= bank.sh_bank_deg.back().first) {
                reject(ppath + ".sh", "must be greater than the previous point's sh");
            }
            if (std::abs(deg) > 180.0) {
                reject(ppath + ".degrees", "must be inside [-180, 180]");
            }
            bank.sh_bank_deg.emplace_back(arc, deg);
        }
        out.push_back(std::move(bank));
    }
    return out;
}

/// Read an optional number into @p field, enforcing [lo, hi].
void train_number(const json &obj, const char *key, double &field, double low, double high) {
    if (!obj.contains(key)) {
        return;
    }
    const std::string path = std::string("train.") + key;
    const double val = number(obj.at(key), path);
    if (val < low || val > high) {
        reject(path, "(" + std::to_string(val) + ") must be inside [" + std::to_string(low) + ", " +
                         std::to_string(high) + "]");
    }
    field = val;
}

void train_count(const json &obj, const char *key, int &field, int low, int high) {
    if (!obj.contains(key)) {
        return;
    }
    const std::string path = std::string("train.") + key;
    const json &val = obj.at(key);
    if (!val.is_number_integer()) {
        reject(path, "must be an integer");
    }
    const auto num = val.get<long long>();
    if (num < low || num > high) {
        reject(path, "must be inside [" + std::to_string(low) + ", " + std::to_string(high) + "]");
    }
    field = static_cast<int>(num);
}

TrainParams parse_train(const json &doc) {
    TrainParams out;
    if (!doc.contains("train")) {
        return out;
    }
    const json &obj = doc.at("train");
    only_keys(obj,
              {"cars", "riders_per_car", "car_mass_empty", "rider_mass", "car_pitch", "com_offset",
               "mu_r", "cda", "air_density", "gravity"},
              "train");
    // Calibration ranges from the plan's Global Constraints; the rest are sanity bounds.
    train_count(obj, "cars", out.cars, 1, 20);
    train_count(obj, "riders_per_car", out.riders_per_car, 0, 8);
    train_number(obj, "car_mass_empty", out.car_mass_empty, 700.0, 1000.0);
    train_number(obj, "rider_mass", out.rider_mass, 0.0, 200.0);
    train_number(obj, "car_pitch", out.car_pitch, 0.5, 10.0);
    train_number(obj, "com_offset", out.com_offset, -2.0, 2.0);
    // Sourced range: PU coaster wheels on steel roll at 0.010-0.017 (US patent 6,598,919).
    train_number(obj, "mu_r", out.mu_r, 0.002, 0.015);
    train_number(obj, "cda", out.cda, 1.0, 2.0);
    train_number(obj, "air_density", out.air_density, 0.5, 2.0);
    // Ruling FR-gravity: g is a model constant, not a calibration knob. The key stays accepted
    // for explicitness, but only at the TrainParams default (standard gravity, 9.80665 m/s²).
    if (obj.contains("gravity") && number(obj.at("gravity"), "train.gravity") != out.gravity) {
        reject("train.gravity", "must be standard gravity, 9.80665 m/s² (or omitted)");
    }
    return out;
}

std::vector<PlanOverride> parse_plan_overrides(const json &doc) {
    const json &arr = array_of(doc, "plan_overrides");
    std::vector<PlanOverride> out;
    for (std::size_t i = 0; i < arr.size(); ++i) {
        const std::string path = index_path("plan_overrides", i);
        const json &obj = arr[i];
        only_keys(obj, {"osm_s_begin", "osm_s_end", "offset_m_left"}, path);
        const PlanOverride over{.osm_s_begin = member(obj, "osm_s_begin", path),
                                .osm_s_end = member(obj, "osm_s_end", path),
                                .offset_m_left = member(obj, "offset_m_left", path)};
        if (over.osm_s_begin < 0.0) {
            reject(path + ".osm_s_begin", "must not be negative");
        }
        if (over.osm_s_begin >= over.osm_s_end) {
            reject(path + ".osm_s_begin", "must be less than osm_s_end");
        }
        if (!out.empty() && over.osm_s_begin < out.back().osm_s_end) {
            reject(path + ".osm_s_begin", "must not be before the previous override's osm_s_end");
        }
        if (std::abs(over.offset_m_left) > kMaxPlanOverrideOffset) {
            reject(path + ".offset_m_left", "must be inside [-" +
                                                std::to_string(kMaxPlanOverrideOffset) + ", " +
                                                std::to_string(kMaxPlanOverrideOffset) + "] m");
        }
        out.push_back(over);
    }
    return out;
}

json parse_document(std::string_view json_text) {
    try {
        return json::parse(json_text);
    } catch (const json::exception &err) { // syntax errors and out-of-range numbers
        throw std::runtime_error(std::string("profile: invalid JSON: ") + err.what());
    }
}

/// The whole profile in @p json_text, every `sh` checked against @p plan_length (infinite for
/// validate_profile, which then only requires `sh ≥ 0`).
Profile parse_profile(std::string_view json_text, double plan_length) {
    const json doc = parse_document(json_text);
    only_keys(doc, {"knots", "zones", "markers", "bank_overrides", "plan_overrides", "train"}, "");
    Profile out;
    out.knots = parse_knots(doc, plan_length);
    out.zones = parse_zones(doc, plan_length);
    out.markers = parse_markers(doc, plan_length);
    out.bank_overrides = parse_bank_overrides(doc, plan_length);
    out.plan_overrides = parse_plan_overrides(doc);
    out.train = parse_train(doc);
    return out;
}

} // namespace

std::vector<PlanOverride> load_plan_overrides(std::string_view json_text) {
    const json doc = parse_document(json_text);
    if (!doc.is_object()) {
        reject("", "must be an object");
    }
    return parse_plan_overrides(doc);
}

void validate_profile(std::string_view json_text) {
    static_cast<void>(parse_profile(json_text, std::numeric_limits<double>::infinity()));
}

Profile load_profile(std::string_view json_text, double plan_length) {
    if (!(plan_length > 0.0) || !std::isfinite(plan_length)) {
        throw std::runtime_error("profile: plan_length must be positive and finite");
    }
    return parse_profile(json_text, plan_length);
}

// --- Elevation -----------------------------------------------------------------------------

Elevation::Elevation(std::vector<ElevationKnot> knots, double plan_length)
    : knots_(std::move(knots)), length_(plan_length) {
    if (!(length_ > 0.0) || !std::isfinite(length_)) {
        throw std::invalid_argument("Elevation: plan length must be positive and finite");
    }
    if (knots_.size() < 2) {
        throw std::invalid_argument("Elevation: need at least 2 knots");
    }
    for (std::size_t i = 0; i < knots_.size(); ++i) {
        const ElevationKnot &knot = knots_[i];
        const std::string where = "Elevation: knot " + std::to_string(i);
        if (!std::isfinite(knot.sh) || !std::isfinite(knot.z) || !std::isfinite(knot.slope) ||
            !std::isfinite(knot.z2)) {
            throw std::invalid_argument(where + " is not finite");
        }
        if (knot.sh < 0.0 || knot.sh >= length_) {
            throw std::invalid_argument(where + " sh is outside [0, plan length)");
        }
        if (i > 0 && knot.sh <= knots_[i - 1].sh) {
            throw std::invalid_argument(where + " sh is not greater than the previous knot's");
        }
    }
}

Elevation::Eval Elevation::eval(double arc) const {
    double pos = std::fmod(arc, length_);
    if (pos < 0.0) {
        pos += length_;
    }
    if (pos >= length_) {
        pos = 0.0;
    }
    // Segment [knots_[i], knots_[i+1]); the last one wraps to knots_[0] + length.
    const auto upper =
        std::upper_bound(knots_.begin(), knots_.end(), pos,
                         [](double val, const ElevationKnot &knot) { return val < knot.sh; });
    const ElevationKnot *prev_knot = nullptr;
    const ElevationKnot *next_knot = nullptr;
    double start = 0.0;
    double end = 0.0;
    if (upper == knots_.begin()) { // before the first knot: wrap segment, shifted down by L
        prev_knot = &knots_.back();
        next_knot = &knots_.front();
        start = prev_knot->sh - length_;
        end = next_knot->sh;
    } else if (upper == knots_.end()) { // after the last knot: wrap segment
        prev_knot = &knots_.back();
        next_knot = &knots_.front();
        start = prev_knot->sh;
        end = next_knot->sh + length_;
    } else {
        prev_knot = &*(upper - 1);
        next_knot = &*upper;
        start = prev_knot->sh;
        end = next_knot->sh;
    }
    const double seg = end - start;
    const auto res = hermite_eval<double>({prev_knot->z, prev_knot->slope, prev_knot->z2},
                                          {next_knot->z, next_knot->slope, next_knot->z2},
                                          {.length = seg, .frac = (pos - start) / seg});
    return {.z = res.value, .dz = res.d1, .d2z = res.d2};
}

double Elevation::z(double arc) const { return eval(arc).z; }
double Elevation::dz(double arc) const { return eval(arc).dz; }
double Elevation::d2z(double arc) const { return eval(arc).d2z; }

} // namespace coaster::trackgen
