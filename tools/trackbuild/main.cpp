/**
 * @file main.cpp
 * @brief `trackbuild --osm <geojson> --profile <json> --out <file.trk> [--report]`: bake the
 *        Ride of Steel track. Only argument parsing and file I/O live here; the build itself is
 *        `trackgen::build_track_from_text`.
 *
 * Exit codes: 0 success; 2 usage, I/O or validation error (one line on stderr).
 */
#include <algorithm>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <filesystem>
#include <fstream>
#include <iostream>
#include <numbers>
#include <ostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <system_error>
#include <vector>

#include "trackgen/pipeline.hpp"

namespace {

constexpr int kUsageExit = 2;

struct Args {
    std::string osm;
    std::string profile;
    std::string out;
    bool report = false;
};

/// Read a whole file. @throws std::runtime_error if it can't be opened or read.
std::string read_file(const std::string &path) {
    std::ifstream file(path, std::ios::binary);
    if (!file) {
        throw std::runtime_error("cannot read " + path);
    }
    std::ostringstream buf;
    buf << file.rdbuf();
    if (file.bad()) {
        throw std::runtime_error("error reading " + path);
    }
    return buf.str();
}

/// Write @p bytes to `<path>.tmp` then rename over @p path, so a failure leaves no partial file.
void write_atomically(const std::string &path, const std::vector<std::uint8_t> &bytes) {
    const std::string tmp = path + ".tmp";
    {
        std::ofstream out(tmp, std::ios::binary | std::ios::trunc);
        const std::string data(bytes.begin(), bytes.end());
        out << data;
        out.flush();
        if (!out) {
            std::error_code ignored;
            std::filesystem::remove(tmp, ignored);
            throw std::runtime_error("cannot write " + tmp);
        }
    }
    std::error_code err;
    std::filesystem::rename(tmp, path, err);
    if (err) {
        std::error_code ignored;
        std::filesystem::remove(tmp, ignored);
        throw std::runtime_error("cannot rename " + tmp + " to " + path + ": " + err.message());
    }
}

/// @throws std::invalid_argument on an unknown flag, a missing value or a missing required flag.
Args parse_args(std::span<char *> argv) {
    Args args;
    for (std::size_t i = 1; i < argv.size(); ++i) {
        const std::string flag = argv[i];
        if (flag == "--report") {
            args.report = true;
            continue;
        }
        std::string *target = nullptr;
        if (flag == "--osm") {
            target = &args.osm;
        } else if (flag == "--profile") {
            target = &args.profile;
        } else if (flag == "--out") {
            target = &args.out;
        }
        if (target == nullptr) {
            throw std::invalid_argument("unknown argument " + flag);
        }
        if (i + 1 >= argv.size()) {
            throw std::invalid_argument(flag + " needs a value");
        }
        *target = argv[++i];
    }
    if (args.osm.empty() || args.profile.empty() || args.out.empty()) {
        throw std::invalid_argument("usage: trackbuild --osm <geojson> --profile <json> --out "
                                    "<file.trk> [--report]");
    }
    return args;
}

/// Human-readable name of a zone kind.
const char *zone_name(coaster::ZoneKind kind) {
    switch (kind) {
    case coaster::ZoneKind::TireDrive:
        return "TireDrive";
    case coaster::ZoneKind::Chain:
        return "Chain";
    case coaster::ZoneKind::Brake:
        return "Brake";
    case coaster::ZoneKind::Station:
        return "Station";
    }
    return "Unknown";
}

void print_report(const coaster::trackgen::BuiltTrack &built, std::ostream &out) {
    const auto &track = built.baked.track;
    double max_bank = 0.0;
    for (const double bank : built.banking.bank_rad) {
        max_bank = std::max(max_bank, std::abs(bank));
    }
    out << "length_m " << track.length() << '\n'
        << "samples " << built.banking.bank_rad.size() << '\n'
        << "banking_iterations " << built.banking.iterations << '\n'
        << "max_bank_deg " << max_bank * 180.0 / std::numbers::pi << '\n';
    for (const auto &zone : built.baked.zones) {
        out << "zone kind=" << zone_name(zone.kind) << " s_begin=" << zone.s_begin
            << " s_end=" << zone.s_end << '\n';
    }
    for (const auto &marker : built.baked.markers) {
        out << "marker " << marker.name << " s=" << marker.s << '\n';
    }
}

} // namespace

int main(int argc, char **argv) {
    try {
        const Args args = parse_args(std::span<char *>(argv, static_cast<std::size_t>(argc)));
        const std::string osm_text = read_file(args.osm);
        const std::string profile_text = read_file(args.profile);
        const auto built = coaster::trackgen::build_track_from_text(
            {.osm_geojson = osm_text, .profile_json = profile_text});
        write_atomically(args.out, coaster::serialize_baked(built.baked));
        if (args.report) {
            print_report(built, std::cout);
        }
        return 0;
    } catch (const std::exception &err) {
        std::cerr << "trackbuild: " << err.what() << '\n';
        return kUsageExit;
    }
}
