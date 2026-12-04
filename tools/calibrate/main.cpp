/**
 * @file main.cpp
 * @brief `calibrate --trk <file.trk> --profile <json> [--gates]`: ride the baked track once and
 *        print the spec section 8 scorecard (`id | hard | PASS/FAIL | detail`), then the marker
 *        timeline (measured vs target `t_crest`). Simulation and scoring live in scorecard.cpp;
 *        this file only parses arguments and does the file I/O.
 *
 * The profile supplies the train parameters (the .trk carries geometry, zones and markers). It is
 * validated against the track's 3D length, an upper bound on the plan length since `s ≥ sh`.
 * `--gates` makes the calibration targets C3–C5 hard; the physics invariants always are, and C2
 * (top speed) is only ever reported.
 *
 * Exit codes: 0 every hard check passes; 1 a hard check fails; 2 usage, I/O or validation error
 * (one line on stderr).
 */
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <exception>
#include <fstream>
#include <iomanip>
#include <iostream>
#include <ostream>
#include <span>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

#include "calibrate/scorecard.hpp"
#include "coaster/baked.hpp"
#include "trackgen/profile.hpp"

namespace {

constexpr int kHardFailExit = 1;
constexpr int kUsageExit = 2;

struct Args {
    std::string trk;
    std::string profile;
    bool gates = false;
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

/// @throws std::invalid_argument on an unknown flag, a missing value or a missing required flag.
Args parse_args(std::span<char *> argv) {
    Args args;
    for (std::size_t i = 1; i < argv.size(); ++i) {
        const std::string flag = argv[i];
        if (flag == "--gates") {
            args.gates = true;
            continue;
        }
        std::string *target = nullptr;
        if (flag == "--trk") {
            target = &args.trk;
        } else if (flag == "--profile") {
            target = &args.profile;
        }
        if (target == nullptr) {
            throw std::invalid_argument("unknown argument " + flag);
        }
        if (i + 1 >= argv.size()) {
            throw std::invalid_argument(flag + " needs a value");
        }
        *target = argv[++i];
    }
    if (args.trk.empty() || args.profile.empty()) {
        throw std::invalid_argument("usage: calibrate --trk <file.trk> --profile <json> [--gates]");
    }
    return args;
}

void print_scorecard(const std::vector<coaster::calibrate::Check> &checks, std::ostream &out) {
    out << std::left << std::setw(20) << "id" << " | hard | result | detail\n";
    for (const auto &chk : checks) {
        out << std::left << std::setw(20) << chk.id << " | " << (chk.hard ? "yes " : "no  ")
            << " | " << (chk.pass ? "PASS  " : "FAIL  ") << " | " << chk.detail << '\n';
    }
}

/// Every marker in track order: measured `t_crest`, its target and the difference ("-" if
/// unknown).
void print_timeline(const coaster::calibrate::RideRun &run, const coaster::BakedTrack &baked,
                    std::ostream &out) {
    out << "\nmarker timeline (t_crest, s)\n"
        << std::left << std::setw(18) << "marker" << std::right << std::setw(10) << "measured"
        << std::setw(10) << "target" << std::setw(10) << "delta" << '\n'
        << std::fixed << std::setprecision(2);
    const auto cell = [&out](double value) {
        if (std::isnan(value)) {
            out << std::setw(10) << "-";
        } else {
            out << std::setw(10) << value;
        }
    };
    for (const auto &marker : baked.markers) {
        double measured = std::nan("");
        for (const auto &[name, t_crest] : run.marker_t_crest) {
            if (name == marker.name) {
                measured = t_crest;
            }
        }
        out << std::left << std::setw(18) << marker.name << std::right;
        cell(measured);
        cell(marker.target_t_crest);
        cell(measured - marker.target_t_crest);
        out << '\n';
    }
}

} // namespace

int main(int argc, char **argv) {
    try {
        const Args args = parse_args(std::span<char *>(argv, static_cast<std::size_t>(argc)));
        const std::string trk = read_file(args.trk);
        const std::vector<std::uint8_t> bytes(trk.begin(), trk.end());
        const coaster::BakedTrack baked = coaster::parse_baked(bytes);
        const auto profile =
            coaster::trackgen::load_profile(read_file(args.profile), baked.track.length());

        const auto run = coaster::calibrate::run_ride(baked, profile.train);
        const auto checks = coaster::calibrate::score(run, baked, args.gates);
        print_scorecard(checks, std::cout);
        print_timeline(run, baked, std::cout);
        return coaster::calibrate::hard_checks_pass(checks) ? 0 : kHardFailExit;
    } catch (const std::exception &err) {
        std::cerr << "calibrate: " << err.what() << '\n';
        return kUsageExit;
    }
}
