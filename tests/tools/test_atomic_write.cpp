/**
 * @file test_atomic_write.cpp
 * @brief Tests for `trackbuild::write_atomically`: the staging file never collides with an
 *        existing `<out>.tmp`, and a failed write leaves no staging file behind.
 */
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <stdexcept>
#include <string>
#include <vector>

#include <unistd.h>

#include "atomic_write.hpp"
#include "doctest/doctest.h"

namespace {

namespace fs = std::filesystem;

/// A fresh empty directory removed on destruction.
struct TempDir {
    fs::path path = fs::temp_directory_path() / ("atomic_write_test_" + std::to_string(::getpid()));
    TempDir() {
        fs::remove_all(path);
        fs::create_directories(path);
    }
    ~TempDir() {
        std::error_code ignored;
        fs::remove_all(path, ignored);
    }
    TempDir(const TempDir &) = delete;
    TempDir &operator=(const TempDir &) = delete;
};

std::string slurp(const fs::path &file) {
    std::ifstream in(file, std::ios::binary);
    return {std::istreambuf_iterator<char>(in), std::istreambuf_iterator<char>()};
}

std::size_t entries(const fs::path &dir) {
    return static_cast<std::size_t>(std::distance(fs::directory_iterator(dir), {}));
}

} // namespace

TEST_CASE("write_atomically never touches an existing <out>.tmp") {
    const TempDir dir;
    const fs::path out = dir.path / "r.trk";
    const fs::path stale = dir.path / "r.trk.tmp";
    std::ofstream(stale) << "someone else's staging file";

    trackbuild::write_atomically(out.string(), std::vector<std::uint8_t>{'a', 'b', 'c'});

    CHECK(slurp(out) == "abc");
    CHECK(slurp(stale) == "someone else's staging file");
    CHECK(entries(dir.path) == 2); // out + stale; no leftover staging file
}

TEST_CASE("write_atomically leaves nothing behind when the rename fails") {
    const TempDir dir;
    const fs::path out = dir.path / "target";
    fs::create_directory(out); // renaming a file over a directory fails
    CHECK_THROWS_AS(trackbuild::write_atomically(out.string(), {1, 2, 3}), std::runtime_error);
    CHECK(entries(dir.path) == 1);
}

TEST_CASE("write_atomically throws when the directory does not exist") {
    const TempDir dir;
    const fs::path out = dir.path / "missing" / "r.trk";
    CHECK_THROWS_AS(trackbuild::write_atomically(out.string(), {1}), std::runtime_error);
}
