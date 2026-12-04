/**
 * @file atomic_write.cpp
 * @brief Implementation of `trackbuild::write_atomically` (POSIX `mkstemp`, `fsync`, `rename`
 *        and a directory `fsync`).
 */
#include "atomic_write.hpp"

#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstdio>
#include <cstring>
#include <filesystem>
#include <span>
#include <stdexcept>
#include <string>
#include <system_error>

namespace trackbuild {

namespace {

/// Remove @p path, ignoring errors (cleanup on an already failing path).
void discard(const std::string &path) {
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
}

/// fsync the directory holding @p path, so a rename into it survives a crash.
/// @throws std::runtime_error if the directory can't be opened or synced.
void sync_parent_directory(const std::string &path) {
    std::filesystem::path dir = std::filesystem::path(path).parent_path();
    if (dir.empty()) {
        dir = ".";
    }
    // fopen rather than the variadic POSIX open(); POSIX lets a directory be opened read-only.
    std::FILE *dir_file = std::fopen(dir.c_str(), "re");
    if (dir_file == nullptr) {
        throw std::runtime_error("cannot open directory " + dir.string() +
                                 " to sync it: " + std::strerror(errno));
    }
    const int synced = ::fsync(::fileno(dir_file));
    const int saved = errno;
    static_cast<void>(std::fclose(dir_file));
    if (synced != 0) {
        throw std::runtime_error("cannot sync directory " + dir.string() + ": " +
                                 std::strerror(saved));
    }
}

} // namespace

void write_atomically(const std::string &path, const std::vector<std::uint8_t> &bytes) {
    std::string tmp = path + ".tmp.XXXXXX";
    const int file_desc = ::mkstemp(tmp.data());
    if (file_desc < 0) {
        throw std::runtime_error("cannot create temporary file for " + path + ": " +
                                 std::strerror(errno));
    }
    std::size_t done = 0;
    while (done < bytes.size()) {
        const std::span<const std::uint8_t> rest = std::span(bytes).subspan(done);
        const ssize_t wrote = ::write(file_desc, rest.data(), rest.size());
        if (wrote < 0 && errno == EINTR) {
            continue;
        }
        if (wrote <= 0) {
            // write() returning 0 for a non-empty buffer sets no errno, so don't report a stale
            // one from an earlier call.
            const std::string why = wrote < 0 ? std::strerror(errno) : "no bytes written";
            ::close(file_desc);
            discard(tmp);
            throw std::runtime_error("cannot write " + tmp + ": " + why);
        }
        done += static_cast<std::size_t>(wrote);
    }
    // Flush the data before the rename publishes it, so a crash can't leave a renamed but
    // empty or partial file.
    if (::fsync(file_desc) != 0) {
        const int saved = errno;
        ::close(file_desc);
        discard(tmp);
        throw std::runtime_error("cannot sync " + tmp + ": " + std::strerror(saved));
    }
    if (::close(file_desc) != 0) {
        const int saved = errno;
        discard(tmp);
        throw std::runtime_error("cannot write " + tmp + ": " + std::strerror(saved));
    }
    // mkstemp creates the file 0600; publish it as 0644 (rw-r--r--), a fixed mode the process
    // umask doesn't change, so the baked track is readable like any other build output.
    std::error_code err;
    std::filesystem::permissions(
        tmp,
        std::filesystem::perms::owner_read | std::filesystem::perms::owner_write |
            std::filesystem::perms::group_read | std::filesystem::perms::others_read,
        err);
    if (err) {
        discard(tmp);
        throw std::runtime_error("cannot set the mode of " + tmp + ": " + err.message());
    }
    std::filesystem::rename(tmp, path, err);
    if (err) {
        discard(tmp);
        throw std::runtime_error("cannot rename " + tmp + " to " + path + ": " + err.message());
    }
    sync_parent_directory(path);
}

} // namespace trackbuild
