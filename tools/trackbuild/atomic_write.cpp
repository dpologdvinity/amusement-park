/**
 * @file atomic_write.cpp
 * @brief Implementation of `trackbuild::write_atomically` (POSIX `mkstemp` + `rename`).
 */
#include "atomic_write.hpp"

#include <unistd.h>

#include <cerrno>
#include <cstddef>
#include <cstring>
#include <filesystem>
#include <span>
#include <stdexcept>
#include <system_error>

namespace trackbuild {

namespace {

/// Remove @p path, ignoring errors (cleanup on an already failing path).
void discard(const std::string &path) {
    std::error_code ignored;
    std::filesystem::remove(path, ignored);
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
            const int saved = errno;
            ::close(file_desc);
            discard(tmp);
            throw std::runtime_error("cannot write " + tmp + ": " + std::strerror(saved));
        }
        done += static_cast<std::size_t>(wrote);
    }
    if (::close(file_desc) != 0) {
        const int saved = errno;
        discard(tmp);
        throw std::runtime_error("cannot write " + tmp + ": " + std::strerror(saved));
    }
    // mkstemp creates the file 0600; publish with the usual umask-governed mode instead.
    std::error_code err;
    std::filesystem::permissions(
        tmp,
        std::filesystem::perms::owner_read | std::filesystem::perms::owner_write |
            std::filesystem::perms::group_read | std::filesystem::perms::others_read,
        err);
    std::filesystem::rename(tmp, path, err);
    if (err) {
        discard(tmp);
        throw std::runtime_error("cannot rename " + tmp + " to " + path + ": " + err.message());
    }
}

} // namespace trackbuild
