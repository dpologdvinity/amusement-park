/**
 * @file atomic_write.hpp
 * @brief Crash- and race-safe file publication for `trackbuild`: stage into a uniquely named
 *        temporary file next to the target, then rename over it.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace trackbuild {

/// Write @p bytes to @p path atomically. The bytes are staged in `<path>.tmp.XXXXXX`, created
/// exclusively by POSIX `mkstemp` (unique per call, so concurrent runs with the same @p path never
/// share a staging file and never publish a partial one), then renamed over @p path. The staging
/// file is removed on every failure path.
/// @throws std::runtime_error if the file can't be created, written, or renamed.
void write_atomically(const std::string &path, const std::vector<std::uint8_t> &bytes);

} // namespace trackbuild
