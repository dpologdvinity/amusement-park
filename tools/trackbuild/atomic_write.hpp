/**
 * @file atomic_write.hpp
 * @brief Crash- and race-safe file publication for `trackbuild`: stage into a uniquely named
 *        temporary file next to the target, fsync it, rename it over the target, then fsync the
 *        directory, so after a crash the target is either the old file or the complete new one.
 */
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace trackbuild {

/// Write @p bytes to @p path atomically. The bytes are staged in `<path>.tmp.XXXXXX`, created
/// exclusively by POSIX `mkstemp` (unique per call, so concurrent runs with the same @p path never
/// share a staging file and never publish a partial one), flushed to disk with `fsync`, given mode
/// 0644 and renamed over @p path; the containing directory is then `fsync`ed so the rename itself
/// is durable. The staging file is removed on every failure path before the rename.
/// @throws std::runtime_error if the file can't be created, written, synced, given its mode or
///         renamed, or the directory can't be synced (the new file is then in place but its
///         rename may not survive a crash).
void write_atomically(const std::string &path, const std::vector<std::uint8_t> &bytes);

} // namespace trackbuild
