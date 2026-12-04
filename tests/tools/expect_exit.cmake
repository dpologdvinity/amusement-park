# expect_exit.cmake: run one command line and check its exit code and stderr, for CLI tests.
#
# Usage (from add_test):
#   cmake -DEXE=<program> -DARGS=<arg1|arg2|...> -DEXPECT_EXIT=<code> -DEXPECT_STDERR=<regex>
#         -P expect_exit.cmake
# ARGS separates arguments with '|' because a CMake list's ';' doesn't survive the -D round trip.
# The test fails (FATAL_ERROR) unless the program exits with EXPECT_EXIT and its stderr matches
# EXPECT_STDERR.
string(REPLACE "|" ";" arg_list "${ARGS}")
execute_process(
  COMMAND "${EXE}" ${arg_list}
  RESULT_VARIABLE exit_code
  OUTPUT_VARIABLE out
  ERROR_VARIABLE err)
if(NOT exit_code STREQUAL EXPECT_EXIT)
  message(FATAL_ERROR "expected exit ${EXPECT_EXIT}, got ${exit_code}\nstdout:\n${out}\nstderr:\n${err}")
endif()
if(NOT err MATCHES "${EXPECT_STDERR}")
  message(FATAL_ERROR "stderr does not match '${EXPECT_STDERR}':\n${err}")
endif()
