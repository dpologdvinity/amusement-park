# Contributing

Requires CMake ≥ 3.25, Ninja, a C++20 compiler (clang or gcc), clang-format, clang-tidy and cppcheck.

## Build and test

```sh
cmake --preset native-debug          # or native-release
cmake --build --preset native-debug
ctest --preset native-debug --output-on-failure
```

Warnings are errors (`-Wall -Wextra -Wpedantic -Werror -Wconversion -Wshadow`).

## Format and lint

```sh
find core trackgen tools tests \( -name '*.cpp' -o -name '*.hpp' \) | xargs clang-format -i
cppcheck --enable=warning,performance --error-exitcode=1 core trackgen tools
run-clang-tidy -p build/native-release core trackgen tools
```

`scripts/lint.sh` runs every linter at once (clang-format, cppcheck, clang-tidy, actionlint, zizmor,
shellcheck, codespell). `pre-commit install` enables the fast subset on each commit.
CI runs the C++ checks (`.github/workflows/ci.yml`). Do not suppress diagnostics; fix the cause.

## Workflow

- Write a failing test first, then the code.
- The default branch is `master`.
- Use [Conventional Commits](https://www.conventionalcommits.org/): `feat:`, `fix:`, `refactor:`,
  `test:`, `chore:`, `docs:`. Keep commits small and atomic.
- Every source file starts with a header docstring. Never commit absolute home paths or secrets.
- `core/` must stay free of I/O (see [ARCHITECTURE.md](ARCHITECTURE.md)).
