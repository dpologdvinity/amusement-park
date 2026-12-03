/**
 * @file test_vec3.cpp
 * @brief Unit tests for coaster::Vec3 arithmetic and vector operations.
 */
#define DOCTEST_CONFIG_IMPLEMENT_WITH_MAIN
#include <limits>
#include <numbers>
#include <stdexcept>

#include "coaster/vec3.hpp"
#include "doctest/doctest.h"

using coaster::cross;
using coaster::dot;
using coaster::norm;
using coaster::normalized;
using coaster::Vec3;

namespace {
bool equal(const Vec3 &a, const Vec3 &b) { return a.x == b.x && a.y == b.y && a.z == b.z; }
} // namespace

TEST_CASE("cross of x and y axes is the z axis") {
    CHECK(equal(cross({1, 0, 0}, {0, 1, 0}), {0, 0, 1}));
}

TEST_CASE("dot product of (1,2,3) and (4,5,6) is 32") {
    CHECK(dot({1, 2, 3}, {4, 5, 6}) == doctest::Approx(32.0));
}

TEST_CASE("norm of (3,4,0) is 5") { CHECK(norm({3, 4, 0}) == doctest::Approx(5.0)); }

TEST_CASE("normalized scales to unit length") { CHECK(equal(normalized({0, 0, 2}), {0, 0, 1})); }

TEST_CASE("normalized throws domain_error on zero vector") {
    CHECK_THROWS_AS(normalized({0, 0, 0}), std::domain_error);
}

TEST_CASE("operators: add, subtract, negate, scale, divide") {
    const Vec3 a{1, 2, 3};
    const Vec3 b{4, 5, 6};
    CHECK(equal(a + b, {5, 7, 9}));
    CHECK(equal(b - a, {3, 3, 3}));
    CHECK(equal(-a, {-1, -2, -3}));
    CHECK(equal(a * 2.0, {2, 4, 6}));
    CHECK(equal(2.0 * a, {2, 4, 6}));
    CHECK(equal(b / 2.0, {2, 2.5, 3}));
}

TEST_CASE("compound assignment += and -=") {
    Vec3 a{1, 2, 3};
    a += Vec3{1, 1, 1};
    CHECK(equal(a, {2, 3, 4}));
    a -= Vec3{2, 2, 2};
    CHECK(equal(a, {0, 1, 2}));
}

TEST_CASE("normalized rejects non-finite components with domain_error") {
    const double nan = std::numeric_limits<double>::quiet_NaN();
    const double inf = std::numeric_limits<double>::infinity();
    CHECK_THROWS_AS(normalized({nan, 0, 0}), std::domain_error);
    CHECK_THROWS_AS(normalized({0, inf, 0}), std::domain_error);
    CHECK_THROWS_AS(normalized({0, 0, -inf}), std::domain_error);
}

TEST_CASE("normalized survives squared-length overflow and underflow") {
    const Vec3 huge = normalized({1e200, 1e200, 0});
    CHECK(huge.x == doctest::Approx(std::numbers::sqrt2 / 2.0));
    CHECK(huge.y == doctest::Approx(std::numbers::sqrt2 / 2.0));
    CHECK(huge.z == 0.0);
    CHECK(equal(normalized({1e-170, 0, 0}), {1, 0, 0}));
    CHECK(equal(normalized({0, -1e-300, 0}), {0, -1, 0}));
}
