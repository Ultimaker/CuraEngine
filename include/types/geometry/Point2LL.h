// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

/**
The integer point classes are used as soon as possible and represent microns in 2D or 3D space.
Integer points are used to avoid floating point rounding errors, and because Clipper uses them.
*/
#include <cmath>
#include <limits>
#include <clipper2/clipper.h>

#include "types/AngleDegrees.h"
#include "types/AngleRadians.h"
#include "types/Coord_t.h"
#include "types/generic.h"

namespace curaengine::types::geometry
{

using types::fuzzy_equal;
using types::lerp;

class Point3LL;

/* 64bit Points are used mostly throughout the code, these are the 2D points from Clipper2 */
using Point2LL = Clipper2Lib::Point64;

inline constexpr coord_t point_min = std::numeric_limits<coord_t>::min();
inline constexpr coord_t point_max = std::numeric_limits<coord_t>::max();

static Point2LL no_point(point_min, point_min);

/* Extra operators to make it easier to do math with the 64bit Point objects */
/* Unary minus, binary plus and minus, equality and inequality are provided by Clipper2Lib::Point64 */

static inline Point2LL operator*(const Point2LL& p0, const types::coord_t i)
{
    return { p0.x * i, p0.y * i };
}

template<types::numeric T> // Use only for numeric types.
static inline Point2LL operator*(const Point2LL& p0, const T i)
{
    return { std::llrint(static_cast<T>(p0.x) * i), std::llrint(static_cast<T>(p0.y) * i) };
}

template<types::numeric T>
static inline Point2LL operator*(const T i, const Point2LL& p0)
{
    return p0 * i;
}

static inline Point2LL operator/(const Point2LL& p0, const types::coord_t i)
{
    return { p0.x / i, p0.y / i };
}

static inline Point2LL operator/(const Point2LL& p0, const Point2LL& p1)
{
    return { p0.x / p1.x, p0.y / p1.y };
}

static inline Point2LL operator%(const Point2LL& p0, const types::coord_t i)
{
    return { p0.x % i, p0.y % i };
}

static inline Point2LL& operator+=(Point2LL& p0, const Point2LL& p1)
{
    p0.x += p1.x;
    p0.y += p1.y;
    return p0;
}

static inline Point2LL& operator-=(Point2LL& p0, const Point2LL& p1)
{
    p0.x -= p1.x;
    p0.y -= p1.y;
    return p0;
}


// static inline bool operator==(const Point& p0, const Point& p1) { return p0.x==p1.x&&p0.y==p1.y; }
// static inline bool operator!=(const Point& p0, const Point& p1) { return p0.x!=p1.x||p0.y!=p1.y; }

static inline types::coord_t vSize2(const Point2LL& p0)
{
    return p0.x * p0.x + p0.y * p0.y;
}

static inline double vSize2f(const Point2LL& p0)
{
    return static_cast<double>(p0.x) * static_cast<double>(p0.x) + static_cast<double>(p0.y) * static_cast<double>(p0.y);
}

static inline bool shorterThan(const Point2LL& p0, const types::coord_t len)
{
    if (p0.x > len || p0.x < -len)
    {
        return false;
    }
    if (p0.y > len || p0.y < -len)
    {
        return false;
    }
    return vSize2(p0) <= len * len;
}

static inline types::coord_t vSize(const Point2LL& p0)
{
    return std::llrint(sqrt(static_cast<double>(vSize2(p0))));
}

static inline types::coord_t vSizef(const Point2LL& p0)
{
    return std::sqrt(vSize2f(p0));
}

static inline double vSizeMM(const Point2LL& p0)
{
    double fx = intToMm(p0.x);
    double fy = intToMm(p0.y);
    return std::sqrt(fx * fx + fy * fy);
}

static inline Point2LL normal(const Point2LL& p0, types::coord_t length)
{
    const types::coord_t len{ vSize(p0) };
    if (len < 1)
    {
        return { length, types::coord_t{ 0 } };
    }
    return p0 * length / len;
}

static inline Point2LL turn90CCW(const Point2LL& p0)
{
    return { -p0.y, p0.x };
}

static inline Point2LL rotate(const Point2LL& p0, double angle)
{
    const double cos_component = std::cos(angle);
    const double sin_component = std::sin(angle);
    const auto x = static_cast<double>(p0.x);
    const auto y = static_cast<double>(p0.y);
    return { std::llrint(cos_component * x - sin_component * y), std::llrint(sin_component * x + cos_component * y) };
}

static inline types::coord_t dot(const Point2LL& p0, const Point2LL& p1)
{
    return p0.x * p1.x + p0.y * p1.y;
}

static inline types::coord_t cross(const Point2LL& p0, const Point2LL& p1)
{
    return p0.x * p1.y - p0.y * p1.x;
}

// Identity function, used to be able to make templated algorithms where the input is sometimes points, sometimes things that contain or can be converted to points.
static inline const Point2LL& make_point(const Point2LL& p)
{
    return p;
}

static inline const types::AngleRadians angle_rad(const Point2LL& p)
{
    return std::atan2(p.y, p.x);
}

static inline const types::AngleDegrees angle_deg(const Point2LL& p)
{
    return types::AngleDegrees(angle_rad(p));
}

Point2LL operator+(const Point2LL& p2, const Point3LL& p3);

Point3LL operator+(const Point3LL& p3, const Point2LL& p2);

Point3LL& operator+=(Point3LL& p3, const Point2LL& p2);

Point3LL operator-(const Point3LL& p3, const Point2LL& p2);

Point3LL& operator-=(Point3LL& p3, const Point2LL& p2);

Point2LL operator-(const Point2LL& p2, const Point3LL& p3);

inline Point2LL lerp(const Point2LL& a, const Point2LL& b, const double t)
{
    return Point2LL(lerp(a.x, b.x, t), lerp(a.y, b.y, t));
}

/*! Returns true if the points are equal or close enough to each other to be considered equal */
inline bool fuzzy_equal(const Point2LL& a, const Point2LL& b)
{
    return fuzzy_equal(a.x, b.x) && fuzzy_equal(a.y, b.y);
}

} // namespace curaengine::types::geometry

namespace std
{
template<>
struct hash<::curaengine::types::geometry::Point2LL>
{
    size_t operator()(const ::curaengine::types::geometry::Point2LL& pp) const noexcept
    {
        static int prime = 31;
        int result = 89;
        result = static_cast<int>(result * prime + pp.x);
        result = static_cast<int>(result * prime + pp.y);
        return static_cast<size_t>(result);
    }
};
} // namespace std

namespace Clipper2Lib
{
using ::curaengine::types::geometry::operator*;
using ::curaengine::types::geometry::operator/;
using ::curaengine::types::geometry::operator%;
using ::curaengine::types::geometry::operator+=;
using ::curaengine::types::geometry::operator-=;

inline bool operator<(const Point64& lhs, const Point64& rhs)
{
    return lhs.x < rhs.x || (lhs.x == rhs.x && lhs.y < rhs.y);
}
} // namespace Clipper2Lib
