// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <cmath>
#include <optional>

#include "utils/math.h"

namespace curaengine::types::geometry
{

class Point2D
{
public:
    Point2D() = default;

    Point2D(const double x, const double y)
        : x_(x)
        , y_(y)
    {
    }

    double x() const
    {
        return x_;
    }

    double y() const
    {
        return y_;
    }

    double vSize2() const
    {
        return x_ * x_ + y_ * y_;
    }

    double vSize() const
    {
        return std::sqrt(vSize2());
    }

    std::optional<Point2D> vNormalized() const
    {
        const double size = vSize();
        if (utils::is_zero(size))
        {
            return std::nullopt;
        }
        return *this / size;
    }

    Point2D rotated90CCW() const
    {
        return Point2D(-y_, x_);
    }

    /*!
     * Rotates the point around the origin
     * \param angle The angle to rotate by, in radians. A positive angle rotates counter-clockwise
     */
    Point2D rotated(const double angle) const
    {
        const double cosine = std::cos(angle);
        const double sine = std::sin(angle);
        return Point2D(x_ * cosine - y_ * sine, x_ * sine + y_ * cosine);
    }

    Point2D operator/(const double scale) const
    {
        return Point2D(x_ / scale, y_ / scale);
    }

    Point2D operator*(const double scale) const
    {
        return Point2D(x_ * scale, y_ * scale);
    }

    Point2D operator-(const Point2D& other) const
    {
        return Point2D(x_ - other.x_, y_ - other.y_);
    }

    Point2D operator+(const Point2D& other) const
    {
        return Point2D(x_ + other.x_, y_ + other.y_);
    }

    Point2D operator-() const
    {
        return Point2D(-x_, -y_);
    }

    static double dot(const Point2D& p0, const Point2D& p1)
    {
        return p0.x_ * p1.x_ + p0.y_ * p1.y_;
    }

    /*!
     * The z component of the cross product of the two vectors, which is positive if p1 is counter-clockwise from p0
     */
    static double cross(const Point2D& p0, const Point2D& p1)
    {
        return p0.x_ * p1.y_ - p0.y_ * p1.x_;
    }

    auto operator<=>(const Point2D&) const = default;

private:
    double x_{}, y_{};
};

inline Point2D lerp(const Point2D& a, const Point2D& b, const double t)
{
    return Point2D(std::lerp(a.x(), b.x(), t), std::lerp(a.y(), b.y(), t));
}

} // namespace curaengine::types::geometry
