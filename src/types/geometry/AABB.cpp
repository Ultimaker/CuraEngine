// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "types/geometry/AABB.h"

#include <algorithm>
#include <limits>

#include "types/AngleRadians.h"
#include "types/geometry/OpenLinesSet.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "utils/linear_alg_2d.h"

namespace curaengine::types::geometry
{

using namespace types;
using namespace utils;


AABB::AABB()
    : min_(point_max, point_max)
    , max_(point_min, point_min)
{
}

AABB::AABB(const Point2LL& min, const Point2LL& max)
    : min_(min)
    , max_(max)
{
}

AABB::AABB(const std::initializer_list<Point2LL>& points)
    : AABB()
{
    for (const auto& pt : points)
    {
        include(pt);
    }
}

AABB::AABB(const Shape& shape)
    : min_(point_max, point_max)
    , max_(point_min, point_min)
{
    calculate(shape);
}

AABB::AABB(const OpenLinesSet& lines)
    : min_(point_max, point_max)
    , max_(point_min, point_min)
{
    calculate(lines);
}

AABB::AABB(const PointsSet& poly)
    : min_(point_max, point_max)
    , max_(point_min, point_min)
{
    calculate(poly);
}

Point2LL AABB::getMiddle() const
{
    return (min_ + max_) / 2;
}

coord_t AABB::distanceSquared(const Point2LL& p) const
{
    const Point2LL a = Point2LL(max_.x, min_.y);
    const Point2LL b = Point2LL(min_.x, max_.y);
    return (contains(p) ? -1 : 1)
         * std::min(
               { linear_alg_2d::getDist2FromLineSegment(min_, a, p),
                 linear_alg_2d::getDist2FromLineSegment(a, max_, p),
                 linear_alg_2d::getDist2FromLineSegment(max_, b, p),
                 linear_alg_2d::getDist2FromLineSegment(b, min_, p) });
}

coord_t AABB::distanceSquared(const AABB& other) const
{
    return std::min(
        {
            distanceSquared(other.min_),
            other.distanceSquared(min_),
            distanceSquared(other.max_),
            other.distanceSquared(max_),
            distanceSquared(Point2LL(other.max_.x, other.min_.y)),
            other.distanceSquared(Point2LL(max_.x, min_.y)),
            distanceSquared(Point2LL(other.min_.x, other.max_.y)),
            other.distanceSquared(Point2LL(min_.x, max_.y)),
        });
}

void AABB::calculate(const Shape& shape)
{
    min_ = Point2LL(point_max, point_max);
    max_ = Point2LL(point_min, point_min);
    for (const Polygon& poly : shape)
    {
        for (const Point2LL& point : poly)
        {
            include(point);
        }
    }
}

void AABB::calculate(const OpenLinesSet& lines)
{
    min_ = Point2LL(point_max, point_max);
    max_ = Point2LL(point_min, point_min);
    for (const OpenPolyline& line : lines)
    {
        for (const Point2LL& point : line)
        {
            include(point);
        }
    }
}

void AABB::calculate(const PointsSet& poly)
{
    min_ = Point2LL(point_max, point_max);
    max_ = Point2LL(point_min, point_min);
    for (const Point2LL& p : poly)
    {
        include(p);
    }
}

bool AABB::contains(const Point2LL& point) const
{
    return point.x >= min_.x && point.x <= max_.x && point.y >= min_.y && point.y <= max_.y;
}

bool AABB::contains(const AABB& other) const
{
    if (area() < 0)
    {
        return false;
    }
    if (other.area() < 0)
    {
        return true;
    }
    return other.min_.x >= min_.x && other.max_.x <= max_.x && other.min_.y >= min_.y && other.max_.y <= max_.y;
}

coord_t AABB::area() const
{
    if (max_.x < min_.x || max_.y < min_.y)
    {
        return -1;
    } // Do the unititialized check explicitly, so there aren't any problems with over/underflow and point_max/point_min.
    return (max_.x - min_.x) * (max_.y - min_.y);
}

bool AABB::hit(const AABB& other) const
{
    if (max_.x < other.min_.x)
        return false;
    if (min_.x > other.max_.x)
        return false;
    if (max_.y < other.min_.y)
        return false;
    if (min_.y > other.max_.y)
        return false;
    return true;
}

void AABB::include(const Point2LL& point)
{
    min_.x = std::min(min_.x, point.x);
    min_.y = std::min(min_.y, point.y);
    max_.x = std::max(max_.x, point.x);
    max_.y = std::max(max_.y, point.y);
}

void AABB::include(const PointsSet& polygon)
{
    for (const Point2LL& point : polygon)
    {
        include(point);
    }
}

void AABB::include(const AABB& other)
{
    // Note that this is different from including the min and max points, since when 'min > max' it's used to denote an negative/empty box.
    min_.x = std::min(min_.x, other.min_.x);
    min_.y = std::min(min_.y, other.min_.y);
    max_.x = std::max(max_.x, other.max_.x);
    max_.y = std::max(max_.y, other.max_.y);
}

void AABB::expand(int dist)
{
    if (min_ == Point2LL(point_max, point_max) || max_ == Point2LL(point_min, point_min))
    {
        return;
    }
    min_.x -= dist;
    min_.y -= dist;
    max_.x += dist;
    max_.y += dist;
}

Polygon AABB::toPolygon() const
{
    return Polygon({ min_, Point2LL(max_.x, min_.y), max_, Point2LL(min_.x, max_.y) }, false);
}

coord_t AABB::width() const
{
    return max_.x - min_.x;
}

coord_t AABB::height() const
{
    return max_.y - min_.y;
}

std::tuple<AABB, AngleRadians> AABB::minimumAreaOrientedBoundingBox(const Shape& shape)
{
    if (shape[0].size() < 2)
    {
        return { { { 0, 0 }, { 0, 0 } }, 0.0 };
    }

    coord_t min_area = std::numeric_limits<coord_t>::max();
    AngleRadians best_angle = 0.0;
    AABB best_aabb = { { 0, 0 }, { 0, 0 } };

    // Iterate through every edge of the polygon
    for (auto iterator = shape[0].beginSegments(); iterator != shape[0].endSegments(); ++iterator)
    {
        const Point2LL& p1 = (*iterator).start;
        const Point2LL& p2 = (*iterator).end;

        const auto x_hat = p2 - p1;
        const auto length = types::geometry::vSize(x_hat);

        if (length < 5)
        {
            continue;
        }

        const auto y_hat = types::geometry::turn90CCW(x_hat);

        AABB aabb;

        // Project all points onto the local axes defined by this edge
        for (const auto& p : shape[0])
        {
            Point2LL local_p = {
                types::geometry::dot(p, x_hat) / length,
                types::geometry::dot(p, y_hat) / length,
            };
            aabb.include(local_p);
        }

        coord_t area = aabb.area();
        if (area < min_area)
        {
            min_area = area;
            best_angle = types::geometry::angle_rad(x_hat);
            best_aabb = aabb;
        }
    }

    return { best_aabb, best_angle };
}

} // namespace curaengine::types::geometry
