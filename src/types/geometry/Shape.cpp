// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "types/geometry/Shape.h"

#include <algorithm>
#include <cstddef>
#include <mapbox/geometry/wagyu/wagyu.hpp>
#include <numeric>
#include <unordered_set>

#include "types/AngleDegrees.h"
#include "types/AngleRadians.h"

#ifdef BUILD_TESTS
#include <boost/geometry/geometries/point_xy.hpp>
#include <boost/geometry/geometries/polygon.hpp>
#include <boost/geometry/io/wkt/read.hpp>
#include <fmt/format.h>
#include <range/v3/to_container.hpp>
#include <range/v3/view/c_str.hpp>
#include <range/v3/view/concat.hpp>
#include <range/v3/view/join.hpp>
#include <range/v3/view/take.hpp>
#include <range/v3/view/transform.hpp>
#endif

#include <range/v3/view/filter.hpp>
#include <range/v3/view/sliding.hpp>

#include "types/Ratio.h"
#include "types/geometry/AABB.h"
#include "types/geometry/MixedLinesSet.h"
#include "types/geometry/OpenLinesSet.h"
#include "types/geometry/OpenPolylineStitcher.h"
#include "types/geometry/PartsView.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/SingleShape.h"
#include "utils/linear_alg_2d.h"

namespace curaengine::types::geometry
{
using namespace types;
using namespace utils;
using types::operator""_mu;

namespace
{
// The polygon of a PolyTree node is only exposed as const, but the tree is a temporary that is discarded after use,
// so we can safely steal the content instead of copying it
Clipper2Lib::Path64&& takePolygon(Clipper2Lib::PolyPath64& node)
{
    return std::move(const_cast<Clipper2Lib::Path64&>(node.Polygon()));
}
} // namespace


Shape::Shape(Clipper2Lib::Paths64&& paths, bool explicitely_closed)
{
    emplace_back(std::move(paths), explicitely_closed);
}

Shape::Shape(const std::vector<Polygon>& polygons)
    : LinesSet<Polygon>(polygons)
{
}

Shape::Shape(const Polygon& polygon)
    : LinesSet<Polygon>(polygon)
{
}

void Shape::emplace_back(Clipper2Lib::Paths64&& paths, bool explicitely_closed)
{
    reserve(size() + paths.size());
    for (Clipper2Lib::Path64& path : paths)
    {
        emplace_back(std::move(path), explicitely_closed);
    }
}

void Shape::emplace_back(Clipper2Lib::Path64&& path, bool explicitely_closed)
{
    static_cast<LinesSet<Polygon>*>(this)->emplace_back(std::move(path), explicitely_closed);
}

void Shape::makeConvex()
{
    // early out if there is nothing to do
    if (empty())
    {
        return;
    }

    // Andrew’s Monotone Chain Convex Hull Algorithm
    std::vector<Point2LL> points;
    for (const Polygon& poly : getLines())
    {
        points.insert(points.end(), poly.begin(), poly.end());
    }

    Polygon convexified;
    auto make_sorted_poly_convex = [&convexified](std::vector<Point2LL>& poly)
    {
        convexified.push_back(poly[0]);

        for (const auto window : poly | ranges::views::sliding(2))
        {
            const auto& current = window[0];
            const auto& after = window[1];

            if (linear_alg_2d::pointIsLeftOfLine(current, convexified.back(), after) < 0)
            {
                // Track backwards to make sure we haven't been in a concave pocket for multiple vertices already.
                while (convexified.size() >= 2
                       && (linear_alg_2d::pointIsLeftOfLine(convexified.back(), convexified[convexified.size() - 2], current) >= 0
                           || linear_alg_2d::pointIsLeftOfLine(convexified.back(), convexified[convexified.size() - 2], convexified.front()) > 0))
                {
                    convexified.pop_back();
                }
                convexified.push_back(current);
            }
        }

        while (convexified.size() >= 2 && (linear_alg_2d::pointIsLeftOfLine(convexified.back(), convexified[convexified.size() - 2], poly.back()) >= 0))
        {
            convexified.pop_back();
        }
    };

    std::stable_sort(
        points.begin(),
        points.end(),
        [](const Point2LL& a, const Point2LL& b)
        {
            return a.x == b.x ? a.y < b.y : a.x < b.x;
        });
    make_sorted_poly_convex(points);
    std::reverse(points.begin(), points.end());
    make_sorted_poly_convex(points);

    setLines({ convexified });
}

Shape Shape::difference(const Shape& other) const
{
    if (empty())
    {
        return {};
    }
    if (other.empty())
    {
        return *this;
    }
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    other.addPaths(clipper, Clipper2Lib::PathType::Clip);
    clipper.Execute(Clipper2Lib::ClipType::Difference, Clipper2Lib::FillRule::EvenOdd, ret);
    return Shape(std::move(ret));
}

Shape Shape::difference(const Polygon& other) const
{
    if (empty())
    {
        return {};
    }
    if (other.empty())
    {
        return *this;
    }
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    other.addPath(clipper, Clipper2Lib::PathType::Clip);
    clipper.Execute(Clipper2Lib::ClipType::Difference, Clipper2Lib::FillRule::EvenOdd, ret);
    return Shape(std::move(ret));
}

Shape Shape::unionPolygons(const Shape& other, Clipper2Lib::FillRule fill_type) const
{
    if (empty() && other.empty())
    {
        return {};
    }
    // No further early outs, as shapes should be able to be 'unioned' with themselves, which will resolve certain issues like self-overlapping polygons.
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    other.addPaths(clipper, Clipper2Lib::PathType::Subject);
    clipper.Execute(Clipper2Lib::ClipType::Union, fill_type, ret);
    return Shape{ std::move(ret) };
}

Shape Shape::unionPolygons(const Polygon& polygon, Clipper2Lib::FillRule fill_type) const
{
    if (empty() && polygon.empty())
    {
        return {};
    }
    // No further early outs, as unioning even with another empty polygon has some beneficial side-effects, such as removing self-overlapping polygons.
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    polygon.addPath(clipper, Clipper2Lib::PathType::Subject);
    clipper.Execute(Clipper2Lib::ClipType::Union, fill_type, ret);
    return Shape{ std::move(ret) };
}

Shape Shape::unionPolygons() const
{
    return unionPolygons(Shape());
}

Shape Shape::intersection(const Shape& other) const
{
    if (empty() || other.empty())
    {
        return {};
    }
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    other.addPaths(clipper, Clipper2Lib::PathType::Clip);
    clipper.Execute(Clipper2Lib::ClipType::Intersection, Clipper2Lib::FillRule::EvenOdd, ret);
    return Shape{ std::move(ret) };
}

Shape Shape::offset(coord_t distance, Clipper2Lib::JoinType join_type, double miter_limit) const
{
    if (empty())
    {
        return {};
    }
    if (distance == 0)
    {
        return *this;
    }

    Clipper2Lib::Paths64 ret;
    Clipper2Lib::ClipperOffset clipper(miter_limit, 10.0);
    unionPolygons().addPaths(clipper, join_type, Clipper2Lib::EndType::Polygon);
    clipper.MiterLimit(miter_limit);
    clipper.Execute(static_cast<double>(distance), ret);
    return Shape{ std::move(ret) };
}

bool Shape::inside(const Point2LL& p, bool border_result) const
{
    return insideWithoutBorder(p).value_or(border_result);
}

[[nodiscard]] std::optional<bool> Shape::insideWithoutBorder(const Point2LL& p) const
{
    int poly_count_inside = 0;
    for (const Polygon& poly : *this)
    {
        const Clipper2Lib::PointInPolygonResult is_inside_this_poly = Clipper2Lib::PointInPolygon(p, poly.getPoints());
        if (is_inside_this_poly == Clipper2Lib::PointInPolygonResult::IsOn)
        {
            // Point is on the border of the polygon, so we cannot conclude if it is inside or outside.
            return std::nullopt;
        }
        if (is_inside_this_poly == Clipper2Lib::PointInPolygonResult::IsInside)
        {
            ++poly_count_inside;
        }
    }
    return (poly_count_inside % 2) == 1;
}

size_t Shape::findInside(const Point2LL& p, bool border_result) const
{
    if (empty())
    {
        return no_index;
    }

    // NOTE: Keep these vectors fixed-size, they replace an (non-standard, sized at runtime) arrays.
    std::vector<int64_t> min_x(size(), std::numeric_limits<int64_t>::max());
    std::vector<int64_t> crossings(size());

    for (size_t poly_idx = 0; poly_idx < size(); poly_idx++)
    {
        const Polygon& poly = (*this)[poly_idx];
        Point2LL p0 = poly.back();
        for (const Point2LL& p1 : poly)
        {
            short comp = linear_alg_2d::pointLiesOnTheRightOfLine(p, p0, p1);
            if (comp == 1)
            {
                crossings[poly_idx]++;
                int64_t x;
                if (p1.y == p0.y)
                {
                    x = p0.x;
                }
                else
                {
                    x = p0.x + (p1.x - p0.x) * (p.y - p0.y) / (p1.y - p0.y);
                }
                min_x[poly_idx] = std::min(x, min_x[poly_idx]);
            }
            else if (border_result && comp == 0)
            {
                return poly_idx;
            }
            p0 = p1;
        }
    }

    int64_t min_x_uneven = std::numeric_limits<int64_t>::max();
    size_t ret = no_index;
    size_t n_unevens = 0;
    for (size_t array_idx = 0; array_idx < size(); array_idx++)
    {
        if (crossings[array_idx] % 2 == 1)
        {
            n_unevens++;
            if (min_x[array_idx] < min_x_uneven)
            {
                min_x_uneven = min_x[array_idx];
                ret = array_idx;
            }
        }
    }
    if (n_unevens % 2 == 0)
    {
        ret = no_index;
    }
    return ret;
}

template<class LineType>
OpenLinesSet Shape::intersection(const LinesSet<LineType>& polylines, bool restitch, const coord_t max_stitch_distance, const bool split_into_segments) const
{
    if (empty() || polylines.empty())
    {
        return {};
    }


    Clipper clipper;
    if (split_into_segments)
    {
        polylines.splitIntoSegments().addPaths(clipper, Clipper2Lib::PathType::Subject);
    }
    else
    {
        polylines.addPaths(clipper, Clipper2Lib::PathType::Subject);
    }
    addPaths(clipper, Clipper2Lib::PathType::Clip);
    Clipper2Lib::Paths64 closed_paths;
    Clipper2Lib::Paths64 result_paths;
    clipper.Execute(Clipper2Lib::ClipType::Intersection, Clipper2Lib::FillRule::EvenOdd, closed_paths, result_paths);

    OpenLinesSet result_lines(std::move(result_paths));

    if (restitch)
    {
        OpenLinesSet result_open_lines;
        Shape result_closed_lines;

        const coord_t snap_distance = 10_mu;
        OpenPolylineStitcher::stitch(result_lines, result_open_lines, result_closed_lines, max_stitch_distance, snap_distance);

        result_lines = std::move(result_open_lines);
        // if open polylines got stitched into closed polylines, split them back up into open polylines again, because the result only admits open polylines
        for (ClosedPolyline& closed_line : result_closed_lines)
        {
            if (! closed_line.empty())
            {
                if (closed_line.size() > 2)
                {
                    closed_line.push_back(closed_line.front());
                }
                result_lines.emplace_back(std::move(closed_line.getPoints()));
            }
        }
    }

    return result_lines;
}

Shape Shape::xorPolygons(const Shape& other, Clipper2Lib::FillRule pft) const
{
    if (empty())
    {
        return other;
    }
    if (other.empty())
    {
        return *this;
    }
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    other.addPaths(clipper, Clipper2Lib::PathType::Clip);
    clipper.Execute(Clipper2Lib::ClipType::Xor, pft, ret);
    return Shape{ std::move(ret) };
}

Shape Shape::execute(Clipper2Lib::FillRule pft) const
{
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    clipper.Execute(Clipper2Lib::ClipType::Xor, pft, ret);
    return Shape{ std::move(ret) };
}

Shape Shape::offsetMulti(const std::vector<coord_t>& offset_dists) const
{
    // we need as many offset-dists as points
    assert(pointCount() == offset_dists.size());

    Clipper2Lib::Paths64 ret;
    size_t i = 0;
    for (const Polygon& poly_line : (*this)
                                        | ranges::views::filter(
                                            [](const Polygon& path)
                                            {
                                                return ! path.empty();
                                            }))
    {
        Polygon ret_poly_line;

        auto prev_p = poly_line.back();
        auto prev_dist = offset_dists[i + poly_line.size() - 1];

        for (const Point2LL& p : poly_line)
        {
            auto offset_dist = offset_dists[i];

            auto vec_dir = prev_p - p;

            constexpr coord_t min_vec_len = 10;
            if (vSize2(vec_dir) > min_vec_len * min_vec_len)
            {
                auto offset_p1 = turn90CCW(normal(vec_dir, prev_dist));
                auto offset_p2 = turn90CCW(normal(vec_dir, offset_dist));

                ret_poly_line.push_back(prev_p + offset_p1);
                ret_poly_line.push_back(p + offset_p2);
            }

            prev_p = p;
            prev_dist = offset_dist;
            i++;
        }

        ret.push_back(std::move(ret_poly_line.getPoints()));
    }

    return Shape(Clipper2Lib::Union(ret, Clipper2Lib::FillRule::Positive));
}

Shape Shape::getOutsidePolygons() const
{
    if (empty())
    {
        return {};
    }
    if (size() == 1)
    {
        return *this;
    }

    Shape ret;
    Clipper clipper;
    Clipper2Lib::PolyTree64 poly_tree;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    clipper.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::EvenOdd, poly_tree);

    for (size_t outer_poly_idx = 0; outer_poly_idx < static_cast<size_t>(poly_tree.Count()); outer_poly_idx++)
    {
        Clipper2Lib::PolyPath64* child = poly_tree.Child(outer_poly_idx);
        ret.emplace_back(takePolygon(*child));
    }
    return ret;
}

void Shape::removeEmptyHolesProcessPolyTreeNode(const Clipper2Lib::PolyPath64& node, const bool remove_holes, Shape& ret) const
{
    for (size_t outer_poly_idx = 0; outer_poly_idx < static_cast<size_t>(node.Count()); outer_poly_idx++)
    {
        Clipper2Lib::PolyPath64* child = node.Child(outer_poly_idx);
        if (remove_holes)
        {
            ret.emplace_back(takePolygon(*child));
        }
        for (size_t hole_node_idx = 0; hole_node_idx < static_cast<size_t>(child->Count()); hole_node_idx++)
        {
            Clipper2Lib::PolyPath64& hole_node = *child->Child(hole_node_idx);
            if ((hole_node.Count() > 0) == remove_holes)
            {
                ret.emplace_back(takePolygon(hole_node));
                removeEmptyHolesProcessPolyTreeNode(hole_node, remove_holes, ret);
            }
        }
    }
}

void Shape::removeSmallAreas(const double min_area_size, const bool remove_holes)
{
    auto new_end = end();
    if (remove_holes)
    {
        for (auto it = begin(); it < new_end;)
        {
            // All polygons smaller than target are removed by replacing them with a polygon from the back of the vector
            if (std::abs(it->area()) / 1000000.0 < min_area_size)
            {
                *it = std::move(*--new_end);
                continue;
            }
            it++; // Skipped on removal such that the polygon just swaped in is checked next
        }
    }
    else
    {
        // For each polygon, computes the signed area, move small outlines at the end of the vector and keep references on small holes
        std::vector<Polygon*> small_holes;
        for (auto it = begin(); it < new_end;)
        {
            double area = it->area() / 1000000.0;
            if (std::abs(area) < min_area_size)
            {
                if (area >= 0)
                {
                    --new_end;
                    if (it < new_end)
                    {
                        std::swap(*new_end, *it);
                        continue;
                    }
                    break;
                }
                small_holes.push_back(&(*it));
            }
            it++; // Skipped on removal such that the polygon just swaped in is checked next
        }

        // Removes small holes that have their first point inside one of the removed outlines
        // Iterating in reverse ensures that unprocessed small holes won't be moved
        const auto removed_outlines_start = new_end;
        for (auto hole_it = small_holes.rbegin(); hole_it < small_holes.rend(); hole_it++)
        {
            for (auto outline_it = removed_outlines_start; outline_it < end(); outline_it++)
            {
                if (outline_it->inside((*hole_it)->front()))
                {
                    **hole_it = std::move(*--new_end);
                    break;
                }
            }
        }
    }
    resize(new_end - begin());
}

Shape Shape::removePolygon(const Shape& to_be_removed, int same_distance) const
{
    Shape result;
    for (size_t poly_keep_idx = 0; poly_keep_idx < size(); poly_keep_idx++)
    {
        const Polygon& poly_keep = (*this)[poly_keep_idx];
        bool should_be_removed = false;
        if (! poly_keep.empty())
        {
            for (const Polygon& poly_rem : to_be_removed)
            {
                if (poly_rem.size() != poly_keep.size() || poly_rem.empty())
                {
                    continue;
                }

                // find closest point, supposing this point aligns the two shapes in the best way
                size_t closest_point_idx = 0;
                coord_t smallest_dist2 = -1;
                for (size_t point_rem_idx = 0; point_rem_idx < poly_rem.size(); point_rem_idx++)
                {
                    coord_t dist2 = vSize2(poly_rem[point_rem_idx] - poly_keep[0]);
                    if (dist2 < smallest_dist2 || smallest_dist2 < 0)
                    {
                        smallest_dist2 = dist2;
                        closest_point_idx = point_rem_idx;
                    }
                }
                bool poly_rem_is_poly_keep = true;
                // compare the two polygons on all points
                if (smallest_dist2 > static_cast<coord_t>(same_distance * same_distance))
                {
                    continue;
                }
                for (size_t point_idx = 0; point_idx < poly_rem.size(); point_idx++)
                {
                    coord_t dist2 = vSize2(poly_rem[(closest_point_idx + point_idx) % poly_rem.size()] - poly_keep[point_idx]);
                    if (dist2 > static_cast<coord_t>(same_distance * same_distance))
                    {
                        poly_rem_is_poly_keep = false;
                        break;
                    }
                }
                if (poly_rem_is_poly_keep)
                {
                    should_be_removed = true;
                    break;
                }
            }
        }
        if (! should_be_removed)
        {
            result.push_back(poly_keep);
        }
    }
    return result;
}

Shape Shape::processEvenOdd(Clipper2Lib::FillRule poly_fill_type) const
{
    Clipper2Lib::Paths64 ret;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    clipper.Execute(Clipper2Lib::ClipType::Union, poly_fill_type, ret);
    return Shape{ std::move(ret) };
}

Shape Shape::smoothOutward(const AngleDegrees max_angle, int shortcut_length) const
{
    Shape ret;
    for (const Polygon& poly : (*this))
    {
        if (poly.size() < 3)
        {
            continue;
        }
        if (poly.size() == 3)
        {
            ret.push_back(poly);
            continue;
        }
        poly.smoothOutward(max_angle, shortcut_length, ret.newLine());
        if (ret.back().size() < 3)
        {
            ret.resize(ret.size() - 1);
        }
    }
    return ret;
}

Shape Shape::smooth(int remove_length) const
{
    Shape ret;
    for (const Polygon& poly : (*this))
    {
        if (poly.size() < 3)
        {
            continue;
        }
        if (poly.size() == 3)
        {
            ret.push_back(poly);
            continue;
        }
        poly.smooth(remove_length, ret.newLine());
        Polygon& back = ret.back();
        if (back.size() < 3)
        {
            back.resize(back.size() - 1);
        }
    }
    return ret;
}

Shape Shape::smooth2(int remove_length, int min_area) const
{
    Shape ret;
    for (const Polygon& poly : (*this))
    {
        if (poly.empty())
        {
            continue;
        }
        if (poly.area() < min_area || poly.size() <= 5) // when optimally removing, a poly with 5 pieces results in a triangle. Smaller polys dont have area!
        {
            ret.push_back(poly);
            continue;
        }
        if (poly.size() < 4)
        {
            ret.push_back(poly);
        }
        else
        {
            poly.smooth2(remove_length, ret.newLine());
        }
    }
    return ret;
}

void Shape::removeColinearEdges(const AngleRadians max_deviation_angle)
{
    Shape& thiss = *this;
    for (size_t p = 0; p < size(); p++)
    {
        thiss[p].removeColinearEdges(max_deviation_angle);
        if (thiss[p].size() < 3)
        {
            removeAt(p);
            p--;
        }
    }
}

double Shape::area() const
{
    return std::accumulate(
        begin(),
        end(),
        0.0,
        [](double total, const Polygon& poly)
        {
            // note: holes already have negative area
            return total + poly.area();
        });
}

std::vector<SingleShape> Shape::splitIntoParts(bool union_all) const
{
    std::vector<SingleShape> ret;
    Clipper clipper;
    Clipper2Lib::PolyTree64 result_poly_tree;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    if (union_all)
    {
        clipper.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::NonZero, result_poly_tree);
    }
    else
    {
        clipper.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::EvenOdd, result_poly_tree);
    }

    splitIntoPartsProcessPolyTreeNode(&result_poly_tree, ret);
    return ret;
}

void Shape::splitIntoPartsProcessPolyTreeNode(Clipper2Lib::PolyPath64* node, std::vector<SingleShape>& ret) const
{
    for (size_t n = 0; n < static_cast<size_t>(node->Count()); n++)
    {
        Clipper2Lib::PolyPath64* child = node->Child(n);
        SingleShape part;
        part.emplace_back(takePolygon(*child));
        for (size_t i = 0; i < static_cast<size_t>(child->Count()); i++)
        {
            part.emplace_back(takePolygon(*child->Child(i)));
            splitIntoPartsProcessPolyTreeNode(child->Child(i), ret);
        }
        ret.push_back(std::move(part));
    }
}

std::vector<Shape> Shape::sortByNesting() const
{
    std::vector<Shape> ret;
    Clipper clipper;
    Clipper2Lib::PolyTree64 result_poly_tree;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    clipper.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::EvenOdd, result_poly_tree);

    sortByNestingProcessPolyTreeNode(&result_poly_tree, 0, ret);
    return ret;
}

void Shape::sortByNestingProcessPolyTreeNode(Clipper2Lib::PolyPath64* node, const size_t nesting_idx, std::vector<Shape>& ret) const
{
    for (size_t n = 0; n < static_cast<size_t>(node->Count()); n++)
    {
        Clipper2Lib::PolyPath64* child = node->Child(n);
        if (nesting_idx >= ret.size())
        {
            ret.resize(nesting_idx + 1);
        }
        ret[nesting_idx].emplace_back(takePolygon(*child));
        sortByNestingProcessPolyTreeNode(child, nesting_idx + 1, ret);
    }
}

PartsView Shape::splitIntoPartsView(bool union_all)
{
    Shape reordered;
    PartsView parts_view(*this);
    Clipper clipper;
    Clipper2Lib::PolyTree64 result_poly_tree;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    if (union_all)
    {
        clipper.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::NonZero, result_poly_tree);
    }
    else
    {
        clipper.Execute(Clipper2Lib::ClipType::Union, Clipper2Lib::FillRule::EvenOdd, result_poly_tree);
    }

    splitIntoPartsViewProcessPolyTreeNode(parts_view, reordered, &result_poly_tree);

    (*this) = std::move(reordered);
    return parts_view;
}

void Shape::splitIntoPartsViewProcessPolyTreeNode(PartsView& partsView, Shape& reordered, Clipper2Lib::PolyPath64* node) const
{
    for (size_t n = 0; n < static_cast<size_t>(node->Count()); n++)
    {
        Clipper2Lib::PolyPath64* child = node->Child(n);
        partsView.emplace_back();
        size_t pos = partsView.size() - 1;
        partsView[pos].push_back(reordered.size());
        reordered.emplace_back(takePolygon(*child));
        for (size_t i = 0; i < static_cast<size_t>(child->Count()); i++)
        {
            partsView[pos].push_back(reordered.size());
            reordered.emplace_back(takePolygon(*child->Child(i)));
            splitIntoPartsViewProcessPolyTreeNode(partsView, reordered, child->Child(i));
        }
    }
}

Shape Shape::removeNearSelfIntersections() const
{
    using map_pt = mapbox::geometry::point<coord_t>;
    using map_ring = mapbox::geometry::linear_ring<coord_t>;
    using map_poly = mapbox::geometry::polygon<coord_t>;
    using map_mpoly = mapbox::geometry::multi_polygon<coord_t>;

    map_mpoly mwpoly;

    mapbox::geometry::wagyu::wagyu<coord_t> wagyu;

    for (auto& polygon : splitIntoParts())
    {
        mwpoly.emplace_back();
        map_poly& wpoly = mwpoly.back();
        for (auto& path : polygon)
        {
            wpoly.push_back(std::move(*reinterpret_cast<std::vector<mapbox::geometry::point<coord_t>>*>(&path.getPoints())));
            for (auto& point : wpoly.back())
            {
                point.x /= 4;
                point.y /= 4;
            }
            wagyu.add_ring(wpoly.back());
        }
    }

    map_mpoly sln;

    wagyu.execute(mapbox::geometry::wagyu::clip_type_union, sln, mapbox::geometry::wagyu::fill_type_even_odd, mapbox::geometry::wagyu::fill_type_even_odd);

    Shape polys;

    for (auto& poly : sln)
    {
        for (auto& ring : poly)
        {
            ring.pop_back();
            for (auto& point : ring)
            {
                point.x *= 4;
                point.y *= 4;
            }
            polys.emplace_back(std::move(*reinterpret_cast<Clipper2Lib::Path64*>(&ring)));
        }
    }
    polys = polys.unionPolygons();
    polys.removeColinearEdges();

    return polys;
}

void Shape::simplify(Clipper2Lib::FillRule fill_type)
{
    if (empty())
    {
        return;
    }

    // Union with the given fill rule, written here in order to avoid having to put all the polygons in a transitory list
    Clipper clipper;
    Clipper2Lib::Paths64 ret;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    clipper.Execute(Clipper2Lib::ClipType::Union, fill_type, ret);

    resize(ret.size());

    for (size_t i = 0; i < ret.size(); i++)
    {
        Polygon& polygon = getLines()[i];
        polygon.setExplicitlyClosed(clipper_explicitely_closed_); // Required for polygon newly created by resize()
        polygon.setPoints(std::move(ret[i]));
    }
}

std::vector<float> Shape::intersectionsWithSegment(const Point2LL& start, const Point2LL& end) const
{
    std::vector<float> result;

    const AABB lineseg_aabb({ start, end });

    for (const Polygon& polygon : getLines())
    {
        for (auto iterator = polygon.beginSegments(); iterator != polygon.endSegments(); ++iterator)
        {
            if (! AABB({ (*iterator).start, (*iterator).end }).hit(lineseg_aabb))
            {
                continue;
            }

            float t, u;
            if (linear_alg_2d::segmentSegmentIntersection(start, end, (*iterator).start, (*iterator).end, t, u))
            {
                result.push_back(t);
            }
        }
    }

    return result;
}

Shape Shape::createTubeShape(const coord_t inner_offset, const coord_t outer_offset) const
{
    return offset(outer_offset).difference(offset(-inner_offset));
}

void Shape::ensureManifold()
{
    std::vector<Point2LL> duplicate_locations;
    std::unordered_set<Point2LL> poly_locations;
    for (const Polygon& poly : (*this))
    {
        for (const Point2LL& p : poly)
        {
            if (poly_locations.find(p) != poly_locations.end())
            {
                duplicate_locations.push_back(p);
            }
            poly_locations.emplace(p);
        }
    }
    Shape removal_dots;
    for (const Point2LL& p : duplicate_locations)
    {
        Polygon& dot = removal_dots.newLine();
        dot.push_back(p + Point2LL(0, 5));
        dot.push_back(p + Point2LL(5, 0));
        dot.push_back(p + Point2LL(0, -5));
        dot.push_back(p + Point2LL(-5, 0));
    }
    if (! removal_dots.empty())
    {
        *this = difference(removal_dots);
    }
}

#ifdef BUILD_TESTS
[[maybe_unused]] Shape Shape::fromWkt(const std::string& wkt)
{
    typedef boost::geometry::model::d2::point_xy<double> point_type;
    typedef boost::geometry::model::polygon<point_type> polygon_type;

    polygon_type poly;
    boost::geometry::read_wkt(wkt, poly);

    Shape ret;

    Polygon outer;
    for (const auto& point : poly.outer())
    {
        outer.emplace_back(point.x(), point.y());
    }
    ret.push_back(outer);

    for (const auto& hole : poly.inners())
    {
        Polygon inner;
        for (const auto& point : hole)
        {
            inner.emplace_back(point.x(), point.y());
        }
        ret.push_back(inner);
    }

    return ret;
}

[[maybe_unused]] void Shape::writeWkt(std::ostream& stream) const
{
    stream << "POLYGON (";
    const auto paths_str = getLines()
                         | ranges::views::transform(
                               [](const Polygon& path)
                               {
                                   const auto line_string = ranges::views::concat(path, path | ranges::views::take(1))
                                                          | ranges::views::transform(
                                                                [](const Point2LL& point)
                                                                {
                                                                    return fmt::format("{} {}", point.x, point.y);
                                                                })
                                                          | ranges::views::join(ranges::views::c_str(", ")) | ranges::to<std::string>();
                                   return "(" + line_string + ")";
                               })
                         | ranges::views::join(ranges::views::c_str(", ")) | ranges::to<std::string>();
    stream << paths_str;
    stream << ")";
}
#endif

template OpenLinesSet Shape::intersection(const LinesSet<OpenPolyline>& polylines, bool restitch, const coord_t max_stitch_distance, const bool split_into_segments) const;
template OpenLinesSet Shape::intersection(const LinesSet<ClosedPolyline>& polylines, bool restitch, const coord_t max_stitch_distance, const bool split_into_segments) const;
template OpenLinesSet Shape::intersection(const LinesSet<Polygon>& polylines, bool restitch, const coord_t max_stitch_distance, const bool split_into_segments) const;

} // namespace curaengine::types::geometry
