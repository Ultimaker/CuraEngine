// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "seam/CornerSeamCandidatesGenerator.h"

#include <cmath>
#include <numbers>
#include <optional>

#include <range/v3/algorithm/remove_if.hpp>

#include "types/AngleDegrees.h"
#include "types/AngleRadians.h"
#include "types/geometry/Point2D.h"
#include "types/geometry/conversions/Point2D_Point2LL.h"
#include "utils/linear_alg_2d.h"
#include "utils/math.h"

namespace curaengine::seam
{

using namespace types;
using namespace types::geometry;
using namespace types::geometry::conversions;
using namespace utils;

/*! The parameters of the detection of the corners of a path. All lengths are in micrometers, all angles in radians */
struct CornerDetectionParams
{
    AngleRadians min_vertex_turn; // Vertices turning by less than this angle are considered as straight, so they never belong to a corner and they end the current one
    double max_radius; // The radius of the arc of a corner cannot exceed this value, flatter arcs are not corners. A corner that spreads over this length gets half the score
    double max_deviation; // The maximum distance between the path and the fillet that models a corner. Corners that are so close that a single fillet fits them are merged
    double concave_weight; // The weight of the score of the concave corners
    double convex_weight; // The weight of the score of the convex corners
};

namespace
{

/*! Data of the segment that goes from a vertex to the next one */
struct Segment
{
    double length;
    Point2D direction; // Normalized direction
};

/*! The data of a closed path that is needed to find its corners */
struct PathData
{
    std::vector<Point2D> positions;
    std::vector<Segment> segments; // Segment i goes from vertex i to vertex i + 1
    std::vector<double> turns; // Signed turn of each vertex, positive is a left turn, which is concave
};

/*! A fillet is an arc of circle that is prolonged by its two tangents, which is how a rounded corner looks like */
struct Fillet
{
    Point2D tangent_in; // Where the arc starts
    Point2D direction_in;
    Point2D tangent_out; // Where the arc ends
    Point2D direction_out;
    Point2D center;
    double radius;
    double turn; // Signed turn of the arc
};

/*! The result of fitting a fillet on a group of consecutive vertices */
struct FilletFit
{
    double turn; // Total signed turn of the vertices
    double residual; // Maximum distance between the path and the fillet
    size_t nearest_vertex; // Start of the segment that contains the point of the path that is the closest to the apex of the fillet
    double nearest_distance; // Distance of that point to the start of the segment
};

} // namespace

static CornerDetectionParams makeCornerDetectionParams(const coord_t wall_line_width_0, const EZSeamCornerPrefType corner_preference)
{
    double concave_weight{ 1.0 };
    double convex_weight{ 1.0 };

    switch (corner_preference)
    {
    case EZSeamCornerPrefType::ZSeamCornerPrefInner:
        // Give advantage to concave corners. More advantage for sharper corners.
        concave_weight = 1.0;
        convex_weight = 0.0;
        break;
    case EZSeamCornerPrefType::ZSeamCornerPrefOuter:
        // Give advantage to convex corners. More advantage for sharper corners.
        concave_weight = 0.0;
        convex_weight = 1.0;
        break;
    case EZSeamCornerPrefType::ZSeamCornerPrefAny:
        // Still give sharper corners more advantage.
        concave_weight = 1.0;
        convex_weight = 1.0;
        break;
    case EZSeamCornerPrefType::ZSeamCornerPrefWeighted:
        // Give sharper corners some advantage, but concave sharper corners even more.
        concave_weight = 1.0;
        convex_weight = 0.5;
        break;
    case EZSeamCornerPrefType::Plugin:
        break;
    }

    return CornerDetectionParams{ .min_vertex_turn = AngleRadians{ AngleDegrees{ 1 } }, // 1°, below this a turn is considered as straight
                                  .max_radius = 2000.0, // Arcs flatter than a 2 mm radius are not corners
                                  .max_deviation
                                  = static_cast<double>(wall_line_width_0) * 0.25, // Corners that are closer than this deviation from a single rounded corner cannot be told apart
                                  .concave_weight = concave_weight,
                                  .convex_weight = convex_weight };
}

static double distanceToFillet(const Fillet& fillet, const Point2D& point)
{
    double distance
        = std::min(linear_alg_2d::getDistFromRay(point, fillet.tangent_in, -fillet.direction_in), linear_alg_2d::getDistFromRay(point, fillet.tangent_out, fillet.direction_out));

    if (fillet.radius > 0.0)
    {
        const Point2D from_center = point - fillet.center;
        const Point2D start = fillet.tangent_in - fillet.center;
        double angle = std::atan2(Point2D::cross(start, from_center), Point2D::dot(start, from_center)) * sign(fillet.turn);
        if (angle < 0.0)
        {
            angle += 2.0 * std::numbers::pi;
        }

        if (angle <= std::abs(fillet.turn))
        {
            distance = std::min(distance, std::abs(from_center.vSize() - fillet.radius));
        }
    }

    return distance;
}

/*!
 * Fits a fillet on a group of consecutive vertices. The two tangents of the fillet are the directions of the path at the first
 * and last vertices of the group (the mean of the directions of the segments around them), which gives the apex. The radius is then
 * deduced from how deep the group is from the apex.
 * @param path The path
 * @param first The first vertex of the group
 * @param size The number of vertices in the group
 * @param params The parameters of the detection of the corners
 * @return The fit, or nullopt if the vertices cannot be described by a single fillet
 */
static std::optional<FilletFit> fitFillet(const PathData& path, const size_t first, const size_t size, const CornerDetectionParams& params)
{
    const size_t count = path.positions.size();
    const size_t last = (first + size - 1) % count;
    const size_t previous = (first + count - 1) % count;

    double total_turn = 0.0;
    for (size_t i = 0; i < size; ++i)
    {
        total_turn += path.turns[(first + i) % count];
    }

    if (size == 1)
    {
        // A single vertex is a perfectly sharp corner
        return FilletFit{ .turn = total_turn, .residual = 0.0, .nearest_vertex = first, .nearest_distance = 0.0 };
    }

    // The tangents are the directions of the path at the first and last vertices of the group
    const Point2D direction_in = path.segments[previous].direction.rotated(path.turns[first] / 2.0);
    const Point2D direction_out = path.segments[last].direction.rotated(-path.turns[last] / 2.0);
    const double arc_turn = total_turn - (path.turns[first] + path.turns[last]) / 2.0;

    constexpr double max_arc_turn = std::numbers::pi - 0.1; // The tangents get parallel for a U-turn, so the apex is not defined
    if (std::abs(arc_turn) >= max_arc_turn)
    {
        return std::nullopt;
    }

    // The apex is the intersection of the tangents. It must be ahead of the first vertex and behind the last one
    const Point2D chord = path.positions[last] - path.positions[first];
    const double determinant = Point2D::cross(direction_in, direction_out);
    const double along_in = Point2D::cross(chord, direction_out) / determinant;
    const double along_out = Point2D::cross(direction_in, chord) / determinant;
    if (along_in < -static_cast<double>(epsilon) || along_out < -static_cast<double>(epsilon))
    {
        return std::nullopt;
    }
    const Point2D apex = path.positions[first] + direction_in * std::max(along_in, 0.0);

    // How deep the path is from the apex, along the bisector of the tangents, gives the radius, because the middle of an arc is at a distance of
    // tangent_length * tan(turn / 4) from the apex
    const Point2D bisector = (direction_out - direction_in) / (direction_out - direction_in).vSize();
    double depth = std::numeric_limits<double>::max();
    size_t nearest_vertex = first;
    double nearest_distance = 0.0;
    for (size_t i = 0; i + 1 < size; ++i)
    {
        const size_t vertex = (first + i) % count;
        const Segment& segment = path.segments[vertex];
        const Point2D to_start = path.positions[vertex] - apex;
        const double denominator = Point2D::cross(bisector, segment.direction);
        if (std::abs(denominator) < 1e-9)
        {
            continue;
        }
        const double along_bisector = Point2D::cross(to_start, segment.direction) / denominator;
        const double along_segment = Point2D::cross(to_start, bisector) / denominator;
        if (along_bisector >= 0.0 && along_bisector < depth && along_segment >= -static_cast<double>(epsilon) && along_segment <= segment.length + static_cast<double>(epsilon))
        {
            depth = along_bisector;
            nearest_vertex = vertex;
            nearest_distance = std::clamp(along_segment, 0.0, segment.length);
        }
    }

    if (depth == std::numeric_limits<double>::max())
    {
        return std::nullopt; // The bisector does not meet the path, so it is not a rounded corner
    }

    const double abs_turn = std::abs(arc_turn);
    const double tangent_length = depth / std::tan(abs_turn / 4.0);
    const double radius = tangent_length / std::tan(abs_turn / 2.0);
    if (radius > params.max_radius)
    {
        return std::nullopt;
    }

    Fillet fillet{ .tangent_in = apex - direction_in * tangent_length,
                   .direction_in = direction_in,
                   .tangent_out = apex + direction_out * tangent_length,
                   .direction_out = direction_out,
                   .center = Point2D(),
                   .radius = radius,
                   .turn = arc_turn };
    fillet.center = fillet.tangent_in + direction_in.rotated90CCW() * (sign(arc_turn) * radius);

    // The vertices and the segments between them must stay close to the fillet
    double residual = 0.0;
    for (size_t i = 0; i + 1 < size; ++i)
    {
        const size_t vertex = (first + i) % count;
        const Point2D& start = path.positions[vertex];
        const Point2D end = path.positions[(vertex + 1) % count];
        residual = std::max({ residual, distanceToFillet(fillet, start), distanceToFillet(fillet, (start + end) / 2.0), distanceToFillet(fillet, end) });
        if (residual > params.max_deviation)
        {
            return std::nullopt;
        }
    }

    return FilletFit{ .turn = total_turn, .residual = residual, .nearest_vertex = nearest_vertex, .nearest_distance = nearest_distance };
}

/*!
 * Converts a group of vertices that has been fitted into a corner
 * @param fit The fit of the vertices
 * @param first The first vertex of the group
 * @param size The number of vertices in the group
 * @param line The extrusion line the path comes from
 * @param path The data of the path
 * @param params The parameters of the detection of the corners
 */
static SeamCandidate makeCornerFromFit(const FilletFit& fit, const size_t first, const size_t size, ExtrusionLine& line, const PathData& path, const CornerDetectionParams& params)
{
    const size_t junctions_count = line.size() - 1;
    const size_t vertex = fit.nearest_vertex;
    const double distance_to_next_vertex = path.segments[vertex].length - fit.nearest_distance;

    SeamCandidate corner(line);
    if (fit.nearest_distance <= static_cast<double>(epsilon))
    {
        corner.position = line[vertex].p_;
        corner.segment_index = vertex;
        corner.on_vertex = true;
    }
    else if (distance_to_next_vertex <= static_cast<double>(epsilon))
    {
        const size_t next_vertex = (vertex + 1) % junctions_count;
        corner.position = line[next_vertex].p_;
        corner.segment_index = next_vertex;
        corner.on_vertex = true;
    }
    else
    {
        corner.position = line[vertex].p_ + toPoint2LL(path.segments[vertex].direction * fit.nearest_distance);
        corner.segment_index = vertex;
        corner.on_vertex = false;
    }

    double extent = 0.0;
    for (size_t i = 0; i + 1 < size; ++i)
    {
        extent += path.segments[(first + i) % junctions_count].length;
    }
    corner.turn = fit.turn;
    corner.extent = std::llrint(extent);

    // Angle score, from 0 for the minimum turn to 1 for a U-turn
    const double angle_score = std::clamp(std::abs(fit.turn) / std::numbers::pi, 0.0, 1.0);

    // Favor corners that are concentrated on a short section
    const double length_score = params.max_radius > 0.0 ? 1.0 / (1.0 + extent / params.max_radius) : 1.0;

    // Negative turns are convex (right turning), positive ones are concave (left turning)
    const bool convex = corner.turn < 0.0;
    const double turning_weight = convex ? params.convex_weight : params.concave_weight;

    corner.score = sign(fit.turn) * angle_score * length_score * turning_weight;

    return corner;
}

/*!
 * Finds the corners in a run of consecutive turning vertices. All the vertices of the run are covered by groups, each group being
 * a single corner. The fewest groups that fit are used, which merges the corners that are too close to be told apart.
 * @param line The extrusion line the path comes from
 * @param path The data of the path
 * @param run_first The first vertex of the run
 * @param run_size The number of vertices in the run
 * @param params The parameters of the detection of the corners
 * @param corners [out] The corners are appended in the order of the path
 */
static void findCornersOfRun(
    ExtrusionLine& line,
    const PathData& path,
    const size_t run_first,
    const size_t run_size,
    const CornerDetectionParams& params,
    std::vector<SeamCandidate>& corners)
{
    const size_t count = path.positions.size();
    const double max_extent = params.max_radius * std::numbers::pi; // Length of half a circle of the maximum radius

    // The groups of vertices that can be described by a fillet, by index of their last vertex in the run
    struct Group
    {
        size_t size;
        FilletFit fit;
    };
    std::vector<std::vector<Group>> groups_by_end(run_size);

    for (size_t start = 0; start < run_size; ++start)
    {
        double extent = 0.0;
        size_t consecutive_misses = 0;
        for (size_t size = 1; start + size <= run_size; ++size)
        {
            if (size > 1)
            {
                extent += path.segments[(run_first + start + size - 2) % count].length;
                if (extent > max_extent)
                {
                    break;
                }
            }

            const std::optional<FilletFit> fit = fitFillet(path, (run_first + start) % count, size, params);
            if (! fit.has_value())
            {
                // Adding more vertices to a group that does not fit hardly ever makes it fit again
                if (++consecutive_misses >= 2)
                {
                    break;
                }
                continue;
            }

            consecutive_misses = 0;
            groups_by_end[start + size - 1].push_back(Group{ .size = size, .fit = fit.value() });
        }
    }

    // Find the covering of the run with the fewest groups, and then with the smallest deviation
    struct Best
    {
        size_t group_count{ std::numeric_limits<size_t>::max() };
        double residual{ 0.0 };
        const Group* group{ nullptr };
    };
    std::vector<Best> best(run_size + 1);
    best[0] = Best{ .group_count = 0 };
    for (size_t end = 1; end <= run_size; ++end)
    {
        for (const Group& group : groups_by_end[end - 1])
        {
            const Best& before = best[end - group.size];
            const size_t group_count = before.group_count + 1;
            const double residual = before.residual + group.fit.residual;
            if (group_count < best[end].group_count || (group_count == best[end].group_count && residual < best[end].residual))
            {
                best[end] = Best{ .group_count = group_count, .residual = residual, .group = &group };
            }
        }
    }

    std::vector<SeamCandidate> run_corners;
    for (size_t end = run_size; end > 0; end -= best[end].group->size)
    {
        const Group& group = *best[end].group;
        run_corners.push_back(makeCornerFromFit(group.fit, (run_first + end - group.size) % count, group.size, line, path, params));
    }
    corners.insert(corners.end(), run_corners.rbegin(), run_corners.rend());
}

CornerSeamCandidatesGenerator::CornerSeamCandidatesGenerator(const coord_t wall_line_width_0, const EZSeamCornerPrefType corner_preference)
    : params_(std::make_shared<const CornerDetectionParams>(makeCornerDetectionParams(wall_line_width_0, corner_preference)))
{
}

std::vector<SeamCandidate> CornerSeamCandidatesGenerator::generateCandidates(ExtrusionLine& line) const
{
    const CornerDetectionParams& params = *params_;

    constexpr double min_score = 0.15;

    const size_t points_count = line.size() - 1;
    if (points_count < 3)
    {
        return {};
    }

    PathData path;
    path.positions.reserve(points_count);
    for (size_t i = 0; i < points_count; ++i)
    {
        path.positions.push_back(toPoint2D(line[i].p_));
    }

    path.segments.resize(points_count);
    for (size_t i = 0; i < points_count; ++i)
    {
        const Point2D vector = path.positions[(i + 1) % points_count] - path.positions[i];
        const double length = vector.vSize();
        path.segments[i] = Segment{ .length = length, .direction = is_zero(length) ? Point2D() : vector / length };
    }

    path.turns.resize(points_count);
    for (size_t i = 0; i < points_count; ++i)
    {
        const Segment& previous = path.segments[(i + points_count - 1) % points_count];
        path.turns[i] = std::atan2(Point2D::cross(previous.direction, path.segments[i].direction), Point2D::dot(previous.direction, path.segments[i].direction));
    }

    // Two consecutive vertices are linked if they turn in the same direction and are close enough to be on the same arc of the maximum radius
    std::vector<bool> is_linked_to_next(points_count);
    for (size_t i = 0; i < points_count; ++i)
    {
        const double turn = path.turns[i];
        const double next_turn = path.turns[(i + 1) % points_count];
        const bool is_turning = std::abs(turn) >= params.min_vertex_turn && std::abs(next_turn) >= params.min_vertex_turn && sign(turn) == sign(next_turn);
        is_linked_to_next[i] = is_turning && path.segments[i].length <= params.max_radius * (std::abs(turn) + std::abs(next_turn)) / 2.0;
    }

    // Start just after a segment that is not linked, so that no run is split by the start of the loop
    std::optional<size_t> start;
    for (size_t i = 0; i < points_count; ++i)
    {
        if (! is_linked_to_next[(i + points_count - 1) % points_count])
        {
            start = i;
            break;
        }
    }

    if (! start.has_value())
    {
        // The whole path is a single continuous arc, it cannot have any corner
        return {};
    }

    std::vector<SeamCandidate> corners;
    for (size_t rank = 0; rank < points_count;)
    {
        const size_t vertex = (start.value() + rank) % points_count;
        if (std::abs(path.turns[vertex]) < params.min_vertex_turn)
        {
            ++rank;
            continue;
        }

        size_t run_end = rank;
        while (run_end + 1 < points_count && is_linked_to_next[(start.value() + run_end) % points_count])
        {
            ++run_end;
        }

        findCornersOfRun(line, path, vertex, run_end - rank + 1, params, corners);
        rank = run_end + 1;
    }

    corners.erase(
        ranges::remove_if(
            corners,
            [&min_score](SeamCandidate& candidate)
            {
                return std::abs(candidate.score) < min_score;
            }),
        corners.end());

    return corners;
}

} // namespace curaengine::seam
