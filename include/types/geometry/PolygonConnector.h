// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#ifdef BUILD_TESTS
#include <gtest/gtest_prod.h>
#endif
#include <vector>

#include "types/Ratio.h"
#include "types/geometry/Point2LL.h"
#include "types/geometry/Polygon.h"
#include "utils/linear_alg_2d.h"
#include "utils/math.h"
#include "utils/polygon_utils.h"

#ifdef BUILD_TESTS
namespace curaengine
{
class PolygonConnectorTest_getBridgeNestedSquares_Test;
class PolygonConnectorTest_getBridgeAdjacentSquares_Test;
class PolygonConnectorTest_getBridgeClosest_Test;
class PolygonConnectorTest_getBridgeTooFar_Test;
class PolygonConnectorTest_getBridgeTooNarrow_Test;
} // namespace curaengine
#endif

namespace curaengine::types::geometry
{

/*!
 * Class for connecting polygons together into fewer polygons.
 *                          /.                             .
 * \                       /                               .
 *  \                     /                                .
 *   o-------+ . +-------o                                 .
 *           |   |        > bridge which connects the two polygons
 *     o-----+ . +-----o                                   .
 *    /                 \                                  .
 *   /                   \                                 .
 *
 *  This way two polygons become one.
 *
 * By repeating such a procedure many polygons can be connected into a single
 * continuous line.
 *
 * This connector can handle ordinary Polygons (which is assumed to print with a
 * fixed, given line width) as well as variable-width paths. However with the
 * paths it will only connect paths that form closed loops. Paths that don't
 * form closed loops will be left unconnected.
 *
 * While this connector can connect Polygons and VariableWidthLines at the same
 * time, it will never connect them together. This is done to keep the result
 * and the algorithm simpler. Otherwise it would have to convert polygons to
 * paths to make them partially variable width. This is not a use case we need
 * right now, since infill patterns cannot generate a mix of these types.
 *
 * Basic usage of this class is as follows:
 * ``
 * PolygonConnector connector(line_width, max_dist); //Construct first.
 * connector.add(polygons); //Add the polygons and paths you want to connect up.
 * connector.add(paths);
 * Polygons output_polygons; //Prepare some output variables to store results in.
 * VariableWidthLines output_paths;
 * connector.connect(output_polygons, output_paths);
 * ``
 */
class PolygonConnector
{
#ifdef BUILD_TESTS
    friend class ::curaengine::PolygonConnectorTest_getBridgeNestedSquares_Test;
    friend class ::curaengine::PolygonConnectorTest_getBridgeAdjacentSquares_Test;
    friend class ::curaengine::PolygonConnectorTest_getBridgeClosest_Test;
    friend class ::curaengine::PolygonConnectorTest_getBridgeTooFar_Test;
    friend class ::curaengine::PolygonConnectorTest_getBridgeTooNarrow_Test;
#endif
public:
    /*!
     * Create a connector object that can connect polygons.
     *
     * This specifies a few settings for the connector.
     * \param line_width The width at which the polygons will be printed.
     */
    PolygonConnector(const coord_t line_width);

    /*!
     * Add polygons to be connected by a future call to \ref PolygonConnector::connect()
     */
    void add(const types::geometry::Shape& input);

    /*!
     * Add variable-width paths to be connected by a future call to
     * \ref PolygonConnector::connect().
     *
     * Only the paths that form closed loops will be connected to each other.
     * \param input The paths to connect.
     */
    void add(const std::vector<VariableWidthLines>& input);

    /*!
     * Connect as many polygons together as possible and return the resulting polygons.
     *
     * Algorithm outline:
     * try to connect a polygon to any of the other polygons
     * - if succeeded, add to pool of polygons to connect
     * - if failed, remove from pool and add to the result
     * \param output_polygons Polygons that were connected as much as possible.
     * These are expected to be empty to start with.
     * \param output_paths Paths that were connected as much as possible. These
     * are expected to be empty to start with.
     */
    void connect(types::geometry::Shape& output_polygons, std::vector<VariableWidthLines>& output_paths);

protected:
    coord_t line_width_; //!< The distance between the line segments which connect two polygons.
    std::vector<types::geometry::Polygon> input_polygons_; //!< The polygons assembled by calls to \ref PolygonConnector::add.
    std::vector<ExtrusionLine> input_paths_; //!< The paths assembled by calls to \ref PolygonConnector::add.

    constexpr static types::Ratio max_gap_ = 0.5; //!< The maximum allowed gap between lines that get connected, in multiples of the local line width. Allows connections inside
                                                  //!< corners where the endpoints are slightly apart.

    /*!
     * Line segment to connect two polygons, with all the necessary information
     * to connect them.
     *
     * A bridge consists of two such connections.
     * \tparam Polygonal The type of polygon data to refer to, either Polygon or
     * ExtrusionLine.
     */
    template<typename Polygonal>
    struct PolygonConnection
    {
        /*!
         * The polygon at the source of the connection.
         */
        Polygonal* from_poly_;

        /*!
         * The index of the line segment at the source of the connection.
         *
         * This line segment is the one after the vertex with the same index.
         */
        size_t from_segment_;

        /*!
         * The precise location of the source of the connection.
         */
        types::geometry::Point2LL from_point_;

        /*!
         * The polygon at the destination of the connection.
         */
        Polygonal* to_poly_;

        /*!
         * The index of the line segment at the destination of the connection.
         *
         * This line segment is the one after the vertex with the same index.
         */
        size_t to_segment_;

        /*!
         * The precise location of the destination of the connection.
         */
        types::geometry::Point2LL to_point_;

        /*!
         * Create a new connection.
         * \param from_poly The polygon at the source of the connection.
         * \param from_segment The index of the line segment at the source of
         * the connection.
         * \param from_point The precise location at the source of the
         * connection.
         * \param to_poly The polygon at the destination of the connection.
         * \param to_segment The index of the line segment at the destination of
         * the connection.
         * \param to_point The precise location at the destination of the
         * connection.
         */
        PolygonConnection(
            Polygonal* from_poly,
            const size_t from_segment,
            const types::geometry::Point2LL from_point,
            Polygonal* to_poly,
            const size_t to_segment,
            const types::geometry::Point2LL to_point)
            : from_poly_(from_poly)
            , from_segment_(from_segment)
            , from_point_(from_point)
            , to_poly_(to_poly)
            , to_segment_(to_segment)
            , to_point_(to_point)
        {
        }

        /*!
         * Get the squared length of the connection.
         *
         * The squared length is faster to compute than the real length. Compare
         * it only with the squared maximum distance.
         */
        coord_t getDistance2() const
        {
            return types::geometry::vSize2(from_point_ - to_point_);
        }
    };

    /*!
     * Bridge to connect two polygons twice in order to make it into one polygon.
     * A bridge consists of two connections.
     *     -----o-----o-----
     *          ^     ^
     *        a ^     ^ b      --> connection a is always the left one
     *          ^     ^   --> direction of the two connections themselves.
     *     -----o-----o----
     *
     * The resulting polygon will travel along the edges in a direction different from each other.
     */
    template<typename Polygonal>
    struct PolygonBridge
    {
        PolygonConnection<Polygonal> a_; //!< first connection
        PolygonConnection<Polygonal> b_; //!< second connection
        PolygonBridge(const PolygonConnection<Polygonal>& a, const PolygonConnection<Polygonal>& b)
            : a_(a)
            , b_(b)
        {
        }
    };

    /*!
     * Connect a group of polygonal objects - either polygons or paths.
     *
     * This function is generic and will work the same way with either data
     * type. However it will call specialized functions, for instance to get the
     * position of a vertex in the data. This reduces code duplication.
     * \tparam The type of polygonal data to connect.
     * \param to_connect The input polygonals that need to be connected.
     * \return The connected polygonals.
     */
    struct PolyBounds
    {
        types::geometry::Point2LL min;
        types::geometry::Point2LL max;
        coord_t max_width{ 0 };
        bool is_closed{ false };
        bool empty{ true };
    };

    template<typename Polygonal>
    PolyBounds computeBounds(Polygonal& poly) const
    {
        PolyBounds b;
        if (poly.empty())
        {
            return b;
        }
        b.empty = false;
        b.is_closed = isClosed(poly);
        const types::geometry::Point2LL p0 = getPosition(poly[0]);
        b.min = p0;
        b.max = p0;
        b.max_width = getWidth(poly[0]);
        for (size_t i = 1; i < poly.size(); ++i)
        {
            const types::geometry::Point2LL p = getPosition(poly[i]);
            if (p.X < b.min.X)
            {
                b.min.X = p.X;
            }
            else if (p.X > b.max.X)
            {
                b.max.X = p.X;
            }
            if (p.Y < b.min.Y)
            {
                b.min.Y = p.Y;
            }
            else if (p.Y > b.max.Y)
            {
                b.max.Y = p.Y;
            }
            const coord_t w = getWidth(poly[i]);
            if (w > b.max_width)
            {
                b.max_width = w;
            }
        }
        return b;
    }

    template<typename Polygonal>
    std::vector<Polygonal> connectGroup(std::vector<Polygonal>& to_connect)
    {
        std::vector<Polygonal> result;
        std::vector<PolyBounds> bounds;
        bounds.reserve(to_connect.size());
        for (Polygonal& poly : to_connect)
        {
            bounds.push_back(computeBounds(poly));
        }

        while (! to_connect.empty())
        {
            if (to_connect.size() == 1) // Nothing to connect it to any more.
            {
                result.push_back(std::move(to_connect[0]));
                break;
            }
            Polygonal current = std::move(to_connect.back());
            PolyBounds current_bounds = bounds.back();
            to_connect.pop_back();
            bounds.pop_back();

            if (! current_bounds.is_closed) // Only bridge closed contours.
            {
                result.push_back(std::move(current));
                continue;
            }
            std::optional<PolygonBridge<Polygonal>> bridge = getBridgeWithBounds(current, current_bounds, to_connect, bounds);
            if (bridge)
            {
                Polygonal* target = bridge->a_.to_poly_;
                connectPolygonsAlongBridge(*bridge, *target); // Connect the polygons, and store the result in the to_poly.
                const size_t target_idx = static_cast<size_t>(target - to_connect.data());
                bounds[target_idx] = computeBounds(*target);
                // Don't store the current polygon. It has just been merged into the other one.
            }
            else // Can't connect this to anything. Leave it as-is.
            {
                result.push_back(std::move(current));
            }
        }
        return result;
    }

    /*!
     * Get the position of a vertex, if the vertex is a point.
     *
     * This overload is simply the identity function. It will return the given
     * vertex. This is a helper function to get the position of generic
     * vertices.
     * \param vertex The vertex to get the position of.
     * \return The position of that vertex.
     */
    types::geometry::Point2LL getPosition(const types::geometry::Point2LL& vertex) const;

    /*!
     * Get the position of a vertex, if the vertex is a junction.
     *
     * This is a helper function to get the position of generic vertices.
     * \param vertex The vertex to get the position of.
     * \return The position of that vertex.
     */
    types::geometry::Point2LL getPosition(const ExtrusionJunction& vertex) const;

    /*!
     * Get the width at a certain vertex.
     *
     * This is the overload that works for fixed-width polygons. They get their
     * width from the width that was given at the constructor.
     * \param vertex The vertex to get the width of.
     * \return The line width of the polygon.
     */
    coord_t getWidth(const types::geometry::Point2LL& vertex) const;

    /*!
     * Get the width at a certain junction.
     *
     * This is the overload that works for variable-width polygons. The width is
     * stored in the junction then.
     * \param vertex The vertex to get the width of.
     * \return The line width at that vertex.
     */
    coord_t getWidth(const ExtrusionJunction& vertex) const;

    /*!
     * Add a vertex at the end of the polygonal object.
     *
     * This is the overload for fixed-width polygons. The width will be ignored.
     * \param polygonal The polygon to add a vertex to.
     * \param position The position of the vertex to add.
     * \param width The width of the vertex to add, ignored in this overload.
     */
    void addVertex(types::geometry::Polygon& polygonal, const types::geometry::Point2LL& position, const coord_t width) const;

    /*!
     * Add a vertex at the end of the polygonal object.
     *
     * This is the overload for fixed-width polygons.
     * \param polygonal The polygon to add a vertex to.
     * \param vertex The vertex to add.
     */
    void addVertex(types::geometry::Polygon& polygonal, const types::geometry::Point2LL& vertex) const;

    /*!
     * Add a vertex at the end of the polygonal object.
     *
     * This is the overload for variable-width paths.
     * \param polygonal The variable-width path to add a vertex to.
     * \param position The position of the vertex to add.
     * \param width The width of the vertex to add.
     */
    void addVertex(ExtrusionLine& polygonal, const types::geometry::Point2LL& position, const coord_t width) const;

    /*!
     * Add a vertex at the end of the polygonal object.
     *
     * This is the overload for variable-width paths.
     * \param polygonal The variable-width path to add a vertex to.
     * \param vertex The vertex to add.
     */
    void addVertex(ExtrusionLine& polygonal, const ExtrusionJunction& vertex) const;

    /*!
     * Tests whether this is a closed polygonal object, rather than a polyline.
     *
     * Polygons are always closed, so this overload will always return true.
     * \param polygonal The polygonal object to check.
     * \return ``true``, indicating that this polygon is closed.
     */
    bool isClosed(types::geometry::Polygon& polygonal) const;

    /*!
     * Tests whether this is a closed polygonal object, rather than a polyline.
     *
     * If the endpoints of the extrusion line meet, it is a closed shape. If
     * not, it is open.
     * \param polygonal The polygonal object to check.
     * \return ``true`` if that shape is closed, or ``false`` otherwise.
     */
    bool isClosed(ExtrusionLine& polygonal) const;

    /*!
     * Construct an empty polygonal object, without any vertices.
     *
     * This is to be template-specialized for every type. The default
     * constructor for some types creates some invalid data.
     * \return An empty polygonal object.
     */
    template<typename Polygonal>
    Polygonal createEmpty() const
    {
        return Polygonal();
    }

    /*!
     * Get the amount of space in between the polygons at the given connection.
     *
     * The space is the length of the connection, minus the width of the
     * lines at the two endpoints.
     * \param connection The connection to calculate the space of.
     */
    template<typename Polygonal>
    coord_t getSpace(const PolygonConnection<Polygonal>& connection) const
    {
        const coord_t from_width = interpolateWidth(
            connection.from_point_,
            (*connection.from_poly_)[connection.from_segment_],
            (*connection.from_poly_)[(connection.from_segment_ + 1) % connection.from_poly_->size()]);
        const coord_t to_width = interpolateWidth(
            connection.to_point_,
            (*connection.to_poly_)[connection.to_segment_],
            (*connection.to_poly_)[(connection.to_segment_ + 1) % connection.to_poly_->size()]);
        return types::geometry::vSize(connection.to_point_ - connection.from_point_) - from_width / 2 - to_width / 2;
    }

    /*!
     * Get the local width at a certain position along a line segment.
     *
     * If the line segment has a variable width, the local line width will be
     * interpolated between the two endpoints.
     * \param position The position at which to get the line width. This should
     * be (approximately) in between the position of the two vertices.
     * \param a One of the vertices between which to interpolate.
     * \param b The other vertex between which to interpolate.
     */
    template<typename Vertex>
    coord_t interpolateWidth(const types::geometry::Point2LL position, Vertex a, Vertex b) const
    {
        const coord_t total_length = types::geometry::vSize(getPosition(a) - getPosition(b));
        if (total_length == 0) // Prevent division by 0 when the vertices are on top of each other.
        {
            return getWidth(a); // Just return one of them. They are on top of each other anyway.
        }
        const coord_t position_along_length = types::geometry::vSize(position - getPosition(a));
        return utils::round_divide(getWidth(b) * position_along_length, total_length) + utils::round_divide(getWidth(a) * (total_length - position_along_length), total_length);
    }

    /*!
     * Find the smallest connection between a polygon and a set of other
     * candidate polygons to connect to.
     */
    template<typename Polygonal>
    std::optional<PolygonBridge<Polygonal>>
        findConnectionWithBounds(Polygonal& from_poly, const PolyBounds& from_bounds, std::vector<Polygonal>& to_polygons, const std::vector<PolyBounds>& to_bounds)
    {
        if (from_bounds.empty)
        {
            return std::nullopt;
        }
        // Optimise for finding the best connection.
        const coord_t max_allowed_gap = line_width_ * max_gap_;
        coord_t best_distance = max_allowed_gap; // Allow up to the max_gap.
        std::optional<PolygonConnection<Polygonal>> best_connection;
        std::optional<PolygonConnection<Polygonal>> best_second_connection;

        const size_t from_size = from_poly.size();

        // The smallest connection will be from one of the vertices. So go through all of the vertices to find the closest place where they approach.
        for (size_t poly_index = 0; poly_index < to_polygons.size(); ++poly_index)
        {
            const PolyBounds& tb = to_bounds[poly_index];
            if (tb.empty || ! tb.is_closed)
            {
                continue;
            }

            // Polygon-level AABB rejection: any valid connection must have vSize(p - q) < best_distance + from_max_width + to_max_width + 2.
            const coord_t poly_margin = best_distance + from_bounds.max_width + tb.max_width + 2;
            if (poly_margin <= 0 || from_bounds.max.X + poly_margin <= tb.min.X || tb.max.X + poly_margin <= from_bounds.min.X || from_bounds.max.Y + poly_margin <= tb.min.Y
                || tb.max.Y + poly_margin <= from_bounds.min.Y)
            {
                continue;
            }

            Polygonal& to_poly = to_polygons[poly_index];
            const size_t to_size = to_poly.size();
            for (size_t to_index = 0; to_index < to_size; ++to_index)
            {
                const size_t next_to_index = (to_index + 1 == to_size) ? 0 : to_index + 1;
                const types::geometry::Point2LL to_pos1 = getPosition(to_poly[to_index]);
                const coord_t to_width1 = getWidth(to_poly[to_index]);
                const types::geometry::Point2LL to_pos2 = getPosition(to_poly[next_to_index]);
                const coord_t to_width2 = getWidth(to_poly[next_to_index]);
                const coord_t smallest_to_width = std::min(to_width1, to_width2);
                const coord_t largest_to_width = std::max(to_width1, to_width2);

                const coord_t to_seg_min_x = std::min(to_pos1.X, to_pos2.X);
                const coord_t to_seg_max_x = std::max(to_pos1.X, to_pos2.X);
                const coord_t to_seg_min_y = std::min(to_pos1.Y, to_pos2.Y);
                const coord_t to_seg_max_y = std::max(to_pos1.Y, to_pos2.Y);

                // Segment-vs-polygon AABB rejection: skip entire inner from_poly loop when this segment is far from from_poly.
                const coord_t seg_poly_margin = best_distance + from_bounds.max_width + largest_to_width + 2;
                if (seg_poly_margin <= 0 || from_bounds.max.X + seg_poly_margin <= to_seg_min_x || to_seg_max_x + seg_poly_margin <= from_bounds.min.X
                    || from_bounds.max.Y + seg_poly_margin <= to_seg_min_y || to_seg_max_y + seg_poly_margin <= from_bounds.min.Y)
                {
                    continue;
                }

                for (size_t from_index = 0; from_index < from_size; ++from_index)
                {
                    const size_t next_from_index = (from_index + 1 == from_size) ? 0 : from_index + 1;
                    const types::geometry::Point2LL from_pos1 = getPosition(from_poly[from_index]);
                    const coord_t from_width1 = getWidth(from_poly[from_index]);
                    const types::geometry::Point2LL from_pos2 = getPosition(from_poly[next_from_index]);
                    const coord_t from_width2 = getWidth(from_poly[next_from_index]);
                    const coord_t smallest_from_width = std::min(from_width1, from_width2);
                    const coord_t largest_from_width = std::max(from_width1, from_width2);

                    // Try a naive distance first (guarded by exact segment-AABB check to skip sqrt() on distant pairs).
                    const coord_t dir1_margin = best_distance + from_width1 + largest_to_width + 2;
                    if (dir1_margin > 0 && from_pos1.X + dir1_margin > to_seg_min_x && from_pos1.X - dir1_margin < to_seg_max_x && from_pos1.Y + dir1_margin > to_seg_min_y
                        && from_pos1.Y - dir1_margin < to_seg_max_y)
                    {
                        const coord_t naive_dist = utils::linear_alg_2d::getDistFromLine(from_pos1, to_pos1, to_pos2);
                        if (naive_dist - from_width1 - smallest_to_width < max_allowed_gap)
                        {
                            const types::geometry::Point2LL closest_point = utils::linear_alg_2d::getClosestOnLineSegment(from_pos1, to_pos1, to_pos2);
                            if (closest_point != to_pos2) // The last endpoint of a vertex is considered to be part of the next segment. Let that one handle it.
                            {
                                const coord_t width_at_closest = interpolateWidth(closest_point, to_poly[to_index], to_poly[next_to_index]);
                                const coord_t distance
                                    = types::geometry::vSize(closest_point - from_pos1) - from_width1 - width_at_closest; // Actual, accurate distance to the other polygon.
                                if (distance < best_distance)
                                {
                                    PolygonConnection<Polygonal> first_connection
                                        = PolygonConnection<Polygonal>(&from_poly, from_index, from_pos1, &to_poly, to_index, closest_point);
                                    std::optional<PolygonConnection<Polygonal>> second_connection = getSecondConnection(first_connection, (width_at_closest + from_width1) / 2);
                                    if (second_connection) // Second connection is also valid.
                                    {
                                        best_distance = distance;
                                        best_connection = first_connection;
                                        best_second_connection = second_connection;
                                    }
                                }
                            }
                        }
                    }

                    // Also try the other way around: From the line segment of the from_poly to a vertex in the to_polygons.
                    const coord_t dir2_margin = best_distance + largest_from_width + to_width1 + 2;
                    if (dir2_margin > 0 && to_pos1.X + dir2_margin > std::min(from_pos1.X, from_pos2.X) && to_pos1.X - dir2_margin < std::max(from_pos1.X, from_pos2.X)
                        && to_pos1.Y + dir2_margin > std::min(from_pos1.Y, from_pos2.Y) && to_pos1.Y - dir2_margin < std::max(from_pos1.Y, from_pos2.Y))
                    {
                        const coord_t naive_dist = utils::linear_alg_2d::getDistFromLine(to_pos1, from_pos1, from_pos2);
                        if (naive_dist - smallest_from_width - to_width1 < max_allowed_gap)
                        {
                            const types::geometry::Point2LL closest_point = utils::linear_alg_2d::getClosestOnLineSegment(to_pos1, from_pos1, from_pos2);
                            if (closest_point != from_pos2) // The last endpoint of a vertex is considered to be part of the next segment. Let that one handle it.
                            {
                                const coord_t width_at_closest = interpolateWidth(closest_point, from_poly[from_index], from_poly[next_from_index]);
                                const coord_t distance = types::geometry::vSize(closest_point - to_pos1) - width_at_closest - to_width1; // Actual, accurate distance.
                                if (distance < best_distance)
                                {
                                    PolygonConnection<Polygonal> first_connection
                                        = PolygonConnection<Polygonal>(&from_poly, from_index, closest_point, &to_poly, to_index, to_pos1);
                                    std::optional<PolygonConnection<Polygonal>> second_connection = getSecondConnection(first_connection, (to_width1 + width_at_closest) / 2);
                                    if (second_connection) // Second connection is also valid.
                                    {
                                        best_distance = distance;
                                        best_connection = first_connection;
                                        best_second_connection = second_connection;
                                    }
                                }
                            }
                        }
                    }
                }
            }
        }

        if (best_connection)
        {
            return PolygonBridge<Polygonal>(*best_connection, *best_second_connection);
        }
        else
        {
            return std::nullopt;
        }
    }

    template<typename Polygonal>
    std::optional<PolygonBridge<Polygonal>> findConnection(Polygonal& from_poly, std::vector<Polygonal>& to_polygons)
    {
        const PolyBounds from_bounds = computeBounds(from_poly);
        std::vector<PolyBounds> to_bounds;
        to_bounds.reserve(to_polygons.size());
        for (Polygonal& poly : to_polygons)
        {
            to_bounds.push_back(computeBounds(poly));
        }
        return findConnectionWithBounds(from_poly, from_bounds, to_polygons, to_bounds);
    }

    template<typename Polygonal>
    std::optional<PolygonBridge<Polygonal>>
        getBridgeWithBounds(Polygonal& from_poly, const PolyBounds& from_bounds, std::vector<Polygonal>& to_polygons, const std::vector<PolyBounds>& to_bounds)
    {
        std::optional<PolygonBridge<Polygonal>> connection = findConnectionWithBounds(from_poly, from_bounds, to_polygons, to_bounds);
        if (! connection) // We didn't find a connection. No bridge.
        {
            return std::nullopt;
        }

        // Ensure that B is always the right connection and A the left.
        if (utils::linear_alg_2d::pointIsLeftOfLine(connection->b_.from_point_, connection->a_.from_point_, connection->a_.to_point_) > 0)
        {
            std::swap(connection->a_, connection->b_);
        }
        return connection;
    }

    /*!
     * Get the bridge to cross between two polygons.
     *
     * If no bridge is possible, or if no bridge is found for any reason, then no object is returned.
     *
     * Algorithm outline:
     * - find the closest first connection between a \p poly and all (other) \p polygons
     * - find the best second connection parallel to that one at a line_width away
     *
     * if no second connection is found:
     * - find the second connection at half a line width away and
     * - the first connection at a whole line distance away
     * So as to try and find a bridge which is centered around the initiall found first connection
     */
    template<typename Polygonal>
    std::optional<PolygonBridge<Polygonal>> getBridge(Polygonal& from_poly, std::vector<Polygonal>& to_polygons)
    {
        std::optional<PolygonBridge<Polygonal>> connection = findConnection(from_poly, to_polygons);
        if (! connection) // We didn't find a connection. No bridge.
        {
            return std::nullopt;
        }

        // Ensure that B is always the right connection and A the left.
        if (utils::linear_alg_2d::pointIsLeftOfLine(connection->b_.from_point_, connection->a_.from_point_, connection->a_.to_point_) > 0)
        {
            std::swap(connection->a_, connection->b_);
        }
        return connection;
    }

    /*!
     * Walk along a polygon to find the first point that is exactly ``distance``
     * away from a given line.
     *
     * The resulting point does not have to be exactly on a vertex. Most likely
     * it will be on a line segment.
     * \param poly The polygonal shape along which to walk.
     * \param start_index The vertex at which to start looking. This vertex
     * should be on the wrong side of the line.
     * \param distance The distance from the line at which the resulting point
     * should be.
     * \param line_a The line passes through this point.
     * \param line_b The line also passes through this point.
     * \param direction Use +1 to iterate in the forward direction through the
     * polygon, or -1 to iterate backwards.
     * \return If there is a point that is the correct distance from the line,
     * the first such point is returned, and the segment index that it's on. If
     * the polygon is entirely close to the line, returns
     * ``std::nullopt``.
     */
    template<typename Polygonal>
    std::optional<std::pair<types::geometry::Point2LL, size_t>> walkUntilDistanceFromLine(
        const Polygonal& poly,
        const size_t start_index,
        const coord_t distance,
        const types::geometry::Point2LL& line_a,
        const types::geometry::Point2LL& line_b,
        const short direction)
    {
        const size_t poly_size = poly.size();
        const coord_t line_magnitude = types::geometry::vSize(line_b - line_a); // Pre-compute, used for line distance calculation.
        if (line_magnitude == 0)
        {
            return std::nullopt; // Line doesn't have a direction, so we can't be on any one side of it.
        }

        for (size_t index = (start_index + direction + poly_size) % poly_size; index != start_index; index = (index + direction + poly_size) % poly_size)
        {
            const types::geometry::Point2LL vertex_pos = getPosition(poly[index]);
            const coord_t vertex_distance = types::geometry::cross(line_a - line_b, line_a - vertex_pos) / line_magnitude; // Signed distance!
            if (std::abs(vertex_distance) >= distance) // Further away from the line than the threshold.
            {
                // Interpolate over that last line segment to find the point at exactly the right distance.
                const size_t previous_index = (index - direction + poly_size) % poly_size;
                const types::geometry::Point2LL previous_pos = getPosition(poly[previous_index]);
                const coord_t previous_distance = types::geometry::cross(line_a - line_b, line_a - previous_pos) / line_magnitude;
                if (previous_distance == vertex_distance) // 0-length line segment, or parallel to line.
                {
                    continue;
                }
                const double interpolation_pos = double(distance - previous_distance) / (vertex_distance - previous_distance);
                const double interpolation_neg = double(-distance - previous_distance) / (vertex_distance - previous_distance);
                double interpolation;
                if (interpolation_pos >= 0 && interpolation_pos < 1)
                {
                    interpolation = interpolation_pos;
                }
                else if (interpolation_neg >= 0 && interpolation_neg < 1)
                {
                    interpolation = interpolation_neg;
                }
                else
                {
                    continue;
                }
                const types::geometry::Point2LL interpolated_point = previous_pos + (vertex_pos - previous_pos) * interpolation;
                return std::make_pair(interpolated_point, (direction == +1) ? previous_index : index); // Choose the "earlier" index of the two, regardless of direction.
            }
        }
        return std::nullopt; // None of the vertices were far enough away from the line.
    }

    /*!
     * Get a connection parallel to a given \p first connection at an orthogonal distance line_width from the \p first connection.
     *
     * From a given \p first connection,
     * walk along both polygons in each direction
     * until we are at a distance of line_width away orthogonally from the line segment of the \p first connection.
     *
     * For all combinations of such found points:
     * - check whether they are both on the same side of the \p first connection
     * - choose the connection which woukd form the smalles bridge
     */
    template<typename Polygonal>
    std::optional<PolygonConnection<Polygonal>> getSecondConnection(PolygonConnection<Polygonal>& first, const coord_t adjacent_distance)
    {
        std::optional<PolygonConnection<Polygonal>> result = std::nullopt;
        coord_t best_connection_length = std::numeric_limits<coord_t>::max();

        // Find the four intersections, on both sides of the initial connection, and on both polygons.
        std::optional<std::pair<types::geometry::Point2LL, size_t>> from_forward_intersection
            = walkUntilDistanceFromLine(*first.from_poly_, first.from_segment_, adjacent_distance, first.from_point_, first.to_point_, +1);
        std::optional<std::pair<types::geometry::Point2LL, size_t>> from_backward_intersection
            = walkUntilDistanceFromLine(*first.from_poly_, first.from_segment_, adjacent_distance, first.from_point_, first.to_point_, -1);
        std::optional<std::pair<types::geometry::Point2LL, size_t>> to_forward_intersection
            = walkUntilDistanceFromLine(*first.to_poly_, first.to_segment_, adjacent_distance, first.from_point_, first.to_point_, +1);
        std::optional<std::pair<types::geometry::Point2LL, size_t>> to_backward_intersection
            = walkUntilDistanceFromLine(*first.to_poly_, first.to_segment_, adjacent_distance, first.from_point_, first.to_point_, -1);

        for (const std::optional<std::pair<types::geometry::Point2LL, size_t>>& from_intersection : { from_forward_intersection, from_backward_intersection })
        {
            if (! from_intersection)
            {
                continue;
            }
            // Find the shortest of the connections in the to_poly.
            const bool original_side = utils::linear_alg_2d::pointIsLeftOfLine(first.to_point_, first.from_point_, from_intersection->first) > 0;
            for (const std::optional<std::pair<types::geometry::Point2LL, size_t>>& to_intersection : { to_forward_intersection, to_backward_intersection })
            {
                if (! to_intersection)
                {
                    continue;
                }
                const bool current_side = utils::linear_alg_2d::pointIsLeftOfLine(to_intersection->first, first.from_point_, from_intersection->first) > 0;
                if (original_side != current_side)
                {
                    continue;
                }
                PolygonConnection<Polygonal>
                    connection(first.from_poly_, from_intersection->second, from_intersection->first, first.to_poly_, to_intersection->second, to_intersection->first);
                const coord_t connection_length = getSpace(connection);
                if (connection_length < max_gap_ * line_width_ && connection_length < best_connection_length) // Connection is allowed.
                {
                    result = connection;
                    best_connection_length = connection_length;
                }
            }
        }
        return result;
    }

    template<typename Polygonal>
    void connectPolygonsAlongBridge(const PolygonBridge<Polygonal>& bridge, Polygonal& result)
    {
        // We'll traverse the following path:
        //
        //  <<<<<<X......X<<<<<<< to_poly
        //        ^      v
        //        ^      v
        //        ^ a  b v bridge
        //        ^      v
        //  >>>>>>X......X>>>>>>> from_poly
        //
        // To do this, from_poly and to_poly might need to be traversed in reverse order. This function figures all of that out.

        Polygonal ret = createEmpty<Polygonal>(); // Create a temporary result that we'll move into the result.

        const size_t from_size = bridge.b_.from_poly_->size();
        // Add the from-endpoint of B.
        const coord_t b_from_width
            = interpolateWidth(bridge.b_.from_point_, (*bridge.b_.from_poly_)[bridge.b_.from_segment_], (*bridge.b_.from_poly_)[(bridge.b_.from_segment_ + 1) % from_size]);
        addVertex(ret, bridge.b_.from_point_, b_from_width);

        // Add the from-polygonal from B to A.
        short forwards;
        if (bridge.a_.from_segment_ == bridge.b_.from_segment_) // If we start and end on the same segment, iterate in the direction from A to B.
        {
            const types::geometry::Point2LL vertex = getPosition((*bridge.b_.from_poly_)[bridge.b_.from_segment_]); // Same vertex for A and B.
            const types::geometry::Point2LL next_vertex = getPosition((*bridge.b_.from_poly_)[(bridge.b_.from_segment_ + 1) % from_size]);
            const types::geometry::Point2LL direction = next_vertex - vertex; // Direction we'd go into when forward iterating.
            const types::geometry::Point2LL a_to_b = bridge.b_.from_point_ - bridge.a_.from_point_;
            forwards = types::geometry::vSize2(direction - a_to_b) < types::geometry::vSize2(-direction - a_to_b);
        }
        else
        {
            // If not the same segment, traverse in whichever direction is the long way around.
            forwards
                = ((bridge.b_.from_segment_ + from_size - bridge.a_.from_segment_) % from_size) < ((bridge.a_.from_segment_ + from_size - bridge.b_.from_segment_) % from_size);
        }
        size_t first_segment = forwards ? (bridge.b_.from_segment_ + 1) % from_size : (bridge.b_.from_segment_ + from_size) % from_size;
        size_t last_segment = forwards ? bridge.a_.from_segment_ : bridge.a_.from_segment_;
        if (first_segment == last_segment)
            last_segment = (last_segment + from_size - 2 * forwards + 1) % from_size;
        size_t i = first_segment;
        do // Since we might start and end on the same segment, do a do_while loop to iterate at least once.
        {
            addVertex(ret, (*bridge.b_.from_poly_)[i]);
            i = (i + 2 * forwards - 1 + from_size) % from_size;
        } while (i != (last_segment + from_size + 2 * forwards - 1) % from_size);

        // Add the from-endpoint of A.
        const coord_t a_from_width
            = interpolateWidth(bridge.a_.from_point_, (*bridge.b_.from_poly_)[bridge.a_.from_segment_], (*bridge.b_.from_poly_)[(bridge.a_.from_segment_ + 1) % from_size]);
        addVertex(ret, bridge.a_.from_point_, a_from_width);

        const size_t to_size = bridge.b_.to_poly_->size();
        // Add the to-endpoint of A.
        const coord_t a_to_width
            = interpolateWidth(bridge.a_.to_point_, (*bridge.a_.to_poly_)[bridge.a_.to_segment_], (*bridge.a_.to_poly_)[(bridge.a_.to_segment_ + 1) % to_size]);
        addVertex(ret, bridge.a_.to_point_, a_to_width);

        // Add the to_polygonal from A to B.
        if (bridge.a_.to_segment_ == bridge.b_.to_segment_)
        {
            const types::geometry::Point2LL vertex = getPosition((*bridge.b_.to_poly_)[bridge.b_.to_segment_]); // Same vertex for A and B.
            const types::geometry::Point2LL next_vertex = getPosition((*bridge.b_.to_poly_)[(bridge.b_.to_segment_ + 1) % to_size]);
            const types::geometry::Point2LL direction = next_vertex - vertex;
            const types::geometry::Point2LL a_to_b = bridge.b_.to_point_ - bridge.a_.to_point_;
            forwards = types::geometry::vSize2(direction - a_to_b) > types::geometry::vSize2(-direction - a_to_b);
        }
        else
        {
            forwards = ((bridge.a_.to_segment_ + to_size - bridge.b_.to_segment_) % to_size) < ((bridge.b_.to_segment_ + to_size - bridge.a_.to_segment_) % to_size);
        }
        first_segment = forwards ? (bridge.a_.to_segment_ + 1) % to_size : bridge.a_.to_segment_;
        size_t end_segment = forwards ? (bridge.b_.to_segment_ + 1) % to_size : bridge.b_.to_segment_;
        i = first_segment;
        do
        {
            addVertex(ret, (*bridge.b_.to_poly_)[i]);
            i = (i + 2 * forwards - 1 + to_size) % to_size;
        } while (i != end_segment);

        // Add the to-endpoint of B.
        const coord_t b_to_width
            = interpolateWidth(bridge.b_.to_point_, (*bridge.b_.to_poly_)[bridge.b_.to_segment_], (*bridge.b_.to_poly_)[(bridge.b_.to_segment_ + 1) % to_size]);
        addVertex(ret, bridge.b_.to_point_, b_to_width);

        if (getPosition(ret.back()) != getPosition(ret.front()))
        {
            addVertex(ret, getPosition(ret.front()), getWidth(ret.front()));
        }

        result = std::move(ret); // Override the result with the new combined shape.
    }
};


} // namespace curaengine::types::geometry
