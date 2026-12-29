// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "arachne/SkeletalTrapezoidation.h"

#include <numbers>
#include <queue>
#include <sstream>
#include <stack>

#include <range/v3/algorithm/find_if.hpp>
#include <scripta/logger.h>
#include <spdlog/spdlog.h>

#include "BoostInterface.hpp"
#include "arachne/STHalfEdge.h"
#include "arachne/STHalfEdgeNode.h"
#include "types/Ratio.h"
#include "types/geometry/Simplify.h"
#include "utils/linear_alg_2d.h"
#include "utils/macros.h"
#include "utils/polygon_utils.h"
#include "utils/voronoi_utils.h"

namespace curaengine::arachne
{
using namespace beading_strategy;
using namespace types::geometry;
using namespace types;
using namespace utils;
using types::operator""_r;

// Limit the search for adjacent beads; larger values trade search time for more beading reuse.
constexpr int skeletal_trapezoidation_bead_search_max = 1000;


SkeletalTrapezoidation::node_t& SkeletalTrapezoidation::makeNode(vd_t::vertex_type& vd_node, Point2LL p, VoronoiTransferContext& ctx)
{
    const size_t vd_node_idx = static_cast<size_t>(&vd_node - ctx.vertices_base);
    assert(vd_node_idx < ctx.vd_node_to_he_node.size());
    node_t*& mapped_node = ctx.vd_node_to_he_node[vd_node_idx];
    if (mapped_node == nullptr)
    {
        graph_.nodes_.emplace_front(SkeletalTrapezoidationJoint(), p);
        node_t& node = graph_.nodes_.front();
        mapped_node = &node;
        return node;
    }
    else
    {
        return *mapped_node;
    }
}

void SkeletalTrapezoidation::transferEdge(
    Point2LL from,
    Point2LL to,
    vd_t::edge_type& vd_edge,
    edge_t*& prev_edge,
    Point2LL& start_source_point,
    Point2LL& end_source_point,
    const std::vector<Point2LL>& points,
    const std::vector<Segment>& segments,
    VoronoiTransferContext& ctx)
{
    const size_t twin_idx = static_cast<size_t>(vd_edge.twin() - ctx.edges_base);
    assert(twin_idx < ctx.vd_edge_to_he_edge.size());
    edge_t* source_twin = ctx.vd_edge_to_he_edge[twin_idx];
    if (source_twin != nullptr)
    { // Twin segment(s) have already been made
        const size_t end_node_idx = static_cast<size_t>(vd_edge.vertex1() - ctx.vertices_base);
        assert(end_node_idx < ctx.vd_node_to_he_node.size());
        node_t* end_node = ctx.vd_node_to_he_node[end_node_idx];
        assert(end_node != nullptr);
        for (edge_t* twin = source_twin;; twin = twin->prev_->twin_->prev_)
        {
            if (! twin)
            {
                spdlog::warn("Encountered a voronoi edge without twin.");
                continue; // Prevent reading unallocated memory.
            }
            assert(twin);
            graph_.edges_.emplace_front(SkeletalTrapezoidationEdge());
            edge_t* edge = &graph_.edges_.front();
            edge->from_ = twin->to_;
            edge->to_ = twin->from_;
            edge->twin_ = twin;
            twin->twin_ = edge;
            edge->from_->incident_edge_ = edge;

            if (prev_edge)
            {
                edge->prev_ = prev_edge;
                prev_edge->next_ = edge;
            }

            prev_edge = edge;

            if (prev_edge->to_ == end_node)
            {
                return;
            }

            if (! twin->prev_ || ! twin->prev_->twin_ || ! twin->prev_->twin_->prev_)
            {
                spdlog::error("Discretized segment behaves oddly!");
                return;
            }

            assert(twin->prev_); // Forth rib
            assert(twin->prev_->twin_); // Back rib
            assert(twin->prev_->twin_->prev_); // Prev segment along parabola
            graph_.makeRib(prev_edge, start_source_point, end_source_point);
        }
        assert(prev_edge);
    }
    else
    {
        std::vector<Point2LL> discretized = discretize(vd_edge, points, segments);
        assert(discretized.size() >= 2);
        if (discretized.size() < 2)
        {
            spdlog::warn("Discretized Voronoi edge is degenerate.");
        }

        assert(! prev_edge || prev_edge->to_);
        if (prev_edge && ! prev_edge->to_)
        {
            spdlog::warn("Previous edge doesn't go anywhere.");
        }
        node_t* v0 = (prev_edge) ? prev_edge->to_
                                 : &makeNode(*vd_edge.vertex0(), from, ctx); // TODO: investigate whether boost:voronoi can produce multiple verts and violates consistency
        Point2LL p0 = discretized.front();
        for (size_t p1_idx = 1; p1_idx < discretized.size(); p1_idx++)
        {
            Point2LL p1 = discretized[p1_idx];
            node_t* v1;
            if (p1_idx < discretized.size() - 1)
            {
                graph_.nodes_.emplace_front(SkeletalTrapezoidationJoint(), p1);
                v1 = &graph_.nodes_.front();
            }
            else
            {
                v1 = &makeNode(*vd_edge.vertex1(), to, ctx);
            }

            graph_.edges_.emplace_front(SkeletalTrapezoidationEdge());
            edge_t* edge = &graph_.edges_.front();
            edge->from_ = v0;
            edge->to_ = v1;
            edge->from_->incident_edge_ = edge;

            if (prev_edge)
            {
                edge->prev_ = prev_edge;
                prev_edge->next_ = edge;
            }

            prev_edge = edge;
            p0 = p1;
            v0 = v1;

            if (p1_idx < discretized.size() - 1)
            { // Rib for last segment gets introduced outside this function!
                graph_.makeRib(prev_edge, start_source_point, end_source_point);
            }
        }
        assert(prev_edge);
        const size_t vd_edge_idx = static_cast<size_t>(&vd_edge - ctx.edges_base);
        assert(vd_edge_idx < ctx.vd_edge_to_he_edge.size());
        ctx.vd_edge_to_he_edge[vd_edge_idx] = prev_edge;
    }
}

std::vector<Point2LL> SkeletalTrapezoidation::discretize(const vd_t::edge_type& vd_edge, const std::vector<Point2LL>& points, const std::vector<Segment>& segments)
{
    /*Terminology in this function assumes that the edge moves horizontally from
    left to right. This is not necessarily the case; the edge can go in any
    direction, but it helps to picture it in a certain direction in your head.*/

    const vd_t::cell_type* left_cell = vd_edge.cell();
    const vd_t::cell_type* right_cell = vd_edge.twin()->cell();
    Point2LL start = voronoi_utils::p(vd_edge.vertex0());
    Point2LL end = voronoi_utils::p(vd_edge.vertex1());

    bool point_left = left_cell->contains_point();
    bool point_right = right_cell->contains_point();
    if ((! point_left && ! point_right) || vd_edge.is_secondary()) // Source vert is directly connected to source segment
    {
        return std::vector<Point2LL>({ start, end });
    }
    else if (point_left != point_right) // This is a parabolic edge between a point and a line.
    {
        Point2LL p = voronoi_utils::getSourcePoint(*(point_left ? left_cell : right_cell), points, segments);
        const Segment& s = voronoi_utils::getSourceSegment(*(point_left ? right_cell : left_cell), points, segments);
        return voronoi_utils::discretizeParabola(p, s, start, end, discretization_step_size_, transitioning_angle_);
    }
    else // This is a straight edge between two points.
    {
        /*While the edge is straight, it is still discretized since the part
        becomes narrower between the two points. As such it may need different
        beadings along the way.*/
        Point2LL left_point = voronoi_utils::getSourcePoint(*left_cell, points, segments);
        Point2LL right_point = voronoi_utils::getSourcePoint(*right_cell, points, segments);
        coord_t d = types::geometry::vSize(right_point - left_point);
        Point2LL middle = (left_point + right_point) / 2;
        Point2LL x_axis_dir = types::geometry::turn90CCW(right_point - left_point);
        coord_t x_axis_length = types::geometry::vSize(x_axis_dir);

        const auto projected_x = [x_axis_dir, x_axis_length, middle](Point2LL from) // Project a point on the edge.
        {
            Point2LL vec = from - middle;
            coord_t x = types::geometry::dot(vec, x_axis_dir) / x_axis_length;
            return x;
        };

        coord_t start_x = projected_x(start);
        coord_t end_x = projected_x(end);

        // Part of the edge will be bound to the markings on the endpoints of the edge. Calculate how far that is.
        double bound = 0.5 / tan((std::numbers::pi - transitioning_angle_) * 0.5);
        coord_t marking_start_x = -d * bound;
        coord_t marking_end_x = d * bound;
        Point2LL marking_start = middle + x_axis_dir * marking_start_x / x_axis_length;
        Point2LL marking_end = middle + x_axis_dir * marking_end_x / x_axis_length;
        int direction = 1;

        if (start_x > end_x) // Oops, the Voronoi edge is the other way around.
        {
            direction = -1;
            std::swap(marking_start, marking_end);
            std::swap(marking_start_x, marking_end_x);
        }

        // Start generating points along the edge.
        Point2LL a = start;
        Point2LL b = end;
        std::vector<Point2LL> ret;
        ret.emplace_back(a);

        // Introduce an extra edge at the borders of the markings?
        bool add_marking_start = marking_start_x * direction > start_x * direction;
        bool add_marking_end = marking_end_x * direction > start_x * direction;

        // The edge's length may not be divisible by the step size, so calculate an integer step count and evenly distribute the vertices among those.
        Point2LL ab = b - a;
        coord_t ab_size = types::geometry::vSize(ab);
        coord_t step_count = (ab_size + discretization_step_size_ / 2) / discretization_step_size_;
        if (step_count % 2 == 1)
        {
            step_count++; // enforce a discretization point being added in the middle
        }
        for (coord_t step = 1; step < step_count; step++)
        {
            Point2LL here = a + ab * step / step_count; // Now simply interpolate the coordinates to get the new vertices!
            coord_t x_here = projected_x(here); // If we've surpassed the position of the extra markings, we may need to insert them first.
            if (add_marking_start && marking_start_x * direction < x_here * direction)
            {
                ret.emplace_back(marking_start);
                add_marking_start = false;
            }
            if (add_marking_end && marking_end_x * direction < x_here * direction)
            {
                ret.emplace_back(marking_end);
                add_marking_end = false;
            }
            ret.emplace_back(here);
        }
        if (add_marking_end && marking_end_x * direction < end_x * direction)
        {
            ret.emplace_back(marking_end);
        }
        ret.emplace_back(b);
        return ret;
    }
}


bool SkeletalTrapezoidation::computePointCellRange(
    vd_t::cell_type& cell,
    Point2LL& start_source_point,
    Point2LL& end_source_point,
    vd_t::edge_type*& starting_vd_edge,
    vd_t::edge_type*& ending_vd_edge,
    const std::vector<Point2LL>& points,
    const std::vector<Segment>& segments,
    const Shape& polys)
{
    if (cell.incident_edge()->is_infinite())
    {
        return false; // Infinite edges only occur outside of the polygon. Don't copy any part of this cell.
    }
    // Check if any point of the cell is inside or outside polygon
    // Copy whole cell into graph or not at all

    const Point2LL source_point = voronoi_utils::getSourcePoint(cell, points, segments);
    Point2LL some_point = voronoi_utils::p(cell.incident_edge()->vertex0());
    if (some_point == source_point)
    {
        some_point = voronoi_utils::p(cell.incident_edge()->vertex1());
    }

    // Test if the some_point is even inside the polygon. If not, the whole cell is outside the polygon and must not be considered.
    if (! polys.inside(some_point))
    {
        return false; // Don't copy any part of this cell
    }

    vd_t::edge_type* vd_edge = cell.incident_edge();
    do
    {
        assert(vd_edge->is_finite());
        Point2LL p1 = voronoi_utils::p(vd_edge->vertex1());
        if (p1 == source_point)
        {
            start_source_point = source_point;
            end_source_point = source_point;
            starting_vd_edge = vd_edge->next();
            ending_vd_edge = vd_edge;
        }
        else
        {
            assert(
                (voronoi_utils::p(vd_edge->vertex0()) == source_point || ! vd_edge->is_secondary())
                && "point cells must end in the point! They cannot cross the point with an edge, because collinear edges are not allowed in the input.");
        }
    } while (vd_edge = vd_edge->next(), vd_edge != cell.incident_edge());
    assert(starting_vd_edge && ending_vd_edge);
    assert(starting_vd_edge != ending_vd_edge);
    return true;
}

void SkeletalTrapezoidation::computeSegmentCellRange(
    vd_t::cell_type& cell,
    Point2LL& start_source_point,
    Point2LL& end_source_point,
    vd_t::edge_type*& starting_vd_edge,
    vd_t::edge_type*& ending_vd_edge,
    const std::vector<Point2LL>& points,
    const std::vector<Segment>& segments)
{
    const Segment& source_segment = voronoi_utils::getSourceSegment(cell, points, segments);
    Point2LL from = source_segment.from();
    Point2LL to = source_segment.to();

    // Find starting edge
    // Find end edge
    bool seen_possible_start = false;
    bool after_start = false;
    bool ending_edge_is_set_before_start = false;
    vd_t::edge_type* edge = cell.incident_edge();
    do
    {
        if (edge->is_infinite())
        {
            continue;
        }
        Point2LL v0 = voronoi_utils::p(edge->vertex0());
        Point2LL v1 = voronoi_utils::p(edge->vertex1());
        assert(! (v0 == to && v1 == from));
        if (v0 == to && ! after_start) // Use the last edge which starts in source_segment.to
        {
            starting_vd_edge = edge;
            seen_possible_start = true;
        }
        else if (seen_possible_start)
        {
            after_start = true;
        }

        if (v1 == from && (! ending_vd_edge || ending_edge_is_set_before_start))
        {
            ending_edge_is_set_before_start = ! after_start;
            ending_vd_edge = edge;
        }
    } while (edge = edge->next(), edge != cell.incident_edge());

    assert(starting_vd_edge && ending_vd_edge);
    assert(starting_vd_edge != ending_vd_edge);

    start_source_point = source_segment.to();
    end_source_point = source_segment.from();
}

SkeletalTrapezoidation::SkeletalTrapezoidation(
    const MendedShape& polys,
    const BeadingStrategy& beading_strategy,
    AngleRadians transitioning_angle,
    coord_t discretization_step_size,
    coord_t transition_filter_dist,
    coord_t allowed_filter_deviation,
    coord_t beading_propagation_transition_dist,
    int layer_idx,
    SectionType section_type)
    : transitioning_angle_(transitioning_angle)
    , discretization_step_size_(discretization_step_size)
    , transition_filter_dist_(transition_filter_dist)
    , allowed_filter_deviation_(allowed_filter_deviation)
    , beading_propagation_transition_dist_(beading_propagation_transition_dist)
    , layer_idx_(layer_idx)
    , section_type_(section_type)
    , beading_strategy_(beading_strategy)
{
    scripta::log("skeletal_trapezoidation_0", polys, section_type, layer_idx);
    constructFromPolygons(polys.getShape());
}

void SkeletalTrapezoidation::constructFromPolygons(const Shape& polys)
{
    {
        std::vector<Point2LL> points; // Remains empty

        size_t total_points = 0;
        for (const Polygon& poly : polys)
        {
            total_points += poly.size();
        }
        std::vector<Segment> segments;
        segments.reserve(total_points);
        for (size_t poly_idx = 0; poly_idx < polys.size(); poly_idx++)
        {
            const Polygon& poly = polys[poly_idx];
            for (size_t point_idx = 0; point_idx < poly.size(); point_idx++)
            {
                segments.emplace_back(&polys, poly_idx, point_idx);
            }
        }

        vd_t vonoroi_diagram;
        construct_voronoi(segments.begin(), segments.end(), &vonoroi_diagram);

        VoronoiTransferContext ctx{
            vonoroi_diagram.edges().data(),
            vonoroi_diagram.vertices().data(),
            std::vector<edge_t*>(vonoroi_diagram.num_edges(), nullptr),
            std::vector<node_t*>(vonoroi_diagram.num_vertices(), nullptr),
        };

        for (vd_t::cell_type cell : vonoroi_diagram.cells())
        {
            if (! cell.incident_edge())
            { // There is no spoon
                continue;
            }
            Point2LL start_source_point;
            Point2LL end_source_point;
            vd_t::edge_type* starting_vonoroi_edge = nullptr;
            vd_t::edge_type* ending_vonoroi_edge = nullptr;
            // Compute and store result in above variables

            if (cell.contains_point())
            {
                const bool keep_going = computePointCellRange(cell, start_source_point, end_source_point, starting_vonoroi_edge, ending_vonoroi_edge, points, segments, polys);
                if (! keep_going)
                {
                    continue;
                }
            }
            else
            {
                computeSegmentCellRange(cell, start_source_point, end_source_point, starting_vonoroi_edge, ending_vonoroi_edge, points, segments);
            }

            if (! starting_vonoroi_edge || ! ending_vonoroi_edge)
            {
                assert(false && "Each cell should start / end in a polygon vertex");
                continue;
            }

            // Copy start to end edge to graph
            edge_t* prev_edge = nullptr;
            transferEdge(
                start_source_point,
                voronoi_utils::p(starting_vonoroi_edge->vertex1()),
                *starting_vonoroi_edge,
                prev_edge,
                start_source_point,
                end_source_point,
                points,
                segments,
                ctx);
            const size_t starting_node_idx = static_cast<size_t>(starting_vonoroi_edge->vertex0() - ctx.vertices_base);
            assert(starting_node_idx < ctx.vd_node_to_he_node.size());
            node_t* starting_node = ctx.vd_node_to_he_node[starting_node_idx];
            starting_node->data_.distance_to_boundary_ = 0;

            graph_.makeRib(prev_edge, start_source_point, end_source_point);
            for (vd_t::edge_type* vd_edge = starting_vonoroi_edge->next(); vd_edge != ending_vonoroi_edge; vd_edge = vd_edge->next())
            {
                assert(vd_edge->is_finite());
                Point2LL v1 = voronoi_utils::p(vd_edge->vertex0());
                Point2LL v2 = voronoi_utils::p(vd_edge->vertex1());
                transferEdge(v1, v2, *vd_edge, prev_edge, start_source_point, end_source_point, points, segments, ctx);

                graph_.makeRib(prev_edge, start_source_point, end_source_point);
            }

            transferEdge(
                voronoi_utils::p(ending_vonoroi_edge->vertex0()),
                end_source_point,
                *ending_vonoroi_edge,
                prev_edge,
                start_source_point,
                end_source_point,
                points,
                segments,
                ctx);
            prev_edge->to_->data_.distance_to_boundary_ = 0;
        }
    }

    separatePointyQuadEndNodes();

    graph_.collapseSmallEdges();

    // Set [incident_edge] the the first possible edge that way we can iterate over all reachable edges from node.incident_edge,
    // without needing to iterate backward
    for (edge_t& edge : graph_.edges_)
    {
        if (! edge.prev_)
        {
            edge.from_->incident_edge_ = &edge;
        }
    }
}

void SkeletalTrapezoidation::separatePointyQuadEndNodes()
{
    constexpr coord_t visited_marker = -2;
    for (edge_t& edge : graph_.edges_)
    {
        if (edge.prev_)
        {
            continue;
        }
        edge_t* quad_start = &edge;
        if (quad_start->from_->data_.bead_count_ != visited_marker)
        {
            quad_start->from_->data_.bead_count_ = visited_marker;
        }
        else
        { // Needs to be duplicated
            graph_.nodes_.emplace_back(*quad_start->from_);
            node_t* new_node = &graph_.nodes_.back();
            new_node->incident_edge_ = quad_start;
            quad_start->from_ = new_node;
            quad_start->twin_->to_ = new_node;
        }
    }
    for (node_t& node : graph_.nodes_)
    {
        if (node.data_.bead_count_ == visited_marker)
        {
            node.data_.bead_count_ = -1;
        }
    }
}

//
// ^^^^^^^^^^^^^^^^^^^^^
//    INITIALIZATION
// =====================
//
// =====================
//    TRANSTISIONING
// vvvvvvvvvvvvvvvvvvvvv
//

void SkeletalTrapezoidation::generateToolpaths(std::vector<VariableWidthLines>& generated_toolpaths, bool filter_outermost_central_edges)
{
    p_generated_toolpaths = &generated_toolpaths;

    updateIsCentral();

    filterCentral(central_filter_dist_);

    if (filter_outermost_central_edges)
    {
        filterOuterCentral();
    }

    updateBeadCount();
    scripta::log(
        "st_graph_0",
        graph_,
        section_type_,
        layer_idx_,
        scripta::CellVDI{ "is_central",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.is_central);
                          } },
        scripta::CellVDI{ "type",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.type_);
                          } },
        scripta::PointVDI{ "distance_to_boundary",
                           [](const auto& node)
                           {
                               return node->data_.distance_to_boundary_;
                           } },
        scripta::PointVDI{ "bead_count",
                           [](const auto& node)
                           {
                               return node->data_.bead_count_;
                           } },
        scripta::PointVDI{ "transition_ratio",
                           [](const auto& node)
                           {
                               return node->data_.transition_ratio_;
                           } });

    filterNoncentralRegions();
    scripta::log(
        "st_graph_1",
        graph_,
        section_type_,
        layer_idx_,
        scripta::CellVDI{ "is_central",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.is_central);
                          } },
        scripta::CellVDI{ "type",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.type_);
                          } },
        scripta::PointVDI{ "distance_to_boundary",
                           [](const auto& node)
                           {
                               return node->data_.distance_to_boundary_;
                           } },
        scripta::PointVDI{ "bead_count",
                           [](const auto& node)
                           {
                               return node->data_.bead_count_;
                           } },
        scripta::PointVDI{ "transition_ratio",
                           [](const auto& node)
                           {
                               return node->data_.transition_ratio_;
                           } });

    generateTransitioningRibs();
    scripta::log(
        "st_graph_2",
        graph_,
        section_type_,
        layer_idx_,
        scripta::CellVDI{ "is_central",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.is_central);
                          } },
        scripta::CellVDI{ "type",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.type_);
                          } },
        scripta::PointVDI{ "distance_to_boundary",
                           [](const auto& node)
                           {
                               return node->data_.distance_to_boundary_;
                           } },
        scripta::PointVDI{ "bead_count",
                           [](const auto& node)
                           {
                               return node->data_.bead_count_;
                           } },
        scripta::PointVDI{ "transition_ratio",
                           [](const auto& node)
                           {
                               return node->data_.transition_ratio_;
                           } });

    generateExtraRibs();
    scripta::log(
        "st_graph_3",
        graph_,
        section_type_,
        layer_idx_,
        scripta::CellVDI{ "is_central",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.is_central);
                          } },
        scripta::CellVDI{ "type",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.type_);
                          } },
        scripta::PointVDI{ "distance_to_boundary",
                           [](const auto& node)
                           {
                               return node->data_.distance_to_boundary_;
                           } },
        scripta::PointVDI{ "bead_count",
                           [](const auto& node)
                           {
                               return node->data_.bead_count_;
                           } },
        scripta::PointVDI{ "transition_ratio",
                           [](const auto& node)
                           {
                               return node->data_.transition_ratio_;
                           } });

    generateSegments();
    scripta::log(
        "st_graph_4",
        graph_,
        section_type_,
        layer_idx_,
        scripta::CellVDI{ "is_central",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.is_central);
                          } },
        scripta::CellVDI{ "type",
                          [](const auto& edge)
                          {
                              return static_cast<int>(edge.data_.type_);
                          } },
        scripta::PointVDI{ "distance_to_boundary",
                           [](const auto& node)
                           {
                               return node->data_.distance_to_boundary_;
                           } },
        scripta::PointVDI{ "bead_count",
                           [](const auto& node)
                           {
                               return node->data_.bead_count_;
                           } },
        scripta::PointVDI{ "transition_ratio",
                           [](const auto& node)
                           {
                               return node->data_.transition_ratio_;
                           } });
}

void SkeletalTrapezoidation::updateIsCentral()
{
    //                                            _.-'^`      A and B are the endpoints of an edge we're checking.
    //                                      _.-'^`            Part of the line AB will be used as a cap,
    //                                _.-'^` \                because the polygon is too narrow there.
    //                          _.-'^`        \               If |AB| minus the cap is still bigger than dR,
    //                    _.-'^`               \ R2           the edge AB is considered central. It's then
    //              _.-'^` \              _.-'\`\             significant compared to the edges around it.
    //        _.-'^`        \R1     _.-'^`     '`\ dR
    //  _.-'^`a/2            \_.-'^`a             \           Line AR2 is parallel to the polygon contour.
    //  `^'-._````````````````A```````````v````````B```````   dR is the remaining diameter at B.
    //        `^'-._                     dD = |AB|            As a result, AB is less often central if the polygon
    //              `^'-._                                    corner is obtuse.
    //                             sin a = dR / dD

    coord_t outer_edge_filter_length = beading_strategy_.getTransitionThickness(0) / 2;

    double cap = sin(beading_strategy_.getTransitioningAngle() * 0.5); // = cos(bisector_angle / 2)
    for (edge_t& edge : graph_.edges_)
    {
        assert(edge.twin_);
        if (! edge.twin_)
        {
            spdlog::warn("Encountered a Voronoi edge without twin!");
            continue;
        }
        if (edge.twin_->data_.centralIsSet())
        {
            edge.data_.setIsCentral(edge.twin_->data_.isCentral());
        }
        else if (edge.data_.type_ == SkeletalTrapezoidationEdge::EdgeType::ExtraVd)
        {
            edge.data_.setIsCentral(false);
        }
        else if (std::max(edge.from_->data_.distance_to_boundary_, edge.to_->data_.distance_to_boundary_) < outer_edge_filter_length)
        {
            edge.data_.setIsCentral(false);
        }
        else
        {
            Point2LL a = edge.from_->p_;
            Point2LL b = edge.to_->p_;
            Point2LL ab = b - a;
            coord_t dR = std::abs(edge.to_->data_.distance_to_boundary_ - edge.from_->data_.distance_to_boundary_);
            coord_t dD = types::geometry::vSize(ab);
            edge.data_.setIsCentral(dR < dD * cap);
        }
    }
}

void SkeletalTrapezoidation::filterCentral(coord_t max_length)
{
    for (edge_t& edge : graph_.edges_)
    {
        if (isEndOfCentral(edge) && edge.to_->isLocalMaximum() && ! edge.to_->isLocalMaximum())
        {
            filterCentral(edge.twin_, 0, max_length);
        }
    }
}

bool SkeletalTrapezoidation::filterCentral(edge_t* starting_edge, coord_t traveled_dist, coord_t max_length)
{
    coord_t length = types::geometry::vSize(starting_edge->from_->p_ - starting_edge->to_->p_);
    if (traveled_dist + length > max_length)
    {
        return false;
    }

    bool should_dissolve = true; // Should we unmark this as central and propagate that?
    for (edge_t* next_edge = starting_edge->next_; next_edge && next_edge != starting_edge->twin_; next_edge = next_edge->twin_->next_)
    {
        if (next_edge->data_.isCentral())
        {
            should_dissolve &= filterCentral(next_edge, traveled_dist + length, max_length);
        }
    }

    should_dissolve &= ! starting_edge->to_->isLocalMaximum(); // Don't filter central regions with a local maximum!
    if (should_dissolve)
    {
        starting_edge->data_.setIsCentral(false);
        starting_edge->twin_->data_.setIsCentral(false);
    }
    return should_dissolve;
}

void SkeletalTrapezoidation::filterOuterCentral()
{
    for (edge_t& edge : graph_.edges_)
    {
        if (! edge.prev_)
        {
            edge.data_.setIsCentral(false);
            edge.twin_->data_.setIsCentral(false);
        }
    }
}

void SkeletalTrapezoidation::updateBeadCount()
{
    for (edge_t& edge : graph_.edges_)
    {
        if (edge.data_.isCentral())
        {
            edge.to_->data_.bead_count_ = beading_strategy_.getOptimalBeadCount(edge.to_->data_.distance_to_boundary_ * 2);
        }
    }

    // Fix bead count at locally maximal R, also for central regions!! See TODO s in generateTransitionEnd(.)
    for (node_t& node : graph_.nodes_)
    {
        if (node.data_.isRemoved())
        {
            continue;
        }
        if (node.isLocalMaximum())
        {
            if (node.data_.distance_to_boundary_ < 0)
            {
                spdlog::warn("Distance to boundary not yet computed for local maximum!");
                node.data_.distance_to_boundary_ = std::numeric_limits<coord_t>::max();
                edge_t* edge = node.incident_edge_;
                do
                {
                    node.data_.distance_to_boundary_
                        = std::min(node.data_.distance_to_boundary_, edge->to_->data_.distance_to_boundary_ + types::geometry::vSize(edge->from_->p_ - edge->to_->p_));
                } while (edge = edge->twin_->next_, edge != node.incident_edge_);
            }
            coord_t bead_count = beading_strategy_.getOptimalBeadCount(node.data_.distance_to_boundary_ * 2);
            node.data_.bead_count_ = bead_count;
        }
    }
}

void SkeletalTrapezoidation::filterNoncentralRegions()
{
    for (edge_t& edge : graph_.edges_)
    {
        if (! isEndOfCentral(edge))
        {
            continue;
        }
        if (edge.to_->data_.bead_count_ < 0 && edge.to_->data_.distance_to_boundary_ != 0)
        {
            spdlog::warn("Encountered an uninitialized bead at the boundary!");
        }
        assert(edge.to_->data_.bead_count_ >= 0 || edge.to_->data_.distance_to_boundary_ == 0);
        constexpr coord_t max_dist = 400;
        filterNoncentralRegions(&edge, edge.to_->data_.bead_count_, 0, max_dist);
    }
}

bool SkeletalTrapezoidation::filterNoncentralRegions(edge_t* to_edge, coord_t bead_count, coord_t traveled_dist, coord_t max_dist)
{
    coord_t r = to_edge->to_->data_.distance_to_boundary_;

    edge_t* next_edge = to_edge->next_;
    for (; next_edge && next_edge != to_edge->twin_; next_edge = next_edge->twin_->next_)
    {
        if (next_edge->to_->data_.distance_to_boundary_ >= r || types::geometry::shorterThan(next_edge->to_->p_ - next_edge->from_->p_, 10))
        {
            break; // Only walk upward
        }
    }
    if (next_edge == to_edge->twin_ || ! next_edge)
    {
        return false;
    }

    const coord_t length = types::geometry::vSize(next_edge->to_->p_ - next_edge->from_->p_);

    bool dissolve = false;
    if (next_edge->to_->data_.bead_count_ == bead_count)
    {
        dissolve = true;
    }
    else if (next_edge->to_->data_.bead_count_ < 0)
    {
        dissolve = filterNoncentralRegions(next_edge, bead_count, traveled_dist + length, max_dist);
    }
    else // Upward bead count is different
    {
        // Dissolve if two central regions with different bead count are closer together than the max_dist (= transition distance)
        dissolve = (traveled_dist + length < max_dist) && std::abs(next_edge->to_->data_.bead_count_ - bead_count) == 1;
    }

    if (dissolve)
    {
        next_edge->data_.setIsCentral(true);
        next_edge->twin_->data_.setIsCentral(true);
        next_edge->to_->data_.bead_count_ = beading_strategy_.getOptimalBeadCount(next_edge->to_->data_.distance_to_boundary_ * 2);
        next_edge->to_->data_.transition_ratio_ = 0;
    }
    return dissolve; // Dissolving only depend on the one edge going upward. There cannot be multiple edges going upward.
}

void SkeletalTrapezoidation::generateTransitioningRibs()
{
    // Store the upward edges to the transitions.
    // We only store the halfedge for which the distance_to_boundary is higher at the end than at the beginning.
    arena_t<std::list<TransitionMiddle>> edge_transitions;
    arena_t<std::list<TransitionEnd>> edge_transition_ends; // We only map the half edge in the upward direction. mapped items are not sorted
    struct TransitionCleanupGuard
    {
        graph_t& graph;
        ~TransitionCleanupGuard()
        {
            for (edge_t& edge : graph.edges_)
            {
                edge.data_.setTransitions(nullptr);
                edge.data_.setTransitionEnds(nullptr);
            }
        }
    } cleanup_guard{ graph_ };

    generateTransitionMids(edge_transitions);

    for (edge_t& edge : graph_.edges_)
    { // Check if there is a transition in between nodes with different bead counts
        if (edge.data_.isCentral() && edge.from_->data_.bead_count_ != edge.to_->data_.bead_count_)
        {
            assert(edge.data_.hasTransitions() || edge.twin_->data_.hasTransitions());
        }
    }

    filterTransitionMids();

    generateAllTransitionEnds(edge_transition_ends);

    applyTransitions(edge_transition_ends);
}


void SkeletalTrapezoidation::generateTransitionMids(arena_t<std::list<TransitionMiddle>>& edge_transitions)
{
    for (edge_t& edge : graph_.edges_)
    {
        assert(edge.data_.centralIsSet());
        if (! edge.data_.isCentral())
        { // Only central regions introduce transitions
            continue;
        }
        coord_t start_R = edge.from_->data_.distance_to_boundary_;
        coord_t end_R = edge.to_->data_.distance_to_boundary_;
        int start_bead_count = edge.from_->data_.bead_count_;
        int end_bead_count = edge.to_->data_.bead_count_;

        if (start_R == end_R)
        { // No transitions occur when both end points have the same distance_to_boundary
            assert(edge.from_->data_.bead_count_ == edge.to_->data_.bead_count_);
            if (edge.from_->data_.bead_count_ != edge.to_->data_.bead_count_)
            {
                spdlog::warn("Bead count {} is different from {} even though distance to boundary is the same.", edge.from_->data_.bead_count_, edge.to_->data_.bead_count_);
            }
            continue;
        }
        else if (start_R > end_R)
        { // Only consider those half-edges which are going from a lower to a higher distance_to_boundary
            continue;
        }

        if (edge.from_->data_.bead_count_ == edge.to_->data_.bead_count_)
        { // No transitions should occur according to the enforced bead counts
            continue;
        }

        if (start_bead_count > beading_strategy_.getOptimalBeadCount(start_R * 2) || end_bead_count > beading_strategy_.getOptimalBeadCount(end_R * 2))
        { // Wasn't the case earlier in this function because of already introduced transitions
            spdlog::error("transitioning segment overlap!");
        }
        assert(start_R < end_R);
        if (start_R >= end_R)
        {
            spdlog::warn("Transitioning the wrong way around! This function expects to transition from small R to big R, but was transitioning from {} to {}.", start_R, end_R);
        }
        coord_t edge_size = types::geometry::vSize(edge.from_->p_ - edge.to_->p_);
        for (int transition_lower_bead_count = start_bead_count; transition_lower_bead_count < end_bead_count; transition_lower_bead_count++)
        {
            coord_t mid_R = beading_strategy_.getTransitionThickness(transition_lower_bead_count) / 2;
            if (mid_R > end_R)
            {
                spdlog::error("transition on segment lies outside of segment!");
                mid_R = end_R;
            }
            if (mid_R < start_R)
            {
                spdlog::error("transition on segment lies outside of segment!");
                mid_R = start_R;
            }
            coord_t mid_pos = edge_size * (mid_R - start_R) / (end_R - start_R);
            assert(mid_pos >= 0);
            assert(mid_pos <= edge_size);
            if (mid_pos < 0 || mid_pos > edge_size)
            {
                spdlog::warn("Transition mid is out of bounds of the edge.");
            }
            auto* transitions = edge.data_.getTransitions();
            constexpr bool ignore_empty = true;
            assert((! edge.data_.hasTransitions(ignore_empty)) || mid_pos >= transitions->back().pos_);
            if (! edge.data_.hasTransitions(ignore_empty))
            {
                edge_transitions.emplace_back();
                edge.data_.setTransitions(&edge_transitions.back()); // initialization
                transitions = edge.data_.getTransitions();
            }
            transitions->emplace_back(mid_pos, transition_lower_bead_count, mid_R);
        }
        assert((edge.from_->data_.bead_count_ == edge.to_->data_.bead_count_) || edge.data_.hasTransitions());
    }
}

void SkeletalTrapezoidation::filterTransitionMids()
{
    for (edge_t& edge : graph_.edges_)
    {
        if (! edge.data_.hasTransitions())
        {
            continue;
        }
        auto& transitions = *edge.data_.getTransitions();

        // This is how stuff should be stored in transitions
        assert(transitions.front().lower_bead_count_ <= transitions.back().lower_bead_count_);
        assert(edge.from_->data_.distance_to_boundary_ <= edge.to_->data_.distance_to_boundary_);

        const Point2LL a = edge.from_->p_;
        const Point2LL b = edge.to_->p_;
        Point2LL ab = b - a;
        coord_t ab_size = types::geometry::vSize(ab);

        bool going_up = true;
        std::list<TransitionMidRef> to_be_dissolved_back
            = dissolveNearbyTransitions(&edge, transitions.back(), ab_size - transitions.back().pos_, transition_filter_dist_, going_up);
        bool should_dissolve_back = ! to_be_dissolved_back.empty();
        for (TransitionMidRef& ref : to_be_dissolved_back)
        {
            dissolveBeadCountRegion(&edge, transitions.back().lower_bead_count_ + 1, transitions.back().lower_bead_count_);
            ref.edge_->data_.getTransitions()->erase(ref.transition_it_);
        }

        {
            coord_t trans_bead_count = transitions.back().lower_bead_count_;
            coord_t upper_transition_half_length = (1.0 - beading_strategy_.getTransitionAnchorPos(trans_bead_count)) * beading_strategy_.getTransitioningLength(trans_bead_count);
            should_dissolve_back |= filterEndOfCentralTransition(&edge, ab_size - transitions.back().pos_, upper_transition_half_length, trans_bead_count);
        }

        if (should_dissolve_back)
        {
            transitions.pop_back();
        }
        if (transitions.empty())
        { // FilterEndOfCentralTransition gives inconsistent new bead count when executing for the same transition in two directions.
            continue;
        }

        going_up = false;
        std::list<TransitionMidRef> to_be_dissolved_front = dissolveNearbyTransitions(edge.twin_, transitions.front(), transitions.front().pos_, transition_filter_dist_, going_up);
        bool should_dissolve_front = ! to_be_dissolved_front.empty();
        for (TransitionMidRef& ref : to_be_dissolved_front)
        {
            dissolveBeadCountRegion(edge.twin_, transitions.front().lower_bead_count_, transitions.front().lower_bead_count_ + 1);
            ref.edge_->data_.getTransitions()->erase(ref.transition_it_);
        }

        {
            coord_t trans_bead_count = transitions.front().lower_bead_count_;
            coord_t lower_transition_half_length = beading_strategy_.getTransitionAnchorPos(trans_bead_count) * beading_strategy_.getTransitioningLength(trans_bead_count);
            should_dissolve_front |= filterEndOfCentralTransition(edge.twin_, transitions.front().pos_, lower_transition_half_length, trans_bead_count + 1);
        }

        if (should_dissolve_front)
        {
            transitions.pop_front();
        }
        if (transitions.empty())
        { // FilterEndOfCentralTransition gives inconsistent new bead count when executing for the same transition in two directions.
            continue;
        }
    }
}

std::list<SkeletalTrapezoidation::TransitionMidRef>
    SkeletalTrapezoidation::dissolveNearbyTransitions(edge_t* edge_to_start, TransitionMiddle& origin_transition, coord_t traveled_dist, coord_t max_dist, bool going_up)
{
    std::list<TransitionMidRef> to_be_dissolved;
    if (traveled_dist > max_dist)
    {
        return to_be_dissolved;
    }
    bool should_dissolve = true;
    for (edge_t* edge = edge_to_start->next_; edge && edge != edge_to_start->twin_; edge = edge->twin_->next_)
    {
        if (! edge->data_.isCentral())
        {
            continue;
        }

        Point2LL a = edge->from_->p_;
        Point2LL b = edge->to_->p_;
        Point2LL ab = b - a;
        coord_t ab_size = types::geometry::vSize(ab);
        bool is_aligned = edge->isUpward();
        edge_t* aligned_edge = is_aligned ? edge : edge->twin_;
        bool seen_transition_on_this_edge = false;

        const coord_t origin_radius = origin_transition.feature_radius_;
        const coord_t radius_here = edge->from_->data_.distance_to_boundary_;
        const bool dissolve_result_is_odd = bool(origin_transition.lower_bead_count_ % 2) == going_up;
        const coord_t width_deviation = std::abs(origin_radius - radius_here) * 2; // times by two because the deviation happens at both sides of the significant edge
        const coord_t line_width_deviation = dissolve_result_is_odd
                                               ? width_deviation
                                               : width_deviation / 2; // assume the deviation will be split over either 1 or 2 lines, i.e. assume wall_distribution_count = 1
        if (line_width_deviation > allowed_filter_deviation_)
        {
            should_dissolve = false;
        }

        if (should_dissolve && aligned_edge->data_.hasTransitions())
        {
            auto& transitions = *aligned_edge->data_.getTransitions();
            for (auto transition_it = transitions.begin(); transition_it != transitions.end(); ++transition_it)
            { // Note: this is not necessarily iterating in the traveling direction!
                // Check whether we should dissolve
                coord_t pos = is_aligned ? transition_it->pos_ : ab_size - transition_it->pos_;
                if (traveled_dist + pos < max_dist && transition_it->lower_bead_count_ == origin_transition.lower_bead_count_) // Only dissolve local optima
                {
                    if (traveled_dist + pos < beading_strategy_.getTransitioningLength(transition_it->lower_bead_count_))
                    {
                        // Consecutive transitions both in/decreasing in bead count should never be closer together than the transition distance
                        assert(going_up != is_aligned || transition_it->lower_bead_count_ == 0);
                    }
                    to_be_dissolved.emplace_back(aligned_edge, transition_it);
                    seen_transition_on_this_edge = true;
                }
            }
        }
        if (should_dissolve && ! seen_transition_on_this_edge)
        {
            std::list<SkeletalTrapezoidation::TransitionMidRef> to_be_dissolved_here
                = dissolveNearbyTransitions(edge, origin_transition, traveled_dist + ab_size, max_dist, going_up);
            if (to_be_dissolved_here.empty())
            { // The region is too long to be dissolved in this direction, so it cannot be dissolved in any direction.
                to_be_dissolved.clear();
                return to_be_dissolved;
            }
            to_be_dissolved.splice(to_be_dissolved.end(), to_be_dissolved_here); // Transfer to_be_dissolved_here into to_be_dissolved
            should_dissolve = should_dissolve && ! to_be_dissolved.empty();
        }
    }

    if (! should_dissolve)
    {
        to_be_dissolved.clear();
    }

    return to_be_dissolved;
}


void SkeletalTrapezoidation::dissolveBeadCountRegion(edge_t* edge_to_start, coord_t from_bead_count, coord_t to_bead_count)
{
    assert(from_bead_count != to_bead_count);
    if (edge_to_start->to_->data_.bead_count_ != from_bead_count)
    {
        return;
    }

    edge_to_start->to_->data_.bead_count_ = to_bead_count;
    for (edge_t* edge = edge_to_start->next_; edge && edge != edge_to_start->twin_; edge = edge->twin_->next_)
    {
        if (! edge->data_.isCentral())
        {
            continue;
        }
        dissolveBeadCountRegion(edge, from_bead_count, to_bead_count);
    }
}

bool SkeletalTrapezoidation::filterEndOfCentralTransition(edge_t* edge_to_start, coord_t traveled_dist, coord_t max_dist, coord_t replacing_bead_count)
{
    if (traveled_dist > max_dist)
    {
        return false;
    }

    bool is_end_of_central = true;
    bool should_dissolve = false;
    for (edge_t* next_edge = edge_to_start->next_; next_edge && next_edge != edge_to_start->twin_; next_edge = next_edge->twin_->next_)
    {
        if (next_edge->data_.isCentral())
        {
            coord_t length = types::geometry::vSize(next_edge->to_->p_ - next_edge->from_->p_);
            should_dissolve |= filterEndOfCentralTransition(next_edge, traveled_dist + length, max_dist, replacing_bead_count);
            is_end_of_central = false;
        }
    }
    if (is_end_of_central && traveled_dist < max_dist)
    {
        should_dissolve = true;
    }

    if (should_dissolve)
    {
        edge_to_start->to_->data_.bead_count_ = replacing_bead_count;
    }
    return should_dissolve;
}

void SkeletalTrapezoidation::generateAllTransitionEnds(arena_t<std::list<TransitionEnd>>& edge_transition_ends)
{
    for (edge_t& edge : graph_.edges_)
    {
        if (! edge.data_.hasTransitions())
        {
            continue;
        }
        auto& transition_positions = *edge.data_.getTransitions();

        assert(edge.from_->data_.distance_to_boundary_ <= edge.to_->data_.distance_to_boundary_);
        for (TransitionMiddle& transition_middle : transition_positions)
        {
            assert(transition_positions.front().pos_ <= transition_middle.pos_);
            assert(transition_middle.pos_ <= transition_positions.back().pos_);
            generateTransitionEnds(edge, transition_middle.pos_, transition_middle.lower_bead_count_, edge_transition_ends);
        }
    }
}

void SkeletalTrapezoidation::generateTransitionEnds(edge_t& edge, coord_t mid_pos, coord_t lower_bead_count, arena_t<std::list<TransitionEnd>>& edge_transition_ends)
{
    const Point2LL a = edge.from_->p_;
    const Point2LL b = edge.to_->p_;
    const Point2LL ab = b - a;
    const coord_t ab_size = types::geometry::vSize(ab);

    const coord_t transition_length = beading_strategy_.getTransitioningLength(lower_bead_count);
    const double transition_mid_position = beading_strategy_.getTransitionAnchorPos(lower_bead_count);
    constexpr double inner_bead_width_ratio_after_transition = 1.0;

    constexpr Ratio start_rest{ 0.0 };
    const double mid_rest = transition_mid_position * inner_bead_width_ratio_after_transition;
    constexpr double end_rest = inner_bead_width_ratio_after_transition;

    { // Lower bead count transition end
        const coord_t start_pos = ab_size - mid_pos;
        const coord_t transition_half_length = transition_mid_position * transition_length;
        const coord_t end_pos = start_pos + transition_half_length;
        generateTransitionEnd(*edge.twin_, start_pos, end_pos, transition_half_length, mid_rest, start_rest, lower_bead_count, edge_transition_ends);
    }

    { // Upper bead count transition end
        const coord_t start_pos = mid_pos;
        const coord_t transition_half_length = (1.0 - transition_mid_position) * transition_length;
        const coord_t end_pos = mid_pos + transition_half_length;
#ifdef DEBUG
        if (! generateTransitionEnd(edge, start_pos, end_pos, transition_half_length, mid_rest, end_rest, lower_bead_count, edge_transition_ends))
        {
            spdlog::debug("There must have been at least one direction in which the bead count is increasing enough for the transition to happen!");
        }
#else
        generateTransitionEnd(edge, start_pos, end_pos, transition_half_length, mid_rest, end_rest, lower_bead_count, edge_transition_ends);
#endif
    }
}

bool SkeletalTrapezoidation::generateTransitionEnd(
    edge_t& edge,
    coord_t start_pos,
    coord_t end_pos,
    coord_t transition_half_length,
    Ratio start_rest,
    Ratio end_rest,
    coord_t lower_bead_count,
    arena_t<std::list<TransitionEnd>>& edge_transition_ends)
{
    Point2LL a = edge.from_->p_;
    Point2LL b = edge.to_->p_;
    Point2LL ab = b - a;
    coord_t ab_size = types::geometry::vSize(ab); // TODO: prevent recalculation of these values

    assert(start_pos <= ab_size);
    if (start_pos > ab_size)
    {
        spdlog::warn("Start position of edge is beyond edge range.");
    }

    bool going_up = end_rest > start_rest;

    assert(edge.data_.isCentral());
    if (! edge.data_.isCentral())
    {
        spdlog::warn("This function shouldn't generate ends in or beyond non-central regions.");
        return false;
    }

    if (end_pos > ab_size)
    { // Recurse on all further edges
        double rest = end_rest - (start_rest - end_rest) * (end_pos - ab_size) / (start_pos - end_pos);
        assert(rest >= 0);
        assert(rest <= std::max(end_rest, start_rest));
        assert(rest >= std::min(end_rest, start_rest));

        coord_t central_edge_count = 0;
        for (edge_t* outgoing = edge.next_; outgoing && outgoing != edge.twin_; outgoing = outgoing->twin_->next_)
        {
            if (! outgoing->data_.isCentral())
                continue;
            central_edge_count++;
        }

        bool is_only_going_down = true;
        bool has_recursed = false;
        for (edge_t* outgoing = edge.next_; outgoing && outgoing != edge.twin_;)
        {
            edge_t* next = outgoing->twin_->next_; // Before we change the outgoing edge itself
            if (! outgoing->data_.isCentral())
            {
                outgoing = next;
                continue; // Don't put transition ends in non-central regions
            }
            if (central_edge_count > 1 && going_up && isGoingDown(outgoing, 0, end_pos - ab_size + transition_half_length, lower_bead_count))
            { // We're after a 3-way_all-central_junction-node and going in the direction of lower bead count
                // don't introduce a transition end along this central direction, because this direction is the downward direction
                // while we are supposed to be [going_up]
                outgoing = next;
                continue;
            }
            bool is_going_down = generateTransitionEnd(*outgoing, 0, end_pos - ab_size, transition_half_length, rest, end_rest, lower_bead_count, edge_transition_ends);
            is_only_going_down &= is_going_down;
            outgoing = next;
            has_recursed = true;
        }
        if (! going_up || (has_recursed && ! is_only_going_down))
        {
            edge.to_->data_.transition_ratio_ = rest;
            edge.to_->data_.bead_count_ = lower_bead_count;
        }
        return is_only_going_down;
    }
    else // end_pos < ab_size
    { // Add transition end point here
        bool is_lower_end = end_rest == 0; // TODO collapse this parameter into the bool for which it is used here!
        coord_t pos = -1;

        edge_t* upward_edge = nullptr;
        if (edge.isUpward())
        {
            upward_edge = &edge;
            pos = end_pos;
        }
        else
        {
            upward_edge = edge.twin_;
            pos = ab_size - end_pos;
        }

        if (! upward_edge->data_.hasTransitionEnds())
        {
            // This edge doesn't have a data structure yet for the transition ends. Make one.
            edge_transition_ends.emplace_back();
            upward_edge->data_.setTransitionEnds(&edge_transition_ends.back());
        }
        auto* transitions = upward_edge->data_.getTransitionEnds();

        // Add a transition to it (on the correct side).
        assert(ab_size == types::geometry::vSize(edge.twin_->from_->p_ - edge.twin_->to_->p_));
        assert(pos <= ab_size);
        if (transitions->empty() || pos < transitions->front().pos_)
        { // Preorder so that sorting later on is faster
            transitions->emplace_front(pos, lower_bead_count, is_lower_end);
        }
        else
        {
            transitions->emplace_back(pos, lower_bead_count, is_lower_end);
        }
        return false;
    }
}


bool SkeletalTrapezoidation::isGoingDown(edge_t* outgoing, coord_t traveled_dist, coord_t max_dist, coord_t lower_bead_count) const
{
    // NOTE: the logic below is not fully thought through.
    // TODO: take transition mids into account
    if (outgoing->to_->data_.distance_to_boundary_ == 0)
    {
        return true;
    }
    bool is_upward = outgoing->to_->data_.distance_to_boundary_ >= outgoing->from_->data_.distance_to_boundary_;
    edge_t* upward_edge = is_upward ? outgoing : outgoing->twin_;
    if (outgoing->to_->data_.bead_count_ > lower_bead_count + 1)
    {
        assert(upward_edge->data_.hasTransitions() && "If the bead count is going down there has to be a transition mid!");
        if (! upward_edge->data_.hasTransitions())
        {
            spdlog::warn("If the bead count is going down there has to be a transition mid!");
        }
        return false;
    }
    coord_t length = types::geometry::vSize(outgoing->to_->p_ - outgoing->from_->p_);
    if (upward_edge->data_.hasTransitions())
    {
        auto& transition_mids = *upward_edge->data_.getTransitions();
        TransitionMiddle& mid = is_upward ? transition_mids.front() : transition_mids.back();
        if (mid.lower_bead_count_ == lower_bead_count && ((is_upward && mid.pos_ + traveled_dist < max_dist) || (! is_upward && length - mid.pos_ + traveled_dist < max_dist)))
        {
            return true;
        }
    }
    if (traveled_dist + length > max_dist)
    {
        return false;
    }
    if (outgoing->to_->data_.bead_count_ <= lower_bead_count && ! (outgoing->to_->data_.bead_count_ == lower_bead_count && outgoing->to_->data_.transition_ratio_ > 0.0))
    {
        return true;
    }

    bool is_only_going_down = true;
    bool has_recursed = false;
    for (edge_t* next = outgoing->next_; next && next != outgoing->twin_; next = next->twin_->next_)
    {
        if (! next->data_.isCentral())
        {
            continue;
        }
        bool is_going_down = isGoingDown(next, traveled_dist + length, max_dist, lower_bead_count);
        is_only_going_down &= is_going_down;
        has_recursed = true;
    }
    return has_recursed && is_only_going_down;
}

void SkeletalTrapezoidation::applyTransitions(arena_t<std::list<TransitionEnd>>& edge_transition_ends)
{
    for (edge_t& edge : graph_.edges_)
    {
        if (edge.twin_->data_.hasTransitionEnds())
        {
            coord_t length = types::geometry::vSize(edge.from_->p_ - edge.to_->p_);
            auto& twin_transition_ends = *edge.twin_->data_.getTransitionEnds();
            if (! edge.data_.hasTransitionEnds())
            {
                edge_transition_ends.emplace_back();
                edge.data_.setTransitionEnds(&edge_transition_ends.back());
            }
            auto& transition_ends = *edge.data_.getTransitionEnds();
            for (TransitionEnd& end : twin_transition_ends)
            {
                transition_ends.emplace_back(length - end.pos_, end.lower_bead_count_, end.is_lower_end_);
            }
            twin_transition_ends.clear();
        }
    }

    for (edge_t& edge : graph_.edges_)
    {
        if (! edge.data_.hasTransitionEnds())
        {
            continue;
        }

        assert(edge.data_.isCentral());

        auto& transitions = *edge.data_.getTransitionEnds();
        transitions.sort(
            [](const TransitionEnd& a, const TransitionEnd& b)
            {
                return a.pos_ < b.pos_;
            });

        node_t* from = edge.from_;
        node_t* to = edge.to_;
        Point2LL a = from->p_;
        Point2LL b = to->p_;
        Point2LL ab = b - a;
        coord_t ab_size = types::geometry::vSize(ab);

        edge_t* last_edge_replacing_input = &edge;
        for (TransitionEnd& transition_end : transitions)
        {
            coord_t new_node_bead_count = transition_end.is_lower_end_ ? transition_end.lower_bead_count_ : transition_end.lower_bead_count_ + 1;
            coord_t end_pos = transition_end.pos_;
            node_t* close_node = (end_pos < ab_size / 2) ? from : to;
            if ((end_pos < snap_dist_ || end_pos > ab_size - snap_dist_) && close_node->data_.bead_count_ == new_node_bead_count)
            {
                assert(end_pos <= ab_size);
                close_node->data_.transition_ratio_ = 0;
                continue;
            }
            Point2LL mid = a + types::geometry::normal(ab, end_pos);

            assert(last_edge_replacing_input->data_.isCentral());
            assert(last_edge_replacing_input->data_.type_ != SkeletalTrapezoidationEdge::EdgeType::ExtraVd);
            last_edge_replacing_input = graph_.insertNode(last_edge_replacing_input, mid, new_node_bead_count);
            assert(last_edge_replacing_input->data_.type_ != SkeletalTrapezoidationEdge::EdgeType::ExtraVd);
            assert(last_edge_replacing_input->data_.isCentral());
        }
    }
}

bool SkeletalTrapezoidation::isEndOfCentral(const edge_t& edge_to) const
{
    if (! edge_to.data_.isCentral())
    {
        return false;
    }
    if (! edge_to.next_)
    {
        return true;
    }
    for (const edge_t* edge = edge_to.next_; edge && edge != edge_to.twin_; edge = edge->twin_->next_)
    {
        if (edge->data_.isCentral())
        {
            return false;
        }
        assert(edge->twin_);
    }
    return true;
}

void SkeletalTrapezoidation::generateExtraRibs()
{
    // NOTE: At one point there was a comment here and some odd code that seemed to suggest some edge(s?) at the end should perhaps not be looped over.
    //       The code was equivalent to a full loop over all the edges though, unless there was one edge or less, in which case it would produce undefined behaviour.
    for (auto& edge : graph_.edges_)
    {
        if (! edge.data_.isCentral() || types::geometry::shorterThan(edge.to_->p_ - edge.from_->p_, discretization_step_size_)
            || edge.from_->data_.distance_to_boundary_ >= edge.to_->data_.distance_to_boundary_)
        {
            continue;
        }

        std::vector<coord_t> rib_thicknesses = beading_strategy_.getNonlinearThicknesses(edge.from_->data_.bead_count_);

        if (rib_thicknesses.empty())
        {
            continue;
        }

        // Preload some variables before [edge] gets changed
        node_t* from = edge.from_;
        node_t* to = edge.to_;
        Point2LL a = from->p_;
        Point2LL b = to->p_;
        Point2LL ab = b - a;
        coord_t ab_size = types::geometry::vSize(ab);
        coord_t a_R = edge.from_->data_.distance_to_boundary_;
        coord_t b_R = edge.to_->data_.distance_to_boundary_;

        edge_t* last_edge_replacing_input = &edge;
        for (coord_t rib_thickness : rib_thicknesses)
        {
            if (rib_thickness / 2 <= a_R)
            {
                continue;
            }
            if (rib_thickness / 2 >= b_R)
            {
                break;
            }

            coord_t new_node_bead_count = std::min(edge.from_->data_.bead_count_, edge.to_->data_.bead_count_);
            coord_t end_pos = ab_size * (rib_thickness / 2 - a_R) / (b_R - a_R);
            assert(end_pos > 0);
            assert(end_pos < ab_size);
            node_t* close_node = (end_pos < ab_size / 2) ? from : to;
            if ((end_pos < snap_dist_ || end_pos > ab_size - snap_dist_) && close_node->data_.bead_count_ == new_node_bead_count)
            {
                assert(end_pos <= ab_size);
                close_node->data_.transition_ratio_ = 0;
                continue;
            }
            Point2LL mid = a + types::geometry::normal(ab, end_pos);

            assert(last_edge_replacing_input->data_.isCentral());
            assert(last_edge_replacing_input->data_.type_ != SkeletalTrapezoidationEdge::EdgeType::ExtraVd);
            last_edge_replacing_input = graph_.insertNode(last_edge_replacing_input, mid, new_node_bead_count);
            assert(last_edge_replacing_input->data_.type_ != SkeletalTrapezoidationEdge::EdgeType::ExtraVd);
            assert(last_edge_replacing_input->data_.isCentral());
        }
    }
}

//
// ^^^^^^^^^^^^^^^^^^^^^
//    TRANSITIONING
// =====================
//  TOOLPATH GENERATION
// vvvvvvvvvvvvvvvvvvvvv
//

void SkeletalTrapezoidation::generateSegments()
{
    std::vector<edge_t*> upward_quad_mids;
    for (edge_t& edge : graph_.edges_)
    {
        if (edge.prev_ && edge.next_ && edge.isUpward())
        {
            upward_quad_mids.emplace_back(&edge);
        }
    }

    std::stable_sort(
        upward_quad_mids.begin(),
        upward_quad_mids.end(),
        [this](edge_t* a, edge_t* b)
        {
            if (a->to_->data_.distance_to_boundary_ == b->to_->data_.distance_to_boundary_)
            { // PathOrdering between two 'upward' edges of the same distance is important when one of the edges is flat and connected to the other
                if (a->from_->data_.distance_to_boundary_ == a->to_->data_.distance_to_boundary_ && b->from_->data_.distance_to_boundary_ == b->to_->data_.distance_to_boundary_)
                {
                    coord_t max = std::numeric_limits<coord_t>::max();
                    coord_t a_dist_from_up = std::min(a->distToGoUp().value_or(max), a->twin_->distToGoUp().value_or(max)) - types::geometry::vSize(a->to_->p_ - a->from_->p_);
                    coord_t b_dist_from_up = std::min(b->distToGoUp().value_or(max), b->twin_->distToGoUp().value_or(max)) - types::geometry::vSize(b->to_->p_ - b->from_->p_);
                    return a_dist_from_up < b_dist_from_up;
                }
                else if (a->from_->data_.distance_to_boundary_ == a->to_->data_.distance_to_boundary_)
                {
                    return true; // Edge a might be 'above' edge b
                }
                else if (b->from_->data_.distance_to_boundary_ == b->to_->data_.distance_to_boundary_)
                {
                    return false; // Edge b might be 'above' edge a
                }
                else
                {
                    // PathOrdering is not important
                }
            }
            return a->to_->data_.distance_to_boundary_ > b->to_->data_.distance_to_boundary_;
        });

    arena_t<BeadingPropagation> node_beadings;
    arena_t<LineJunctions> edge_junctions; // junctions ordered high R to low R
    struct SegmentCleanupGuard
    {
        graph_t& graph;
        ~SegmentCleanupGuard()
        {
            for (edge_t& edge : graph.edges_)
            {
                edge.data_.setExtrusionJunctions(nullptr);
            }
            for (node_t& node : graph.nodes_)
            {
                node.data_.setBeading(nullptr);
            }
        }
    } cleanup_guard{ graph_ };

    { // Store beading
        for (node_t& node : graph_.nodes_)
        {
            if (node.data_.isRemoved() || node.data_.bead_count_ <= 0)
            {
                continue;
            }
            if (node.data_.transition_ratio_ == 0)
            {
                node_beadings.emplace_back(beading_strategy_.compute(node.data_.distance_to_boundary_ * 2, node.data_.bead_count_));
                node.data_.setBeading(&node_beadings.back());
                assert(node_beadings.back().beading_.total_thickness == node.data_.distance_to_boundary_ * 2);
                if (node_beadings.back().beading_.total_thickness != node.data_.distance_to_boundary_ * 2)
                {
                    spdlog::warn("If transitioning to an endpoint (ratio 0), the node should be exactly in the middle.");
                }
            }
            else
            {
                Beading low_count_beading = beading_strategy_.compute(node.data_.distance_to_boundary_ * 2, node.data_.bead_count_);
                Beading high_count_beading = beading_strategy_.compute(node.data_.distance_to_boundary_ * 2, node.data_.bead_count_ + 1);
                Beading merged = interpolate(low_count_beading, 1.0 - node.data_.transition_ratio_, high_count_beading);
                const coord_t merged_thickness = merged.total_thickness;
                node_beadings.emplace_back(std::move(merged));
                node.data_.setBeading(&node_beadings.back());
                assert(merged_thickness == node.data_.distance_to_boundary_ * 2);
                if (merged_thickness != node.data_.distance_to_boundary_ * 2)
                {
                    spdlog::warn("If merging two beads, the new bead must be exactly in the middle.");
                }
            }
        }
    }

    propagateBeadingsUpward(upward_quad_mids, node_beadings);

    propagateBeadingsDownward(upward_quad_mids, node_beadings);

    generateJunctions(node_beadings, edge_junctions);

    connectJunctions();

    generateLocalMaximaSingleBeads();
}

SkeletalTrapezoidation::edge_t* SkeletalTrapezoidation::getQuadMaxRedgeTo(edge_t* quad_start_edge)
{
    assert(quad_start_edge->prev_ == nullptr);
    assert(quad_start_edge->from_->data_.distance_to_boundary_ == 0);
    coord_t max_R = -1;
    edge_t* ret = nullptr;
    for (edge_t* edge = quad_start_edge; edge; edge = edge->next_)
    {
        coord_t r = edge->to_->data_.distance_to_boundary_;
        if (r > max_R)
        {
            max_R = r;
            ret = edge;
        }
    }
    if (! ret->next_ && ret->to_->data_.distance_to_boundary_ - 5 < ret->from_->data_.distance_to_boundary_)
    {
        ret = ret->prev_;
    }
    assert(ret);
    assert(ret->next_);
    return ret;
}

void SkeletalTrapezoidation::propagateBeadingsUpward(std::vector<edge_t*>& upward_quad_mids, arena_t<BeadingPropagation>& node_beadings)
{
    for (auto upward_quad_mids_it = upward_quad_mids.rbegin(); upward_quad_mids_it != upward_quad_mids.rend(); ++upward_quad_mids_it)
    {
        edge_t* upward_edge = *upward_quad_mids_it;
        if (upward_edge->to_->data_.bead_count_ >= 0)
        { // Don't override local beading
            continue;
        }
        if (! upward_edge->from_->data_.hasBeading())
        { // Only propagate if we have something to propagate
            continue;
        }
        BeadingPropagation& lower_beading = *upward_edge->from_->data_.getBeading();
        if (upward_edge->to_->data_.hasBeading())
        { // Only propagate to places where there is place
            continue;
        }
        assert(
            (upward_edge->from_->data_.distance_to_boundary_ != upward_edge->to_->data_.distance_to_boundary_
             || types::geometry::shorterThan(upward_edge->to_->p_ - upward_edge->from_->p_, central_filter_dist_))
            && "zero difference R edges should always be central");
        coord_t length = types::geometry::vSize(upward_edge->to_->p_ - upward_edge->from_->p_);
        node_beadings.emplace_back(lower_beading);
        BeadingPropagation& upper_beading = node_beadings.back();
        upper_beading.dist_to_bottom_source_ += length;
        upper_beading.is_upward_propagated_only_ = true;
        upward_edge->to_->data_.setBeading(&upper_beading);
        assert(upper_beading.beading_.total_thickness <= upward_edge->to_->data_.distance_to_boundary_ * 2);
    }
}

void SkeletalTrapezoidation::propagateBeadingsDownward(std::vector<edge_t*>& upward_quad_mids, arena_t<BeadingPropagation>& node_beadings)
{
    for (edge_t* upward_quad_mid : upward_quad_mids)
    {
        // Transfer beading information to lower nodes
        if (! upward_quad_mid->data_.isCentral())
        {
            // for equidistant edge: propagate from known beading to node with unknown beading
            if (upward_quad_mid->from_->data_.distance_to_boundary_ == upward_quad_mid->to_->data_.distance_to_boundary_ && upward_quad_mid->from_->data_.hasBeading()
                && ! upward_quad_mid->to_->data_.hasBeading())
            {
                propagateBeadingsDownward(upward_quad_mid->twin_, node_beadings);
            }
            else
            {
                propagateBeadingsDownward(upward_quad_mid, node_beadings);
            }
        }
    }
}

void SkeletalTrapezoidation::propagateBeadingsDownward(edge_t* edge_to_peak, arena_t<BeadingPropagation>& node_beadings)
{
    coord_t length = types::geometry::vSize(edge_to_peak->to_->p_ - edge_to_peak->from_->p_);
    BeadingPropagation& top_beading = *getOrCreateBeading(edge_to_peak->to_, node_beadings);
    assert(top_beading.beading_.total_thickness >= edge_to_peak->to_->data_.distance_to_boundary_ * 2);
    if (top_beading.beading_.total_thickness < edge_to_peak->to_->data_.distance_to_boundary_ * 2)
    {
        spdlog::warn("Top bead is beyond the center of the total width.");
    }
    assert(! top_beading.is_upward_propagated_only_);

    if (! edge_to_peak->from_->data_.hasBeading())
    { // Set new beading if there is no beading associated with the node yet
        node_beadings.emplace_back(top_beading);
        BeadingPropagation& propagated_beading = node_beadings.back();
        propagated_beading.dist_from_top_source_ += length;
        edge_to_peak->from_->data_.setBeading(&propagated_beading);
        assert(propagated_beading.beading_.total_thickness >= edge_to_peak->from_->data_.distance_to_boundary_ * 2);
        if (propagated_beading.beading_.total_thickness < edge_to_peak->from_->data_.distance_to_boundary_ * 2)
        {
            spdlog::warn("Propagated bead is beyond the center of the total width.");
        }
    }
    else
    {
        BeadingPropagation& bottom_beading = *edge_to_peak->from_->data_.getBeading();
        coord_t total_dist = top_beading.dist_from_top_source_ + length + bottom_beading.dist_to_bottom_source_;
        Ratio ratio_of_top = static_cast<double>(bottom_beading.dist_to_bottom_source_) / std::min(total_dist, beading_propagation_transition_dist_);
        ratio_of_top = std::max(0.0_r, ratio_of_top);
        if (ratio_of_top >= 1.0)
        {
            bottom_beading = top_beading;
            bottom_beading.dist_from_top_source_ += length;
        }
        else
        {
            Beading merged_beading = interpolate(top_beading.beading_, ratio_of_top, bottom_beading.beading_, edge_to_peak->from_->data_.distance_to_boundary_);
            const coord_t merged_thickness = merged_beading.total_thickness;
            bottom_beading = BeadingPropagation(std::move(merged_beading));
            bottom_beading.is_upward_propagated_only_ = false;
            assert(merged_thickness >= edge_to_peak->from_->data_.distance_to_boundary_ * 2);
            if (merged_thickness < edge_to_peak->from_->data_.distance_to_boundary_ * 2)
            {
                spdlog::warn("Merged bead is beyond the center of the total width.");
            }
        }
    }
}


SkeletalTrapezoidation::Beading SkeletalTrapezoidation::interpolate(const Beading& left, Ratio ratio_left_to_whole, const Beading& right, coord_t switching_radius) const
{
    assert(ratio_left_to_whole >= 0.0 && ratio_left_to_whole <= 1.0);
    Beading ret = interpolate(left, ratio_left_to_whole, right);

    // TODO: don't use toolpath locations past the middle!
    // TODO: stretch bead widths and locations of the higher bead count beading to fit in the left over space
    coord_t next_inset_idx;
    for (next_inset_idx = static_cast<coord_t>(left.toolpath_locations.size()) - 1; next_inset_idx >= 0; next_inset_idx--)
    {
        if (switching_radius > left.toolpath_locations[next_inset_idx])
        {
            break;
        }
    }
    if (next_inset_idx < 0)
    { // There is no next inset, because there is only one
        assert(left.toolpath_locations.empty() || left.toolpath_locations.front() >= switching_radius);
        return ret;
    }
    if (next_inset_idx + 1 == coord_t(left.toolpath_locations.size()))
    { // We cant adjust to fit the next edge because there is no previous one?!
        return ret;
    }
    assert(next_inset_idx < coord_t(left.toolpath_locations.size()));
    assert(left.toolpath_locations[next_inset_idx] <= switching_radius);
    assert(left.toolpath_locations[next_inset_idx + 1] >= switching_radius);
    if (ret.toolpath_locations[next_inset_idx] > switching_radius)
    { // One inset disappeared between left and the merged one
        // solve for ratio f:
        // f*l + (1-f)*r = s
        // f*l + r - f*r = s
        // f*(l-r) + r = s
        // f*(l-r) = s - r
        // f = (s-r) / (l-r)
        double new_ratio = static_cast<double>(switching_radius - right.toolpath_locations[next_inset_idx])
                         / static_cast<double>(left.toolpath_locations[next_inset_idx] - right.toolpath_locations[next_inset_idx]);
        new_ratio = std::min(1.0, new_ratio + 0.1);
        return interpolate(left, new_ratio, right);
    }
    return ret;
}


SkeletalTrapezoidation::Beading SkeletalTrapezoidation::interpolate(const Beading& left, Ratio ratio_left_to_whole, const Beading& right) const
{
    assert(ratio_left_to_whole >= 0.0 && ratio_left_to_whole <= 1.0);
    double ratio_right_to_whole = 1.0 - ratio_left_to_whole;

    Beading ret = (left.total_thickness > right.total_thickness) ? left : right;
    for (size_t inset_idx = 0; inset_idx < std::min(left.bead_widths.size(), right.bead_widths.size()); inset_idx++)
    {
        if (left.bead_widths[inset_idx] == 0 || right.bead_widths[inset_idx] == 0)
        {
            ret.bead_widths[inset_idx] = 0; // 0-width wall markers stay 0-width.
        }
        else
        {
            ret.bead_widths[inset_idx] = ratio_left_to_whole * left.bead_widths[inset_idx] + ratio_right_to_whole * right.bead_widths[inset_idx];
        }
        ret.toolpath_locations[inset_idx] = ratio_left_to_whole * left.toolpath_locations[inset_idx] + ratio_right_to_whole * right.toolpath_locations[inset_idx];
    }
    return ret;
}

void SkeletalTrapezoidation::generateJunctions(arena_t<BeadingPropagation>& node_beadings, arena_t<LineJunctions>& edge_junctions)
{
    for (edge_t& edge_ : graph_.edges_)
    {
        edge_t* edge = &edge_;
        if (edge->from_->data_.distance_to_boundary_ > edge->to_->data_.distance_to_boundary_)
        { // Only consider the upward half-edges
            continue;
        }

        coord_t start_R = edge->to_->data_.distance_to_boundary_; // higher R
        coord_t end_R = edge->from_->data_.distance_to_boundary_; // lower R

        if ((edge->from_->data_.bead_count_ == edge->to_->data_.bead_count_ && edge->from_->data_.bead_count_ >= 0) || end_R >= start_R)
        { // No beads to generate
            continue;
        }

        Beading* beading = &getOrCreateBeading(edge->to_, node_beadings)->beading_;
        edge_junctions.emplace_back();
        LineJunctions& ret = edge_junctions.back();
        edge_.data_.setExtrusionJunctions(&ret); // initialization

        assert(beading->total_thickness >= edge->to_->data_.distance_to_boundary_ * 2);
        if (beading->total_thickness < edge->to_->data_.distance_to_boundary_ * 2)
        {
            spdlog::warn("Generated junction is beyond the center of total width.");
        }

        Point2LL a = edge->to_->p_;
        Point2LL b = edge->from_->p_;
        Point2LL ab = b - a;

        const size_t num_junctions = beading->toolpath_locations.size();
        size_t junction_idx;
        // Compute starting junction_idx for this segment
        for (junction_idx = (std::max(size_t(1), beading->toolpath_locations.size()) - 1) / 2; junction_idx < num_junctions; junction_idx--)
        {
            coord_t bead_R = beading->toolpath_locations[junction_idx];
            // Adding a small epsilon (+1) to resolve an edge-case caused by rounding errors. (Would result in missing middle line.)
            if (bead_R <= start_R + 1)
            { // Junction coinciding with start node is used in this function call
                break;
            }
        }

        // Robustness against odd segments which might lie just slightly outside of the range due to rounding errors
        // not sure if this is really needed (TODO)
        if (junction_idx + 1 < num_junctions && beading->toolpath_locations[junction_idx + 1] <= start_R + 5 && beading->total_thickness < start_R + 5)
        {
            junction_idx++;
        }

        for (; junction_idx < num_junctions; junction_idx--) // When junction_idx underflows, it'll be more than num_junctions too.
        {
            coord_t bead_R = beading->toolpath_locations[junction_idx];
            assert(bead_R >= 0);
            if (bead_R < end_R)
            { // Junction coinciding with a node is handled by the next segment
                break;
            }
            Point2LL junction(a + ab * (bead_R - start_R) / (end_R - start_R));
            if (bead_R > start_R - 5)
            { // Snap to start node if it is really close, in order to be able to see 3-way intersection later on more robustly
                junction = a;
            }
            ret.emplace_back(junction, beading->bead_widths[junction_idx], junction_idx);
        }
    }
}

SkeletalTrapezoidationJoint::BeadingPropagation* SkeletalTrapezoidation::getOrCreateBeading(node_t* node, arena_t<BeadingPropagation>& node_beadings)
{
    if (! node->data_.hasBeading())
    {
        if (node->data_.bead_count_ == -1)
        { // This bug is due to too small central edges
            constexpr coord_t nearby_dist = 100; // TODO
            auto* nearest_beading = getNearestBeading(node, nearby_dist);
            if (nearest_beading)
            {
                return nearest_beading;
            }

            // Else make a new beading:
            bool has_central_edge = false;
            bool first = true;
            coord_t dist = std::numeric_limits<coord_t>::max();
            for (edge_t* edge = node->incident_edge_; edge && (first || edge != node->incident_edge_); edge = edge->twin_->next_)
            {
                if (edge->data_.isCentral())
                {
                    has_central_edge = true;
                }
                assert(edge->to_->data_.distance_to_boundary_ >= 0);
                dist = std::min(dist, edge->to_->data_.distance_to_boundary_ + types::geometry::vSize(edge->to_->p_ - edge->from_->p_));
                first = false;
            }
            if (! has_central_edge)
            {
                spdlog::error("Unknown beading for non-central node!");
            }
            assert(dist != std::numeric_limits<coord_t>::max());
            node->data_.bead_count_ = beading_strategy_.getOptimalBeadCount(dist * 2);
        }
        assert(node->data_.bead_count_ != -1);
        node_beadings.emplace_back(beading_strategy_.compute(node->data_.distance_to_boundary_ * 2, node->data_.bead_count_));
        node->data_.setBeading(&node_beadings.back());
    }
    assert(node->data_.hasBeading());
    return node->data_.getBeading();
}

SkeletalTrapezoidationJoint::BeadingPropagation* SkeletalTrapezoidation::getNearestBeading(node_t* node, coord_t max_dist)
{
    struct DistEdge
    {
        edge_t* edge_to_;
        coord_t dist_;

        DistEdge(edge_t* edge_to, coord_t dist)
            : edge_to_(edge_to)
            , dist_(dist)
        {
        }
    };

    auto compare = [](const DistEdge& l, const DistEdge& r) -> bool
    {
        return l.dist_ > r.dist_;
    };
    std::priority_queue<DistEdge, std::vector<DistEdge>, decltype(compare)> further_edges(compare);
    bool first = true;
    for (edge_t* outgoing = node->incident_edge_; outgoing && (first || outgoing != node->incident_edge_); outgoing = outgoing->twin_->next_)
    {
        further_edges.emplace(outgoing, types::geometry::vSize(outgoing->to_->p_ - outgoing->from_->p_));
        first = false;
    }

    for (coord_t counter = 0; counter < skeletal_trapezoidation_bead_search_max; counter++)
    { // Prevent endless recursion
        if (further_edges.empty())
            return nullptr;
        DistEdge here = further_edges.top();
        further_edges.pop();
        if (here.dist_ > max_dist)
            return nullptr;
        if (here.edge_to_->to_->data_.hasBeading())
        {
            return here.edge_to_->to_->data_.getBeading();
        }
        else
        { // recurse
            for (edge_t* further_edge = here.edge_to_->next_; further_edge && further_edge != here.edge_to_->twin_; further_edge = further_edge->twin_->next_)
            {
                further_edges.emplace(further_edge, here.dist_ + types::geometry::vSize(further_edge->to_->p_ - further_edge->from_->p_));
            }
        }
    }
    return nullptr;
}

void SkeletalTrapezoidation::addToolpathSegment(const ExtrusionJunction& from, const ExtrusionJunction& to, bool is_odd, bool force_new_path, bool from_is_3way, bool to_is_3way)
{
    if (from == to)
        return;

    std::vector<VariableWidthLines>& generated_toolpaths = *p_generated_toolpaths;

    size_t inset_idx = from.perimeter_index_;
    if (inset_idx >= generated_toolpaths.size())
    {
        generated_toolpaths.resize(inset_idx + 1);
    }
    assert((generated_toolpaths[inset_idx].empty() || ! generated_toolpaths[inset_idx].back().junctions_.empty()) && "empty extrusion lines should never have been generated");
    if (generated_toolpaths[inset_idx].empty() || generated_toolpaths[inset_idx].back().is_odd_ != is_odd
        || generated_toolpaths[inset_idx].back().junctions_.back().perimeter_index_ != inset_idx // inset_idx should always be consistent
    )
    {
        force_new_path = true;
    }
    if (! force_new_path && types::geometry::shorterThan(generated_toolpaths[inset_idx].back().junctions_.back().p_ - from.p_, 10)
        && std::abs(generated_toolpaths[inset_idx].back().junctions_.back().w_ - from.w_) < 10 && ! from_is_3way // force new path at 3way intersection
    )
    {
        generated_toolpaths[inset_idx].back().junctions_.push_back(to);
    }
    else if (
        ! force_new_path && types::geometry::shorterThan(generated_toolpaths[inset_idx].back().junctions_.back().p_ - to.p_, 10)
        && std::abs(generated_toolpaths[inset_idx].back().junctions_.back().w_ - to.w_) < 10 && ! to_is_3way // force new path at 3way intersection
    )
    {
        if (! is_odd)
        {
            spdlog::error("Reversing even wall line causes it to be printed CCW instead of CW!");
        }
        generated_toolpaths[inset_idx].back().junctions_.push_back(from);
    }
    else
    {
        generated_toolpaths[inset_idx].emplace_back(inset_idx, is_odd);
        generated_toolpaths[inset_idx].back().junctions_.push_back(from);
        generated_toolpaths[inset_idx].back().junctions_.push_back(to);
    }
};

void SkeletalTrapezoidation::connectJunctions()
{
    std::vector<edge_t*> quad_starts;
    quad_starts.reserve(graph_.edges_.size() / 4);
    for (edge_t& edge : graph_.edges_)
    {
        edge.data_.clearQuadProcessed();
        edge.data_.clearOddPassed();
        if (! edge.prev_)
        {
            quad_starts.push_back(&edge);
        }
    }

    static const LineJunctions empty_junctions;
    LineJunctions from_buf;
    LineJunctions to_buf;

    for (edge_t* poly_domain_start : quad_starts)
    {
        if (poly_domain_start->data_.isQuadProcessed())
        {
            continue;
        }
        edge_t* quad_start = poly_domain_start;
        bool new_domain_start = true;
        do
        {
            edge_t* quad_end = quad_start;
            while (quad_end->next_)
            {
                quad_end = quad_end->next_;
            }

            edge_t* edge_to_peak = getQuadMaxRedgeTo(quad_start);
            // walk down on both sides and connect junctions
            edge_t* edge_from_peak = edge_to_peak->next_;
            assert(edge_from_peak);

            quad_start->data_.markQuadProcessed();

            // The junctions on the edge(s) from the start of the quad to the node with highest R
            const LineJunctions* from_ptr = edge_to_peak->data_.getExtrusionJunctions();
            if (edge_to_peak->prev_)
            {
                from_buf.clear();
                if (from_ptr != nullptr)
                {
                    from_buf.assign(from_ptr->begin(), from_ptr->end());
                }
                const LineJunctions* from_prev_ptr = edge_to_peak->prev_->data_.getExtrusionJunctions();
                if (from_prev_ptr != nullptr && ! from_prev_ptr->empty())
                {
                    while (! from_buf.empty() && from_buf.back().perimeter_index_ <= from_prev_ptr->front().perimeter_index_)
                    {
                        from_buf.pop_back();
                    }
                    from_buf.reserve(from_buf.size() + from_prev_ptr->size());
                    from_buf.insert(from_buf.end(), from_prev_ptr->begin(), from_prev_ptr->end());
                }
                from_ptr = &from_buf;
                assert(! edge_to_peak->prev_->prev_);
                if (edge_to_peak->prev_->prev_)
                {
                    spdlog::warn("The edge we're about to connect is already connected.");
                }
            }
            else if (from_ptr == nullptr)
            {
                from_ptr = &empty_junctions;
            }
            const LineJunctions& from_junctions = *from_ptr;

            // The junctions on the edge(s) from the end of the quad to the node with highest R
            const LineJunctions* to_ptr = edge_from_peak->twin_->data_.getExtrusionJunctions();
            if (edge_from_peak->next_)
            {
                to_buf.clear();
                if (to_ptr != nullptr)
                {
                    to_buf.assign(to_ptr->begin(), to_ptr->end());
                }
                const LineJunctions* to_next_ptr = edge_from_peak->next_->twin_->data_.getExtrusionJunctions();
                if (to_next_ptr != nullptr && ! to_next_ptr->empty())
                {
                    while (! to_buf.empty() && to_buf.back().perimeter_index_ <= to_next_ptr->front().perimeter_index_)
                    {
                        to_buf.pop_back();
                    }
                    to_buf.reserve(to_buf.size() + to_next_ptr->size());
                    to_buf.insert(to_buf.end(), to_next_ptr->begin(), to_next_ptr->end());
                }
                to_ptr = &to_buf;
                assert(! edge_from_peak->next_->next_);
                if (edge_from_peak->next_->next_)
                {
                    spdlog::warn("The edge we're about to connect is already connected!");
                }
            }
            else if (to_ptr == nullptr)
            {
                to_ptr = &empty_junctions;
            }
            const LineJunctions& to_junctions = *to_ptr;

            assert(std::abs(int(from_junctions.size()) - int(to_junctions.size())) <= 1); // at transitions one end has more beads
            if (std::abs(int(from_junctions.size()) - int(to_junctions.size())) > 1)
            {
                spdlog::warn(
                    "Can't create a transition when connecting two perimeters where the number of beads differs too much! {} vs. {}",
                    from_junctions.size(),
                    to_junctions.size());
            }

            size_t segment_count = std::min(from_junctions.size(), to_junctions.size());
            for (size_t junction_rev_idx = 0; junction_rev_idx < segment_count; junction_rev_idx++)
            {
                const ExtrusionJunction& from = from_junctions[from_junctions.size() - 1 - junction_rev_idx];
                const ExtrusionJunction& to = to_junctions[to_junctions.size() - 1 - junction_rev_idx];
                assert(from.perimeter_index_ == to.perimeter_index_);
                if (from.perimeter_index_ != to.perimeter_index_)
                {
                    spdlog::warn("Connecting two perimeters with different indices! Perimeter {} and {}", from.perimeter_index_, to.perimeter_index_);
                }
                const bool from_is_odd = quad_start->to_->data_.bead_count_ > 0 && quad_start->to_->data_.bead_count_ % 2 == 1 // quad contains single bead segment
                                      && quad_start->to_->data_.transition_ratio_ == 0 // We're not in a transition
                                      && junction_rev_idx == segment_count - 1 // Is single bead segment
                                      && types::geometry::shorterThan(from.p_ - quad_start->to_->p_, 5);
                const bool to_is_odd = quad_end->from_->data_.bead_count_ > 0 && quad_end->from_->data_.bead_count_ % 2 == 1 // quad contains single bead segment
                                    && quad_end->from_->data_.transition_ratio_ == 0 // We're not in a transition
                                    && junction_rev_idx == segment_count - 1 // Is single bead segment
                                    && types::geometry::shorterThan(to.p_ - quad_end->from_->p_, 5);
                const bool is_odd_segment = from_is_odd && to_is_odd;

                if (is_odd_segment && quad_start->next_->twin_->data_.isOddPassed()) // Only generate toolpath for odd segments once
                {
                    continue; // Prevent duplication of single bead segments
                }

                bool from_is_3way = from_is_odd && quad_start->to_->isMultiIntersection();
                bool to_is_3way = to_is_odd && quad_end->from_->isMultiIntersection();

                quad_start->next_->data_.markOddPassed();

                addToolpathSegment(from, to, is_odd_segment, new_domain_start, from_is_3way, to_is_3way);
            }
            new_domain_start = false;
        } while (quad_start = quad_start->getNextUnconnected(), quad_start != poly_domain_start);
    }
}

void SkeletalTrapezoidation::generateLocalMaximaSingleBeads()
{
    std::vector<VariableWidthLines>& generated_toolpaths = *p_generated_toolpaths;

    const auto addCircleToToolpath = [&](const Point2LL& center, coord_t width, size_t inset_index)
    {
        if (inset_index >= generated_toolpaths.size())
        {
            generated_toolpaths.resize(inset_index + 1);
        }
        constexpr bool is_odd = true;
        generated_toolpaths[inset_index].emplace_back(inset_index, is_odd);
        ExtrusionLine& line = generated_toolpaths[inset_index].back();
        // total area to be extruded is pi*(w/2)^2 = pi*w*w/4
        // Width a constant extrusion width w, that would be a length of pi*w/4
        // If we make a small circle to fill up the hole, then that circle would have a circumference of 2*pi*r
        // So our circle needs to be such that r=w/8
        const coord_t r = width / 8;
        constexpr coord_t n_segments = 6;
        const auto circle = polygon_utils::makeCircle<std::vector<ExtrusionJunction>, true>(center, r, n_segments, width, inset_index);
        line.junctions_.insert(line.junctions_.end(), circle.begin(), circle.end());
    };

    struct LocalMaximaPoint
    {
        Point2LL p_;
        coord_t width_;
        size_t accumulator_;

        LocalMaximaPoint(const Point2LL& p, coord_t width)
            : p_(p)
            , width_(width)
            , accumulator_(1)
        {
        }

        void operator+=(const LocalMaximaPoint& other)
        {
            p_ += other.p_;
            width_ += other.width_;
            accumulator_ += other.accumulator_;
        }

        Point2LL getAveragePoint() const
        {
            return p_ / static_cast<coord_t>(accumulator_);
        }

        coord_t getAverageWidth() const
        {
            return width_ / static_cast<coord_t>(accumulator_);
        }
    };

    std::vector<LocalMaximaPoint> local_maxima_points;

    for (const auto& node : graph_.nodes_)
    {
        if (node.data_.isRemoved() || ! node.data_.hasBeading())
        {
            continue;
        }
        const Beading& beading = node.data_.getBeading()->beading_;
        if (beading.bead_widths.size() % 2 == 1 && node.isLocalMaximum(true))
        {
            const size_t inset_index = beading.bead_widths.size() / 2;
            const coord_t width = beading.bead_widths[inset_index];
            if (! node.isCentral())
            {
                addCircleToToolpath(node.p_, width, inset_index);
            }
            else
            {
                // lines will be removed if they are wider then they are long, if we detect such lines we don't want to print
                // nothing since this will leave unpredictable gaps in the print. If we detect such small lines we will instead
                // replace them with a small circle to fill the gap.
                const auto max_local_maxima_dist = (beading_strategy_.getOptimalWidth() * 3) / 2;
                const auto max_local_maxima_dist2 = max_local_maxima_dist * max_local_maxima_dist;
                const auto it = ranges::find_if(
                    local_maxima_points,
                    [&](const LocalMaximaPoint& local_maxima_point)
                    {
                        return types::geometry::vSize2(local_maxima_point.p_ - node.p_) < max_local_maxima_dist2;
                    });

                if (it != local_maxima_points.end())
                {
                    *it += (LocalMaximaPoint(node.p_, width));
                }
                else
                {
                    local_maxima_points.emplace_back(node.p_, width);
                }
            }
        }
    }

    bool replace_with_local_maxima = generated_toolpaths.empty() || generated_toolpaths[0].empty();
    coord_t total_path_length = 0;
    if (! replace_with_local_maxima)
    {
        coord_t min_width = std::numeric_limits<coord_t>::max();
        for (const auto& line : generated_toolpaths[0])
        {
            total_path_length += line.length();
            for (const ExtrusionJunction& j : line)
            {
                min_width = std::min(min_width, j.w_);
            }
        }
        replace_with_local_maxima |= total_path_length <= min_width / 2;
    }

    if (replace_with_local_maxima)
    {
        if (generated_toolpaths.empty())
        {
            generated_toolpaths.emplace_back();
        }
        else
        {
            generated_toolpaths[0].clear();
        }

        for (const auto& local_maxima_point : local_maxima_points)
        {
            addCircleToToolpath(local_maxima_point.getAveragePoint(), local_maxima_point.getAverageWidth(), 0);
        }
    }
}
//
// ^^^^^^^^^^^^^^^^^^^^^
//  TOOLPATH GENERATION
// =====================
//

} // namespace curaengine::arachne
