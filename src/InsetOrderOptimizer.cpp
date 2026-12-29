// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "InsetOrderOptimizer.h"

#include <functional>
#include <limits>
#include <queue>
#include <tuple>

#include <range/v3/algorithm/max.hpp>
#include <range/v3/algorithm/stable_sort.hpp>
#include <range/v3/range/conversion.hpp>
#include <range/v3/view/addressof.hpp>
#include <range/v3/view/any_view.hpp>
#include <range/v3/view/drop_last.hpp>
#include <range/v3/view/filter.hpp>
#include <range/v3/view/join.hpp>
#include <range/v3/view/remove_if.hpp>
#include <range/v3/view/reverse.hpp>
#include <range/v3/view/take_exactly.hpp>
#include <range/v3/view/transform.hpp>

#include "ExtruderTrain.h"
#include "FffGcodeWriter.h"
#include "ForceRetract.h"
#include "LayerPlan.h"
#include "types/EZSeamType.h"
#include "types/InsetDirection.h"
#include "types/RetractBeforeOuterWall.h"
#include "utils/linear_alg_2d.h"

namespace rg = ranges;
namespace rv = ranges::views;

namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;
using types::operator""_r;


InsetOrderOptimizer::InsetOrderOptimizer(
    const SliceDataStorage& storage,
    LayerPlan& gcode_layer,
    const Settings& settings,
    const int extruder_nr,
    const GCodePathConfig& inset_0_default_config,
    const GCodePathConfig& inset_X_default_config,
    const GCodePathConfig& inset_0_roofing_config,
    const GCodePathConfig& inset_X_roofing_config,
    const GCodePathConfig& inset_0_flooring_config,
    const GCodePathConfig& inset_X_flooring_config,
    const GCodePathConfig& inset_0_bridge_config,
    const GCodePathConfig& inset_X_bridge_config,
    const coord_t wall_0_wipe_dist,
    const coord_t wall_x_wipe_dist,
    const size_t wall_0_extruder_nr,
    const size_t wall_x_extruder_nr,
    const ZSeamConfig& z_seam_config,
    const std::vector<VariableWidthLines>& paths,
    const Point2LL& model_center_point,
    const Shape& disallowed_areas_for_seams,
    const bool scarf_seam,
    const bool smooth_speed,
    const Shape& overhang_areas,
    const std::shared_ptr<TextureDataProvider>& texture_data_provider,
    const bool start_width_longest_wall)
    : storage_(storage)
    , gcode_layer_(gcode_layer)
    , settings_(settings)
    , extruder_nr_(extruder_nr)
    , inset_0_default_config_(inset_0_default_config)
    , inset_X_default_config_(inset_X_default_config)
    , inset_0_roofing_config_(inset_0_roofing_config)
    , inset_X_roofing_config_(inset_X_roofing_config)
    , inset_0_flooring_config_(inset_0_flooring_config)
    , inset_X_flooring_config_(inset_X_flooring_config)
    , inset_0_bridge_config_(inset_0_bridge_config)
    , inset_X_bridge_config_(inset_X_bridge_config)
    , wall_0_wipe_dist_(wall_0_wipe_dist)
    , wall_x_wipe_dist_(wall_x_wipe_dist)
    , wall_0_extruder_nr_(wall_0_extruder_nr)
    , wall_x_extruder_nr_(wall_x_extruder_nr)
    , z_seam_config_(z_seam_config)
    , paths_(paths)
    , layer_nr_(gcode_layer.getLayerNr())
    , model_center_point_(model_center_point)
    , disallowed_areas_for_seams_{ disallowed_areas_for_seams }
    , scarf_seam_(scarf_seam)
    , smooth_speed_(smooth_speed)
    , overhang_areas_(overhang_areas)
    , texture_data_provider_(texture_data_provider)
    , start_width_longest_wall_(start_width_longest_wall)
{
}

void InsetOrderOptimizer::optimize()
{
    // Settings & configs:
    const auto pack_by_inset = ! settings_.get<bool>("optimize_wall_printing_order");
    const auto inset_direction = settings_.get<InsetDirection>((layer_nr_ == 0) ? "initial_layer_inset_direction" : "inset_direction");

    const bool outer_to_inner = inset_direction == InsetDirection::OutsideIn;
    const bool use_one_extruder = wall_0_extruder_nr_ == wall_x_extruder_nr_;
    const bool current_extruder_is_wall_x = wall_x_extruder_nr_ == extruder_nr_;

    const bool reverse = shouldReversePath(use_one_extruder, current_extruder_is_wall_x, outer_to_inner);
    const bool use_shortest_for_inner_walls = outer_to_inner;
    walls_to_be_added_ = getWallsToBeAdded(reverse, use_one_extruder);

    const std::unordered_multimap<const ExtrusionLine*, const ExtrusionLine*> order
        = pack_by_inset ? getInsetOrder(walls_to_be_added_, outer_to_inner) : getRegionOrder(walls_to_be_added_, outer_to_inner);

    constexpr bool detect_loops = false;
    constexpr Shape* combing_boundary = nullptr;
    const auto group_outer_walls = settings_.get<bool>("group_outer_walls");
    // When we alternate walls, also alternate the direction at which the first wall starts in.
    // On even layers we start with normal direction, on odd layers with inverted direction.
    path_optimizer_ = std::make_shared<PathOrderOptimizer<const ExtrusionLine*>>(
        gcode_layer_.getLastPlannedPositionOrStartingPosition(),
        z_seam_config_,
        detect_loops,
        combing_boundary,
        reverse,
        order,
        group_outer_walls,
        disallowed_areas_for_seams_,
        use_shortest_for_inner_walls,
        overhang_areas_,
        texture_data_provider_,
        start_width_longest_wall_);

    for (auto& line : walls_to_be_added_)
    {
        if (line.is_closed_)
        {
            std::optional<size_t> force_start;
            if (! settings_.get<bool>("z_seam_on_vertex"))
            {
                // If the user indicated that we may deviate from the vertices for the seam, we can insert a seam point, if needed.
                force_start = insertSeamPoint(line);
            }
            path_optimizer_->addPolygon(&line, force_start, line.is_outer_wall());
        }
        else
        {
            path_optimizer_->addPolyline(&line);
        }
    }

    path_optimizer_->optimize();
}

bool InsetOrderOptimizer::addToLayer(const RetractBeforeOuterWall retract_before_outer_wall, const OverrideAreas& override_areas)
{
    if (path_optimizer_ == nullptr)
    {
        optimize();
    }

    const auto alternate_walls = settings_.get<bool>("material_alternate_walls");
    constexpr Ratio flow = 1.0_r;
    bool added_something = false;

    ForceRetract force_retract = ForceRetract::Automatic;
    switch (retract_before_outer_wall)
    {
    case RetractBeforeOuterWall::Automatic:
        force_retract = ForceRetract::Automatic;
        break;
    case RetractBeforeOuterWall::Retracted:
        force_retract = ForceRetract::Retracted;
        break;
    case RetractBeforeOuterWall::NotRetracted:
    case RetractBeforeOuterWall::NotRetractedFromInfill:
        force_retract = ForceRetract::NotRetracted;
        break;
    }

    for (const PathOrdering<const ExtrusionLine*>& path : path_optimizer_->paths_)
    {
        if (path.vertices_->empty())
        {
            continue;
        }

        const bool is_outer_wall = path.vertices_->inset_idx_ == 0; // or thin wall 'gap filler'
        const bool is_gap_filler = path.vertices_->is_odd_;
        const GCodePathConfig& default_config = is_outer_wall ? inset_0_default_config_ : inset_X_default_config_;
        const GCodePathConfig& roofing_config = is_outer_wall ? inset_0_roofing_config_ : inset_X_roofing_config_;
        const GCodePathConfig& flooring_config = is_outer_wall ? inset_0_flooring_config_ : inset_X_flooring_config_;
        const GCodePathConfig& bridge_config = is_outer_wall ? inset_0_bridge_config_ : inset_X_bridge_config_;
        const coord_t wipe_dist = is_outer_wall && ! is_gap_filler ? wall_0_wipe_dist_ : wall_x_wipe_dist_;
        const ForceRetract retract_before = is_outer_wall ? force_retract : ForceRetract::Automatic;
        const bool scarf_seam = scarf_seam_ && is_outer_wall;
        const bool smooth_speed = smooth_speed_ && is_outer_wall;

        const bool revert_inset = alternate_walls && (path.vertices_->inset_idx_ % 2 != 0);
        const bool revert_layer = alternate_walls && (layer_nr_ % 2 != 0);
        const bool backwards = path.backwards_ != (revert_inset != revert_layer);
        const size_t start_index = (backwards != path.backwards_) ? path.vertices_->size() - (path.start_vertex_ + 1) : path.start_vertex_;
        const bool linked_path = ! path.is_closed_;

        gcode_layer_.setIsInside(true); // Going to print walls, which are always inside.
        gcode_layer_.addWall(
            *path.vertices_,
            start_index,
            settings_,
            default_config,
            roofing_config,
            flooring_config,
            bridge_config,
            wipe_dist,
            flow,
            retract_before,
            path.is_closed_,
            backwards,
            linked_path,
            scarf_seam,
            smooth_speed,
            override_areas);
        added_something = true;

        if (retract_before_outer_wall == RetractBeforeOuterWall::NotRetractedFromInfill)
        {
            // Only the first should be forced, the next ones use auto
            force_retract = ForceRetract::Automatic;
        }
    }

    return added_something;
}

std::optional<size_t> InsetOrderOptimizer::insertSeamPoint(ExtrusionLine& closed_line)
{
    assert(closed_line.is_closed_);
    assert(closed_line.size() >= 3);

    Point2LL request_point;
    switch (z_seam_config_.type_)
    {
    case EZSeamType::UserSpecified:
        request_point = z_seam_config_.pos_;
        break;
    case EZSeamType::Shortest:
        request_point = gcode_layer_.getLastPlannedPositionOrStartingPosition();
        break;
    default:
        return std::nullopt;
    }

    // Find the 'closest' point on the polygon to the request_point.
    Point2LL closest_point;
    size_t closest_junction_idx = 0;
    coord_t closest_distance_sqd = std::numeric_limits<coord_t>::max();
    bool should_recalculate_closest = false;
    if (z_seam_config_.type_ == EZSeamType::UserSpecified)
    {
        // For user-defined seams you usually don't _actually_ want the _closest_ point, per-se,
        // since you want the seam-line to be continuous in 3D space.
        // To that end, take the center of the 3D model (not of the current polygon, as that would give the same problems)
        // and project the point along the ray from the center to the request_point.

        const Point2LL ray_origin = model_center_point_;
        request_point = ray_origin + (request_point - ray_origin) * 10;

        for (const auto& [i, junction] : closed_line.junctions_ | ranges::views::enumerate)
        {
            // NOTE: Maybe rewrite this once we can use C++23 ranges::views::adjacent
            const auto& next_junction = closed_line.junctions_[(i + 1) % closed_line.junctions_.size()];

            float t, u;
            if (linear_alg_2d::segmentSegmentIntersection(ray_origin, request_point, junction.p_, next_junction.p_, t, u))
            {
                const Point2LL intersection = ray_origin + (request_point - ray_origin) * t;
                const coord_t distance_sqd = types::geometry::vSize2(request_point - intersection);
                if (distance_sqd < closest_distance_sqd)
                {
                    closest_point = intersection;
                    closest_distance_sqd = distance_sqd;
                    closest_junction_idx = i;
                }
            }
        }
    }
    if (closest_distance_sqd >= std::numeric_limits<coord_t>::max())
    {
        // If it the method isn't 'user-defined', or the attempt to do user-defined above failed
        // (since we don't take the center of the polygon, but of the model, there's a chance there's no intersection),
        // then just find the closest point on the polygon.

        for (const auto& [i, junction] : closed_line.junctions_ | ranges::views::enumerate)
        {
            const auto& next_junction = closed_line.junctions_[(i + 1) % closed_line.junctions_.size()];
            const coord_t distance_sqd = linear_alg_2d::getDist2FromLineSegment(junction.p_, request_point, next_junction.p_);
            if (distance_sqd < closest_distance_sqd)
            {
                closest_distance_sqd = distance_sqd;
                closest_junction_idx = i;
            }
        }
        should_recalculate_closest = true;
    }

    const auto& start_pt = closed_line.junctions_[closest_junction_idx];
    const auto& end_pt = closed_line.junctions_[(closest_junction_idx + 1) % closed_line.junctions_.size()];
    if (should_recalculate_closest)
    {
        // In the second case (see above) the closest point hasn't actually been calculated yet,
        // since in that case we'de need the start and end points. So do that here.
        closest_point = linear_alg_2d::getClosestOnLineSegment(request_point, start_pt.p_, end_pt.p_);
    }
    constexpr coord_t smallest_dist_sqd = 25;
    if (types::geometry::vSize2(closest_point - start_pt.p_) <= smallest_dist_sqd)
    {
        // If the closest point is very close to the start point, just use it instead.
        return closest_junction_idx;
    }
    if (types::geometry::vSize2(closest_point - end_pt.p_) <= smallest_dist_sqd)
    {
        // If the closest point is very close to the end point, just use it instead.
        return (closest_junction_idx + 1) % closed_line.junctions_.size();
    }

    // NOTE: This could also be done on a single axis (skipping the implied sqrt), but figuring out which one and then using the right values became a bit messy/verbose.
    const coord_t total_dist = types::geometry::vSize(end_pt.p_ - start_pt.p_);
    const coord_t start_dist = types::geometry::vSize(closest_point - start_pt.p_);
    const coord_t end_dist = types::geometry::vSize(closest_point - end_pt.p_);
    const coord_t w = ((end_pt.w_ * end_dist) / total_dist) + ((start_pt.w_ * start_dist) / total_dist);

    closed_line.junctions_.insert(closed_line.junctions_.begin() + closest_junction_idx + 1, ExtrusionJunction(closest_point, w, start_pt.perimeter_index_));
    return closest_junction_idx + 1;
}

InsetOrderOptimizer::value_type InsetOrderOptimizer::getRegionOrder(const std::vector<ExtrusionLine>& extrusion_lines, const bool outer_to_inner)
{
    const size_t line_count = extrusion_lines.size();
    if (line_count == 0)
    {
        // Early out
        return {};
    }

    struct LineInfo
    {
        size_t index;
        AABB aabb;
        coord_t area;
    };

    std::vector<LineInfo> sorted_lines;
    sorted_lines.reserve(line_count);
    for (size_t i = 0; i < line_count; ++i)
    {
        AABB aabb;
        for (const ExtrusionJunction& junction : extrusion_lines[i].junctions_)
        {
            aabb.include(junction.p_);
        }
        sorted_lines.push_back({ i, aabb, aabb.area() });
    }

    ranges::stable_sort(
        sorted_lines,
        [](const LineInfo& lhs, const LineInfo& rhs)
        {
            return lhs.area < rhs.area;
        });

    // Undirected containment forest indexed by position in extrusion_lines.
    // Every non-root polygon is matched to at most one smallest enclosing polygon, so each component is a tree.
    std::vector<std::vector<size_t>> adj(line_count);
    std::vector<std::pair<size_t, Point2LL>> invariant_outer_parents;
    invariant_outer_parents.reserve(line_count);

    for (const LineInfo& info : sorted_lines)
    {
        const ExtrusionLine& extrusion_line = extrusion_lines[info.index];
        if (extrusion_line.junctions_.empty())
        {
            continue;
        }
        const Point2LL first_point = extrusion_line.junctions_[0].p_;

        if (! extrusion_line.is_closed_)
        {
            invariant_outer_parents.emplace_back(info.index, first_point);
            continue;
        }

        // Lazily materialize the polygon only if at least one invariant parent falls inside its AABB.
        std::optional<Polygon> hole_polygon;
        size_t write_idx = 0;
        for (size_t read_idx = 0; read_idx < invariant_outer_parents.size(); ++read_idx)
        {
            const auto& [parent_idx, parent_point] = invariant_outer_parents[read_idx];
            if (info.aabb.contains(parent_point))
            {
                if (! hole_polygon.has_value())
                {
                    hole_polygon.emplace(extrusion_line.toPolygon());
                }
                if (ClipperLib::PointInPolygon(parent_point, hole_polygon->getPoints()) == 1)
                {
                    // The root polygon is inside this polygon, so it is no longer a root in the containment forest.
                    adj[info.index].push_back(parent_idx);
                    adj[parent_idx].push_back(info.index);
                    continue;
                }
            }
            invariant_outer_parents[write_idx++] = invariant_outer_parents[read_idx];
        }
        invariant_outer_parents.resize(write_idx);

        // The current extrusion line is now an invariant parent.
        invariant_outer_parents.emplace_back(info.index, first_point);
    }

    // Multi-source BFS from all outer walls in their exact order in extrusion_lines.
    // Because the containment graph is a forest, BFS distance equals unique-path DFS depth and FIFO level order
    // breaks equal-distance ties in favor of the earliest outer wall in extrusion_lines.
    constexpr size_t unvisited = std::numeric_limits<size_t>::max();
    std::vector<size_t> parent_in_tree(line_count, unvisited);
    std::vector<uint8_t> visited(line_count, 0);
    std::queue<size_t> bfs_queue;

    for (size_t i = 0; i < line_count; ++i)
    {
        if (extrusion_lines[i].is_outer_wall())
        {
            visited[i] = 1;
            bfs_queue.push(i);
        }
    }

    while (! bfs_queue.empty())
    {
        const size_t current = bfs_queue.front();
        bfs_queue.pop();
        for (const size_t neighbour : adj[current])
        {
            if (! visited[neighbour])
            {
                visited[neighbour] = 1;
                parent_in_tree[neighbour] = current;
                bfs_queue.push(neighbour);
            }
        }
    }

    std::unordered_multimap<const ExtrusionLine*, const ExtrusionLine*> order;
    order.reserve(line_count);
    for (size_t i = 0; i < line_count; ++i)
    {
        if (parent_in_tree[i] == unvisited)
        {
            continue;
        }
        const ExtrusionLine* parent_line = &extrusion_lines[parent_in_tree[i]];
        const ExtrusionLine* current_line = &extrusion_lines[i];
        if (outer_to_inner)
        {
            order.emplace(parent_line, current_line);
        }
        else
        {
            order.emplace(current_line, parent_line);
        }
    }

    return order;
}

std::optional<Point2LL> InsetOrderOptimizer::getStartPosition() const
{
    if (path_optimizer_ == nullptr || path_optimizer_->paths_.empty())
    {
        return std::nullopt;
    }

    PathOrdering<const ExtrusionLine*>& first_path = path_optimizer_->paths_.front();

    const auto& vert_data = first_path.getVertexData();
    return vert_data.at(first_path.start_vertex_);
}

InsetOrderOptimizer::value_type InsetOrderOptimizer::getInsetOrder(const auto& input, const bool outer_to_inner)
{
    value_type order;

    std::vector<std::vector<const ExtrusionLine*>> walls_by_inset;
    std::vector<std::vector<const ExtrusionLine*>> fillers_by_inset;

    for (const auto& line : input)
    {
        if (line.is_odd_)
        {
            if (line.inset_idx_ >= fillers_by_inset.size())
            {
                fillers_by_inset.resize(line.inset_idx_ + 1);
            }
            fillers_by_inset[line.inset_idx_].emplace_back(&line);
        }
        else
        {
            if (line.inset_idx_ >= walls_by_inset.size())
            {
                walls_by_inset.resize(line.inset_idx_ + 1);
            }
            walls_by_inset[line.inset_idx_].emplace_back(&line);
        }
    }
    for (size_t inset_idx = 0; inset_idx + 1 < walls_by_inset.size(); inset_idx++)
    {
        for (const ExtrusionLine* line : walls_by_inset[inset_idx])
        {
            for (const ExtrusionLine* inner_line : walls_by_inset[inset_idx + 1])
            {
                const ExtrusionLine* before = inner_line;
                const ExtrusionLine* after = line;
                if (outer_to_inner)
                {
                    std::swap(before, after);
                }
                order.emplace(before, after);
            }
        }
    }
    for (size_t inset_idx = 1; inset_idx < fillers_by_inset.size(); inset_idx++)
    {
        for (const ExtrusionLine* line : fillers_by_inset[inset_idx])
        {
            if (inset_idx - 1 >= walls_by_inset.size())
                continue;
            for (const ExtrusionLine* enclosing_wall : walls_by_inset[inset_idx - 1])
            {
                order.emplace(enclosing_wall, line);
            }
        }
    }

    return order;
}

constexpr bool InsetOrderOptimizer::shouldReversePath(const bool use_one_extruder, const bool current_extruder_is_wall_x, const bool outer_to_inner)
{
    if (use_one_extruder && current_extruder_is_wall_x)
    {
        return ! outer_to_inner;
    }
    return current_extruder_is_wall_x;
}

std::vector<ExtrusionLine> InsetOrderOptimizer::getWallsToBeAdded(const bool reverse, const bool use_one_extruder)
{
    if (paths_.empty())
    {
        return {};
    }
    rg::any_view<VariableWidthLines> view;
    if (reverse)
    {
        if (use_one_extruder)
        {
            view = paths_ | rv::reverse;
        }
        else
        {
            view = paths_ | rv::reverse | rv::drop_last(1);
        }
    }
    else
    {
        if (use_one_extruder)
        {
            view = paths_ | rv::all;
        }
        else
        {
            view = paths_ | rv::take_exactly(1);
        }
    }
    return view | rv::join | rv::remove_if(rg::empty) | rg::to_vector;
}

} // namespace curaengine
