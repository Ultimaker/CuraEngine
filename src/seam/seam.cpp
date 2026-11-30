// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "seam/seam.h"

#include <cmath>
#include <memory>
#include <optional>
#include <span>
#include <unordered_set>
#include <vector>

#include <range/v3/algorithm/find.hpp>
#include <range/v3/algorithm/sort.hpp>
#include <range/v3/algorithm/unique.hpp>
#include <range/v3/view/enumerate.hpp>
#include <spdlog/spdlog.h>

#include "ExtruderTrain.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayer.h"
#include "SliceMeshStorage.h"
#include "seam/CornerSeamCandidatesGenerator.h"
#include "seam/JunctionsSeamCandidatesGenerator.h"
#include "seam/RandomSeamCandidatesGenerator.h"
#include "seam/SeamCandidate.h"
#include "seam/SeamCandidatesGenerator.h"
#include "seam/UserSpecifiedSeamCandidatesGenerator.h"
#include "types/AngleDegrees.h"
#include "types/EZSeamCornerPrefType.h"
#include "types/EZSeamType.h"
#include "types/InsetDirection.h"
#include "types/geometry/PointsSet.h"
#include "types/scoring/BestElementFinder.h"
#include "types/scoring/DistanceScoringCriterion.h"
#include "types/scoring/ExclusionAreaFilteringPass.h"
#include "types/scoring/TextureFilteringPass.h"
#include "types/scoring/WeighedScoringCriteriaPass.h"
#include "utils/linear_alg_2d.h"
#include "utils/math.h"


namespace curaengine::seam
{
using namespace types;
using namespace types::geometry;
using namespace types::scoring;
using namespace utils;

/*! The settings of the seams of a mesh, which are read once and used by all the steps of their calculation */
struct SeamSettings
{
    EZSeamType seam_type;
    EZSeamCornerPrefType corner_pref;
    double z_seam_alignment_weight; // The importance of the vertical alignment of the seams, between 0 and 1
    Point2LL target_pos; // The position the seams have to be close to, when it is specified by the user
    coord_t wall_line_width_0;
    bool z_seam_on_vertex;
    AngleDegrees seam_overhang_angle;
    coord_t layer_height;
    InsetDirection initial_layer_inset_direction; // The order of the walls of the first layer
    InsetDirection inset_direction; // The order of the walls of the other layers
    coord_t max_inner_wall_seam_distance; // The maximum distance between the seam of an inner wall and the closest seam of an outer wall
    Shape machine_borders; // The borders of the machine, only used to find the overhanging areas, and empty if there is no need to avoid them
    Point2LL models_center;
    coord_t max_alignment_distance{ 1600 }; // Used both to link the candidates of consecutive layers and to project the seams from a layer to the next one
};

/*! The finders that filter the candidates of the parts of a mesh, by layer and then by part, in the same order as the layers and parts of the mesh */
using PartsCandidatesFinders = std::vector<std::vector<BestElementFinder<SeamCandidate>>>;

struct SeamCandidateNode;

/*! A link from a seam candidate to a candidate of the layer above that it could be vertically aligned with */
struct SeamCandidateNodeChild
{
    const SeamCandidateNode* node; // The candidate above, owned by the graph
    double weight; // 1 if the candidates are perfectly aligned, down to 0 when they are as far as the maximum distance allowed for the link
};

/*! A seam candidate of a layer, with the candidates of the layer above that it could be vertically aligned with */
struct SeamCandidateNode
{
    const SeamCandidate* candidate; // Not owned, it points to the input candidates, which have to remain alive and unchanged
    std::vector<SeamCandidateNodeChild> links_above;
    size_t id; // Unique index of the node in the graph, in layer order
    bool is_root; // True if no candidate of the layer below is linked to this one, which means that a string can start here
};

/*!
 * The nodes of all the seam candidates, by layer. The nodes link to each other by their addresses, so the graph owns them and must not be copied
 */
struct SeamCandidatesGraph
{
    std::vector<std::vector<SeamCandidateNode>> nodes_per_layer;
    size_t nodes_count{ 0 };
};

/*! A vertical string of seam candidates, from a root node up to a node that has no candidate above */
struct SeamCandidatesString
{
    const SeamCandidateNode* root_node; // Owned by the graph, which has to remain alive
    std::vector<size_t> child_choices; // When reaching nodes that have multiple children, this is the index of the child this path moves to
    double total_score{ 0.0 }; // Score of the string, which depends on the alignment weight. See findBestStringFromCandidatesGraph()
};

/*!
 * Adds the fallback passes, which pick the back-most candidate, then the right-most one if there are still multiple candidates that are aligned on Y (e.g. cube). They are
 * used to differentiate candidates that have very similar scores (e.g. corner on a cylinder), and also to choose a position when nothing else tells which one is the best
 * @param elements The elements that are going to be evaluated, only used to find the extents of their positions
 */
static void appendFallbackPasses(BestElementFinder<SeamCandidate>& best_candidate_finder, const std::span<const SeamCandidate> candidates)
{
    Point2LL max_position(std::numeric_limits<coord_t>::lowest(), std::numeric_limits<coord_t>::lowest());
    for (const SeamCandidate& candidate : candidates)
    {
        const Point2LL& position = candidate.position;
        max_position.X = std::max(max_position.X, position.X);
        max_position.Y = std::max(max_position.Y, position.Y);
    }

    { // First fallback strategy is to take points on the back-most position
        const auto fallback_criterion = DistanceScoringCriterion<SeamCandidate>::makeUnbounded(max_position, DistanceScoringCriterion<SeamCandidate>::DistanceType::YOnly);
        constexpr double outsider_delta_threshold = 0.01;
        best_candidate_finder.appendSingleCriterionPass(fallback_criterion, outsider_delta_threshold);
    }

    { // Second fallback strategy, in case we still have multiple points that are aligned on Y (e.g. cube), take the right-most point
        const auto fallback_criterion = DistanceScoringCriterion<SeamCandidate>::makeUnbounded(max_position, DistanceScoringCriterion<SeamCandidate>::DistanceType::XOnly);
        best_candidate_finder.appendSingleCriterionPass(fallback_criterion);
    }
}

/*!
 * Makes the areas of a part where the seam should not be placed because they are overhanging. It is empty if the machine borders are not known or if the part has no
 * supported region
 */
static Shape makeSeamOverhangExclusionAreas(const SliceLayerPart& part, const Shape& machine_borders, const coord_t layer_height, const AngleDegrees& seam_overhang_angle)
{
    if (machine_borders.empty())
    {
        return Shape();
    }

    const Shape seam_supported_region = part.getSupportedRegion(layer_height, seam_overhang_angle);
    if (seam_supported_region.empty())
    {
        return Shape();
    }

    return machine_borders.difference(seam_supported_region);
}

/*!
 * Makes, for each part of the mesh, the finder that keeps only the acceptable seam candidates, which are the ones that are not in an area that is avoided by the texture, nor
 * in an overhanging area, unless all the candidates are. They are calculated only once, so that the data they depend on is not calculated again for each extrusion line
 * @param mesh The mesh to make the finders for. The finders do not depend on it once they are made
 * @param settings The seam settings
 */
static PartsCandidatesFinders makePartsCandidatesFinders(const SliceMeshStorage::Ptr& mesh, const SeamSettings& settings)
{
    PartsCandidatesFinders finders;
    finders.reserve(mesh->layers.size());

    for (const SliceLayer& layer : mesh->layers)
    {
        std::vector<BestElementFinder<SeamCandidate>>& layer_finders = finders.emplace_back();
        layer_finders.reserve(layer.parts.size());

        for (const SliceLayerPart& part : layer.parts)
        {
            BestElementFinder<SeamCandidate>& part_finder = layer_finders.emplace_back();

            if (layer.texture_data_provider_)
            {
                part_finder.appendCriteriaPass(std::make_shared<TextureFilteringPass<SeamCandidate>>(layer.texture_data_provider_, "seam"));
            }

            Shape part_overhang_exclusion_area = makeSeamOverhangExclusionAreas(part, settings.machine_borders, settings.layer_height, settings.seam_overhang_angle);
            if (! part_overhang_exclusion_area.empty())
            {
                part_finder.appendCriteriaPass(std::make_shared<ExclusionAreaFilteringPass<SeamCandidate>>(std::move(part_overhang_exclusion_area)));
            }
        }
    }

    return finders;
}

/*!
 * Makes the generator of the seam candidates that corresponds to the seam type
 * @param settings The seam settings
 * @return The generator, or nullptr if the seam type is not supposed to generate candidates
 */
static std::unique_ptr<SeamCandidatesGenerator> makeSeamCandidatesGenerator(const SeamSettings& settings)
{
    switch (settings.seam_type)
    {
    case EZSeamType::Random:
        return std::make_unique<RandomSeamCandidatesGenerator>();
    case EZSeamType::SharpestCorner:
        return std::make_unique<CornerSeamCandidatesGenerator>(settings.wall_line_width_0, settings.corner_pref);
    case EZSeamType::UserSpecified:
        return std::make_unique<UserSpecifiedSeamCandidatesGenerator>(settings.z_seam_on_vertex, settings.models_center, settings.target_pos);
    case EZSeamType::Shortest:
    case EZSeamType::SkirtBrim:
    case EZSeamType::Plugin:
        break;
    }

    spdlog::warn("Unexpected seam type {}", static_cast<int>(settings.seam_type));
    return nullptr;
}

/*!
 * Makes the good-enough seam candidates of the outer walls of each layer of the mesh
 * @param mesh The mesh to make the candidates for. The candidates point to its extrusion lines, which have to remain alive and in place
 * @param settings The seam settings
 * @param parts_candidates_finders The finders of the parts of the mesh, that filter the acceptable candidates
 * @return The seam candidates, by layer
 */
static std::vector<std::vector<SeamCandidate>>
    makeSeamCandidatesAcrossLayers(const SliceMeshStorage::Ptr& mesh, const SeamSettings& settings, const PartsCandidatesFinders& parts_candidates_finders)
{
    std::vector<std::vector<SeamCandidate>> seam_candidates(mesh->layers.size()); // Good-enough seam candidates, per layer

    const std::unique_ptr<SeamCandidatesGenerator> candidates_generator = makeSeamCandidatesGenerator(settings);
    if (candidates_generator == nullptr)
    {
        return seam_candidates;
    }

    for (auto [layer_index, layer] : mesh->layers | ranges::views::enumerate)
    {
        std::vector<SeamCandidate>& layer_seam_candidates = seam_candidates[layer_index];

        for (auto [part_index, part] : layer.parts | ranges::views::enumerate)
        {
            const BestElementFinder<SeamCandidate>& part_candidates_finder = parts_candidates_finders[layer_index][part_index];

            for (VariableWidthLines& extrusion_lines : part.wall_toolpaths)
            {
                for (ExtrusionLine& extrusion_line : extrusion_lines)
                {
                    if (! extrusion_line.is_outer_wall() || ! extrusion_line.isRotatable())
                    {
                        continue;
                    }

                    std::vector<SeamCandidate> line_seam_candidates = candidates_generator->makeCandidates(extrusion_line, part_candidates_finder);

                    layer_seam_candidates.insert(
                        layer_seam_candidates.end(),
                        std::make_move_iterator(line_seam_candidates.begin()),
                        std::make_move_iterator(line_seam_candidates.end()));
                }
            }
        }
    }

    return seam_candidates;
}

/*!
 * Links the seam candidates of each layer to the nearby seam candidates of the layer just above, which builds all the possible "strings" of vertically aligned candidates.
 * A node may be linked to several candidates above, and a candidate of the layer above may be linked by several nodes below, so this is a graph where all
 * the paths that go upward from a node are the potential strings.
 * @param seam_candidates_per_layer The seam candidates of each layer, in layer order. They have to remain alive and unchanged as long as the returned graph is used
 * @param max_distance The maximum horizontal distance between two candidates of consecutive layers to be linked. The weight of a link decreases linearly with the distance, from 1
 * for candidates that are perfectly aligned to 0 for candidates that are at this distance
 * @return The graph, whose root nodes are the candidates that no candidate of the layer below is linked to (all the candidates of the first layer, and the ones that start a new
 * string higher)
 */
static SeamCandidatesGraph makeSeamCandidatesGraph(const std::vector<std::vector<SeamCandidate>>& seam_candidates_per_layer, const coord_t max_distance)
{
    const coord_t max_distance_squared = max_distance * max_distance;

    SeamCandidatesGraph graph;
    graph.nodes_per_layer.reserve(seam_candidates_per_layer.size());

    for (const std::vector<SeamCandidate>& layer_seam_candidates : seam_candidates_per_layer)
    {
        std::vector<SeamCandidateNode>& layer_nodes = graph.nodes_per_layer.emplace_back();
        layer_nodes.reserve(layer_seam_candidates.size());

        for (const SeamCandidate& candidate : layer_seam_candidates)
        {
            layer_nodes.push_back(SeamCandidateNode{ .candidate = &candidate, .links_above = {}, .id = graph.nodes_count++, .is_root = true });
        }
    }

    // There is a small number of candidates per layer, so a direct comparison of each candidate with those of the next layer is good enough
    for (size_t layer_index = 0; layer_index + 1 < graph.nodes_per_layer.size(); ++layer_index)
    {
        std::vector<SeamCandidateNode>& layer_above_nodes = graph.nodes_per_layer[layer_index + 1];

        for (SeamCandidateNode& node : graph.nodes_per_layer[layer_index])
        {
            for (SeamCandidateNode& node_above : layer_above_nodes)
            {
                const coord_t distance_squared = vSize2(node_above.candidate->position - node.candidate->position);
                if (distance_squared <= max_distance_squared)
                {
                    const double distance = std::sqrt(static_cast<double>(distance_squared));
                    const double weight = max_distance > 0 ? 1.0 - distance / static_cast<double>(max_distance) : 1.0;
                    node.links_above.push_back(SeamCandidateNodeChild{ .node = &node_above, .weight = weight });
                    node_above.is_root = false;
                }
            }
        }
    }

    return graph;
}

/*!
 * Finds the best vertical string of candidates, which is the path that goes from one of the root nodes up to a node that has no candidate above, and that has the highest total
 * score. With S the sum of the absolute scores of the candidates of the string, and N the number of candidates, the total score of a string is S / N^(1 - alignment weight). When
 * the alignment weight is 1, this is the sum, which favors long strings. When it is 0, this is the average of the scores, so the length doesn't matter. The alignment weight also
 * tells how much the links count: the score of a candidate is multiplied by the weight of the link that goes to it from the candidate below (so that well aligned candidates count
 * more), but this influence fades to nothing when the alignment weight goes to 0. The score of the root candidate always counts fully. The graph can contain a huge number of
 * paths, so they are not listed. Instead, since the strings go up one layer at a time, the length of a string is determined by its first and last layers. So the best path from
 * each node to each of the layers it can end at is calculated once from the top to the bottom, and reused by all the paths that join this node.
 * @param graph The candidates graph, which has to remain alive as long as the returned string is used
 * @param z_seam_alignment_weight The importance of the alignment, between 0 and 1
 * @return The best string, or nullopt if there is no candidate. If several strings have the same score, the first found is returned
 */
static std::optional<SeamCandidatesString> findBestStringFromCandidatesGraph(const SeamCandidatesGraph& graph, const double z_seam_alignment_weight)
{
    // The best path from a node to the top, for a given layer where the path ends. All the paths go up one layer at a time, so the end layer also gives the length of the path
    struct BestPath
    {
        size_t end_layer; // The layer of the last candidate of the path
        double score_above; // Weighted sum of the absolute scores of the candidates of the best path to this end layer, this node excluded
        size_t child_index; // The index, in the candidates above, of the child that this best path goes through
    };

    // By node id
    std::vector<std::vector<BestPath>> best_paths(graph.nodes_count);

    // The candidates above a node are always in the next layer, so by starting from the top layer, the best path of all the candidates above a node is already known when it is
    // evaluated
    for (size_t layer_index = graph.nodes_per_layer.size(); layer_index-- > 0;)
    {
        for (const SeamCandidateNode& node_ref : graph.nodes_per_layer[layer_index])
        {
            const SeamCandidateNode* node = &node_ref;
            std::vector<BestPath> node_best_paths;

            if (node->links_above.empty())
            {
                node_best_paths.push_back(BestPath{ .end_layer = layer_index, .score_above = 0.0, .child_index = 0 });
            }

            for (const auto& [child_index, link] : node->links_above | ranges::views::enumerate)
            {
                // The influence of the link fades when we don't care about the alignment
                const double link_weight = 1.0 - z_seam_alignment_weight * (1.0 - link.weight);
                const double child_score = link_weight * std::abs(link.node->candidate->score);

                for (const BestPath& child_best_path : best_paths[link.node->id])
                {
                    const double score_through_child = child_score + child_best_path.score_above;

                    // There are few possible end layers per node, so a linear search is fine
                    auto same_end = ranges::find(node_best_paths, child_best_path.end_layer, &BestPath::end_layer);
                    if (same_end == node_best_paths.end())
                    {
                        node_best_paths.push_back(BestPath{ .end_layer = child_best_path.end_layer, .score_above = score_through_child, .child_index = child_index });
                    }
                    else if (score_through_child > same_end->score_above)
                    {
                        *same_end = BestPath{ .end_layer = child_best_path.end_layer, .score_above = score_through_child, .child_index = child_index };
                    }
                }
            }

            best_paths[node->id] = std::move(node_best_paths);
        }
    }

    // Select the best root and the best end layer for it. The root has no link that goes to it, so its own score is not weighted
    const SeamCandidateNode* best_root_node = nullptr;
    size_t best_end_layer = 0;
    double best_total_score = 0.0;

    for (const auto& [root_layer, layer_nodes] : graph.nodes_per_layer | ranges::views::enumerate)
    {
        for (const SeamCandidateNode& root_node : layer_nodes)
        {
            if (! root_node.is_root)
            {
                continue;
            }

            for (const BestPath& best_path : best_paths[root_node.id])
            {
                const double candidates_count = static_cast<double>(best_path.end_layer - root_layer + 1);
                const double total_score = (std::abs(root_node.candidate->score) + best_path.score_above) / std::pow(candidates_count, 1.0 - z_seam_alignment_weight);

                if (! best_root_node || total_score > best_total_score)
                {
                    best_root_node = &root_node;
                    best_end_layer = best_path.end_layer;
                    best_total_score = total_score;
                }
            }
        }
    }

    if (! best_root_node)
    {
        return std::nullopt;
    }

    // Build the string by following the best children from the root, towards the best end layer
    SeamCandidatesString best_string{ .root_node = best_root_node, .child_choices = {}, .total_score = best_total_score };

    for (const SeamCandidateNode* node = best_root_node; ! node->links_above.empty();)
    {
        const std::vector<BestPath>& node_best_paths = best_paths[node->id];
        const size_t child_index = ranges::find(node_best_paths, best_end_layer, &BestPath::end_layer)->child_index;

        // The path only stores the choices that are made at the nodes that have multiple children
        if (node->links_above.size() > 1)
        {
            best_string.child_choices.push_back(child_index);
        }

        node = node->links_above[child_index].node;
    }

    return best_string;
}

/*!
 * Lists the candidates of a string, from the bottom to the top
 * @param string The string, as built by findBestStringFromCandidatesGraph()
 * @return The candidates of the string, in the order they are met when going upward
 */
static std::vector<const SeamCandidate*> getCandidatesOfString(const SeamCandidatesString& string)
{
    std::vector<const SeamCandidate*> candidates;

    size_t path_index = 0;
    for (const SeamCandidateNode* node = string.root_node; node != nullptr;)
    {
        candidates.push_back(node->candidate);

        if (node->links_above.empty())
        {
            break;
        }

        // The path only stores the choices that were made at the nodes that have multiple children
        const size_t child_index = node->links_above.size() > 1 ? string.child_choices[path_index++] : 0;
        node = node->links_above[child_index].node;
    }

    return candidates;
}

/*!
 * Inserts a junction at the position of the given candidate if it is not on an existing junction, and makes the extrusion line of the candidate start there if requested
 * @param candidate The candidate to be applied
 * @param set_as_start If true, the extrusion line is rotated to start at the position of the candidate, and is flagged as having its start position set. Otherwise the line is
 * left unchanged, except for the new junction
 */
static void applySeamCandidate(const SeamCandidate& candidate, const bool set_as_start = true)
{
    ExtrusionLine& extrusion_line = *candidate.extrusion_line;

    size_t start_index = candidate.segment_index;
    if (! candidate.on_vertex)
    {
        start_index = extrusion_line.insertJunction(candidate.segment_index, candidate.position);
    }

    if (set_as_start)
    {
        extrusion_line.setStartJunction(start_index);
        extrusion_line.has_start_position_set_ = true;
    }
}

/*!
 * Gets the number of different junctions of a closed extrusion line. Closed lines are explicitly closed, so the last junction is the same as the first one
 */
static size_t getUniqueJunctionsCount(const ExtrusionLine& extrusion_line)
{
    return extrusion_line.size() > 1 && extrusion_line.front().p_ == extrusion_line.back().p_ ? extrusion_line.size() - 1 : extrusion_line.size();
}

/*!
 * Gets the seam positions of the outer walls of a layer, which are the start positions of the closed outer walls that have a seam
 */
static std::vector<Point2LL> collectOuterWallSeams(const SliceLayer& layer)
{
    std::vector<Point2LL> seams;
    for (const SliceLayerPart& part : layer.parts)
    {
        for (const VariableWidthLines& extrusion_lines : part.wall_toolpaths)
        {
            for (const ExtrusionLine& extrusion_line : extrusion_lines)
            {
                if (extrusion_line.is_outer_wall() && extrusion_line.is_closed_ && extrusion_line.has_start_position_set_ && ! extrusion_line.empty())
                {
                    seams.push_back(extrusion_line.front().p_);
                }
            }
        }
    }

    return seams;
}

/*!
 * Makes the candidates that are between two junctions of the line: for each group of seams, the closest position of the line to any seam of the group, if there is one that is
 * close enough and that is not already on a junction
 * @param seams_groups The groups of seam positions. Using a single group with all the seams gives the closest position to any seam, using one group per seam gives the closest
 * position to each seam
 * @param max_distance_squared The maximum squared distance between a seam and the candidate
 */
static std::vector<SeamCandidate>
    makeCandidatesBetweenJunctions(ExtrusionLine& extrusion_line, const std::span<const std::vector<Point2LL>> seams_groups, const coord_t max_distance_squared)
{
    std::vector<SeamCandidate> candidates;

    for (const std::vector<Point2LL>& seams_group : seams_groups)
    {
        const std::optional<SeamCandidate> candidate = JunctionsSeamCandidatesGenerator::makeInterJunctionsCandidate(
            extrusion_line,
            [&seams_group,
             max_distance_squared](const Point2LL& segment_start, const Point2LL& segment_end) -> std::optional<JunctionsSeamCandidatesGenerator::AddSplitJunctionCandidate>
            {
                // For this segment, keep the seam that is the closest to it, if there is any close enough
                std::optional<JunctionsSeamCandidatesGenerator::AddSplitJunctionCandidate> best_segment_candidate;
                coord_t best_distance_squared = max_distance_squared;
                for (const Point2LL& seam : seams_group)
                {
                    const Point2LL closest_on_segment = linear_alg_2d::getClosestOnLineSegment(seam, segment_start, segment_end);
                    const coord_t distance_squared = vSize2(closest_on_segment - seam);
                    if (distance_squared <= best_distance_squared)
                    {
                        best_segment_candidate = JunctionsSeamCandidatesGenerator::AddSplitJunctionCandidate{ .reference_position = seam, .split_position = closest_on_segment };
                        best_distance_squared = distance_squared;
                    }
                }
                return best_segment_candidate;
            });

        if (candidate.has_value() && ! candidate->on_vertex)
        {
            candidates.push_back(candidate.value());
        }
    }

    return candidates;
}

/*!
 * Makes the pass that keeps only the candidates that are close enough to the seams, and sorts them from the closest to the farthest
 * @param seams The seam positions to be close to
 * @param max_distance The maximum distance between a candidate and its closest seam
 */
static std::shared_ptr<WeighedScoringCriteriaPass<SeamCandidate>> makeCloseToSeamsPass(const std::vector<Point2LL>& seams, const coord_t max_distance)
{
    auto distance_pass = std::make_shared<WeighedScoringCriteriaPass<SeamCandidate>>();
    distance_pass->appendCriterion(DistanceScoringCriterion<SeamCandidate>::makeBounded(seams, max_distance));
    distance_pass->min_score = 0.0; // The score is 0 at the maximum distance and beyond, so only the candidates that are closer are accepted
    return distance_pass;
}

/*!
 * Makes the extrusion line start at the position that is the closest to the seams, if it is close enough. Otherwise the start is not set
 * @param seams The seam positions to be close to
 * @param closest_seam_finder The finder that selects the candidate that is the closest to the seams, and rejects the ones that are too far
 * @param z_seam_on_vertex Whether the start has to be on an existing junction
 * @param max_distance_squared The maximum squared distance between a seam and the start of the line
 */
static void setStartNextToSeams(
    ExtrusionLine& extrusion_line,
    const std::vector<Point2LL>& seams,
    const BestElementFinder<SeamCandidate>& closest_seam_finder,
    const bool z_seam_on_vertex,
    const coord_t max_distance_squared)
{
    std::vector<SeamCandidate> candidates = JunctionsSeamCandidatesGenerator::makeJunctionsCandidates(extrusion_line);

    if (! z_seam_on_vertex)
    {
        const std::vector<SeamCandidate> candidates_between_junctions = makeCandidatesBetweenJunctions(extrusion_line, std::span(&seams, 1), max_distance_squared);
        candidates.insert(candidates.end(), candidates_between_junctions.begin(), candidates_between_junctions.end());
    }

    if (const std::optional<Candidate<SeamCandidate>> best_candidate = closest_seam_finder.findBestElement(candidates))
    {
        applySeamCandidate(*best_candidate->element);
    }
}

/*!
 * Sets the seam of the outer walls of a layer that don't have any, by projecting the seams of another layer onto them. The walls that already have a seam are not changed.
 * @param source_layer The layer that holds the seams to be projected
 * @param target_layer The layer whose outer walls without seam will get one, if a seam of the source layer is close enough
 * @param target_layer_candidates_finders The finders of the parts of the target layer, that filter the acceptable candidates
 * @param settings The seam settings
 */
static void propagateSeamsOnAdjacentLayer(
    const SliceLayer& source_layer,
    SliceLayer& target_layer,
    const std::vector<BestElementFinder<SeamCandidate>>& target_layer_candidates_finders,
    const SeamSettings& settings)
{
    const std::vector<Point2LL> seams = collectOuterWallSeams(source_layer);

    if (seams.empty())
    {
        return;
    }

    const coord_t max_distance_squared = settings.max_alignment_distance * settings.max_alignment_distance;

    const auto close_to_seams_pass = makeCloseToSeamsPass(seams, settings.max_alignment_distance);

    for (auto [part_index, part] : target_layer.parts | ranges::views::enumerate)
    {
        // First keep the acceptable candidates, and then the closest to the seams
        BestElementFinder<SeamCandidate> closest_seam_finder = target_layer_candidates_finders[part_index];
        closest_seam_finder.appendCriteriaPass(close_to_seams_pass);

        for (VariableWidthLines& extrusion_lines : part.wall_toolpaths)
        {
            for (ExtrusionLine& extrusion_line : extrusion_lines)
            {
                if (! extrusion_line.is_outer_wall() || ! extrusion_line.isRotatable() || extrusion_line.has_start_position_set_)
                {
                    continue;
                }

                setStartNextToSeams(extrusion_line, seams, closest_seam_finder, settings.z_seam_on_vertex, max_distance_squared);
            }
        }
    }
}

/*!
 * Gives a seam to the outer walls that don't have any yet, by propagating the existing seams from layer to layer, first from the bottom to the top, and then from the top to
 * the bottom. The walls that cannot be reached because no seam is close enough are left unchanged.
 */
static void propagateSeamsAcrossLayers(SliceMeshStorage::Ptr& mesh, const SeamSettings& settings, const PartsCandidatesFinders& parts_candidates_finders)
{
    std::vector<SliceLayer>& layers = mesh->layers;

    for (size_t source_layer_index = 0; source_layer_index < layers.size() - 1; ++source_layer_index)
    {
        const size_t target_layer_index = source_layer_index + 1;
        propagateSeamsOnAdjacentLayer(layers[source_layer_index], layers[target_layer_index], parts_candidates_finders[target_layer_index], settings);
    }

    for (size_t source_layer_index = layers.size() - 1; source_layer_index > 0; --source_layer_index)
    {
        const size_t target_layer_index = source_layer_index - 1;
        propagateSeamsOnAdjacentLayer(layers[source_layer_index], layers[target_layer_index], parts_candidates_finders[target_layer_index], settings);
    }
}

/*!
 * Sets the seam of the outer walls of a layer that don't have any, on the junction that is the best according to the fallback criteria (back-most, then right-most), while
 * still avoiding the avoided areas of the texture and the overhanging areas if possible
 * @param layer The layer to set the seams on
 * @param layer_candidates_finders The finders of the parts of the layer, that filter the acceptable candidates
 */
static void setFallbackSeamsOnLayer(SliceLayer& layer, const std::vector<BestElementFinder<SeamCandidate>>& layer_candidates_finders)
{
    for (auto [part_index, part] : layer.parts | ranges::views::enumerate)
    {
        for (VariableWidthLines& extrusion_lines : part.wall_toolpaths)
        {
            for (ExtrusionLine& extrusion_line : extrusion_lines)
            {
                if (! extrusion_line.is_outer_wall() || ! extrusion_line.isRotatable() || extrusion_line.has_start_position_set_)
                {
                    continue;
                }

                const size_t junctions_count = getUniqueJunctionsCount(extrusion_line);
                if (junctions_count == 0)
                {
                    continue;
                }

                const std::vector<SeamCandidate> candidates = JunctionsSeamCandidatesGenerator::makeJunctionsCandidates(extrusion_line);

                // Start from the filters of the part, and add the fallback criteria
                BestElementFinder<SeamCandidate> best_candidate_finder = layer_candidates_finders[part_index];
                appendFallbackPasses(best_candidate_finder, candidates);

                if (const std::optional<Candidate<SeamCandidate>> best_candidate = best_candidate_finder.findBestElement(candidates))
                {
                    extrusion_line.setStartJunction(best_candidate->candidate_index);
                    extrusion_line.has_start_position_set_ = true;
                }
            }
        }
    }
}

/*!
 * Gives a seam to all the outer walls that still don't have any, which are the ones that have no candidate to align to and no seam close enough to be projected from.
 * Going from the bottom to the top, the seams of the layer below are projected as usual, and the walls that still have no seam get one from the fallback criteria. This seam is
 * then used as a starting point by the layers above to align with it.
 */
static void fillRemainingSeams(SliceMeshStorage::Ptr& mesh, const SeamSettings& settings, const PartsCandidatesFinders& parts_candidates_finders)
{
    std::vector<SliceLayer>& layers = mesh->layers;

    for (size_t layer_index = 0; layer_index < layers.size(); ++layer_index)
    {
        if (layer_index > 0)
        {
            propagateSeamsOnAdjacentLayer(layers[layer_index - 1], layers[layer_index], parts_candidates_finders[layer_index], settings);
        }

        setFallbackSeamsOnLayer(layers[layer_index], parts_candidates_finders[layer_index]);
    }
}

/*!
 * Inserts a junction in the extrusion line next to each of the seams, without changing the start of the line. The line is then free to start next to the seam it is the closest to
 * @param seams_per_group One group per seam
 * @param max_distance_squared The maximum squared distance between a seam and its new junction
 */
static void insertJunctionsNextToSeams(ExtrusionLine& extrusion_line, const std::vector<std::vector<Point2LL>>& seams_per_group, const coord_t max_distance_squared)
{
    std::vector<SeamCandidate> candidates = makeCandidatesBetweenJunctions(extrusion_line, seams_per_group, max_distance_squared);

    // Inserting a junction shifts the following ones, so go from the last segment to the first one. On a same segment, insert the farthest from its start first, so that the other
    // ones remain in the right order
    ranges::sort(
        candidates,
        [&extrusion_line](const SeamCandidate& candidate1, const SeamCandidate& candidate2)
        {
            if (candidate1.segment_index != candidate2.segment_index)
            {
                return candidate1.segment_index > candidate2.segment_index;
            }

            const Point2LL& segment_start = extrusion_line[candidate1.segment_index].p_;
            return vSize2(candidate1.position - segment_start) > vSize2(candidate2.position - segment_start);
        });

    // Candidates from different seams may be at the same position
    const auto new_end = ranges::unique(
        candidates,
        [](const SeamCandidate& candidate1, const SeamCandidate& candidate2)
        {
            return candidate1.segment_index == candidate2.segment_index && vSize2(candidate1.position - candidate2.position) <= epsilon_squared;
        });
    candidates.erase(new_end, candidates.end());

    for (const SeamCandidate& candidate : candidates)
    {
        constexpr bool do_not_set_as_start = false;
        applySeamCandidate(candidate, do_not_set_as_start);
    }
}

/*!
 * Sets the seam of the inner walls, which only try to be close to a seam of an outer wall of the same layer.
 * - When the outer walls are printed last (inside out), the start of the inner walls is set to the position that is the closest to a seam of the outer walls. If no seam is close
 *   enough, the start position is not set, and the 'shortest' strategy will be applied in the end, which is the best we can do in such cases anyway.
 * - When the outer walls are printed first (outside in), the start position is never set so that the 'shortest' strategy picks the best one, but junctions are inserted next to
 *   the seams of the outer walls so that it can find positions that are close to the end of the outer walls. This is only possible if the seams are not forced to be on junctions.
 * @param settings The seam settings. The seams are only inserted at an existing junction if z_seam_on_vertex is set, otherwise a new junction can be inserted at the closest
 * point to the outer wall seam
 */
static void calculateInnerWallsSeamPosition(SliceMeshStorage::Ptr& mesh, const SeamSettings& settings)
{
    const coord_t max_inner_wall_seam_distance = settings.max_inner_wall_seam_distance;
    const bool z_seam_on_vertex = settings.z_seam_on_vertex;

    if (settings.initial_layer_inset_direction == InsetDirection::Plugin || settings.inset_direction == InsetDirection::Plugin)
    {
        spdlog::warn("The inset direction is not expected to be set by a plugin, the seams of the inner walls will be ignored");
    }

    const coord_t max_distance_squared = max_inner_wall_seam_distance * max_inner_wall_seam_distance;

    for (const auto& [layer_index, layer] : mesh->layers | ranges::views::enumerate)
    {
        const InsetDirection layer_inset_direction = layer_index == 0 ? settings.initial_layer_inset_direction : settings.inset_direction;
        const bool outside_in = layer_inset_direction == InsetDirection::OutsideIn;

        if (layer_inset_direction == InsetDirection::Plugin || layer_inset_direction == InsetDirection::CenterLast || (outside_in && z_seam_on_vertex))
        {
            continue;
        }

        const std::vector<Point2LL> seams = collectOuterWallSeams(layer);
        if (seams.empty())
        {
            continue;
        }

        // Data that is shared by the lines of the layer
        BestElementFinder<SeamCandidate> closest_seam_finder;
        std::vector<std::vector<Point2LL>> seams_per_group;
        if (outside_in)
        {
            for (const Point2LL& seam : seams)
            {
                seams_per_group.push_back({ seam });
            }
        }
        else
        {
            closest_seam_finder.appendCriteriaPass(makeCloseToSeamsPass(seams, max_inner_wall_seam_distance));
        }

        for (SliceLayerPart& part : layer.parts)
        {
            for (VariableWidthLines& extrusion_lines : part.wall_toolpaths)
            {
                for (ExtrusionLine& extrusion_line : extrusion_lines)
                {
                    if (extrusion_line.is_outer_wall() || ! extrusion_line.isRotatable() || extrusion_line.has_start_position_set_)
                    {
                        continue;
                    }

                    if (outside_in)
                    {
                        insertJunctionsNextToSeams(extrusion_line, seams_per_group, max_distance_squared);
                    }
                    else
                    {
                        setStartNextToSeams(extrusion_line, seams, closest_seam_finder, z_seam_on_vertex, max_distance_squared);
                    }
                }
            }
        }
    }
}

/*!
 * Sets the seam of the outer walls. The seams are aligned vertically as much as possible, on the best candidates, which are typically the sharpest corners
 * @param settings The seam settings
 */
static void calculateOuterWallsSeamPosition(SliceMeshStorage::Ptr& mesh, const SeamSettings& settings)
{
    // The filters of the candidates, which are common to the creation of the candidates and to the fallback positions
    const PartsCandidatesFinders parts_candidates_finders = makePartsCandidatesFinders(mesh, settings);

    std::vector<std::vector<SeamCandidate>> remaining_seam_candidates = makeSeamCandidatesAcrossLayers(mesh, settings, parts_candidates_finders);

    // Each loop applies the best string to the extrusion lines. Since an extrusion line can have only one seam, the candidates of the lines that have been done are removed, which
    // cuts or discards some of the remaining strings. Rebuilding the strings from the remaining candidates is the simplest way to get the new valid ones. Each loop removes at
    // least one line, so this always ends
    while (true)
    {
        const SeamCandidatesGraph seam_candidates_graph = makeSeamCandidatesGraph(remaining_seam_candidates, settings.max_alignment_distance);
        const std::optional<SeamCandidatesString> best_string = findBestStringFromCandidatesGraph(seam_candidates_graph, settings.z_seam_alignment_weight);

        if (! best_string.has_value())
        {
            break;
        }

        std::unordered_set<const ExtrusionLine*> done_extrusion_lines;
        for (const SeamCandidate* candidate : getCandidatesOfString(best_string.value()))
        {
            applySeamCandidate(*candidate);
            done_extrusion_lines.insert(candidate->extrusion_line);
        }

        for (std::vector<SeamCandidate>& layer_seam_candidates : remaining_seam_candidates)
        {
            std::erase_if(
                layer_seam_candidates,
                [&done_extrusion_lines](const SeamCandidate& candidate)
                {
                    return done_extrusion_lines.contains(candidate.extrusion_line);
                });
        }
    }

    // The layers that have no candidate to align with don't have seams yet, so get them from the neighbour layers
    propagateSeamsAcrossLayers(mesh, settings, parts_candidates_finders);

    // Some lines may still have no seam, because there was no candidate nor any other seam close enough
    fillRemainingSeams(mesh, settings, parts_candidates_finders);
}

/*!
 * Reads the seam settings of a mesh
 * @param storage The storage that holds the mesh
 * @param seam_type The seam type of the mesh
 * @param models_center The center of all the models
 */
static SeamSettings makeSeamSettings(SliceDataStorage& storage, SliceMeshStorage& mesh, const EZSeamType seam_type, const Point2LL& models_center)
{
    const Settings& settings = mesh.settings;

    const auto wall_line_width_0 = settings.get<coord_t>("wall_line_width_0");
    const auto wall_line_width_x = settings.get<coord_t>("wall_line_width_x");
    const auto wall_line_count = settings.get<size_t>("wall_line_count");
    const size_t inner_walls_count = wall_line_count > 0 ? wall_line_count - 1 : 0;
    const AngleDegrees seam_overhang_angle{ settings.get<AngleDegrees>("seam_overhang_angle") };
    const size_t wall_0_extruder_nr{ settings.get<ExtruderTrain&>("wall_0_extruder_nr").extruder_nr_ };

    return SeamSettings{ .seam_type = seam_type,
                         .corner_pref = settings.get<EZSeamCornerPrefType>("z_seam_corner"),
                         .z_seam_alignment_weight = settings.get<double>("z_seam_alignment_weight"),
                         .target_pos = mesh.getZSeamHint(),
                         .wall_line_width_0 = wall_line_width_0,
                         .z_seam_on_vertex = settings.get<bool>("z_seam_on_vertex"),
                         .seam_overhang_angle = seam_overhang_angle,
                         .layer_height = settings.get<coord_t>("layer_height"),
                         .initial_layer_inset_direction = settings.get<InsetDirection>("initial_layer_inset_direction"),
                         .inset_direction = settings.get<InsetDirection>("inset_direction"),
                         .max_inner_wall_seam_distance = (wall_line_width_0 / 2) + (static_cast<coord_t>(inner_walls_count) * wall_line_width_x),
                         .machine_borders = seam_overhang_angle < 90.0 ? storage.getMachineBorder(static_cast<int>(wall_0_extruder_nr)) : Shape{},
                         .models_center = models_center };
}

void calculateWallsSeamPositions(SliceDataStorage& storage)
{
    const Point2LL models_center = storage.getModelBoundingBox().flatten().getMiddle();

    for (SliceMeshStorage::Ptr& mesh : storage.meshes)
    {
        if (mesh->layers.empty())
        {
            continue;
        }

        const auto seam_type = mesh->settings.get<EZSeamType>("z_seam_type");

        if (seam_type == EZSeamType::Shortest || seam_type == EZSeamType::Plugin || seam_type == EZSeamType::SkirtBrim)
        {
            continue;
        }

        const SeamSettings seam_settings = makeSeamSettings(storage, *mesh, seam_type, models_center);

        calculateOuterWallsSeamPosition(mesh, seam_settings);
        calculateInnerWallsSeamPosition(mesh, seam_settings);
    }
}

size_t calculateShortestSeamPosition(const PointsSet& candidates, const Point2LL& target_pos, const Shape& seam_exclusion_areas)
{
    BestElementFinder<Point2LL> best_candidate_finder;

    if (! seam_exclusion_areas.empty())
    {
        best_candidate_finder.appendCriteriaPass(std::make_shared<ExclusionAreaFilteringPass<Point2LL>>(seam_exclusion_areas));
    }

    best_candidate_finder.appendSingleCriterionPass(DistanceScoringCriterion<Point2LL>::makeUnbounded(target_pos));

    const std::optional<Candidate<Point2LL>> best_candidate = best_candidate_finder.findBestElement(std::span<const Point2LL>(candidates.begin(), candidates.end()));
    return best_candidate.has_value() ? best_candidate->candidate_index : 0;
}

} // namespace curaengine::seam