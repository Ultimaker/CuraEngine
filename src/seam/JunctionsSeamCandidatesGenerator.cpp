// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "seam/JunctionsSeamCandidatesGenerator.h"

#include <range/v3/view/enumerate.hpp>
#include <range/v3/view/sliding.hpp>

#include "utils/math.h"

namespace curaengine::seam
{

using namespace types;
using namespace types::geometry;
using namespace utils;

std::vector<SeamCandidate> JunctionsSeamCandidatesGenerator::generateCandidates(ExtrusionLine& extrusion_line) const
{
    return makeJunctionsCandidates(extrusion_line);
}

std::vector<SeamCandidate> JunctionsSeamCandidatesGenerator::makeJunctionsCandidates(ExtrusionLine& extrusion_line)
{
    const size_t candidates_count = extrusion_line.size() > 1 ? extrusion_line.size() - 1 : 0;
    std::vector<SeamCandidate> candidates;
    candidates.reserve(candidates_count);

    for (size_t junction_index = 0; junction_index < candidates_count; ++junction_index)
    {
        candidates.emplace_back(extrusion_line, junction_index);
    }

    return candidates;
}

std::optional<SeamCandidate> JunctionsSeamCandidatesGenerator::makeInterJunctionsCandidate(ExtrusionLine& extrusion_line, const SegmentEvaluator& segment_evaluator)
{
    struct BestCandidate
    {
        size_t start_index;
        Point2LL segment_start;
        Point2LL segment_end;
        Point2LL split_position;
        double distance_to_ref_squared;
    };

    std::optional<BestCandidate> best_candidate;

    // Extrusion lines are explicitly closed, so there is no need to loop
    for (const auto&& [segment_index, segment] : extrusion_line | ranges::views::sliding(2) | ranges::views::enumerate)
    {
        const Point2LL& segment_start = segment[0].p_;
        const Point2LL& segment_end = segment[1].p_;

        const std::optional<AddSplitJunctionCandidate> candidate = segment_evaluator(segment_start, segment_end);
        if (! candidate.has_value())
        {
            continue;
        }

        const double distance_to_ref_squared = vSize2(candidate->split_position - candidate->reference_position);
        if (! best_candidate.has_value() || distance_to_ref_squared < best_candidate->distance_to_ref_squared)
        {
            best_candidate = BestCandidate{ .start_index = segment_index,
                                            .segment_start = segment_start,
                                            .segment_end = segment_end,
                                            .split_position = candidate->split_position,
                                            .distance_to_ref_squared = distance_to_ref_squared };
        }
    }

    if (! best_candidate.has_value())
    {
        return std::nullopt;
    }

    const Point2LL& split_position = best_candidate->split_position;
    if (vSize2(split_position - best_candidate->segment_start) <= epsilon_squared)
    {
        return SeamCandidate(extrusion_line, best_candidate->start_index);
    }

    if (vSize2(split_position - best_candidate->segment_end) <= epsilon_squared)
    {
        return SeamCandidate(extrusion_line, best_candidate->start_index + 1);
    }

    return SeamCandidate(extrusion_line, best_candidate->start_index, split_position);
}

} // namespace curaengine::seam
