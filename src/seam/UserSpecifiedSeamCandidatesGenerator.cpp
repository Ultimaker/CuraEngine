// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "seam/UserSpecifiedSeamCandidatesGenerator.h"

#include <range/v3/algorithm/find_if.hpp>

#include "utils/linear_alg_2d.h"

namespace curaengine::seam
{

using namespace types::geometry;
using namespace utils;

UserSpecifiedSeamCandidatesGenerator::UserSpecifiedSeamCandidatesGenerator(const bool z_seam_on_vertex, const Point2LL& models_center, const Point2LL& target_position)
    : z_seam_on_vertex_(z_seam_on_vertex)
    , models_center_(models_center)
    , target_position_(target_position)
{
}

std::vector<SeamCandidate> UserSpecifiedSeamCandidatesGenerator::generateCandidates(ExtrusionLine& extrusion_line) const
{
    std::vector<SeamCandidate> candidates = makeJunctionsCandidates(extrusion_line);

    if (z_seam_on_vertex_)
    {
        return candidates;
    }

    // For user-defined seams you usually don't _actually_ want the _closest_ point, per-se,
    // since you want the seam-line to be continuous in 3D space.
    // To that end, take the center of the 3D model (not of the current polygon, as that would give the same problems)
    // and project the point along the ray from the center to the request_point.
    const Point2LL ray_origin = models_center_;
    const Point2LL request_point = ray_origin + (target_position_ - ray_origin) * 10;

    std::optional<SeamCandidate> preferred_candidate = makeInterJunctionsCandidate(
        extrusion_line,
        [&ray_origin, &request_point](const Point2LL& segment_start, const Point2LL& segment_end) -> std::optional<AddSplitJunctionCandidate>
        {
            float t, u;
            if (! linear_alg_2d::segmentSegmentIntersection(ray_origin, request_point, segment_start, segment_end, t, u))
            {
                return std::nullopt;
            }

            const Point2LL intersection = ray_origin + (request_point - ray_origin) * t;
            return AddSplitJunctionCandidate{ .reference_position = request_point, .split_position = intersection };
        });

    if (preferred_candidate.has_value())
    {
        if (preferred_candidate->on_vertex)
        {
            candidates[preferred_candidate->segment_index].preferred_candidate = true;
        }
        else
        {
            preferred_candidate->preferred_candidate = true;
            candidates.emplace_back(*preferred_candidate);
        }
    }

    return candidates;
}

void UserSpecifiedSeamCandidatesGenerator::selectCandidates(std::vector<SeamCandidate>& candidates) const
{
    // If there is a preferred candidate, only keep it and drop the rest
    const auto preferred_candidate = ranges::find_if(
        candidates,
        [](const SeamCandidate& candidate)
        {
            return candidate.preferred_candidate;
        });

    if (preferred_candidate != candidates.end())
    {
        SeamCandidate kept_candidate = std::move(*preferred_candidate);
        candidates.clear();
        candidates.push_back(std::move(kept_candidate));
    }
}

} // namespace curaengine::seam
