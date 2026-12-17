// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "seam/SeamCandidatesGenerator.h"

namespace curaengine::seam
{

using namespace types::geometry;
using namespace types::scoring;

std::vector<SeamCandidate> SeamCandidatesGenerator::makeCandidates(ExtrusionLine& extrusion_line, const BestElementFinder<SeamCandidate>& acceptable_candidates_finder) const
{
    std::vector<SeamCandidate> candidates = generateCandidates(extrusion_line);

    if (candidates.empty())
    {
        return candidates;
    }

    if (! acceptable_candidates_finder.isEmpty())
    {
        // Keep only the acceptable candidates, in the same order
        const std::vector<Candidate<SeamCandidate>> accepted_candidates = acceptable_candidates_finder.findBestElements(candidates);
        std::vector<SeamCandidate> kept_candidates;
        kept_candidates.reserve(accepted_candidates.size());
        for (const Candidate<SeamCandidate>& accepted_candidate : accepted_candidates)
        {
            kept_candidates.push_back(std::move(candidates[accepted_candidate.candidate_index]));
        }
        candidates = std::move(kept_candidates);
    }

    if (! candidates.empty())
    {
        selectCandidates(candidates);
    }

    return candidates;
}

void SeamCandidatesGenerator::selectCandidates([[maybe_unused]] std::vector<SeamCandidate>& candidates) const
{
}

} // namespace curaengine::seam
