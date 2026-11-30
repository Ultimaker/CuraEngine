// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "seam/RandomSeamCandidatesGenerator.h"

#include <cstdlib>

namespace curaengine::seam
{

void RandomSeamCandidatesGenerator::selectCandidates(std::vector<SeamCandidate>& candidates) const
{
    SeamCandidate chosen_candidate = std::move(candidates[static_cast<size_t>(rand()) % candidates.size()]);
    candidates.clear();
    candidates.push_back(std::move(chosen_candidate));
}

} // namespace curaengine::seam
