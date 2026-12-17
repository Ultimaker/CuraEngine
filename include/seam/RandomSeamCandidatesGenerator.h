// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include "seam/JunctionsSeamCandidatesGenerator.h"

namespace curaengine::seam
{

/*! Generator that makes a candidate for each junction of the extrusion line, and then keeps a random one */
class RandomSeamCandidatesGenerator : public JunctionsSeamCandidatesGenerator
{
protected:
    void selectCandidates(std::vector<SeamCandidate>& candidates) const override;
};

} // namespace curaengine::seam
