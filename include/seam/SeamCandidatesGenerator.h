// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <vector>

#include "seam/SeamCandidate.h"
#include "types/geometry/ExtrusionLine.h"
#include "types/scoring/BestElementFinder.h"

namespace curaengine::seam
{

/*!
 * Base class for the generators of the seam candidates of an extrusion line. A generator creates all the candidates that are relevant for its kind of seam, then the common
 * filter removes the candidates that are not acceptable (e.g. avoided by the texture, or in an overhanging area), and finally the generator selects the ones that are kept.
 */
class SeamCandidatesGenerator
{
public:
    virtual ~SeamCandidatesGenerator() = default;

    /*!
     * Makes the seam candidates of an extrusion line: generates them, filters them, and then selects them
     * \param extrusion_line The closed extrusion line to make the candidates for. The candidates point to it, so it has to remain alive and in place
     * \param acceptable_candidates_finder The finder that keeps only the acceptable candidates. It is ignored if it has no pass
     * \return The seam candidates of the line, which may be empty
     */
    std::vector<SeamCandidate>
        makeCandidates(types::geometry::ExtrusionLine& extrusion_line, const types::scoring::BestElementFinder<SeamCandidate>& acceptable_candidates_finder) const;

    /*!
     * Generates all the candidates of an extrusion line, without any filtering or selection
     * \param extrusion_line The closed extrusion line to generate the candidates for
     */
    virtual std::vector<SeamCandidate> generateCandidates(types::geometry::ExtrusionLine& extrusion_line) const = 0;

protected:
    /*!
     * Selects the candidates to be kept once the unacceptable ones have been removed. By default all of them are kept
     * \param candidates The remaining candidates, which are never empty, and which have to be replaced by the selected ones
     */
    virtual void selectCandidates(std::vector<SeamCandidate>& candidates) const;
};

} // namespace curaengine::seam
