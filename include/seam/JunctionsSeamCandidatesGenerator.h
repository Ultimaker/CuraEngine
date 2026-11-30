// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <functional>
#include <optional>
#include <vector>

#include "seam/SeamCandidatesGenerator.h"
#include "types/geometry/Point2LL.h"

namespace curaengine::seam
{

/*!
 * Generator that makes one candidate for each junction of the extrusion line. It also provides the tools that are needed to make candidates between two junctions
 */
class JunctionsSeamCandidatesGenerator : public SeamCandidatesGenerator
{
public:
    /*! A position of a segment where a new junction could be inserted */
    struct AddSplitJunctionCandidate
    {
        types::geometry::Point2LL reference_position; // The position that the new junction is supposed to be close to
        types::geometry::Point2LL split_position; // The position of the segment where the junction would be inserted
    };

    /*! Function called with the start and end points of a segment, which returns either nullopt if the segment is not a candidate, or the candidate data */
    using SegmentEvaluator = std::function<std::optional<AddSplitJunctionCandidate>(const types::geometry::Point2LL&, const types::geometry::Point2LL&)>;

    std::vector<SeamCandidate> generateCandidates(types::geometry::ExtrusionLine& extrusion_line) const override;

    /*!
     * Makes a candidate for each junction of the line
     * \param extrusion_line The closed extrusion line, which is explicitly closed so its last junction is not duplicated
     */
    static std::vector<SeamCandidate> makeJunctionsCandidates(types::geometry::ExtrusionLine& extrusion_line);

    /*!
     * Evaluates all the segments of the extrusion line with the given function, and makes a candidate at the best split position, which is the one that is the closest to its
     * reference position. If the position is on a junction, the candidate is on this junction.
     * \param extrusion_line The closed extrusion line
     * \param segment_evaluator The function that evaluates each segment
     * \return The candidate at the best position, or nullopt if no segment was a candidate
     */
    static std::optional<SeamCandidate> makeInterJunctionsCandidate(types::geometry::ExtrusionLine& extrusion_line, const SegmentEvaluator& segment_evaluator);
};

} // namespace curaengine::seam
