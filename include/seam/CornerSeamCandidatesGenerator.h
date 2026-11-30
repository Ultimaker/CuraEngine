// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <memory>

#include "seam/SeamCandidatesGenerator.h"
#include "types/Coord_t.h"
#include "types/EZSeamCornerPrefType.h"

namespace curaengine::seam
{
struct CornerDetectionParams;

/*!
 * Generator that finds the corners of the extrusion line, and makes one candidate for each of them, whatever its rounding. A corner is modeled as a fillet, which is an arc of
 * circle prolonged by its two tangents. Each turning vertex belongs to exactly one corner, and the fewest corners that describe the path within a maximum deviation are used. So a
 * rounded corner gives one candidate at the middle of its arc, a sharp corner gives one candidate on the vertex, and corners that are too close to be told apart are merged.
 * The score of the candidates tells how sharp the corners are, and the corners that are too flat are discarded.
 */
class CornerSeamCandidatesGenerator : public SeamCandidatesGenerator
{
private:
    std::shared_ptr<const CornerDetectionParams> params_;

public:
    /*!
     * \param wall_line_width_0 The line width of the outer wall, which gives the deviation under which corners cannot be told apart
     * \param corner_preference The kind of corners to favor, which gives the weights of the concave and convex corners
     */
    explicit CornerSeamCandidatesGenerator(const types::coord_t wall_line_width_0, const types::EZSeamCornerPrefType corner_preference);

    /*!
     * Finds the corners of a closed path
     * \param line The closed extrusion line, which is explicitly closed so its last junction is not duplicated and must not contain consecutive duplicates
     * \return The corners, in the order they are met on the path
     */
    std::vector<SeamCandidate> generateCandidates(types::geometry::ExtrusionLine& line) const override;
};

} // namespace curaengine::seam
