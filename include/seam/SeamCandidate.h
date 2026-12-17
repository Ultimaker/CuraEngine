// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <cstddef>

#include "types/Coord_t.h"
#include "types/geometry/ExtrusionLine.h"
#include "types/geometry/Point2LL.h"

namespace curaengine::seam
{

/*! A position of an extrusion line that can be used as its seam. Candidates that come from the corners of the path also have the data that tells how sharp the corner is */
struct SeamCandidate
{
    types::geometry::Point2LL position; // The position of the candidate, which is at the center of the turning angle for a corner
    size_t segment_index{ 0 }; // Index of the junction that starts the segment containing the position, or of the junction at the position if on_vertex is true
    bool on_vertex{ true }; // True if the position coincides with an existing junction, so no junction needs to be inserted
    double turn{ 0.0 }; // Total signed turn in radians. Positive is left-turning (concave), negative is right-turning (convex)
    types::coord_t extent{ 0 }; // Length of the path section over which the turn happens, in micrometers. Zero for a perfectly sharp corner
    double score{ 0.0 }; // Score of the corner in [0 ; max(weights)], the higher the sharper
    types::geometry::ExtrusionLine* extrusion_line{ nullptr }; // The extrusion line this candidate belongs to. Not owned, it has to remain alive and in place
    bool preferred_candidate{ false };

    explicit SeamCandidate(types::geometry::ExtrusionLine& extrusion_line)
        : extrusion_line(&extrusion_line)
    {
    }

    SeamCandidate(types::geometry::ExtrusionLine& extrusion_line, const size_t junction_index)
        : position(extrusion_line[junction_index].p_)
        , segment_index(junction_index)
        , on_vertex(true)
        , extrusion_line(&extrusion_line)
    {
    }

    SeamCandidate(types::geometry::ExtrusionLine& extrusion_line, const size_t junction_index, const types::geometry::Point2LL& position)
        : position(position)
        , segment_index(junction_index)
        , on_vertex(false)
        , extrusion_line(&extrusion_line)
    {
    }
};

} // namespace curaengine::seam
