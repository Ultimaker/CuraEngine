// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include "seam/JunctionsSeamCandidatesGenerator.h"
#include "types/geometry/Point2LL.h"

namespace curaengine::seam
{

/*!
 * Generator that makes a candidate for each junction of the extrusion line, and a preferred candidate at the position that is the closest to the position specified by the
 * user. If there is a preferred candidate, it is the only one to be kept
 */
class UserSpecifiedSeamCandidatesGenerator : public JunctionsSeamCandidatesGenerator
{
private:
    const bool z_seam_on_vertex_;
    const types::geometry::Point2LL models_center_;
    const types::geometry::Point2LL target_position_;

public:
    /*!
     * \param z_seam_on_vertex Whether the preferred candidate has to be on an existing junction
     * \param models_center The center of the models, from which the target position is projected
     * \param target_position The position specified by the user
     */
    explicit UserSpecifiedSeamCandidatesGenerator(const bool z_seam_on_vertex, const types::geometry::Point2LL& models_center, const types::geometry::Point2LL& target_position);

    std::vector<SeamCandidate> generateCandidates(types::geometry::ExtrusionLine& extrusion_line) const override;

protected:
    void selectCandidates(std::vector<SeamCandidate>& candidates) const override;
};

} // namespace curaengine::seam
