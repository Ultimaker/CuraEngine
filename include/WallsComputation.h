// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#pragma once

#include <optional>

#include "Settings.h"
#include "types/Coord_t.h"
#include "types/LayerIndex.h"
#include "types/SectionType.h"

namespace curaengine
{

class SliceLayer;
class SliceLayerPart;

/*!
 * Function container for computing the outer walls / insets / perimeters polygons of a layer
 */
class WallsComputation
{
public:
    /*!
     * \brief Basic constructor initialising the parameters with which to
     * perform the walls computation.
     *
     * \param settings The per-mesh settings object to get setting values from.
     * \param layer_nr The layer index that these walls are generated for.
     * \param adaptive_initial_bottom_layer_count Override for the spiralized cap boundary when layer heights are adaptive.
     */
    WallsComputation(const Settings& settings, const types::LayerIndex layer_nr, const std::optional<size_t> adaptive_initial_bottom_layer_count = std::nullopt);

    /*!
     * \brief Generates the walls / inner area for all parts in a layer.
     *
     * Generates walls for all parts, by calling the generateWall for the individual parts.
     *
     * \param layer The layer for which to generate the walls and inner area.
     */
    void generateWalls(SliceLayer* layer, types::SectionType section);

private:
    /*!
     * \brief Settings container to get my settings from.
     *
     * Normally this is a mesh's settings.
     */
    const Settings& settings_;

    /*!
     * \brief The layer that these walls are generated for.
     */
    const types::LayerIndex layer_nr_;
    const std::optional<size_t> adaptive_initial_bottom_layer_count_;

    /*!
     * Generates the walls / inner area for a single layer part.
     *
     * \param part The part for which to generate the insets.
     */
    void generateWalls(SliceLayerPart* part, types::SectionType section);

    /*!
     * Generates the outer inset / perimeter used in spiralize mode for a single layer part. The spiral inset is
     * generated using offsets.
     *
     * \param part The part for which to generate the spiral inset.
     * \param line_width_0 The width of the outer (spiralized) wall.
     * \param wall_0_inset The part for which to generate the spiral inset.
     * \param recompute_outline_based_on_outer_wall Whether we need to recompute the print outline according to the
     *        generated spiral inset.
     */
    void generateSpiralInsets(SliceLayerPart* part, types::coord_t line_width_0, types::coord_t wall_0_inset, bool recompute_outline_based_on_outer_wall);
};
} // namespace curaengine
