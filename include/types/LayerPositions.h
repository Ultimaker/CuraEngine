// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#pragma once

#include <vector>

#include "types/Coord_t.h"
#include "types/LayerIndex.h"

namespace curaengine::types
{

/*!
 * The heights at which layers are printed, to find out which layers are at a certain vertical distance from each other.
 *
 * With adaptive layers, the number of layers that fit in a distance depends on the heights of the layers at that place.
 * Without adaptive layers, every layer counts as a layer with the nominal height. That includes the initial layer.
 *
 * Layers below the first layer and above the last layer are assumed to have the nominal height.
 */
class LayerPositions
{
public:
    /*!
     * Creates layers that all have the same height.
     * \param layer_height The nominal layer height, in micrometers.
     */
    explicit LayerPositions(const types::coord_t layer_height);

    /*!
     * Creates layers with different heights.
     * \param layer_height The nominal layer height, in micrometers.
     * \param layer_heights The height of each of the layers, in micrometers, starting with the initial layer.
     */
    LayerPositions(const types::coord_t layer_height, const std::vector<types::coord_t>& layer_heights);

    /*!
     * Finds the highest layer of which the bottom is at least \p distance below the bottom of \p layer.
     */
    types::LayerIndex getLayerBelow(const types::LayerIndex& layer, const types::coord_t distance) const;

    /*!
     * Finds the lowest layer of which the bottom is at least \p distance above the bottom of \p layer.
     */
    types::LayerIndex getLayerAbove(const types::LayerIndex& layer, const types::coord_t distance) const;

    /*!
     * Finds the highest layer that can have support for an overhang. A part of the height of that layer may be too close to
     * the overhang, see \ref getSupportReduction.
     * \param overhang_layer The layer that needs support.
     * \param distance The distance to keep between the support and the overhang, in micrometers.
     */
    types::LayerIndex getSupportLayer(const types::LayerIndex& overhang_layer, const types::coord_t distance) const;

    /*!
     * Finds the lowest layer that is far enough above a layer with support. The layers from this one up to the one for the
     * next support layer have \p support_layer as their highest support layer. There may be none if the support layer is thin.
     * \param support_layer The layer that contains the support.
     * \param distance The distance to keep between the support and the overhang, in micrometers.
     */
    types::LayerIndex getOverhangLayer(const types::LayerIndex& support_layer, const types::coord_t distance) const;

    /*!
     * Gets how much lower the top of the support has to be than the top of its layer, in micrometers, to keep the distance to
     * the overhangs that have this layer as their highest support layer.
     * \param support_layer The layer that contains the support.
     * \param distance The distance to keep between the support and the overhang, in micrometers.
     */
    types::coord_t getSupportReduction(const types::LayerIndex& support_layer, const types::coord_t distance) const;

private:
    types::coord_t layer_height_; //!< The nominal layer height, in micrometers.
    types::coord_t minimum_support_height_{ 0 }; //!< Support that fills only a part of a layer isn't printed if it is thinner than this, in micrometers.
    std::vector<types::coord_t> bottoms_{ 0 }; //!< The height of the bottom of each layer, in micrometers. The last one is the top of the last layer.

    /*!
     * Gets the height of the bottom of a layer above the build plate, in micrometers.
     */
    types::coord_t getBottom(const types::LayerIndex& layer) const;

    /*!
     * Finds the lowest layer that has its bottom at or above a height.
     * \param height The height above the build plate, in micrometers.
     */
    types::LayerIndex findLayer(const types::coord_t height) const;
};

} // namespace curaengine::types
