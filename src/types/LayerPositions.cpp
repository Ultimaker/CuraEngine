// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "types/LayerPositions.h"

#include <algorithm>
#include <iterator>

#include "utils/math.h"

namespace curaengine::types
{
using namespace utils;

LayerPositions::LayerPositions(const coord_t layer_height)
    : layer_height_(layer_height)
{
}

LayerPositions::LayerPositions(const coord_t layer_height, const std::vector<coord_t>& layer_heights)
    : layer_height_(layer_height)
{
    bottoms_.reserve(layer_heights.size() + 1);
    for (const coord_t height : layer_heights)
    {
        bottoms_.push_back(bottoms_.back() + height);
    }

    // With different layer heights, the part of a layer that is left for support can have any height, so it may be too thin to print.
    if (layer_heights.size() > 1)
    {
        minimum_support_height_ = *std::min_element(std::next(layer_heights.begin()), layer_heights.end()) / 2; // The initial layer has its own setting.
    }
}

LayerIndex LayerPositions::getLayerBelow(const LayerIndex& layer, const coord_t distance) const
{
    return findLayer(getBottom(layer) - distance + 1) - 1;
}

LayerIndex LayerPositions::getLayerAbove(const LayerIndex& layer, const coord_t distance) const
{
    return findLayer(getBottom(layer) + distance);
}

LayerIndex LayerPositions::getSupportLayer(const LayerIndex& overhang_layer, const coord_t distance) const
{
    const coord_t support_top = getBottom(overhang_layer) - distance;
    const LayerIndex support_layer = findLayer(support_top) - 1; // The layer that contains the top of the support.
    const bool is_full_layer = support_top == getBottom(support_layer + 1);
    const bool is_too_thin = support_top - getBottom(support_layer) < minimum_support_height_;
    return (! is_full_layer && is_too_thin) ? support_layer - 1 : support_layer;
}

LayerIndex LayerPositions::getOverhangLayer(const LayerIndex& support_layer, const coord_t distance) const
{
    LayerIndex overhang_layer = getLayerAbove(support_layer, distance + 1);
    while (getSupportLayer(overhang_layer, distance) < support_layer) // The part of the support layer that can be used may be too thin.
    {
        ++overhang_layer;
    }
    return overhang_layer;
}

coord_t LayerPositions::getSupportReduction(const LayerIndex& support_layer, const coord_t distance) const
{
    const LayerIndex overhang_layer = getOverhangLayer(support_layer, distance);
    if (getSupportLayer(overhang_layer, distance) != support_layer)
    {
        return 0;
    }
    return std::max(getBottom(support_layer + 1) - (getBottom(overhang_layer) - distance), coord_t(0));
}

coord_t LayerPositions::getBottom(const LayerIndex& layer) const
{
    const LayerIndex layer_count = bottoms_.size() - 1;
    if (layer < 0)
    {
        return layer * layer_height_;
    }
    if (layer > layer_count)
    {
        return bottoms_.back() + (layer - layer_count) * layer_height_;
    }
    return bottoms_[layer];
}

LayerIndex LayerPositions::findLayer(const coord_t height) const
{
    if (height < 0)
    {
        return -(-height / layer_height_);
    }
    if (height > bottoms_.back())
    {
        return LayerIndex(bottoms_.size() - 1) + round_up_divide(height - bottoms_.back(), layer_height_);
    }
    return std::distance(bottoms_.begin(), std::lower_bound(bottoms_.begin(), bottoms_.end(), height));
}

} // namespace curaengine::types
