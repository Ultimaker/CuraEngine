// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "types/LayerPositions.h"

#include <vector>

#include <gtest/gtest.h>

#include "utils/math.h"

namespace curaengine
{
using namespace types;
using namespace utils;
// NOLINTBEGIN(*-magic-numbers)

/*
 * Without adaptive layers, the results have to be the same as dividing the distance by the layer height.
 */
TEST(LayerPositionsTest, UniformLayers)
{
    for (const coord_t height : { 60, 100, 113, 200, 300, 900 })
    {
        const LayerPositions positions(height);
        for (coord_t distance = 0; distance <= 1200; distance += 7)
        {
            const coord_t rounded_down = distance / height;
            const coord_t rounded_up = round_up_divide(distance, height);
            for (const LayerIndex layer : { -3, 0, 1, 25 })
            {
                EXPECT_EQ(positions.getLayerBelow(layer, distance), layer - rounded_up);
                EXPECT_EQ(positions.getLayerAbove(layer, distance), layer + rounded_up);
                EXPECT_EQ(positions.getSupportLayer(layer, distance), layer - rounded_down - 1);
                EXPECT_EQ(positions.getOverhangLayer(layer, distance), layer + rounded_down + 1);
                EXPECT_EQ(positions.getSupportReduction(layer, distance), distance % height);
            }
        }
    }
}

TEST(LayerPositionsTest, DistancesWithAdaptiveLayers)
{
    const LayerPositions positions(200, { 300, 300, 300, 100, 100, 100, 100, 300 }); // Bottoms at 0, 300, 600, 900, 1000, 1100, 1200 and 1300. The top is at 1600.


    EXPECT_EQ(positions.getLayerBelow(6, 200), 4);
    EXPECT_EQ(positions.getLayerBelow(3, 200), 2) << "One thick layer is enough.";
    EXPECT_EQ(positions.getLayerAbove(3, 200), 5);
    EXPECT_EQ(positions.getLayerAbove(1, 200), 2);
}

TEST(LayerPositionsTest, SupportWithAdaptiveLayers)
{
    const LayerPositions positions(200, { 300, 300, 300, 100, 100, 100, 100, 300 }); // Bottoms at 0, 300, 600, 900, 1000, 1100, 1200 and 1300. The top is at 1600.

    // The top of the support has to be at 700, 800 or 900 for these overhangs, which is all in one layer.
    EXPECT_EQ(positions.getSupportLayer(3, 200), 2);
    EXPECT_EQ(positions.getSupportLayer(4, 200), 2);
    EXPECT_EQ(positions.getSupportLayer(5, 200), 2);
    EXPECT_EQ(positions.getOverhangLayer(2, 200), 3);
    EXPECT_EQ(positions.getOverhangLayer(3, 200), 6);
    EXPECT_EQ(positions.getSupportReduction(2, 200), 200) << "The lowest overhang determines the height.";


    // The support fills these layers completely.
    EXPECT_EQ(positions.getSupportLayer(6, 200), 3);
    EXPECT_EQ(positions.getSupportReduction(3, 200), 0);

    // The top of the support has to be at 920. That leaves only 20 of the layer, which is too thin to print.
    EXPECT_EQ(positions.getSupportLayer(6, 280), 2);
}

// NOLINTEND(*-magic-numbers)
} // namespace curaengine
