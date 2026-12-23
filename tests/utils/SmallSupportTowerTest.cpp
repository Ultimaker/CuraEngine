// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <vector>

#include <gtest/gtest.h>

#include "Settings.h"
#include "types/Coord_t.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "utils/area_support.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*!
 * Tests the towers below small support areas, layer by layer from the top down, like the support generation does.
 */
class SmallSupportTowerTest : public testing::Test
{
public:
    static constexpr size_t layer_count = 50; //!< The number of layers below the small support area.
    static constexpr coord_t tower_diameter = 3000; //!< The full diameter of a tower, in micrometers.

    Settings settings; //!< The settings of the support.
    std::vector<Shape> tower_roofs; //!< The towers that are not finished yet.
    std::vector<std::vector<Shape>> overhang_points{ layer_count + 2 }; //!< The model has no overhanging points.

    void SetUp() override
    {
        settings.add("layer_height", "0.2");
        settings.add("support_line_width", "0.4");
        settings.add("support_tower_diameter", "3");
        settings.add("support_tower_roof_angle", "65");
    }

    static Shape makeSquare(const Point2LL& middle, const coord_t size)
    {
        Shape result;
        Polygon& square = result.newLine();
        square.push_back(middle + Point2LL(-size / 2, -size / 2));
        square.push_back(middle + Point2LL(size / 2, -size / 2));
        square.push_back(middle + Point2LL(size / 2, size / 2));
        square.push_back(middle + Point2LL(-size / 2, size / 2));
        return result;
    }

    /*!
     * Generates the towers for a support area that has the same size on every layer.
     * \param small_area The support area that needs a tower.
     * \param disallowed_area Where the model leaves no room for support.
     * \return The support on the lowest layer.
     */
    Shape makeTowers(const Shape& small_area, const Shape& disallowed_area)
    {
        Shape support;
        for (size_t layer_idx = layer_count; layer_idx > 0; layer_idx--)
        {
            support = small_area;
            area_support::handleTowers(settings, disallowed_area, support, tower_roofs, overhang_points, layer_idx - 1, overhang_points.size());
            area_support::addTower(small_area, tower_roofs);
        }
        return support;
    }
};

TEST_F(SmallSupportTowerTest, OneTowerIfModelLeavesNoRoom)
{
    // The model surrounds the support area, with a hole that is too narrow for a full tower.
    const Shape hole = makeSquare({ 0, 0 }, 2000);
    const Shape model = makeSquare({ 0, 0 }, mmToInt(20)).difference(hole);

    const Shape support = makeTowers(makeSquare({ 0, 0 }, 1000), model);

    EXPECT_EQ(tower_roofs.size(), 1) << "There must be one tower, not another one in the same place for every layer.";
    EXPECT_GT(support.area(), makeSquare({ 0, 0 }, 1000).area()) << "The tower must still grow as far as the model allows.";
    EXPECT_TRUE(support.difference(hole).empty()) << "The tower must stay out of the model.";
}

TEST_F(SmallSupportTowerTest, TowerForEverySeparateArea)
{
    Shape small_areas[]{ makeSquare({ 0, 0 }, 1000), makeSquare({ mmToInt(5), 0 }, 1000), makeSquare({ 0, mmToInt(5) }, 1000) };
    for (const Shape& small_area : small_areas)
    {
        area_support::addTower(small_area, tower_roofs);
    }
    EXPECT_EQ(tower_roofs.size(), 3) << "A tower elsewhere doesn't support this area.";
}

TEST_F(SmallSupportTowerTest, NewTowerAfterFinishedTower)
{
    const Shape small_area = makeSquare({ 0, 0 }, 1000);
    const Shape no_model;
    Shape support;
    area_support::addTower(small_area, tower_roofs);
    for (size_t layer_idx = layer_count; layer_idx > 0 && ! tower_roofs.front().empty(); layer_idx--)
    {
        support = small_area;
        area_support::handleTowers(settings, no_model, support, tower_roofs, overhang_points, layer_idx - 1, overhang_points.size());
    }
    ASSERT_TRUE(tower_roofs.front().empty()) << "With enough room, the tower must be finished before the lowest layer.";
    EXPECT_GE(support.area(), tower_diameter * tower_diameter) << "The finished tower must have its full size.";

    area_support::addTower(small_area, tower_roofs);
    EXPECT_FALSE(tower_roofs.back().empty()) << "A finished tower must not prevent a new one lower down.";
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
