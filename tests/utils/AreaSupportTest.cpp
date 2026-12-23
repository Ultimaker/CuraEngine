// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <gtest/gtest.h>

#include "Settings.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "utils/area_support.h"

namespace curaengine
{
using namespace types::geometry;

// NOLINTBEGIN(*-magic-numbers)
TEST(AreaSupportTest, TowerCannotGrowAcrossAnUnprintableLayer)
{
    Settings settings;
    settings.add("layer_height", "0.2");
    settings.add("support_line_width", "0.4");
    settings.add("support_tower_diameter", "3");
    settings.add("support_tower_roof_angle", "65");

    const Shape blocked(Polygon({ { 0, 0 }, { 2000, 0 }, { 2000, 2000 }, { 0, 2000 } }, false));
    const Shape printable(Polygon({ { 4000, 0 }, { 6000, 0 }, { 6000, 2000 }, { 4000, 2000 } }, false));
    std::vector<Shape> roofs{ blocked, printable };
    std::vector<std::vector<Shape>> overhangs(6);
    // A new 0.6 mm overhang needs to grow before it reaches printable width.
    overhangs[4].emplace_back(Polygon({ { 8000, 0 }, { 8600, 0 }, { 8600, 600 }, { 8000, 600 } }, false));

    // X/Y clearance leaves two 0.2 mm strips of the first roof and 1.5 mm of the second.
    const Shape clearance(Polygon({ { -500, 200 }, { 4500, 200 }, { 4500, 1800 }, { -500, 1800 } }, false));
    constexpr types::coord_t half_min_feature_width = 350;
    Shape layer;
    utils::area_support::handleTowers(settings, clearance, half_min_feature_width, layer, roofs, overhangs, 3, overhangs.size());

    // Below the wall, the blocked roof must not reappear. The other two should grow.
    Shape below;
    utils::area_support::handleTowers(settings, {}, half_min_feature_width, below, roofs, overhangs, 2, overhangs.size());
    EXPECT_TRUE(below.intersection(blocked).empty());
    EXPECT_TRUE(below.inside({ 6100, 1000 }));
    EXPECT_TRUE(below.inside({ 8700, 300 }));
}
// NOLINTEND(*-magic-numbers)

} // namespace curaengine
