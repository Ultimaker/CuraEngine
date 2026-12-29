// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "WallsComputation.h"

#include <unordered_set>

#include <range/v3/view/join.hpp>
#include <scripta/logger.h>

#include <gtest/gtest.h>

#include "InsetOrderOptimizer.h"
#include "Settings.h"
#include "SliceDataStorage.h"
#include "SliceLayer.h"
#include "SliceLayerPart.h"
#include "Slicer.h"
#include "types/geometry/OpenPolyline.h"
#include "types/geometry/Polygon.h"

#ifdef WALLS_COMPUTATION_TEST_SVG_OUTPUT
#include <cstdlib>

#include "types/SVG.h"
#endif // WALLS_COMPUTATION_TEST_SVG_OUTPUT

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;
/*!
 * Fixture that provides a basis for testing wall computation.
 */
class WallsComputationTest : public testing::Test
{
public:
    /*!
     * Settings to slice with. This is linked in the walls_computation fixture.
     */
    Settings settings;

    /*!
     * WallsComputation instance to test with. The layer index will be 100.
     */
    WallsComputation walls_computation;

    /*!
     * Basic 10x10mm square shape to work with.
     */
    Shape square_shape;

    /*!
     * A rectangle enclosing two triangular holes;
     */
    Shape ff_holes;

    WallsComputationTest()
        : walls_computation(settings, LayerIndex(100))
    {
        square_shape.emplace_back();
        square_shape.back().emplace_back(0, 0);
        square_shape.back().emplace_back(mmToInt(20), 0);
        square_shape.back().emplace_back(mmToInt(20), mmToInt(20));
        square_shape.back().emplace_back(0, mmToInt(20));

        ff_holes.emplace_back();
        ff_holes.back().emplace_back(0, 0);
        ff_holes.back().emplace_back(5000, 0);
        ff_holes.back().emplace_back(5000, 5000);
        ff_holes.back().emplace_back(0, 5000);
        ff_holes.emplace_back();
        ff_holes.back().emplace_back(6000, 9000);
        ff_holes.back().emplace_back(9000, 7500);
        ff_holes.back().emplace_back(6000, 6000);

        // Settings for a simple 2 walls, about as basic as possible.
        settings.add("alternate_extra_perimeter", "false");
        settings.add("fill_outline_gaps", "false");
        settings.add("initial_layer_line_width_factor", "100");
        settings.add("magic_spiralize", "false");
        settings.add("meshfix_maximum_deviation", "0.1");
        settings.add("meshfix_maximum_extrusion_area_deviation", "0.01");
        settings.add("meshfix_fluid_motion_enabled", "false");
        settings.add("meshfix_maximum_resolution", "0.01");
        settings.add("min_wall_line_width", "0.3");
        settings.add("min_bead_width", "0");
        settings.add("min_feature_size", "0");
        settings.add("wall_0_extruder_nr", "0");
        settings.add("wall_0_inset", "0");
        settings.add("wall_x_inset", "0");
        settings.add("wall_line_count", "2");
        settings.add("wall_line_width_0", "0.4");
        settings.add("wall_line_width_x", "0.4");
        settings.add("min_even_wall_line_width", "0.34");
        settings.add("min_odd_wall_line_width", "0.34");
        settings.add("wall_transition_angle", "10");
        settings.add("wall_transition_filter_distance", "1");
        settings.add("wall_transition_filter_deviation", ".2");
        settings.add("wall_transition_length", "1");
        settings.add("wall_x_extruder_nr", "0");
        settings.add("wall_distribution_count", "2");
    }
};

/*!
 * Tests if something is generated in the basic happy case.
 */
TEST_F(WallsComputationTest, GenerateWallsForLayerSinglePart)
{
    auto layers = std::vector<SlicerLayer>(200, SlicerLayer{});
    scripta::setAll(layers);
    SliceLayer layer;
    layer.parts.emplace_back();
    SliceLayerPart& part = layer.parts.back();
    part.outline.push_back(square_shape);

    // Run the test.
    walls_computation.generateWalls(&layer, SectionType::Wall);

    // Verify that something was generated.
    EXPECT_FALSE(part.wall_toolpaths.empty()) << "There must be some walls.";
    EXPECT_GT(part.print_outline.area(), 0) << "The print outline must encompass the outer wall, so it must be more than 0.";
    EXPECT_LE(part.print_outline.area(), square_shape.area()) << "The print outline must stay within the bounds of the original part.";
    EXPECT_GT(part.inner_area.area(), 0)
        << "The inner area must be within the innermost wall. There are not enough walls to fill the entire part, so there is a positive inner area.";
    EXPECT_EQ(layer.parts.size(), 1) << "There is still just 1 part.";
}

/*!
 * Tests if the inner area is properly set.
 */
TEST_F(WallsComputationTest, GenerateWallsZeroWalls)
{
    settings.add("wall_line_count", "0");
    SliceLayer layer;
    layer.parts.emplace_back();
    SliceLayerPart& part = layer.parts.back();
    part.outline.push_back(square_shape);

    // Run the test.
    walls_computation.generateWalls(&layer, SectionType::Wall);

    // Verify that there is still an inner area, outline and parts.
    EXPECT_EQ(part.inner_area.area(), square_shape.area()) << "There are no walls, so the inner area (for infill/skin) needs to be the entire part.";
    EXPECT_EQ(part.print_outline.area(), square_shape.area()) << "There are no walls, so the print outline encompasses the inner area exactly.";
    EXPECT_EQ(part.outline.area(), square_shape.area()) << "The outline is not modified.";
    EXPECT_EQ(layer.parts.size(), 1) << "There is still just 1 part.";
}

/*!
 * Tests if the inner area is properly set.
 */
TEST_F(WallsComputationTest, WallToolPathsGetWeakOrder)
{
    settings.add("wall_line_count", "5");
    SliceLayer layer;
    layer.parts.emplace_back();
    SliceLayerPart& part = layer.parts.back();
    part.outline.push_back(ff_holes);

    // Run the test.
    walls_computation.generateWalls(&layer, SectionType::Wall);

    const bool outer_to_inner = false;
    std::vector<ExtrusionLine> all_paths;
    for (auto& line : part.wall_toolpaths | ranges::views::join)
    {
        all_paths.emplace_back(line);
    }
    auto order = InsetOrderOptimizer::getRegionOrder(all_paths, outer_to_inner);

    // Verify that something was generated.
    EXPECT_FALSE(part.wall_toolpaths.empty()) << "There must be some walls.";
    EXPECT_GT(part.print_outline.area(), 0) << "The print outline must encompass the outer wall, so it must be more than 0.";
    EXPECT_LE(part.print_outline.area(), ff_holes.area()) << "The print outline must stay within the bounds of the original part.";
    EXPECT_GE(part.inner_area.area(), 0) << "The inner area can never have negative area.";
    EXPECT_EQ(layer.parts.size(), 1) << "There is still just 1 part.";

#ifdef WALLS_COMPUTATION_TEST_SVG_OUTPUT
    {
        SVG svg("/tmp/wall_order.svg", AABB(part.outline));
        for (const VariableWidthLines& inset : part.wall_toolpaths)
        {
            for (const ExtrusionLine& line : inset)
            {
                if (line.is_odd)
                {
                    svg.writePolyline(line.toPolygon(), SVG::Color::Yellow);
                    svg.writePoints(line.toPolygon(), true);
                }
                else
                    svg.writePolygon(line.toPolygon(), SVG::Color::Green);
            }
        }
        svg.writePolygons(part.outline, SVG::Color::Red);
        svg.writePolygons(part.inner_area, SVG::Color::Yellow);
        svg.nextLayer();
        for (auto [first, second] : order)
        {
            if (! second->is_odd)
                svg.writeArrow(first->front().p, (++second->begin())->p, SVG::Color::Blue);
        }
        svg.nextLayer();
        for (auto [first, second] : order)
        {
            if (second->is_odd)
                svg.writeArrow(first->front().p, (++second->begin())->p, SVG::Color::Magenta);
        }
    }
#endif // WALLS_COMPUTATION_TEST_SVG_OUTPUT

    size_t n_paths = 0;
    for (auto& lines : part.wall_toolpaths)
    {
        for (auto& line : lines)
        {
            if (! line.empty())
            {
                n_paths++;
            }
        }
    }
    EXPECT_GT(order.size(), 0) << "There should be ordered pairs!";
    std::unordered_set<const ExtrusionLine*> has_order_info(part.wall_toolpaths.size());
    for (auto [from, to] : order)
    {
        has_order_info.emplace(from);
        has_order_info.emplace(to);
    }
    EXPECT_EQ(has_order_info.size(), n_paths) << "Every path should have order information.";
}

TEST_F(WallsComputationTest, RegionOrderMultiHoleTieBreakingAndDirection)
{
    auto make_square = [](coord_t min_x, coord_t min_y, coord_t max_x, coord_t max_y, size_t inset_idx)
    {
        ExtrusionLine line(inset_idx, false, true);
        line.emplace_back(Point2LL(min_x, min_y), 400, inset_idx);
        line.emplace_back(Point2LL(max_x, min_y), 400, inset_idx);
        line.emplace_back(Point2LL(max_x, max_y), 400, inset_idx);
        line.emplace_back(Point2LL(min_x, max_y), 400, inset_idx);
        return line;
    };

    // Nested structure: outer_0 (outer wall) -> inner_1 (middle wall) -> hole_outer_0 (outer wall of hole)
    // Plus a second hole inside outer_0: outer_0 -> inner_2 -> hole2_outer_0.
    // inner_1 is distance 1 from both outer_0 and hole_outer_0; outer_0 comes first in vector, so outer_0 wins tie.
    std::vector<ExtrusionLine> lines;
    lines.push_back(make_square(0, 0, 100000, 100000, 0)); // 0: outer perimeter (outer wall)
    lines.push_back(make_square(1000, 1000, 99000, 99000, 1)); // 1: inner wall of perimeter
    lines.push_back(make_square(10000, 10000, 40000, 40000, 1)); // 2: inner wall around hole 1
    lines.push_back(make_square(12000, 12000, 38000, 38000, 0)); // 3: hole 1 outer wall
    lines.push_back(make_square(60000, 10000, 90000, 40000, 1)); // 4: inner wall around hole 2
    lines.push_back(make_square(62000, 12000, 88000, 38000, 0)); // 5: hole 2 outer wall

    const auto order_o2i = InsetOrderOptimizer::getRegionOrder(lines, true);
    EXPECT_EQ(order_o2i.size(), 3);
    auto has_edge = [](const InsetOrderOptimizer::value_type& map, const ExtrusionLine* from, const ExtrusionLine* to)
    {
        auto [b, e] = map.equal_range(from);
        for (auto it = b; it != e; ++it)
        {
            if (it->second == to)
            {
                return true;
            }
        }
        return false;
    };
    EXPECT_TRUE(has_edge(order_o2i, &lines[0], &lines[1]));
    EXPECT_TRUE(has_edge(order_o2i, &lines[3], &lines[2]));
    EXPECT_TRUE(has_edge(order_o2i, &lines[5], &lines[4]));

    const auto order_i2o = InsetOrderOptimizer::getRegionOrder(lines, false);
    EXPECT_EQ(order_i2o.size(), 3);
    EXPECT_TRUE(has_edge(order_i2o, &lines[1], &lines[0]));
    EXPECT_TRUE(has_edge(order_i2o, &lines[2], &lines[3]));
    EXPECT_TRUE(has_edge(order_i2o, &lines[4], &lines[5]));
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
