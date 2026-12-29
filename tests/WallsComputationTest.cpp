// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "WallsComputation.h"

#include <memory>
#include <unordered_set>
#include <utility>

#include <range/v3/view/join.hpp>
#include <scripta/logger.h>

#include <gtest/gtest.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "InsetOrderOptimizer.h"
#include "Mesh.h"
#include "Settings.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayer.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "Slicer.h"
#include "infill/lightning/LightningGenerator.h"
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

TEST_F(WallsComputationTest, LightningIgnoresOnlyTheAlternateExtraWall)
{
    // Inspect the new overhangs before they are mixed with branches propagated from higher layers.
    struct TestLightningGenerator : infill::lightning::LightningGenerator
    {
        using LightningGenerator::LightningGenerator;
        using LightningGenerator::overhang_per_layer;
    };

    settings.add("alternate_extra_perimeter", "true");
    settings.add("cutting_mesh", "false");
    settings.add("anti_overhang_mesh", "false");
    settings.add("infill_mesh", "false");
    settings.add("infill_extruder_nr", "0");
    settings.add("infill_wall_line_count", "0");
    settings.add("infill_line_width", "0.4");
    settings.add("infill_line_distance", "5");
    settings.add("layer_height", "0.1");
    settings.add("lightning_infill_overhang_angle", "45");
    settings.add("lightning_infill_prune_angle", "40");
    settings.add("lightning_infill_straightening_angle", "40");
    auto& slice = Application::getInstance().current_slice_;
    const auto previous_slice = std::exchange(slice, std::make_shared<Slice>(1));
    slice->scene.extruders.emplace_back(0, &settings);
    Mesh mesh(settings);
    SliceMeshStorage storage(&mesh, 2);

    const auto make_layer = [&](const size_t index, const coord_t inset)
    {
        auto& layer = storage.layers[index];
        layer.parts.clear();
        layer.parts.emplace_back().outline = SingleShape{ square_shape.offset(-inset) };
        WallsComputation(storage.settings, LayerIndex(index)).generateWalls(&layer, SectionType::Wall);
        auto& part = layer.parts.front();
        part.infill_area = part.inner_area;
    };

    // At 45 degrees the wall supports a 0.1 mm step, even when the next layer adds a 0.4 mm wall.
    make_layer(0, 0);
    make_layer(1, mmToInt(0.05));
    EXPECT_TRUE(storage.layers[1].parts.front().hasWallAtInsetIndex(2));
    EXPECT_TRUE(TestLightningGenerator(storage).overhang_per_layer.front().empty());

    storage.settings.add("infill_wall_line_count", "1");
    EXPECT_TRUE(TestLightningGenerator(storage).overhang_per_layer.front().empty());
    storage.settings.add("infill_wall_line_count", "0");

    // A 0.3 mm band of skin just inside the three walls must still be supported.
    auto& upper = storage.layers[1].parts.front();
    upper.infill_area = upper.inner_area.offset(-mmToInt(0.3));
    EXPECT_TRUE(TestLightningGenerator(storage).overhang_per_layer.front().inside(Point2LL(mmToInt(1.4), mmToInt(10))));

    // A 0.3 mm step needs support beyond the normal two walls and the 0.1 mm allowance.
    make_layer(1, mmToInt(0.3));
    EXPECT_TRUE(TestLightningGenerator(storage).overhang_per_layer.front().inside(Point2LL(mmToInt(1), mmToInt(10))));

    // Spiralized bottoms add five more walls. Inset 2 is buried, so keep the overhang at the innermost wall.
    storage.settings.add("magic_spiralize", "true");
    storage.settings.add("initial_bottom_layers", "2");
    storage.settings.add("support_enable", "false");
    make_layer(0, 0);
    make_layer(1, mmToInt(0.05));
    EXPECT_TRUE(storage.layers[1].parts.front().hasWallAtInsetIndex(7));
    EXPECT_TRUE(TestLightningGenerator(storage).overhang_per_layer.front().inside(Point2LL(mmToInt(3), mmToInt(10))));
    slice = previous_slice;
}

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

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
