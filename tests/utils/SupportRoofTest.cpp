// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <memory>
#include <vector>

#include <gtest/gtest.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "Mesh.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "types/Coord_t.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "utils/area_support.h"
#include "utils/polygon_utils.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*!
 * Tests which support stays normal support when the support roof is generated. The roof is 4 layers thick.
 */
class SupportRoofTest : public testing::Test
{
public:
    static constexpr size_t layer_count = 40;
    static constexpr coord_t layer_height = 200;
    static constexpr coord_t width = 10000; //!< The width of the support, and of the model above it.

    std::unique_ptr<SliceDataStorage> storage;
    std::unique_ptr<Mesh> mesh;
    std::unique_ptr<SliceMeshStorage> model;
    std::vector<Shape> support{ layer_count }; //!< The normal support on each layer.

    void SetUp() override
    {
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);
        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.settings.add("anti_overhang_mesh", "false");
        scene.settings.add("cutting_mesh", "false");
        scene.settings.add("infill_mesh", "false");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("machine_center_is_zero", "false");
        scene.settings.add("machine_depth", "200");
        scene.settings.add("machine_height", "200");
        scene.settings.add("machine_width", "200");
        scene.settings.add("minimum_roof_area", "0");
        scene.settings.add("support_roof_extruder_nr", "0");
        scene.settings.add("support_roof_height", "0.8");
        scene.settings.add("support_roof_line_width", "0.4");
        scene.settings.add("support_roof_offset", "0");

        scene.extruders.emplace_back(0, &scene.settings);

        storage = std::make_unique<SliceDataStorage>();
        storage->support.supportLayers.resize(layer_count);
        mesh = std::make_unique<Mesh>(scene.settings);
        model = std::make_unique<SliceMeshStorage>(mesh.get(), layer_count);
    }

    //! Makes a rectangle that is as deep as the support.
    static Shape makeRectangle(const coord_t left, const coord_t right)
    {
        Shape result;
        Polygon& rectangle = result.newLine();
        rectangle.emplace_back(left, 0);
        rectangle.emplace_back(right, 0);
        rectangle.emplace_back(right, width);
        rectangle.emplace_back(left, width);
        return result;
    }

    //! Makes a disc in the middle of the support.
    static Shape makeDisc(const coord_t radius, const size_t steps)
    {
        Shape result;
        result.push_back(polygon_utils::makeDisc({ width / 2, width / 2 }, radius, steps));
        return result;
    }

    void addModel(const size_t layer_idx, const Shape& outline)
    {
        model->layers[layer_idx].parts.emplace_back().print_outline = outline;
    }

    /*!
     * Generates the support roof, and checks that all support is still there, either as roof or as normal support.
     * \param first_layer The lowest layer to check.
     */
    void expectNoSupportLost(const size_t first_layer)
    {
        const std::vector<Shape> original_support = support;
        area_support::generateSupportRoof(*storage, *model, support);
        for (size_t layer_idx = first_layer; layer_idx < layer_count; ++layer_idx)
        {
            const Shape lost = original_support[layer_idx].difference(support[layer_idx]).difference(storage->support.supportLayers[layer_idx].support_roof);
            EXPECT_TRUE(lost.offset(-10).empty()) << "There is support missing on layer " << layer_idx << ".";
        }
    }
};

TEST_F(SupportRoofTest, KeepSupportOnTopOfThinPart)
{
    model->settings.add("support_top_distance", "0.2");
    constexpr size_t thin_part_bottom = 10;
    constexpr size_t thin_part_top = 12; // Thinner than the support roof.
    for (size_t layer_idx = 0; layer_idx < 29; ++layer_idx)
    {
        if (layer_idx >= thin_part_bottom && layer_idx <= thin_part_top)
        {
            addModel(layer_idx, makeRectangle(0, width / 2));
        }
        // The support keeps a distance of 1 layer below and above the thin part.
        const bool near_thin_part = layer_idx + 1 >= thin_part_bottom && layer_idx <= thin_part_top + 1;
        support[layer_idx] = makeRectangle(near_thin_part ? width / 2 + 200 : 0, width);
    }
    addModel(29, makeRectangle(0, width));

    expectNoSupportLost(thin_part_bottom);
    EXPECT_FALSE(storage->support.supportLayers[thin_part_bottom - 2].support_roof.empty()) << "There must be a roof below the thin part.";
}

TEST_F(SupportRoofTest, KeepSupportOnTopOfSlope)
{
    model->settings.add("support_top_distance", "0");
    for (size_t layer_idx = 0; layer_idx < 29; ++layer_idx)
    {
        // A cone, with an upward facing slope of 45 degrees that is touched by the support. Like in a real print, the outlines don't match exactly.
        const coord_t radius = 7000 - static_cast<coord_t>(layer_idx) * layer_height;
        addModel(layer_idx, makeDisc(radius, 100));
        support[layer_idx] = makeRectangle(0, width).difference(makeDisc(radius, 73));
    }
    addModel(29, makeRectangle(0, width));

    expectNoSupportLost(0);
}

TEST_F(SupportRoofTest, RemoveSupportBetweenRoofAndModel)
{
    model->settings.add("support_top_distance", "0.4");
    addModel(10, makeRectangle(0, width / 2));
    for (size_t layer_idx = 0; layer_idx < 10; ++layer_idx)
    {
        support[layer_idx] = makeRectangle(0, width);
    }

    area_support::generateSupportRoof(*storage, *model, support);

    const Shape& roof = storage->support.supportLayers[8].support_roof; // 2 layers below the model.
    EXPECT_GT(roof.area(), makeRectangle(0, width / 2).area()) << "The roof must be a bit wider than the model.";
    EXPECT_TRUE(support[9].intersection(roof).empty()) << "There must be no normal support on top of the roof.";
    EXPECT_GT(support[9].area(), 0) << "The support next to the roof must stay.";
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
