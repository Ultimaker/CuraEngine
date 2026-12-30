// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <functional>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../arcus/MockCommunication.h"
#include "Application.h"
#include "ExtruderTrain.h"
#include "Mesh.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "types/Coord_t.h"
#include "types/geometry/AABB.h"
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
 * Tests the stair steps of normal support, without a distance between the support and the model below it.
 */
class SupportStairStepTest : public testing::Test
{
public:
    static constexpr size_t layer_count = 30; //!< The number of layers of the model.
    static constexpr size_t step_layer_count = 3; //!< The number of layers of each stair step.
    static constexpr coord_t slope_per_layer = 500; //!< How far the slopes move inwards on each layer, in micrometers.

    void SetUp() override
    {
        Application& application = Application::getInstance();
        application.startThreadPool();
        application.communication_ = std::make_shared<testing::NiceMock<MockCommunication>>();
        application.current_slice_ = std::make_shared<Slice>(1);

        Scene& scene = application.current_slice_->scene;
        std::ifstream file(std::filesystem::path(__FILE__).parent_path().parent_path().append("test_default_settings.txt"));
        ASSERT_TRUE(file);
        for (std::string line; std::getline(file, line);)
        {
            const size_t separator = line.find('=');
            scene.settings.add(line.substr(0, separator), line.substr(separator + 1));
        }
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("support_enable", "true");
        scene.settings.add("support_type", "everywhere");
        scene.settings.add("support_top_distance", "0");
        scene.settings.add("support_bottom_distance", "0");
        scene.settings.add("support_bottom_stair_step_height", "0.4");
        scene.settings.add("support_bottom_enable", "false");
        scene.settings.add("support_roof_enable", "false");
        scene.settings.add("support_offset", "0");
        scene.settings.add("support_wall_thickness", "0");
        scene.settings.add("support_xy_distance", "0");
        scene.settings.add("support_xy_distance_overhang", "0");

        scene.extruders.emplace_back(0, &scene.settings);
        scene.current_mesh_group = scene.mesh_groups.begin();
    }

    void TearDown() override
    {
        Application::getInstance().communication_ = nullptr;
        Application::getInstance().current_slice_ = nullptr;
    }

    static Shape makeRectangle(const coord_t min_x, const coord_t max_x)
    {
        Shape result;
        Polygon& rectangle = result.newLine();
        rectangle.emplace_back(min_x, 0);
        rectangle.emplace_back(max_x, 0);
        rectangle.emplace_back(max_x, mmToInt(20));
        rectangle.emplace_back(min_x, mmToInt(20));
        return result;
    }

    /*!
     * Generates support for a model.
     * \param get_outline Gets the outline of the model on a layer.
     * \return The support on each layer.
     */
    static std::vector<Shape> generateSupport(const std::function<Shape(size_t)>& get_outline)
    {
        Mesh mesh(Application::getInstance().current_slice_->scene.settings);
        SliceDataStorage storage;
        storage.print_layer_count = layer_count;
        storage.support.supportLayers.resize(layer_count);
        storage.meshes.push_back(std::make_shared<SliceMeshStorage>(&mesh, layer_count));
        for (size_t layer_idx = 0; layer_idx < layer_count; layer_idx++)
        {
            for (const SingleShape& outline : get_outline(layer_idx).splitIntoParts())
            {
                SliceLayerPart& part = storage.meshes.front()->layers[layer_idx].parts.emplace_back();
                part.outline = outline;
                part.print_outline = outline;
            }
        }

        area_support::generateOverhangAreas(storage);
        area_support::generateSupportAreas(storage);

        std::vector<Shape> support(layer_count);
        for (size_t layer_idx = 0; layer_idx < layer_count; layer_idx++)
        {
            for (const SupportInfillPart& part : storage.support.supportLayers[layer_idx].support_infill_parts)
            {
                support[layer_idx].push_back(part.outline_);
            }
        }
        return support;
    }
};

/*!
 * Tests that there is support right below all of a flat plate. The sides of the plate slope inwards, so stair steps are used for support that stands on top of it.
 */
TEST_F(SupportStairStepTest, SupportBelowFlatPlate)
{
    // Start the plate at each of the layers of a stair step.
    for (size_t plate_layer = 15; plate_layer < 15 + step_layer_count; plate_layer++)
    {
        const std::vector<Shape> support = generateSupport(
            [plate_layer](const size_t layer_idx) -> Shape
            {
                if (layer_idx < plate_layer)
                {
                    return {};
                }
                const coord_t inset = static_cast<coord_t>(layer_idx - plate_layer) * slope_per_layer;
                return makeRectangle(inset, mmToInt(20) - inset);
            });

        for (size_t layer_idx = 0; layer_idx < plate_layer; layer_idx++)
        {
            EXPECT_NEAR(intToMm2(support[layer_idx].area()), 20 * 20, 1) << "Hole in the support on layer " << layer_idx << " below a plate that starts at layer " << plate_layer;
        }
    }
}

/*!
 * Tests that support standing on a slope has stair steps.
 */
TEST_F(SupportStairStepTest, StepsOnSlope)
{
    const auto get_slope_edge = [](const size_t layer_idx)
    {
        return mmToInt(12) - static_cast<coord_t>(layer_idx) * slope_per_layer;
    };
    const std::vector<Shape> support = generateSupport(
        [&get_slope_edge](const size_t layer_idx)
        {
            return makeRectangle(0, layer_idx < 15 ? get_slope_edge(layer_idx) : mmToInt(20));
        });

    // The lowest layer of each step follows the slope. The other layers all end at the same place.
    for (size_t step = 0; step < 4; step++)
    {
        const size_t lowest_layer = step * step_layer_count;
        EXPECT_NEAR(AABB(support[lowest_layer]).min_.X, get_slope_edge(lowest_layer), 10) << "On layer " << lowest_layer;
        for (size_t layer_idx = lowest_layer + 1; layer_idx < lowest_layer + step_layer_count; layer_idx++)
        {
            EXPECT_NEAR(AABB(support[layer_idx]).min_.X, get_slope_edge(lowest_layer + 1), 10) << "On layer " << layer_idx;
        }
    }
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
