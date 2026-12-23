// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <numbers>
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
 * Tests the distance between a model and the support below its sloped overhang. The parameter is whether support meshes are dropped down.
 */
class SupportMeshDistanceTest : public testing::TestWithParam<bool>
{
public:
    static constexpr size_t layer_count = 45; //!< The number of layers of the model.
    static constexpr size_t first_sloped_layer = 20; //!< The first layer that overhangs the layer below.
    static constexpr size_t last_sloped_layer = 40; //!< The last layer that overhangs the layer below.
    static constexpr coord_t layer_height = 200; //!< The height of each layer, in micrometers.
    static constexpr coord_t xy_distance = 1200; //!< The regular X/Y distance of the support, in micrometers.

    Settings* settings{ nullptr }; //!< The settings that everything in the scene inherits from.
    std::vector<std::unique_ptr<Mesh>> meshes; //!< The meshes that the storage was made for, which own the settings.

    void SetUp() override
    {
        Application::getInstance().startThreadPool();
        Application::getInstance().communication_ = std::make_shared<testing::NiceMock<MockCommunication>>();
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);

        Scene& scene = Application::getInstance().current_slice_->scene;
        settings = &scene.settings;
        std::ifstream file(std::filesystem::path(__FILE__).parent_path().parent_path().append("test_default_settings.txt"));
        for (std::string line; std::getline(file, line);)
        {
            const size_t separator = line.find('=');
            settings->add(line.substr(0, separator), line.substr(separator + 1));
        }
        settings->add("layer_height", "0.2");
        settings->add("support_angle", "50");
        settings->add("support_bottom_enable", "false");
        settings->add("support_offset", "0");
        settings->add("support_top_distance", "0.2");
        settings->add("support_type", "everywhere");
        settings->add("support_wall_thickness", "0");
        settings->add("support_xy_distance", "1.2");
        settings->add("support_xy_distance_overhang", "0.2");

        scene.extruders.emplace_back(0, settings);
        scene.current_mesh_group = scene.mesh_groups.begin();
    }

    void TearDown() override
    {
        Application::getInstance().communication_ = nullptr;
        Application::getInstance().current_slice_ = nullptr;
    }

    /*!
     * Gets how far the model reaches in the X direction. The model has a vertical wall with an overhang of 60 degrees above it.
     */
    static coord_t getModelEdge(const size_t layer_idx)
    {
        const size_t sloped_layers = std::clamp(layer_idx, first_sloped_layer, last_sloped_layer) - first_sloped_layer;
        return mmToInt(10) + std::llround(sloped_layers * layer_height * std::numbers::sqrt3);
    }

    static Polygon makeRectangle(const coord_t min_x, const coord_t max_x)
    {
        Polygon rectangle;
        rectangle.emplace_back(min_x, 0);
        rectangle.emplace_back(max_x, 0);
        rectangle.emplace_back(max_x, mmToInt(20));
        rectangle.emplace_back(min_x, mmToInt(20));
        return rectangle;
    }

    SliceMeshStorage& addMesh(SliceDataStorage& storage)
    {
        meshes.push_back(std::make_unique<Mesh>(*settings));
        storage.meshes.push_back(std::make_shared<SliceMeshStorage>(meshes.back().get(), layer_count));
        return *storage.meshes.back();
    }

    /*!
     * Generates support for the model, and gets the distance between the model and the support on each of the sloped layers.
     * \param use_support_mesh Whether to support the model with a support mesh that overlaps with it, rather than with automatic support.
     */
    std::vector<coord_t> getSupportDistances(const bool use_support_mesh)
    {
        settings->add("support_enable", use_support_mesh ? "false" : "true");
        SliceDataStorage storage;
        storage.print_layer_count = layer_count;
        storage.support.supportLayers.resize(layer_count);

        if (use_support_mesh)
        {
            SliceMeshStorage& support_mesh = addMesh(storage);
            support_mesh.settings.add("support_mesh", "true");
            support_mesh.settings.add("support_mesh_drop_down", GetParam() ? "true" : "false");
        }
        addMesh(storage); // An empty model, to test that support meshes keep their distance from every model.
        SliceMeshStorage& model = addMesh(storage);

        for (size_t layer_idx = 0; layer_idx < layer_count; layer_idx++)
        {
            SliceLayerPart& part = model.layers[layer_idx].parts.emplace_back();
            part.outline.push_back(makeRectangle(0, getModelEdge(layer_idx)));
            part.print_outline = part.outline;

            if (use_support_mesh)
            {
                SupportLayer& support_layer = storage.support.supportLayers[layer_idx];
                (GetParam() ? support_layer.support_mesh_drop_down : support_layer.support_mesh).push_back(makeRectangle(mmToInt(5), getModelEdge(last_sloped_layer)));
            }
        }

        area_support::generateOverhangAreas(storage);
        area_support::generateSupportAreas(storage);

        std::vector<coord_t> distances;
        for (size_t layer_idx = first_sloped_layer + 1; layer_idx < last_sloped_layer - 5; layer_idx++)
        {
            coord_t support_edge = std::numeric_limits<coord_t>::max();
            for (const SupportInfillPart& part : storage.support.supportLayers[layer_idx].support_infill_parts)
            {
                support_edge = std::min(support_edge, AABB(part.outline_).min_.X);
            }
            distances.push_back(support_edge - getModelEdge(layer_idx));
        }
        return distances;
    }
};

INSTANTIATE_TEST_SUITE_P(
    DropDown,
    SupportMeshDistanceTest,
    testing::Bool(),
    [](const testing::TestParamInfo<bool>& info)
    {
        return info.param ? "Enabled" : "Disabled";
    });

/*!
 * Tests that support meshes get as close to sloped overhangs as automatic support does, if the Z distance has priority.
 */
TEST_P(SupportMeshDistanceTest, ZOverridesXY)
{
    settings->add("support_xy_overrides_z", "z_overrides_xy");

    const std::vector<coord_t> automatic_distances = getSupportDistances(false);
    const std::vector<coord_t> support_mesh_distances = getSupportDistances(true);

    ASSERT_EQ(automatic_distances.size(), support_mesh_distances.size());
    for (size_t i = 0; i < automatic_distances.size(); i++)
    {
        EXPECT_GT(automatic_distances[i], 0);
        EXPECT_LT(automatic_distances[i], xy_distance);
        EXPECT_NEAR(support_mesh_distances[i], automatic_distances[i], 10) << "On layer " << first_sloped_layer + 1 + i;
    }
}

/*!
 * Tests that support meshes keep the regular X/Y distance, if that has priority.
 */
TEST_P(SupportMeshDistanceTest, XYOverridesZ)
{
    settings->add("support_xy_overrides_z", "xy_overrides_z");

    for (const coord_t distance : getSupportDistances(true))
    {
        EXPECT_NEAR(distance, xy_distance, 10);
    }
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
