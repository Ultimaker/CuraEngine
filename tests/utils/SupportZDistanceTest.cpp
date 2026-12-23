// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../arcus/MockCommunication.h"
#include "Application.h"
#include "Mesh.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "types/Coord_t.h"
#include "types/LayerPositions.h"
#include "types/geometry/AABB.h"
#include "utils/area_support.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*!
 * Tests the vertical distance between normal support and the model, for support between two plates with adaptive layers.
 */
TEST(SupportZDistanceTest, SupportBetweenPlates)
{
    Application::getInstance().startThreadPool();
    Application::getInstance().communication_ = std::make_shared<testing::NiceMock<MockCommunication>>();
    Application::getInstance().current_slice_ = std::make_shared<Slice>(1);
    Scene& scene = Application::getInstance().current_slice_->scene;
    std::ifstream file(std::filesystem::path(__FILE__).parent_path().parent_path().append("test_default_settings.txt"));
    for (std::string line; std::getline(file, line);)
    {
        const size_t separator = line.find('=');
        scene.settings.add(line.substr(0, separator), line.substr(separator + 1));
    }
    scene.settings.add("layer_height", "0.2");
    scene.settings.add("support_bottom_distance", "0.3");
    scene.settings.add("support_bottom_enable", "false");
    scene.settings.add("support_enable", "true");
    scene.settings.add("support_top_distance", "0.3");
    scene.settings.add("support_type", "everywhere");
    scene.settings.add("support_wall_thickness", "0");
    scene.extruders.emplace_back(0, &scene.settings);
    scene.current_mesh_group = scene.mesh_groups.begin();

    constexpr size_t bottom_plate_end = 5; // The top of the bottom plate is at 1.5 mm.
    constexpr size_t top_plate_start = 18; // The bottom of the top plate is at 3.8 mm.
    std::vector<coord_t> layer_heights(10, 300);
    layer_heights.resize(25, 100);

    Mesh mesh(scene.settings);
    SliceDataStorage storage;
    storage.print_layer_count = layer_heights.size();
    storage.support.supportLayers.resize(layer_heights.size());
    storage.layer_positions = LayerPositions(200, layer_heights);
    storage.meshes.push_back(std::make_shared<SliceMeshStorage>(&mesh, layer_heights.size()));
    for (size_t layer_idx = 0; layer_idx < layer_heights.size(); layer_idx++)
    {
        if (layer_idx < bottom_plate_end || layer_idx >= top_plate_start)
        {
            SliceLayerPart& part = storage.meshes.front()->layers[layer_idx].parts.emplace_back();
            const coord_t margin = layer_idx < bottom_plate_end ? mmToInt(5) : 0; // All support rests on the bottom plate.
            part.outline.push_back(AABB({ -margin, -margin }, { mmToInt(20) + margin, mmToInt(20) + margin }).toPolygon());
            part.print_outline = part.outline;
        }
    }

    area_support::generateOverhangAreas(storage);
    area_support::generateSupportAreas(storage);

    for (size_t layer_idx = bottom_plate_end; layer_idx < top_plate_start; layer_idx++)
    {
        const bool has_support = ! storage.support.supportLayers[layer_idx].support_infill_parts.empty();
        EXPECT_EQ(has_support, layer_idx >= 6 && layer_idx <= 14) << "The support has to be between 1.8 and 3.5 mm. This is layer " << layer_idx;
    }

    Application::getInstance().communication_ = nullptr;
    Application::getInstance().current_slice_ = nullptr;
}

// NOLINTEND(*-magic-numbers)
} // namespace curaengine
