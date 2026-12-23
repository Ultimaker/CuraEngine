// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "Application.h"
#include "Mesh.h"
#include "SkinInfillAreaComputation.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "SupportInfillPart.h"
#include "types/Coord_t.h"
#include "types/geometry/AABB.h"
#include "types/geometry/SingleShape.h"
#include "utils/area_support.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*!
 * Tests the height of the top of an object that gets the full density. The parameter is the height of the layers, in micrometers, while the nominal layer height is always 200
 * micrometers.
 */
class GradualDensityTest : public testing::TestWithParam<coord_t>
{
public:
    static constexpr size_t layer_count = 20;
    static constexpr coord_t step_height = 600;

    std::unique_ptr<Mesh> mesh;
    std::unique_ptr<SliceDataStorage> storage;
    SingleShape square;

    void SetUp() override
    {
        Application::getInstance().startThreadPool();
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);

        Scene& scene = Application::getInstance().current_slice_->scene;
        std::ifstream file(std::filesystem::path(__FILE__).parent_path().parent_path().append("test_default_settings.txt"));
        for (std::string line; std::getline(file, line);)
        {
            const size_t separator = line.find('=');
            scene.settings.add(line.substr(0, separator), line.substr(separator + 1));
        }
        scene.settings.add("adaptive_layer_height_enabled", "true");
        scene.settings.add("gradual_infill_step_height", "0.6");
        scene.settings.add("gradual_infill_steps", "1");
        scene.settings.add("gradual_support_infill_step_height", "0.6");
        scene.settings.add("gradual_support_infill_steps", "1");
        scene.settings.add("infill_extruder_nr", "0");
        scene.settings.add("initial_bottom_layers", "0");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("top_layers", "0");
        scene.extruders.emplace_back(0, &scene.settings);
        scene.current_mesh_group = scene.mesh_groups.begin();

        mesh = std::make_unique<Mesh>(scene.settings);
        storage = std::make_unique<SliceDataStorage>();
        storage->print_layer_count = layer_count;
        storage->support.supportLayers.resize(layer_count);
        storage->meshes.push_back(std::make_shared<SliceMeshStorage>(mesh.get(), layer_count));
        for (SliceLayer& layer : storage->meshes.front()->layers)
        {
            layer.thickness = GetParam();
        }
        square.push_back(AABB({ 0, 0 }, { mmToInt(20), mmToInt(20) }).toPolygon());
    }

    void TearDown() override
    {
        storage.reset();
        mesh.reset();
        Application::getInstance().current_slice_ = nullptr;
    }
};

INSTANTIATE_TEST_SUITE_P(LayerHeights, GradualDensityTest, testing::Values(100, 200, 300));

TEST_P(GradualDensityTest, InfillWithAdaptiveLayers)
{
    SliceMeshStorage& model = *storage->meshes.front();
    for (SliceLayer& layer : model.layers)
    {
        SliceLayerPart& part = layer.parts.emplace_back();
        part.boundaryBox = AABB(square);
        part.infill_area = square;
    }

    SkinInfillAreaComputation::generateGradualInfill(model);

    for (size_t layer_idx = 0; layer_idx < layer_count; layer_idx++)
    {
        const bool is_sparse = model.layers[layer_idx].parts.front().infill_area_per_combine_per_density.size() > 1;
        EXPECT_EQ(is_sparse, (layer_count - layer_idx) * GetParam() > step_height) << "Layer " << layer_idx;
    }
}

TEST_P(GradualDensityTest, SupportWithAdaptiveLayers)
{
    constexpr bool use_fractional_config = false;
    for (SupportLayer& layer : storage->support.supportLayers)
    {
        layer.support_infill_parts.emplace_back(square, mmToInt(0.4), use_fractional_config);
    }

    area_support::generateGradualSupport(*storage);

    for (size_t layer_idx = 0; layer_idx < layer_count; layer_idx++)
    {
        const bool is_sparse = storage->support.supportLayers[layer_idx].support_infill_parts.front().infill_area_per_combine_per_density_.size() > 1;
        EXPECT_EQ(is_sparse, (layer_count - layer_idx) * GetParam() > step_height) << "Layer " << layer_idx;
    }
}

// NOLINTEND(*-magic-numbers)
} // namespace curaengine
