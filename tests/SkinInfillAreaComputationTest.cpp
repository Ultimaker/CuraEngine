// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "SkinInfillAreaComputation.h"

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <tuple>

#include <gtest/gtest.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "Mesh.h"
#include "Scene.h"
#include "Slice.h"
#include "SliceLayer.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "types/Coord_t.h"
#include "types/geometry/AABB.h"
#include "types/geometry/SingleShape.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;

/*!
 * Tests which infill patterns get divided into areas of different densities if the gradual infill setting is not 0.
 * The parameters are the infill pattern and the number of densities that its infill should have.
 */
class GradualInfillPatternTest : public testing::TestWithParam<std::tuple<std::string, size_t>>
{
protected:
    void SetUp() override
    {
        Application::getInstance().startThreadPool();
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);

        Scene& scene = Application::getInstance().current_slice_->scene;
        std::ifstream file(std::filesystem::path(__FILE__).parent_path().append("test_default_settings.txt"));
        for (std::string line; std::getline(file, line);)
        {
            const size_t separator = line.find('=');
            scene.settings.add(line.substr(0, separator), line.substr(separator + 1));
        }
        scene.settings.add("gradual_infill_step_height", "0.6");
        scene.settings.add("gradual_infill_steps", "2");
        scene.settings.add("infill_extruder_nr", "0");
        scene.settings.add("infill_pattern", std::get<0>(GetParam()));
        scene.settings.add("initial_bottom_layers", "0");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("top_layers", "0");
        scene.extruders.emplace_back(0, &scene.settings);
    }

    void TearDown() override
    {
        Application::getInstance().current_slice_.reset();
    }
};

INSTANTIATE_TEST_SUITE_P(
    Patterns,
    GradualInfillPatternTest,
    testing::Values(
        std::make_tuple("grid", 3),
        std::make_tuple("cubic", 3),
        std::make_tuple("zigzag", 3),
        std::make_tuple("cubicsubdiv", 1),
        std::make_tuple("cross", 1),
        std::make_tuple("cross_3d", 1),
        std::make_tuple("lightning", 1)));

TEST_P(GradualInfillPatternTest, DividesInfillOnlyIfPatternCanBeSparser)
{
    constexpr size_t layer_count = 20;
    constexpr size_t tested_layer = 8; // Just below the step, so half of the infill is close to the top.
    SingleShape bottom;
    bottom.push_back(AABB({ 0, 0 }, { mmToInt(20), mmToInt(20) }).toPolygon());
    SingleShape top;
    top.push_back(AABB({ 0, 0 }, { mmToInt(10), mmToInt(20) }).toPolygon());

    Mesh mesh(Application::getInstance().current_slice_->scene.settings);
    SliceMeshStorage storage(&mesh, layer_count);
    for (size_t layer_index = 0; layer_index < layer_count; layer_index++)
    {
        SliceLayerPart& part = storage.layers[layer_index].parts.emplace_back();
        part.infill_area = layer_index < 10 ? bottom : top;
        part.boundaryBox = AABB(part.infill_area);
    }

    SkinInfillAreaComputation::generateGradualInfill(storage);

    EXPECT_EQ(storage.layers[tested_layer].parts.front().infill_area_per_combine_per_density.size(), std::get<1>(GetParam()));
}

// NOLINTEND(*-magic-numbers)
} // namespace curaengine
