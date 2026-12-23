// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <cmath>
#include <filesystem>
#include <fstream>
#include <memory>
#include <numbers>
#include <string>

#include <gtest/gtest.h>

#include "Application.h"
#include "Mesh.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "types/Coord_t.h"
#include "types/geometry/AABB.h"
#include "types/geometry/Polygon.h"
#include "utils/area_support.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*!
 * Tests which slopes get support. The parameter is the height of the layers, in micrometers, while the nominal layer height is always 200 micrometers.
 */
class OverhangAngleTest : public testing::TestWithParam<coord_t>
{
public:
    static constexpr size_t layer_count = 20;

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
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("support_angle", "50");
        scene.settings.add("support_enable", "true");
        scene.settings.add("support_use_towers", "false");
        scene.extruders.emplace_back(0, &scene.settings);
        scene.current_mesh_group = scene.mesh_groups.begin();
    }

    void TearDown() override
    {
        Application::getInstance().current_slice_ = nullptr;
    }

    /*!
     * Counts the layers with an overhang that needs support, for a model with a slope.
     * \param angle The angle between the slope and a vertical wall, in degrees.
     */
    static size_t countOverhangLayers(const double angle)
    {
        Mesh mesh(Application::getInstance().current_slice_->scene.settings);
        SliceDataStorage storage;
        storage.print_layer_count = layer_count;
        storage.support.supportLayers.resize(layer_count);
        SliceMeshStorage& model = *storage.meshes.emplace_back(std::make_shared<SliceMeshStorage>(&mesh, layer_count));

        for (size_t layer_idx = 0; layer_idx < layer_count; layer_idx++)
        {
            const coord_t edge = mmToInt(10) + std::llround(layer_idx * GetParam() * std::tan(angle * std::numbers::pi / 180));
            Polygon outline;
            outline.emplace_back(0, 0);
            outline.emplace_back(edge, 0);
            outline.emplace_back(edge, mmToInt(20));
            outline.emplace_back(0, mmToInt(20));

            model.layers[layer_idx].thickness = GetParam();
            SliceLayerPart& part = model.layers[layer_idx].parts.emplace_back();
            part.outline.push_back(outline);
            part.print_outline = part.outline;
        }
        area_support::generateOverhangAreas(storage);

        size_t overhang_layers = 0;
        for (const Shape& overhang : model.overhang_areas)
        {
            overhang_layers += overhang.empty() ? 0 : 1;
        }
        return overhang_layers;
    }
};

INSTANTIATE_TEST_SUITE_P(LayerHeights, OverhangAngleTest, testing::Values(100, 200, 300));

TEST_P(OverhangAngleTest, AdaptiveLayers)
{
    EXPECT_EQ(countOverhangLayers(45), 0) << "This is less than the support angle.";
    EXPECT_EQ(countOverhangLayers(55), layer_count - 1) << "This is more than the support angle, so every layer above the initial layer needs support.";
}

TEST_F(OverhangAngleTest, SmoothingAtBuildPlate)
{
    Mesh mesh(Application::getInstance().current_slice_->scene.settings);
    mesh.settings_.add("support_angle", "45");
    SliceDataStorage storage;
    storage.print_layer_count = 2;
    storage.support.supportLayers.resize(2);
    SliceMeshStorage& model = *storage.meshes.emplace_back(std::make_shared<SliceMeshStorage>(&mesh, 2));
    model.layers[0].thickness = mmToInt(0.2);
    model.layers[1].thickness = mmToInt(0.1);
    model.layers[0].parts.emplace_back().print_outline.push_back(AABB({ 0, 0 }, { mmToInt(10), mmToInt(10) }).toPolygon());
    model.layers[1].parts.emplace_back().print_outline.push_back(AABB({ 0, 0 }, { mmToInt(11), mmToInt(10) }).toPolygon());

    // At 45 degrees the two available layers allow 0.3 mm of extension, plus 0.1 mm for joining.
    const auto [basic, full] = area_support::computeBasicAndFullOverhang(storage, model, 1);
    EXPECT_NEAR(AABB(basic).min_.X, mmToInt(10.1), epsilon);
    EXPECT_NEAR(AABB(full).min_.X, mmToInt(9.7), epsilon);

    // Fixed layers retain the full 0.4 mm smoothing window even at the build plate.
    mesh.settings_.add("adaptive_layer_height_enabled", "false");
    mesh.settings_.add("layer_height", "0.1");
    const auto [fixed_basic, fixed_full] = area_support::computeBasicAndFullOverhang(storage, model, 1);
    EXPECT_NEAR(AABB(fixed_basic).min_.X, mmToInt(10.1), epsilon);
    EXPECT_NEAR(AABB(fixed_full).min_.X, mmToInt(9.6), epsilon);
}

// NOLINTEND(*-magic-numbers)
} // namespace curaengine
