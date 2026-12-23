// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "infill/lightning/LightningGenerator.h"

#include <map>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "Mesh.h"
#include "Scene.h"
#include "Settings.h"
#include "Slice.h"
#include "SliceLayer.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "infill/lightning/LightningLayer.h"
#include "types/geometry/OpenLinesSet.h"
#include "types/geometry/OpenPolyline.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace infill::lightning;
using namespace types::geometry;
using namespace types;

/*!
 * Fixture that generates lightning infill for a 40x40mm block, with settings in its extruder train and in the mesh itself.
 */
class LightningGeneratorTest : public testing::Test
{
protected:
    using SettingValues = std::map<std::string, std::string>;

    static constexpr double tolerance = 0.01; //!< The generated trees may differ slightly between runs, so compare their length with this relative margin.

    void SetUp() override
    {
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);
        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.settings.add("anti_overhang_mesh", "false");
        scene.settings.add("cutting_mesh", "false");
        scene.settings.add("infill_extruder_nr", "0");
        scene.settings.add("infill_mesh", "false");
        scene.settings.add("infill_wall_line_count", "0");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("lightning_infill_overhang_angle", "40");
        scene.settings.add("lightning_infill_prune_angle", "40");
        scene.settings.add("lightning_infill_straightening_angle", "40");
        scene.extruders.emplace_back(0, &scene.settings);
    }

    /*!
     * Generate the infill and get the total length of its lines, in micrometers.
     * \param extruder_values The settings to store in the extruder train.
     * \param mesh_values The settings to override in the mesh.
     */
    static coord_t generateInfillLength(const SettingValues& extruder_values, const SettingValues& mesh_values)
    {
        Settings& extruder_settings = Application::getInstance().current_slice_->scene.extruders.front().settings_;
        for (const auto& [key, value] : extruder_values)
        {
            extruder_settings.add(key, value);
        }

        // Just like for the meshes from the front-end, the mesh itself only contains the settings that are overridden.
        Mesh mesh;
        for (const auto& [key, value] : mesh_values)
        {
            mesh.settings_.add(key, value);
        }
        mesh.settings_.setParent(&extruder_settings);

        Shape square;
        square.emplace_back();
        square.back().emplace_back(0, 0);
        square.back().emplace_back(mmToInt(40), 0);
        square.back().emplace_back(mmToInt(40), mmToInt(40));
        square.back().emplace_back(0, mmToInt(40));

        constexpr size_t layer_count = 20;
        SliceMeshStorage mesh_storage(&mesh, layer_count);
        for (SliceLayer& layer : mesh_storage.layers)
        {
            layer.parts.emplace_back();
            layer.parts.back().infill_area = square;
        }

        const LightningGenerator generator(mesh_storage);
        constexpr coord_t line_width = 400;
        coord_t length = 0;
        for (size_t layer_nr = 0; layer_nr < layer_count; ++layer_nr)
        {
            length += generator.getTreesForLayer(layer_nr).convertToLines(square, line_width).length();
        }
        return length;
    }
};

TEST_F(LightningGeneratorTest, MeshOverridesInfillDensity)
{
    const SettingValues sparse = { { "infill_line_distance", "8" }, { "infill_line_width", "0.4" } };
    const SettingValues dense = { { "infill_line_distance", "2" }, { "infill_line_width", "0.4" } };

    const coord_t sparse_length = generateInfillLength(sparse, {});
    const coord_t dense_length = generateInfillLength(dense, {});
    ASSERT_GT(sparse_length, 0);
    ASSERT_GT(dense_length, sparse_length) << "A smaller line distance must generate more infill.";

    EXPECT_NEAR(generateInfillLength(sparse, dense), dense_length, dense_length * tolerance) << "The density of the mesh must be used, not that of the extruder.";
    EXPECT_NEAR(generateInfillLength(dense, sparse), sparse_length, sparse_length * tolerance) << "The density of the mesh must be used, not that of the extruder.";
}

TEST_F(LightningGeneratorTest, MeshOverridesInfillLineWidth)
{
    // The line width limits how dense the infill can get, so with these line distances it is the line width that determines the density.
    const SettingValues wide = { { "infill_line_distance", "1" }, { "infill_line_width", "8" } };
    const SettingValues narrow = { { "infill_line_distance", "1" }, { "infill_line_width", "2" } };

    const coord_t wide_length = generateInfillLength(wide, {});
    const coord_t narrow_length = generateInfillLength(narrow, {});
    ASSERT_GT(narrow_length, wide_length) << "A smaller line width must allow for more infill.";

    EXPECT_NEAR(generateInfillLength(wide, narrow), narrow_length, narrow_length * tolerance) << "The line width of the mesh must be used, not that of the extruder.";
    EXPECT_NEAR(generateInfillLength(narrow, wide), wide_length, wide_length * tolerance) << "The line width of the mesh must be used, not that of the extruder.";
}

TEST_F(LightningGeneratorTest, InfillExtruderDeterminesDensityWithoutMeshOverride)
{
    const SettingValues sparse = { { "infill_line_distance", "8" }, { "infill_line_width", "0.4" } };
    const SettingValues dense = { { "infill_line_distance", "2" }, { "infill_line_width", "0.4" } };
    const coord_t sparse_length = generateInfillLength(sparse, {});
    const coord_t dense_length = generateInfillLength(dense, {});

    // Print the infill with a second extruder. The front-end limits the infill settings to that extruder.
    Scene& scene = Application::getInstance().current_slice_->scene;
    scene.settings.add("infill_extruder_nr", "1");
    ExtruderTrain& infill_extruder = scene.extruders.emplace_back(1, &scene.settings);
    for (const auto& [key, value] : dense)
    {
        infill_extruder.settings_.add(key, value);
        scene.limit_to_extruder.emplace(key, &infill_extruder);
    }

    EXPECT_NEAR(generateInfillLength(sparse, {}), dense_length, dense_length * tolerance) << "Without override, the density of the infill extruder must be used.";
    EXPECT_NEAR(generateInfillLength(sparse, sparse), sparse_length, sparse_length * tolerance) << "The override of the mesh precedes the density of the infill extruder.";
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
