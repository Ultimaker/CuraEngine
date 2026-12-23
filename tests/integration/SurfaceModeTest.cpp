// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <filesystem>
#include <fstream>
#include <memory>
#include <set>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "../arcus/MockCommunication.h"
#include "Application.h"
#include "ExtruderTrain.h"
#include "FffGcodeWriter.h"
#include "FffPolygonGenerator.h"
#include "Mesh.h"
#include "MeshGroup.h"
#include "PrintFeatureType.h"
#include "Scene.h"
#include "Settings.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "types/LayerIndex.h"
#include "types/TimeKeeper.h"
#include "types/geometry/Point3LL.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;

/*!
 * Integration test for printing meshes with open surfaces. This goes through all stages, from the mesh to the resulting extrusions.
 */
class SurfaceModeTest : public testing::TestWithParam<std::string>
{
protected:
    void SetUp() override
    {
        Application::getInstance().startThreadPool();
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);
        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.current_mesh_group = scene.mesh_groups.begin();

        std::ifstream file(std::filesystem::path(__FILE__).parent_path().parent_path().append("test_default_settings.txt"));
        std::string line;
        while (std::getline(file, line))
        {
            const size_t separator = line.find('=');
            scene.settings.add(line.substr(0, separator), line.substr(separator + 1));
        }

        scene.settings.add("adhesion_type", "none");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("layer_height_0", "0.2");

        // Settings that are missing in the file.
        scene.settings.add("build_volume_fan_nr", "0");
        scene.settings.add("cool_min_layer_time_overhang", "5");
        scene.settings.add("cool_min_layer_time_overhang_min_segment_length", "5");
        scene.settings.add("gradual_flow_enabled", "false");
        scene.settings.add("keep_retracting_during_travel", "false");
        scene.settings.add("machine_extruder_change_duration", "0");
        scene.settings.add("machine_extruder_prestart_code", "");
        scene.settings.add("machine_start_gcode_first", "false");
        scene.settings.add("material_delta_temperature_roofing", "0");
        scene.settings.add("prime_during_travel_ratio", "0");
        scene.settings.add("retraction_combing_avoid_distance", "0.6");
        scene.settings.add("retraction_during_travel_ratio", "0");
        scene.settings.add("support_base_outside_width", "0");
        scene.settings.add("support_outer_brim_enable", "false");
        scene.settings.add("support_outside_base_height", "0");
        scene.settings.add("support_wall_thickness", "0.4");

        scene.current_mesh_group->settings.setParent(&scene.settings);
        scene.extruders.emplace_back(0, &scene.current_mesh_group->settings);
    }

    void TearDown() override
    {
        Application::getInstance().communication_.reset();
        Application::getInstance().current_slice_.reset();
    }

    /*!
     * Print a single vertical sheet of 20mm wide and 2mm high, that doesn't enclose any volume.
     * \param surface_mode The value of the surface mode setting.
     * \return The layers in which an outer wall is extruded.
     */
    static std::set<LayerIndex::value_type> printOpenSheet(const std::string& surface_mode)
    {
        std::set<LayerIndex::value_type> printed_layers;
        LayerIndex::value_type current_layer = -1;
        const auto communication = std::make_shared<testing::NiceMock<MockCommunication>>();
        ON_CALL(*communication, setLayerForSend).WillByDefault(testing::SaveArg<0>(&current_layer));
        ON_CALL(*communication, sendLineTo)
            .WillByDefault(
                [&printed_layers, &current_layer](const PrintFeatureType& type, auto&&...)
                {
                    if (type == PrintFeatureType::OuterWall)
                    {
                        printed_layers.insert(current_layer);
                    }
                });
        Application::getInstance().communication_ = communication;

        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.settings.add("magic_mesh_surface_mode", surface_mode);

        Mesh sheet(scene.extruders.front().settings_);
        const Point3LL bottom_left(10000, 10000, 0);
        const Point3LL bottom_right(30000, 10000, 0);
        const Point3LL top_right(30000, 10000, 2000);
        const Point3LL top_left(10000, 10000, 2000);
        sheet.addFace(bottom_left, bottom_right, top_right);
        sheet.addFace(bottom_left, top_right, top_left);
        sheet.finish();
        scene.current_mesh_group->meshes.push_back(sheet);

        TimeKeeper time_keeper;
        SliceDataStorage storage;
        FffPolygonGenerator polygon_generator;
        EXPECT_TRUE(polygon_generator.generateAreas(storage, &*scene.current_mesh_group, time_keeper));
        FffGcodeWriter gcode_writer;
        gcode_writer.writeGCode(storage, time_keeper);

        return printed_layers;
    }
};

INSTANTIATE_TEST_SUITE_P(
    OpenSheet,
    SurfaceModeTest,
    testing::Values("surface", "both"),
    [](const testing::TestParamInfo<std::string>& info)
    {
        return info.param;
    });

TEST_P(SurfaceModeTest, PrintsAllLayersOfOpenSheet)
{
    EXPECT_THAT(printOpenSheet(GetParam()), testing::ElementsAre(0, 1, 2, 3, 4, 5, 6, 7, 8, 9)) << "Every layer of the sheet must be printed.";
}

TEST_F(SurfaceModeTest, NormalModeIgnoresOpenSheet)
{
    EXPECT_THAT(printOpenSheet("normal"), testing::IsEmpty()) << "Without surface mode, only enclosed volumes must be printed.";
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
