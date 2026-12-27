// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "FffGcodeWriter.h"

#include <filesystem>
#include <fstream>
#include <iostream>
#include <memory>
#include <string>
#include <unordered_set>

#include <scripta/logger.h>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "Application.h"
#include "LayerPlan.h"
#include "Mesh.h"
#include "MeshGroup.h"
#include "Settings.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "arcus/MockCommunication.h"
#include "progress/Progress.h"
#include "types/geometry/Matrix4x3D.h"
#include "types/geometry/OpenPolyline.h"
#include "types/geometry/Polygon.h"
#include "utils/linear_alg_2d.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

static void loadDefaultSettings(Settings& settings)
{
    std::ifstream file(std::filesystem::path(__FILE__).parent_path() / "test_default_settings.txt");
    ASSERT_TRUE(file);
    std::string line;
    while (std::getline(file, line))
    {
        const size_t separator = line.find('=');
        settings.add(line.substr(0, separator), line.substr(separator + 1));
    }
}

TEST(FffGcodeWriterTest, CuttingMeshDoesNotExtendPrintAboveLastExtrusion)
{
    Application& application = Application::getInstance();
    progress::Progress::init();
    application.startThreadPool();
    application.current_slice_ = std::make_shared<Slice>(1);
    Scene& scene = application.current_slice_->scene;
    ASSERT_NO_FATAL_FAILURE(loadDefaultSettings(scene.settings));
    scene.settings.add("adhesion_type", "none");
    scene.settings.add("layer_height_0", "0.2");
    scene.settings.add("layer_height", "0.2");
    scene.extruders.emplace_back(0, &scene.settings);

    // Erase the upper half of a 10 mm cube with a second cube shifted up by 5 mm.
    MeshGroup& group = scene.mesh_groups.front();
    const std::filesystem::path cube = std::filesystem::path(__FILE__).parent_path() / "integration/resources/cube.stl";
    ASSERT_TRUE(loadMeshIntoMeshGroup(&group, cube, Matrix4x3D{}, scene.extruders.front().settings_));
    ASSERT_TRUE(loadMeshIntoMeshGroup(&group, cube, Matrix4x3D{}, scene.extruders.front().settings_));
    Mesh& cutter = group.meshes.back();
    cutter.translate(Point3LL(0, 0, mmToInt(5)));
    cutter.settings_.add("cutting_mesh", "true");
    cutter.settings_.add("extruder_nr", "0");
    cutter.settings_.add("wall_line_count", "0");
    cutter.settings_.add("top_layers", "0");
    cutter.settings_.add("bottom_layers", "0");
    cutter.settings_.add("infill_line_distance", "0");

    std::string gcode;
    const auto communication = std::make_shared<testing::NiceMock<MockCommunication>>();
    ON_CALL(*communication, sendGCodePart)
        .WillByDefault(
            [&gcode](const std::string& part)
            {
                gcode += part;
            });
    application.communication_ = communication;
    application.current_slice_->compute();
    application.communication_.reset();
    application.current_slice_.reset();

    EXPECT_NE(gcode.find(";LAYER_COUNT:25\n"), std::string::npos);
    EXPECT_NE(gcode.find(";LAYER:24\n"), std::string::npos);
    EXPECT_EQ(gcode.find(";LAYER:25\n"), std::string::npos);
}

/*!
 * Fixture that provides a basis for testing wall computation.
 */
class DISABLED_FffGcodeWriterTest : public testing::Test
{
public:
    Settings* settings;
    FffGcodeWriter fff_gcode_writer;

    Shape outer_square;
    // Square that fits wholly inside the above square
    Shape inner_square;

    DISABLED_FffGcodeWriterTest()
        : fff_gcode_writer()
    {
        outer_square.emplace_back();
        outer_square.back().emplace_back(0, 0);
        outer_square.back().emplace_back(mmToInt(100), 0);
        outer_square.back().emplace_back(mmToInt(100), mmToInt(100));
        outer_square.back().emplace_back(0, mmToInt(100));

        inner_square.emplace_back();
        inner_square.back().emplace_back(mmToInt(10), mmToInt(20));
        inner_square.back().emplace_back(mmToInt(60), mmToInt(20));
        inner_square.back().emplace_back(mmToInt(60), mmToInt(60));
        inner_square.back().emplace_back(mmToInt(10), mmToInt(60));

        Application::getInstance().communication_ = std::make_shared<MockCommunication>();
    }

    SliceDataStorage* setUpStorage()
    {
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);

        // Define all settings in the mesh group. The extruder train and model settings will fall back on that then.
        settings = &Application::getInstance().current_slice_->scene.settings;

        loadDefaultSettings(*settings);

        settings->add("infill_line_distance", "10");
        settings->add("retraction_combing_avoid_distance", "0");

        Application::getInstance().current_slice_->scene.extruders.emplace_back(0, settings); // Add an extruder train.

        // Set the retraction settings (also copied by LayerPlan).
        RetractionConfig retraction_config;
        retraction_config.distance = settings->get<double>("retraction_amount");
        retraction_config.prime_volume = settings->get<double>("retraction_extra_prime_amount");
        retraction_config.speed = settings->get<Velocity>("retraction_retract_speed");
        retraction_config.primeSpeed = settings->get<Velocity>("retraction_prime_speed");
        retraction_config.zHop = settings->get<coord_t>("retraction_hop");
        retraction_config.retraction_min_travel_distance = settings->get<coord_t>("retraction_min_travel");
        retraction_config.retraction_extrusion_window = settings->get<double>("retraction_extrusion_window");
        retraction_config.retraction_count_max = settings->get<size_t>("retraction_count_max");

        auto* result = new SliceDataStorage();
        result->retraction_wipe_config_per_extruder[0].retraction_config = retraction_config;
        return result;
    }
};

TEST_F(DISABLED_FffGcodeWriterTest, SurfaceGetsExtraInfillLinesUnderIt)
{
    // SETUP
    SliceDataStorage* storage = setUpStorage();

    // Set the fan speed layer time settings (since the LayerPlan constructor copies these).
    FanSpeedLayerTimeSettings fan_settings;
    fan_settings.cool_min_layer_time = settings->get<Duration>("cool_min_layer_time");
    fan_settings.cool_min_layer_time_fan_speed_max = settings->get<Duration>("cool_min_layer_time_fan_speed_max");
    fan_settings.cool_fan_speed_0 = settings->get<Ratio>("cool_fan_speed_0");
    fan_settings.cool_fan_speed_min = settings->get<Ratio>("cool_fan_speed_min");
    fan_settings.cool_fan_speed_max = settings->get<Ratio>("cool_fan_speed_max");
    fan_settings.cool_min_speed = settings->get<Velocity>("cool_min_speed");
    fan_settings.cool_fan_full_layer = settings->get<LayerIndex>("cool_fan_full_layer");

    Mesh mesh(*settings);

    LayerPlan gcode_layer(*storage, 100, 10000, 100, 0, { fan_settings }, 20, 10, 5000);
    SliceMeshStorage mesh_storage(&mesh, 200);
    size_t extruder_nr = 0;
    MeshPathConfigs mesh_config(mesh_storage, 10, 100, { 0.5 });
    SliceLayerPart part;

    part.infill_area_per_combine_per_density = { { outer_square } };
    part.infill_area = outer_square;

    mesh_storage.layers[101].parts.emplace_back();
    SliceLayerPart& top_part = mesh_storage.layers[101].parts.back();
    top_part.skin_parts.emplace_back();
    top_part.skin_parts[0].outline.push_back(inner_square);

    // The actual thing we're testing
    //  We have set up a large square of infill on layer 100
    //  And a smaller square of skin on layer 101
    //  We're expecting the sparse infill on layer 100 to have
    //  some lines to support the corners of the layer above.
    //  But we arent wanting the whole area densely supported.
    fff_gcode_writer.processSingleLayerInfill(*storage, gcode_layer, mesh_storage, extruder_nr, mesh_config, part);

    /*   Useful code if you're debugging this test.   Also add this test as a friend in GCodeExport.h
    GCodeExport gcode_export;
    std::ofstream output_file;
    output_file.open("test_result.gcode");
    gcode_export.output_stream_ = &output_file;
    gcode_layer.writeGCode(gcode_export);
    */

    // Test helper
    auto checkPointIsPassed = [&](Point2LL p, coord_t margin) -> bool
    {
        Point2LL last;
        for (const auto& path : gcode_layer.extruder_plans_[0].paths_)
        {
            for (const auto& point : path.points)
            {
                Point2LL closest_here = linear_alg_2d::getClosestOnLineSegment(p, point.toPoint2LL(), last);
                int64_t dist = vSize2(p - closest_here);

                if (dist < margin * margin)
                    return true;

                last = point.toPoint2LL();
            }
        }
        return false;
    };

    // Check the results
    for (auto poly : inner_square)
        for (auto point : poly)
            EXPECT_TRUE(checkPointIsPassed(point, mmToInt(0.3))) << "The corners of this square need an infill line under them so they dont droop down!";

    int ctr = 0;
    if (checkPointIsPassed({ mmToInt(90), mmToInt(30) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(8), mmToInt(64) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(5), mmToInt(72) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(77), mmToInt(33) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(12), mmToInt(1) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(88), mmToInt(70) }, mmToInt(0.3)))
        ctr++;
    EXPECT_LE(ctr, 3) << "Selected points outside the square should not be supported by sparse infill";

    ctr = 0;
    if (checkPointIsPassed({ mmToInt(30), mmToInt(32) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(40), mmToInt(35) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(35), mmToInt(49) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(21), mmToInt(42) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(48), mmToInt(32) }, mmToInt(0.3)))
        ctr++;
    if (checkPointIsPassed({ mmToInt(29), mmToInt(45) }, mmToInt(0.3)))
        ctr++;
    EXPECT_LE(ctr, 3) << "Selected points in the middle of the square should not be supported by sparse infill";
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
