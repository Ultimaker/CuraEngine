// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "TreeSupportTipGenerator.h" // The code under test.

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "Application.h"
#include "FffPolygonGenerator.h"
#include "Mesh.h"
#include "MeshGroup.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "arcus/MockCommunication.h"
#include "progress/Progress.h"
#include "types/Coord_t.h"
#include "types/TimeKeeper.h"
#include "types/geometry/Matrix4x3D.h"
#include "types/geometry/Point3LL.h"

namespace curaengine
{
using namespace types::geometry;
using namespace types;

struct MinimumAreaTestCase
{
    std::string name;
    double minimum_support_area; // In mm².
    double minimum_roof_area; // In mm².
    bool expect_support;
    bool expect_roof;
};

/*
 * A cube of 10 mm that floats above the build plate, next to a cube that stands on it. The floating cube has an overhang of 100 mm² that needs tree support.
 */
class TreeSupportMinimumAreaTest : public testing::TestWithParam<MinimumAreaTestCase>
{
public:
    void SetUp() override
    {
        Application& application = Application::getInstance();
        progress::Progress::init();
        application.startThreadPool();
        application.communication_ = std::make_shared<testing::NiceMock<MockCommunication>>();
        application.current_slice_ = std::make_shared<Slice>(1);

        Settings& settings = application.current_slice_->scene.settings;
        std::ifstream file(std::filesystem::path(__FILE__).parent_path() / "test_default_settings.txt");
        ASSERT_TRUE(file);
        std::string line;
        while (std::getline(file, line))
        {
            const size_t separator = line.find('=');
            settings.add(line.substr(0, separator), line.substr(separator + 1));
        }
        settings.add("adhesion_type", "none");
        settings.add("support_enable", "true");
        settings.add("support_structure", "tree");
        settings.add("support_type", "everywhere");
        settings.add("support_angle", "50");
        settings.add("support_roof_enable", "true");
        settings.add("support_bottom_enable", "false");
        settings.add("minimum_support_area", std::to_string(GetParam().minimum_support_area));
        settings.add("minimum_roof_area", std::to_string(GetParam().minimum_roof_area));
        // These are not in the file with default settings.
        settings.add("roofing_expansion", "0");
        settings.add("support_base_inside_width", "0");
        settings.add("support_base_outside_width", "0");
        settings.add("support_enlarged_wall_thickness", "0.4");
        settings.add("support_inside_base_curve_magnitude", "4");
        settings.add("support_inside_base_height", "0");
        settings.add("support_outer_brim_enable", "false");
        settings.add("support_outside_base_curve_magnitude", "4");
        settings.add("support_outside_base_height", "0");
        settings.add("support_tree_smooth_layers", "0");
        settings.add("support_wall_thickness", "0.4");
        settings.add("support_wall_thickness_bottom_layers", "40");
        settings.add("support_wall_thickness_layer_smooth", "15");
        settings.add("support_wall_thickness_top_layers", "40");
        settings.add("top_bottom_skin_merge_distance", "0");
        application.current_slice_->scene.extruders.emplace_back(0, &settings);
    }

    void TearDown() override
    {
        Application::getInstance().current_slice_.reset();
        Application::getInstance().communication_.reset();
    }

    static void addCube(const double x, const double z)
    {
        Scene& scene = Application::getInstance().current_slice_->scene;
        const std::filesystem::path cube = std::filesystem::path(__FILE__).parent_path() / "integration/resources/cube.stl";
        ASSERT_TRUE(loadMeshIntoMeshGroup(&scene.mesh_groups.front(), cube, Matrix4x3D{}, scene.extruders.front().settings_));
        scene.mesh_groups.front().meshes.back().translate(Point3LL(mmToInt(x), mmToInt(50), mmToInt(z)));
    }
};

TEST_P(TreeSupportMinimumAreaTest, SupportAndRoof)
{
    addCube(50, 0);
    addCube(70, 5);
    SliceDataStorage storage;
    TimeKeeper time_keeper;
    ASSERT_TRUE(FffPolygonGenerator().generateAreas(storage, &Application::getInstance().current_slice_->scene.mesh_groups.front(), time_keeper));

    bool has_support = false;
    bool has_roof = false;
    for (const SupportLayer& layer : storage.support.supportLayers)
    {
        has_support |= ! layer.support_infill_parts.empty();
        has_roof |= ! layer.support_roof.empty();
    }
    EXPECT_EQ(has_support, GetParam().expect_support);
    EXPECT_EQ(has_roof, GetParam().expect_roof);
}

INSTANTIATE_TEST_SUITE_P(
    MinimumAreas,
    TreeSupportMinimumAreaTest,
    testing::Values(
        MinimumAreaTestCase{ .name = "NoMinimumArea", .minimum_support_area = 0, .minimum_roof_area = 1, .expect_support = true, .expect_roof = true },
        MinimumAreaTestCase{ .name = "LargeEnough", .minimum_support_area = 90, .minimum_roof_area = 1, .expect_support = true, .expect_roof = true },
        MinimumAreaTestCase{ .name = "TooSmallForRoof", .minimum_support_area = 90, .minimum_roof_area = 150, .expect_support = true, .expect_roof = false },
        MinimumAreaTestCase{ .name = "TooSmallForSupport", .minimum_support_area = 150, .minimum_roof_area = 1, .expect_support = false, .expect_roof = false }),
    [](const testing::TestParamInfo<MinimumAreaTestCase>& info)
    {
        return info.param.name;
    });

} // namespace curaengine
