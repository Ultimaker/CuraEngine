// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "TreeSupport.h" // The code under test.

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
#include "types/LayerIndex.h"
#include "types/TimeKeeper.h"
#include "types/geometry/Matrix4x3D.h"
#include "types/geometry/Point3LL.h"

namespace curaengine
{
using namespace types::geometry;
using namespace types;

/*
 * A cube of 10 mm that floats above the build plate, next to a cube that stands on it. Tree support with an interface of 3 layers holds the floating cube.
 */
class TreeSupportInterfaceTest : public testing::TestWithParam<LayerIndex::value_type>
{
public:
    static constexpr double layer_height = 0.2;
    static constexpr LayerIndex interface_layers = 3;
    static constexpr double cube_area = 10.0 * 10.0;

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
        settings.add("layer_height", std::to_string(layer_height));
        settings.add("layer_height_0", std::to_string(layer_height));
        settings.add("support_enable", "true");
        settings.add("support_structure", "tree");
        settings.add("support_type", "everywhere");
        settings.add("support_angle", "50");
        settings.add("support_top_distance", std::to_string(layer_height));
        settings.add("support_roof_enable", "true");
        settings.add("support_roof_height", std::to_string(interface_layers * layer_height));
        settings.add("support_bottom_enable", "false");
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

    static double getInterfaceArea(const SliceDataStorage& storage, const LayerIndex layer_idx)
    {
        return intToMm2(storage.support.supportLayers[layer_idx].support_roof.area());
    }
};

TEST_P(TreeSupportInterfaceTest, InterfaceStandsOnBranchesOrFirstLayer)
{
    const LayerIndex top_layer_idx = GetParam(); // The topmost layer of the support.
    // Branches only fit if there is a layer left below the interface.
    const LayerIndex lowest_interface_layer_idx = top_layer_idx > interface_layers ? top_layer_idx - interface_layers + 1 : LayerIndex{ 0 };

    addCube(50, 0);
    addCube(70, (top_layer_idx + 2) * layer_height); // There is a Z distance of one layer above the support.
    SliceDataStorage storage;
    TimeKeeper time_keeper;
    ASSERT_TRUE(FffPolygonGenerator().generateAreas(storage, &Application::getInstance().current_slice_->scene.mesh_groups.front(), time_keeper));

    for (LayerIndex layer_idx = 0; layer_idx <= top_layer_idx; ++layer_idx)
    {
        if (layer_idx < lowest_interface_layer_idx)
        {
            EXPECT_EQ(getInterfaceArea(storage, layer_idx), 0) << "On layer " << layer_idx;
            EXPECT_FALSE(storage.support.supportLayers[layer_idx].support_infill_parts.empty()) << "On layer " << layer_idx;
        }
        else
        {
            EXPECT_GE(getInterfaceArea(storage, layer_idx), cube_area) << "On layer " << layer_idx;
        }
    }
    EXPECT_EQ(getInterfaceArea(storage, top_layer_idx + 1), 0);
}

INSTANTIATE_TEST_SUITE_P(TopLayers, TreeSupportInterfaceTest, testing::Range<LayerIndex::value_type>(0, 6));

} // namespace curaengine
