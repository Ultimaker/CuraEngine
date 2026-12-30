// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "FffPolygonGenerator.h" // The code under test.

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "Application.h"
#include "Mesh.h"
#include "MeshGroup.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "arcus/MockCommunication.h"
#include "progress/Progress.h"
#include "types/Coord_t.h"
#include "types/TimeKeeper.h"
#include "types/geometry/AABB.h"
#include "types/geometry/Matrix4x3D.h"
#include "types/geometry/MixedLinesSet.h"
#include "types/geometry/Point3LL.h"
#include "types/geometry/Polyline.h"

namespace curaengine
{
using namespace types::geometry;
using namespace types;

/*
 * A cube of 10 mm with a brim of 2 mm, of which a cutting mesh that doesn't print anything removes one half.
 */
class CuttingMeshBrimTest : public testing::Test
{
public:
    static constexpr coord_t full_size = mmToInt(10 + 2 * 2);
    static constexpr coord_t half_size = mmToInt(5 + 2 * 2);
    static constexpr coord_t tolerance = 10;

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
        settings.add("adhesion_type", "brim");
        settings.add("brim_line_count", "5");
        settings.add("skirt_brim_line_width", "0.4");
        settings.add("initial_layer_line_width_factor", "100");
        settings.add("skirt_brim_minimal_length", "0");
        settings.add("xy_offset_layer_0", "0");
        // These are not in the file with default settings.
        settings.add("roofing_expansion", "0");
        settings.add("support_base_outside_width", "0");
        settings.add("support_outer_brim_enable", "false");
        settings.add("support_outside_base_height", "0");
        settings.add("support_wall_thickness", "0.4");
        settings.add("top_bottom_skin_merge_distance", "0");
        application.current_slice_->scene.extruders.emplace_back(0, &settings);

        addCube();
        Mesh& cutting_mesh = addCube();
        cutting_mesh.translate(Point3LL(mmToInt(5), 0, 0)); // Removes the half with the highest X.
        cutting_mesh.settings_.add("cutting_mesh", "true");
        cutting_mesh.settings_.add("extruder_nr", "0");
        makeEmpty(cutting_mesh);
    }

    void TearDown() override
    {
        Application::getInstance().current_slice_.reset();
        Application::getInstance().communication_.reset();
    }

    static MeshGroup& meshGroup()
    {
        return Application::getInstance().current_slice_->scene.mesh_groups.front();
    }

    static Mesh& addCube()
    {
        const std::filesystem::path cube = std::filesystem::path(__FILE__).parent_path() / "integration/resources/cube.stl";
        EXPECT_TRUE(loadMeshIntoMeshGroup(&meshGroup(), cube, Matrix4x3D{}, Application::getInstance().current_slice_->scene.extruders.front().settings_));
        Mesh& mesh = meshGroup().meshes.back();
        mesh.translate(Point3LL(mmToInt(50), mmToInt(50), 0)); // Keep the brim away from the edge of the build plate.
        return mesh;
    }

    static void makeEmpty(Mesh& mesh)
    {
        mesh.settings_.add("wall_line_count", "0");
        mesh.settings_.add("top_layers", "0");
        mesh.settings_.add("bottom_layers", "0");
        mesh.settings_.add("infill_line_distance", "0");
    }

    static coord_t getBrimSizeX()
    {
        SliceDataStorage storage;
        TimeKeeper time_keeper;
        EXPECT_TRUE(FffPolygonGenerator().generateAreas(storage, &meshGroup(), time_keeper));

        AABB brim_box;
        for (const MixedLinesSet& lines : storage.skirt_brim[0])
        {
            for (const PolylinePtr& line : lines)
            {
                brim_box.include(AABB(*line));
            }
        }
        // The box goes through the middle of the outermost line.
        return brim_box.max_.X - brim_box.min_.X + mmToInt(0.4);
    }
};

TEST_F(CuttingMeshBrimTest, IgnoresPartThatIsNotPrinted)
{
    EXPECT_NEAR(getBrimSizeX(), half_size, tolerance);
}

TEST_F(CuttingMeshBrimTest, IncludesPrintedCuttingMesh)
{
    meshGroup().meshes.back().settings_.add("wall_line_count", "1");
    EXPECT_NEAR(getBrimSizeX(), full_size, tolerance);
}

TEST_F(CuttingMeshBrimTest, IncludesCuttingMeshOfSupportOnlyPrint)
{
    makeEmpty(meshGroup().meshes.front());
    Application::getInstance().current_slice_->scene.settings.add("skirt_brim_extruder_nr", "0");
    EXPECT_NEAR(getBrimSizeX(), full_size, tolerance);
}

TEST_F(CuttingMeshBrimTest, IncludesCuttingMeshWithInfillMesh)
{
    Mesh& infill_mesh = addCube();
    infill_mesh.settings_.add("infill_mesh", "true");
    infill_mesh.settings_.add("infill_mesh_order", "1");
    EXPECT_NEAR(getBrimSizeX(), full_size, tolerance);
}

} // namespace curaengine
