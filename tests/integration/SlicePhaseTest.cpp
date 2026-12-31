// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <array>
#include <filesystem>
#include <numbers>

#include <gtest/gtest.h>

#include "Application.h"
#include "Mesh.h"
#include "Slice.h"
#include "Slicer.h"
#include "types/Coord_t.h"
#include "types/geometry/Matrix4x3D.h"
#include "types/geometry/OpenPolyline.h"
#include "types/geometry/Polygon.h"
#include "utils/multi_volumes.h"
#include "utils/polygon_utils.h"

namespace curaengine::types
{
class AdaptiveLayer;
}

namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*
 * Integration test on the slicing phase of CuraEngine. This tests if the
 * slicing algorithm correctly splits a 3D model up into 2D layers.
 */
class SlicePhaseTest : public testing::Test
{
    void SetUp() override
    {
        // Start the thread pool
        Application::getInstance().startThreadPool();

        // Set up a scene so that we may request settings.
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);

        // And a few settings that we want to default.
        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.settings.add("layer_height_0", "0.2");
        scene.settings.add("layer_height", "0.1");
        scene.settings.add("layer_0_z_overlap", "0.0");
        scene.settings.add("raft_airgap", "0.0");
        scene.settings.add("raft_base_thickness", "0.2");
        scene.settings.add("raft_interface_thickness", "0.2");
        scene.settings.add("raft_interface_layers", "1");
        scene.settings.add("raft_surface_thickness", "0.2");
        scene.settings.add("raft_surface_layers", "1");
        scene.settings.add("raft_surface_extruder_nr", "0");
        scene.settings.add("magic_mesh_surface_mode", "normal");
        scene.settings.add("meshfix_extensive_stitching", "false");
        scene.settings.add("meshfix_keep_open_polygons", "false");
        scene.settings.add("meshfix_union_all", "true");
        scene.settings.add("minimum_polygon_circumference", "1");
        scene.settings.add("meshfix_maximum_resolution", "0.04");
        scene.settings.add("meshfix_maximum_deviation", "0.02");
        scene.settings.add("meshfix_maximum_extrusion_area_deviation", "2000");
        scene.settings.add("wall_transition_angle", "10");
        scene.settings.add("xy_offset", "0");
        scene.settings.add("xy_offset_layer_0", "0");
        scene.settings.add("hole_xy_offset", "0");
        scene.settings.add("hole_xy_offset_max_diameter", "0");
        scene.settings.add("support_mesh", "false");
        scene.settings.add("anti_overhang_mesh", "false");
        scene.settings.add("cutting_mesh", "false");
        scene.settings.add("infill_mesh", "false");
        scene.settings.add("adhesion_type", "none");

        // Register an extruder
        Application::getInstance().current_slice_->scene.extruders.push_back(ExtruderTrain(0, &scene.settings));
    }
};

TEST_F(SlicePhaseTest, Cube)
{
    Scene& scene = Application::getInstance().current_slice_->scene;
    MeshGroup& mesh_group = scene.mesh_groups.back();

    const Matrix4x3D transformation;
    // Path to cube.stl is relative to CMAKE_CURRENT_SOURCE_DIR/tests.
    ASSERT_TRUE(loadMeshIntoMeshGroup(&mesh_group, std::filesystem::path(__FILE__).parent_path().append("resources/cube.stl").string().c_str(), transformation, scene.settings));
    EXPECT_EQ(mesh_group.meshes.size(), 1);
    Mesh& cube_mesh = mesh_group.meshes[0];

    const auto layer_thickness = scene.settings.get<coord_t>("layer_height");
    const auto initial_layer_thickness = scene.settings.get<coord_t>("layer_height_0");
    constexpr bool variable_layer_height = false;
    constexpr std::vector<AdaptiveLayer>* variable_layer_height_values = nullptr;
    const size_t num_layers = (cube_mesh.getAABB().max_.z_ - initial_layer_thickness) / layer_thickness + 1;
    Slicer slicer(&cube_mesh, layer_thickness, num_layers, variable_layer_height, variable_layer_height_values, SlicingTolerance::Middle, initial_layer_thickness);

    ASSERT_EQ(slicer.layers.size(), num_layers) << "The number of layers in the output must equal the requested number of layers.";

    // Since a cube has the same slice at all heights, every layer must be the same square.
    Polygon square;
    square.emplace_back(0, 0);
    square.emplace_back(10000, 0); // 10mm cube.
    square.emplace_back(10000, 10000);
    square.emplace_back(0, 10000);

    for (size_t layer_nr = 0; layer_nr < num_layers; layer_nr++)
    {
        const SlicerLayer& layer = slicer.layers[layer_nr];
        EXPECT_EQ(layer.polygons_.size(), 1);
        if (layer.polygons_.size() == 1)
        {
            Polygon sliced_polygon = layer.polygons_[0];
            EXPECT_EQ(sliced_polygon.size(), square.size());
            if (sliced_polygon.size() == square.size())
            {
                int start_corner = -1;
                for (size_t corner_idx = 0; corner_idx < square.size(); corner_idx++) // Find the starting corner in the sliced layer.
                {
                    if (square[corner_idx] == sliced_polygon[0])
                    {
                        start_corner = corner_idx;
                        break;
                    }
                }
                EXPECT_NE(start_corner, -1) << "The first vertex of the sliced polygon must be one of the vertices of the ground truth square.";

                if (start_corner != -1)
                {
                    for (size_t corner_idx = 0; corner_idx < square.size(); corner_idx++) // Check if every subsequent corner is correct.
                    {
                        EXPECT_EQ(square[(corner_idx + start_corner) % square.size()], sliced_polygon[corner_idx]);
                    }
                }
            }
        }
    }
}

/*
 * Tests whether the overlap of the volumes within a mesh stays solid in the operations that are done on the layers before those volumes are joined.
 */
class OverlappingVolumesTest : public SlicePhaseTest
{
protected:
    // Two cubes that overlap each other by 5 x 5mm.
    static constexpr double union_area = 175.0;
    static constexpr double area_without_overlap = 150.0;

    // Another cube, which covers a part of both cubes and of their overlap.
    static constexpr double shared_area = 31.0;

    static Settings& settings()
    {
        return Application::getInstance().current_slice_->scene.settings;
    }

    // Add a cube of 10mm to the mesh as a separate volume.
    static void addCube(Mesh& mesh, const coord_t x, const coord_t y)
    {
        const auto corner = [&](const size_t index)
        {
            return Point3LL(x + (index & 1) * 10000, y + (index >> 1 & 1) * 10000, (index >> 2) * 10000);
        };
        constexpr std::array<std::array<size_t, 4>, 6> sides{ { { 0, 2, 1, 3 }, { 4, 5, 6, 7 }, { 0, 1, 4, 5 }, { 2, 6, 3, 7 }, { 0, 4, 2, 6 }, { 1, 3, 5, 7 } } };
        for (const auto& [a, b, c, d] : sides)
        {
            mesh.addFace(corner(a), corner(b), corner(c));
            mesh.addFace(corner(b), corner(d), corner(c));
        }
    }

    static Mesh makeOverlappingCubes()
    {
        Mesh mesh(settings());
        addCube(mesh, 0, 0);
        addCube(mesh, 5000, 5000);
        mesh.finish();
        return mesh;
    }

    static Mesh makeOtherCube()
    {
        Mesh mesh(settings());
        addCube(mesh, 7000, -3000);
        mesh.finish();
        return mesh;
    }

    static Slicer slice(Mesh& mesh, const SlicingTolerance slicing_tolerance = SlicingTolerance::Middle)
    {
        return Slicer(&mesh, 100, 90, false, nullptr, slicing_tolerance, 200);
    }

    // The area of a layer halfway up the cubes, in mm².
    static double getArea(const Slicer& slicer)
    {
        return slicer.layers[50].polygons_.area() / 1000000.0;
    }
};

TEST_F(OverlappingVolumesTest, HoleHorizontalExpansion)
{
    settings().add("hole_xy_offset", "0.1");
    Mesh mesh = makeOverlappingCubes();
    EXPECT_NEAR(getArea(slice(mesh)), union_area, 0.01);
}

TEST_F(OverlappingVolumesTest, ExclusiveSlicingTolerance)
{
    Mesh mesh = makeOverlappingCubes();
    EXPECT_NEAR(getArea(slice(mesh, SlicingTolerance::Exclusive)), union_area, 0.01);
}

TEST_F(OverlappingVolumesTest, UnionDisabled)
{
    settings().add("meshfix_union_all", "false");
    Mesh mesh = makeOverlappingCubes();
    EXPECT_NEAR(getArea(slice(mesh, SlicingTolerance::Exclusive)), area_without_overlap, 0.01) << "The volumes may only be joined if that is enabled.";
}

TEST_F(OverlappingVolumesTest, CarveMultipleVolumes)
{
    settings().add("infill_mesh_order", "0");
    Application::getInstance().current_slice_->scene.current_mesh_group->settings.add("alternate_carve_order", "false");
    Mesh other_cube = makeOtherCube();
    Mesh overlapping_cubes = makeOverlappingCubes();
    Slicer other_cube_slicer = slice(other_cube);
    Slicer overlapping_cubes_slicer = slice(overlapping_cubes);

    std::vector<Slicer*> volumes{ &other_cube_slicer, &overlapping_cubes_slicer };
    carveMultipleVolumes(volumes);

    EXPECT_NEAR(getArea(other_cube_slicer), 100.0, 0.01);
    EXPECT_NEAR(getArea(overlapping_cubes_slicer), union_area - shared_area, 0.01);
}

TEST_F(OverlappingVolumesTest, CuttingMesh)
{
    settings().add("wall_line_width_0", "0.4");
    std::vector<Mesh> meshes{ makeOverlappingCubes(), makeOtherCube() };
    meshes[1].settings_.add("cutting_mesh", "true");
    meshes[1].settings_.add("extruder_nr", "0");
    Slicer overlapping_cubes_slicer = slice(meshes[0]);
    Slicer cutting_mesh_slicer = slice(meshes[1]);

    std::vector<Slicer*> volumes{ &overlapping_cubes_slicer, &cutting_mesh_slicer };
    multi_volumes::carveCuttingMeshes(volumes, meshes);

    EXPECT_NEAR(getArea(overlapping_cubes_slicer), union_area - shared_area, 0.01);
    EXPECT_NEAR(getArea(cutting_mesh_slicer), shared_area, 0.01);
}

TEST_F(SlicePhaseTest, Cylinder1000)
{
    Scene& scene = Application::getInstance().current_slice_->scene;
    MeshGroup& mesh_group = scene.mesh_groups.back();

    const Matrix4x3D transformation;
    // Path to cylinder1000.stl is relative to CMAKE_CURRENT_SOURCE_DIR/tests.
    ASSERT_TRUE(
        loadMeshIntoMeshGroup(&mesh_group, std::filesystem::path(__FILE__).parent_path().append("resources/cylinder1000.stl").string().c_str(), transformation, scene.settings));
    EXPECT_EQ(mesh_group.meshes.size(), 1);
    Mesh& cylinder_mesh = mesh_group.meshes[0];

    const auto layer_thickness = scene.settings.get<coord_t>("layer_height");
    const auto initial_layer_thickness = scene.settings.get<coord_t>("layer_height_0");
    constexpr bool variable_layer_height = false;
    constexpr std::vector<AdaptiveLayer>* variable_layer_height_values = nullptr;
    const size_t num_layers = (cylinder_mesh.getAABB().max_.z_ - initial_layer_thickness) / layer_thickness + 1;
    Slicer slicer(&cylinder_mesh, layer_thickness, num_layers, variable_layer_height, variable_layer_height_values, SlicingTolerance::Middle, initial_layer_thickness);

    ASSERT_EQ(slicer.layers.size(), num_layers) << "The number of layers in the output must equal the requested number of layers.";

    // Since a cylinder has the same slice at all heights, every layer must be the same circle.
    constexpr size_t num_vertices = 1000; // Create a circle with this number of vertices (first vertex is in the +X direction).
    constexpr coord_t radius = 10000; // 10mm radius.
    Polygon circle;
    circle.reserve(num_vertices);
    for (size_t i = 0; i < 1000; i++)
    {
        const coord_t x = std::cos(std::numbers::pi * 2 / num_vertices * i) * radius;
        const coord_t y = std::sin(std::numbers::pi * 2 / num_vertices * i) * radius;
        circle.emplace_back(x, y);
    }
    Shape circles;
    circles.push_back(circle);

    for (size_t layer_nr = 0; layer_nr < num_layers; layer_nr++)
    {
        const SlicerLayer& layer = slicer.layers[layer_nr];
        EXPECT_EQ(layer.polygons_.size(), 1);
        if (layer.polygons_.size() == 1)
        {
            Polygon sliced_polygon = layer.polygons_[0];
            // Due to the reduction in resolution, the final slice will not have the same vertices as the input.
            // Let's say that are allowed to be up to 1/500th of the surface area off.
            EXPECT_LE(polygon_utils::relativeHammingDistance(layer.polygons_, circles), 0.002);
        }
    }
}

} // namespace curaengine
