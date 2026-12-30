// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "Application.h"
#include "FffPolygonGenerator.h"
#include "Mesh.h"
#include "MeshGroup.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "TreeSupport.h" // The code under test.
#include "arcus/MockCommunication.h"
#include "progress/Progress.h"
#include "types/Coord_t.h"
#include "types/LayerIndex.h"
#include "types/TimeKeeper.h"
#include "types/geometry/Point3LL.h"

namespace curaengine
{
using namespace types::geometry;
using namespace types;

struct TreeSupportDropTestCase
{
    std::string name;
    double ridge_width;
    double free_width; // The width of the slits between the ridges that is available for support.
    double slit_bottom;
    bool expect_support_in_slits;
};

/*
 * A closed box with a floor of pointed ridges and deep slits between them. The branches that support the ceiling can't stand on the ridges and don't fit in the slits, so they end
 * where the ridges start. From there on, they are dropped down.
 */
class TreeSupportDropTest : public testing::TestWithParam<TreeSupportDropTestCase>
{
public:
    static constexpr double layer_height = 0.2;
    static constexpr double xy_distance = 0.4;
    static constexpr double wall = 2.0;
    static constexpr double ridge_shoulder = 9.0;
    static constexpr double ridge_top = 12.0;
    static constexpr double ceiling = 20.0;
    static constexpr size_t slit_count = 5;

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
        settings.add("support_tree_rest_preference", "graceful");
        settings.add("support_xy_distance", std::to_string(xy_distance));
        settings.add("support_xy_distance_overhang", std::to_string(xy_distance));
        settings.add("support_roof_enable", "false");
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

    /*!
     * Add a shape that is the same all along the Y axis.
     * \param profile The convex outline in X and Z, counter-clockwise.
     */
    static void addPrism(Mesh& mesh, const std::vector<std::pair<double, double>>& profile, const double y_min, const double y_max)
    {
        const auto corner = [&profile](const size_t index, const double y)
        {
            constexpr double offset = 50.0; // Stay away from the edges of the build plate.
            const auto& [x, z] = profile[index % profile.size()];
            return Point3LL(mmToInt(offset + x), mmToInt(offset + y), mmToInt(z));
        };
        for (size_t i = 0; i < profile.size(); ++i)
        {
            mesh.addFace(corner(i, y_min), corner(i + 1, y_min), corner(i + 1, y_max));
            mesh.addFace(corner(i, y_min), corner(i + 1, y_max), corner(i, y_max));
            if (i >= 1 && i + 1 < profile.size())
            {
                mesh.addFace(corner(0, y_min), corner(i, y_min), corner(i + 1, y_min));
                mesh.addFace(corner(0, y_max), corner(i + 1, y_max), corner(i, y_max));
            }
        }
    }

    static void addBlock(Mesh& mesh, const double x_min, const double x_max, const double y_min, const double y_max, const double z_min, const double z_max)
    {
        addPrism(mesh, { { x_min, z_min }, { x_max, z_min }, { x_max, z_max }, { x_min, z_max } }, y_min, y_max);
    }

    static void addModel(const double ridge_width, const double slit_width, const double slit_bottom)
    {
        constexpr double overlap = 0.5; // Between the parts of the model, so that they are printed as one.
        const double inside = slit_count * slit_width + (slit_count - 1) * ridge_width;

        Scene& scene = Application::getInstance().current_slice_->scene;
        Mesh mesh(scene.extruders.front().settings_);
        addBlock(mesh, -wall, inside + wall, -wall, inside + wall, 0, slit_bottom);
        addBlock(mesh, -wall, inside + wall, -wall, inside + wall, ceiling, ceiling + wall);
        addBlock(mesh, -wall, 0, -wall, inside + wall, slit_bottom - overlap, ceiling + overlap);
        addBlock(mesh, inside, inside + wall, -wall, inside + wall, slit_bottom - overlap, ceiling + overlap);
        addBlock(mesh, -wall, inside + wall, -wall, 0, slit_bottom - overlap, ceiling + overlap);
        addBlock(mesh, -wall, inside + wall, inside, inside + wall, slit_bottom - overlap, ceiling + overlap);
        for (size_t i = 0; i < slit_count - 1; ++i)
        {
            const double left = slit_width + i * (slit_width + ridge_width);
            const double right = left + ridge_width;
            const double bottom = slit_bottom - overlap;
            addPrism(
                mesh,
                { { left, bottom }, { right, bottom }, { right, ridge_shoulder }, { (left + right) / 2, ridge_top }, { left, ridge_shoulder } },
                -overlap,
                inside + overlap);
        }
        mesh.finish();
        scene.mesh_groups.front().meshes.push_back(mesh);
    }

    static double getSupportArea(const SliceDataStorage& storage, const double height)
    {
        double area = 0.0;
        for (const SupportInfillPart& part : storage.support.supportLayers[static_cast<size_t>(height / layer_height)].support_infill_parts)
        {
            area += intToMm2(part.outline_.area());
        }
        return area;
    }
};

TEST_P(TreeSupportDropTest, SupportInSlits)
{
    addModel(GetParam().ridge_width, GetParam().free_width + 2 * xy_distance, GetParam().slit_bottom);
    SliceDataStorage storage;
    TimeKeeper time_keeper;
    ASSERT_TRUE(FffPolygonGenerator().generateAreas(storage, &Application::getInstance().current_slice_->scene.mesh_groups.front(), time_keeper));

    EXPECT_GT(getSupportArea(storage, (ridge_top + ceiling) / 2), 0.0);
    if (GetParam().expect_support_in_slits)
    {
        EXPECT_GT(getSupportArea(storage, GetParam().slit_bottom + 3 * layer_height), 0.0);
    }
    else
    {
        EXPECT_EQ(getSupportArea(storage, GetParam().slit_bottom + 3 * layer_height), 0.0);
    }
}

INSTANTIATE_TEST_SUITE_P(
    Slits,
    TreeSupportDropTest,
    testing::Values(
        TreeSupportDropTestCase{ "MostIsSupported", 4.0, 0.9, 2.0, false },
        TreeSupportDropTestCase{ "MostIsSupportedAndRestLandsNearby", 4.0, 0.9, 8.0, true },
        TreeSupportDropTestCase{ "MostHangsInTheAir", 0.4, 1.4, 2.0, true }),
    [](const testing::TestParamInfo<TreeSupportDropTestCase>& info)
    {
        return info.param.name;
    });

} // namespace curaengine
