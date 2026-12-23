// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <algorithm>
#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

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
 * Integration test for gradual infill in a layer that also has infill to support the skin above it. This goes through all stages, from the mesh to the resulting extrusions.
 *
 * The test parameter is whether the infill lines are connected, because the areas of the different densities overlap each other only if they are not.
 */
class GradualInfillTest : public testing::TestWithParam<bool>
{
protected:
    /*!
     * The Y coordinates at which infill lines are printed across the middle of each half of the block, in the layer below the skin.
     */
    struct InfillLines
    {
        std::vector<coord_t> not_below_skin;
        std::vector<coord_t> below_skin;
    };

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
        scene.settings.add("bottom_layers", "2");
        scene.settings.add("gradual_infill_step_height", "1.2");
        scene.settings.add("gradual_infill_steps", "2");
        scene.settings.add("infill_line_distance", "2");
        scene.settings.add("infill_pattern", "lines");
        scene.settings.add("initial_bottom_layers", "2");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("layer_height_0", "0.2");
        scene.settings.add("skin_no_small_gaps_heuristic", GetParam() ? "true" : "false"); // Connected lines only get skin support below a gap that doesn't increase the density.
        scene.settings.add("skin_support_density", "50");
        scene.settings.add("top_layers", "2");
        scene.settings.add("zig_zaggify_infill", GetParam() ? "true" : "false");

        // Settings that are missing in the file.
        scene.settings.add("bridge_interlace_lines", "false");
        scene.settings.add("bridge_wall_max_deviation", "0.2");
        scene.settings.add("build_volume_fan_nr", "0");
        scene.settings.add("cool_min_layer_time_overhang", "5");
        scene.settings.add("cool_min_layer_time_overhang_min_segment_length", "5");
        scene.settings.add("gradual_flow_enabled", "false");
        scene.settings.add("infill_end_move_inwards_length", "0");
        scene.settings.add("infill_start_end_preference", "start_closest");
        scene.settings.add("infill_start_move_inwards_length", "0");
        scene.settings.add("initial_layer_inset_direction", "inside_out");
        scene.settings.add("keep_retracting_during_travel", "false");
        scene.settings.add("machine_extruder_change_duration", "0");
        scene.settings.add("machine_extruder_prestart_code", "");
        scene.settings.add("machine_start_gcode_first", "false");
        scene.settings.add("material_delta_temperature_roofing", "0");
        scene.settings.add("minimum_infill_line_length", "0.0");
        scene.settings.add("prime_during_travel_ratio", "0");
        scene.settings.add("retraction_combing_avoid_distance", "0.6");
        scene.settings.add("retraction_during_travel_ratio", "0");
        scene.settings.add("roofing_expansion", "0");
        scene.settings.add("scarf_joint_seam_length", "0");
        scene.settings.add("scarf_joint_seam_start_height_ratio", "0");
        scene.settings.add("scarf_split_distance", "1.0");
        scene.settings.add("support_base_outside_width", "0");
        scene.settings.add("support_outer_brim_enable", "false");
        scene.settings.add("support_outside_base_height", "0");
        scene.settings.add("support_wall_thickness", "0.4");
        scene.settings.add("top_bottom_skin_merge_distance", "0");
        scene.settings.add("wall_0_acceleration", "20.0");
        scene.settings.add("wall_0_deceleration", "20.0");
        scene.settings.add("wall_0_end_speed_ratio", "100.0");
        scene.settings.add("wall_0_speed_split_distance", "1.0");
        scene.settings.add("wall_0_start_speed_ratio", "100.0");

        scene.current_mesh_group->settings.setParent(&scene.settings);
        scene.extruders.emplace_back(0, &scene.current_mesh_group->settings);
    }

    void TearDown() override
    {
        Application::getInstance().communication_.reset();
        Application::getInstance().current_slice_.reset();
    }

    /*!
     * Add a shape to the mesh by extruding a profile in the XZ plane along the Y axis.
     * \param profile The profile, counter-clockwise. All of its corners must be visible from the first one.
     * \param cavity Whether the shape is a cavity, rather than solid.
     */
    static void addExtrudedProfile(Mesh& mesh, const std::vector<Point2LL>& profile, const coord_t y_min, const coord_t y_max, const bool cavity)
    {
        const auto add_face = [&mesh, cavity](const Point3LL& a, const Point3LL& b, const Point3LL& c)
        {
            mesh.addFace(a, cavity ? c : b, cavity ? b : c);
        };
        const auto front = [&](const size_t i)
        {
            return Point3LL(profile[i].X, y_min, profile[i].Y);
        };
        const auto back = [&](const size_t i)
        {
            return Point3LL(profile[i].X, y_max, profile[i].Y);
        };

        for (size_t i = 0; i < profile.size(); ++i)
        {
            const size_t next = (i + 1) % profile.size();
            add_face(front(i), back(next), front(next));
            add_face(front(i), back(i), back(next));
            if (i > 0 && next > 0)
            {
                add_face(front(0), front(i), front(next));
                add_face(back(0), back(next), back(i));
            }
        }
    }

    /*!
     * Print a block that has skin above one half of its infill, because there is a thin gap inside of the block. The other half is lower than the rest of the block, which causes
     * it to have a higher density at the same height.
     */
    static InfillLines printBlock(const std::string& skin_support)
    {
        constexpr LayerIndex::value_type layer_below_skin = 17; // The gap is in layer 20 and has two layers of skin below it.

        InfillLines result;
        LayerIndex::value_type current_layer = -1;
        Point3LL current_position;
        const auto communication = std::make_shared<testing::NiceMock<MockCommunication>>();
        ON_CALL(*communication, setLayerForSend).WillByDefault(testing::SaveArg<0>(&current_layer));
        ON_CALL(*communication, sendCurrentPosition).WillByDefault(testing::SaveArg<0>(&current_position));
        ON_CALL(*communication, sendLineTo)
            .WillByDefault(
                [&](const PrintFeatureType& type, const Point3LL& to, auto&&...)
                {
                    const Point3LL from = std::exchange(current_position, to);
                    if (current_layer != layer_below_skin || type != PrintFeatureType::Infill)
                    {
                        return;
                    }
                    const auto add_crossing = [&from, &to](std::vector<coord_t>& lines, const coord_t x)
                    {
                        if ((from.x_ < x) == (to.x_ < x))
                        {
                            return;
                        }
                        const coord_t y = from.y_ + (to.y_ - from.y_) * (x - from.x_) / (to.x_ - from.x_);
                        if (y > 2000 && y < 18000) // Leave out the connections between the lines, which are along the walls.
                        {
                            lines.push_back(y);
                        }
                    };
                    add_crossing(result.not_below_skin, 10000);
                    add_crossing(result.below_skin, 30000);
                });
        Application::getInstance().communication_ = communication;

        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.settings.add("skin_support", skin_support);

        Mesh block(scene.extruders.front().settings_);
        addExtrudedProfile(block, { { 20000, 5400 }, { 0, 5400 }, { 0, 0 }, { 40000, 0 }, { 40000, 8000 }, { 20000, 8000 } }, 0, 20000, false);
        addExtrudedProfile(block, { { 23000, 4000 }, { 37000, 4000 }, { 37000, 4200 }, { 23000, 4200 } }, 3000, 17000, true);
        block.finish();
        scene.current_mesh_group->meshes.clear();
        scene.current_mesh_group->meshes.push_back(block);

        TimeKeeper time_keeper;
        SliceDataStorage storage;
        FffPolygonGenerator polygon_generator;
        EXPECT_TRUE(polygon_generator.generateAreas(storage, &*scene.current_mesh_group, time_keeper));
        FffGcodeWriter gcode_writer;
        gcode_writer.writeGCode(storage, time_keeper);

        return result;
    }
};

INSTANTIATE_TEST_SUITE_P(
    Infill,
    GradualInfillTest,
    testing::Bool(),
    [](const testing::TestParamInfo<bool>& info)
    {
        return info.param ? "ConnectedLines" : "SeparateLines";
    });

TEST_P(GradualInfillTest, SkinSupportIsPrintedOnce)
{
    std::vector<coord_t> lines = printBlock("true").below_skin;
    std::ranges::sort(lines);

    ASSERT_GT(lines.size(), 10) << "There must be dense infill to support the skin.";
    for (size_t i = 1; i < lines.size(); ++i)
    {
        ASSERT_GT(lines[i] - lines[i - 1], 400) << "The lines that support the skin must not be printed on top of each other.";
    }
}

TEST_P(GradualInfillTest, SkinSupportKeepsDensityOfOtherInfill)
{
    const size_t line_count_without_skin_support = printBlock("false").not_below_skin.size();

    EXPECT_GT(line_count_without_skin_support, 0);
    EXPECT_EQ(printBlock("true").not_below_skin.size(), line_count_without_skin_support) << "Infill that isn't below the skin must keep its own density.";
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
