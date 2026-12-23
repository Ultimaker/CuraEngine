// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <filesystem>
#include <fstream>
#include <map>
#include <memory>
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
#include "types/Velocity.h"
#include "types/geometry/AABB.h"
#include "types/geometry/Point3LL.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;

/*!
 * Integration test for which surfaces get ironed. This goes through all stages, from the meshes to the resulting extrusions.
 *
 * It prints a block of 20x20mm and 10 layers high, with 2 bottom layers and 2 top layers.
 */
class IroningTest : public testing::Test
{
protected:
    static constexpr LayerIndex::value_type top_layer = 9;
    static constexpr LayerIndex::value_type top_bottom_layer = 1;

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
        scene.settings.add("cool_min_layer_time", "0");
        scene.settings.add("infill_line_distance", "2");
        scene.settings.add("initial_bottom_layers", "2");
        scene.settings.add("ironing_enabled", "true");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("layer_height_0", "0.2");
        scene.settings.add("speed_ironing", "17"); // Not used by anything else, to recognize the ironing.
        scene.settings.add("top_layers", "2");

        // Settings that are missing in the file.
        scene.settings.add("bridge_wall_max_deviation", "0.2");
        scene.settings.add("build_volume_fan_nr", "0");
        scene.settings.add("cool_min_layer_time_overhang", "0");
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
     * Add a box to the scene.
     * \return The settings of the box, which are only valid until the next box is added.
     */
    static Settings& addBox(const Point3LL& min, const Point3LL& max)
    {
        Scene& scene = Application::getInstance().current_slice_->scene;
        Mesh box(scene.extruders.front().settings_);
        const auto add_side = [&box](const Point3LL& a, const Point3LL& b, const Point3LL& c, const Point3LL& d)
        {
            box.addFace(a, b, c);
            box.addFace(a, c, d);
        };
        const Point3LL front_left(min.x_, min.y_, 0);
        const Point3LL front_right(max.x_, min.y_, 0);
        const Point3LL back_right(max.x_, max.y_, 0);
        const Point3LL back_left(min.x_, max.y_, 0);
        const Point3LL bottom(0, 0, min.z_);
        const Point3LL top(0, 0, max.z_);
        add_side(front_left + bottom, back_left + bottom, back_right + bottom, front_right + bottom);
        add_side(front_left + top, front_right + top, back_right + top, back_left + top);
        add_side(front_left + bottom, front_right + bottom, front_right + top, front_left + top);
        add_side(front_right + bottom, back_right + bottom, back_right + top, front_right + top);
        add_side(back_right + bottom, back_left + bottom, back_left + top, back_right + top);
        add_side(back_left + bottom, front_left + bottom, front_left + top, back_left + top);
        box.finish();
        scene.current_mesh_group->meshes.push_back(box);
        return scene.current_mesh_group->meshes.back().settings_;
    }

    static void addBlock()
    {
        addBox(Point3LL(0, 0, 0), Point3LL(20000, 20000, 2000));
    }

    /*!
     * Add a modifier mesh without top and bottom layers, that overlaps with the right half of the block.
     * \param type The setting that makes it a modifier mesh.
     */
    static void addModifierWithoutTopLayers(const std::string& type)
    {
        Settings& settings = addBox(Point3LL(10000, -5000, -1000), Point3LL(25000, 25000, 3000));
        settings.add(type, "true");
        settings.add("bottom_layers", "0");
        settings.add("extruder_nr", "0"); // The front-end always sends this for a mesh with its own settings.
        settings.add("infill_mesh_order", "1");
        settings.add("top_layers", "0");
    }

    /*!
     * Slice the scene.
     * \return The bounding box of the ironing in each layer that has ironing.
     */
    static std::map<LayerIndex::value_type, AABB> getIroning()
    {
        std::map<LayerIndex::value_type, AABB> result;
        LayerIndex::value_type current_layer = -1;
        const auto communication = std::make_shared<testing::NiceMock<MockCommunication>>();
        ON_CALL(*communication, setLayerForSend).WillByDefault(testing::SaveArg<0>(&current_layer));
        ON_CALL(*communication, sendLineTo)
            .WillByDefault(
                [&](const PrintFeatureType& type, const Point3LL& to, const coord_t&, const coord_t&, const Velocity& velocity, auto&&...)
                {
                    if (type == PrintFeatureType::Skin && velocity == Velocity(17.0))
                    {
                        result[current_layer].include(to.toPoint2LL());
                    }
                });
        Application::getInstance().communication_ = communication;

        TimeKeeper time_keeper;
        SliceDataStorage storage;
        FffPolygonGenerator polygon_generator;
        EXPECT_TRUE(polygon_generator.generateAreas(storage, &*Application::getInstance().current_slice_->scene.current_mesh_group, time_keeper));
        FffGcodeWriter gcode_writer;
        gcode_writer.writeGCode(storage, time_keeper);
        return result;
    }
};

TEST_F(IroningTest, TopLayers)
{
    addBlock();
    const std::map<LayerIndex::value_type, AABB> ironing = getIroning();

    ASSERT_THAT(ironing, testing::ElementsAre(testing::Key(top_layer))) << "Only the top of the block must be ironed.";
    EXPECT_LT(ironing.at(top_layer).min_.X, 1000);
    EXPECT_GT(ironing.at(top_layer).max_.X, 19000);
}

TEST_F(IroningTest, NoTopLayers)
{
    Application::getInstance().current_slice_->scene.settings.add("top_layers", "0");
    addBlock();

    EXPECT_THAT(getIroning(), testing::IsEmpty()) << "There is no top skin to iron.";
}

TEST_F(IroningTest, CuttingMeshWithoutTopLayers)
{
    addBlock();
    addModifierWithoutTopLayers("cutting_mesh");
    const std::map<LayerIndex::value_type, AABB> ironing = getIroning();

    ASSERT_THAT(ironing, testing::ElementsAre(testing::Key(top_layer)));
    EXPECT_LT(ironing.at(top_layer).min_.X, 1000) << "The part of the block outside of the modifier mesh has top skin.";
    EXPECT_LT(ironing.at(top_layer).max_.X, 10000) << "There is no top skin to iron within the modifier mesh.";
}

TEST_F(IroningTest, InfillMeshWithoutTopLayers)
{
    addBlock();
    addModifierWithoutTopLayers("infill_mesh");
    const std::map<LayerIndex::value_type, AABB> ironing = getIroning();

    ASSERT_THAT(ironing, testing::ElementsAre(testing::Key(top_layer))) << "The infill below the top skin must not be ironed.";
    EXPECT_LT(ironing.at(top_layer).min_.X, 1000);
    EXPECT_GT(ironing.at(top_layer).max_.X, 19000) << "An infill mesh doesn't change the top skin of the block.";
}

TEST_F(IroningTest, SpiralizeWithoutTopLayers)
{
    Application::getInstance().current_slice_->scene.settings.add("magic_spiralize", "true");
    Application::getInstance().current_slice_->scene.settings.add("top_layers", "0");
    addBlock();

    EXPECT_THAT(getIroning(), testing::ElementsAre(testing::Key(top_bottom_layer))) << "The topmost bottom layer must be ironed.";
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
