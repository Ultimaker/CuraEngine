// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "LayerPlan.h"

#include <algorithm>

#include <gmock/gmock.h>
#include <gtest/gtest.h>

#include "Application.h"
#include "RetractionConfig.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "arcus/MockCommunication.h"
#include "gcode/GCodeExport.h"
#include "routing/Comb.h"
#include "routing/NozzleTempInsert.h"
#include "types/Coord_t.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace gcode;
using namespace types::geometry;
using namespace routing;
using namespace types;
using namespace utils;


/*!
 * A fixture to test layer plans with.
 *
 * This fixture gets the previous location initialised to 0,0. You can
 * optionally fill it with some layer data.
 */
// NOLINTBEGIN(misc-non-private-member-variables-in-classes)
class LayerPlanTest : public testing::Test
{
public:
    /*!
     * Cooling settings, which are passed to the layer plan by reference.
     *
     * One for each extruder. There is only one extruder by default in this
     * fixture.
     *
     * \note This needs to be allocated BEFORE layer_plan since the constructor
     * of layer_plan in the initializer list needs to have a valid vector
     * reference.
     */
    std::vector<FanSpeedLayerTimeSettings> fan_speed_layer_time_settings;

    /*!
     * Sliced layers divided up into regions for each structure.
     */
    SliceDataStorage* storage;

    /*!
     * A pre-filled layer plan.
     */
    LayerPlan layer_plan;

    /*!
     * A shortcut to easily modify settings in a test.
     */
    Settings* settings;

    /*!
     * An empty mesh. You need to add the layers you want to test with yourself.
     *
     * Necessary to get per-mesh settings. This fixture doesn't add per-mesh
     * setting overrides, so the settings are just the global ones.
     */
    Mesh mesh;

    LayerPlanTest()
        : storage(setUpStorage())
        , layer_plan(*storage, 100, 10000, 100, 0, fan_speed_layer_time_settings, 20, 10, 5000)
    {
    }

    /*!
     * Prepares the slice data storage before passing it to the layer plan.
     *
     * In order to prepare the slice data storage, the Application class is also
     * initialized with a proper current slice and all of the settings it needs.
     *
     * This needs to be done in a separate function so that it can be executed
     * in the initializer list.
     * \return That same SliceDataStorage.
     */
    SliceDataStorage* setUpStorage()
    {
        constexpr size_t num_mesh_groups = 1;
        Application::getInstance().current_slice_ = std::make_shared<Slice>(num_mesh_groups);

        // Define all settings in the mesh group. The extruder train and model settings will fall back on that then.
        settings = &Application::getInstance().current_slice_->scene.current_mesh_group->settings;
        // Default settings. These are not (always) the FDM printer defaults, but sometimes just setting values that can be recognised
        // uniquely as much as possible.
        settings->add("acceleration_prime_tower", "5008");
        settings->add("acceleration_skirt_brim", "5007");
        settings->add("acceleration_support_bottom", "5005");
        settings->add("acceleration_support_infill", "5009");
        settings->add("acceleration_support_roof", "5004");
        settings->add("acceleration_travel", "5006");
        settings->add("skirt_brim_extruder_nr", "0");
        settings->add("adhesion_extruder_nr", "0");
        settings->add("raft_base_extruder_nr", "0");
        settings->add("raft_interface_extruder_nr", "0");
        settings->add("raft_surface_extruder_nr", "0");
        settings->add("adhesion_type", "brim");
        settings->add("cool_fan_full_layer", "3");
        settings->add("cool_fan_speed_0", "0");
        settings->add("cool_fan_speed_min", "75");
        settings->add("cool_fan_speed_max", "100");
        settings->add("cool_min_speed", "10");
        settings->add("cool_min_layer_time", "5");
        settings->add("cool_min_layer_time_fan_speed_max", "10");
        settings->add("initial_layer_line_width_factor", "1.0");
        settings->add("jerk_prime_tower", "5.8");
        settings->add("jerk_skirt_brim", "5.7");
        settings->add("jerk_support_bottom", "5.5");
        settings->add("jerk_support_infill", "5.9");
        settings->add("jerk_support_roof", "5.4");
        settings->add("jerk_travel", "5.6");
        settings->add("layer_height", "0.1");
        settings->add("layer_start_x", "0");
        settings->add("layer_start_y", "0");
        settings->add("machine_center_is_zero", "false");
        settings->add("machine_depth", "1000");
        settings->add("machine_extruders_share_nozzle", "false");
        settings->add("machine_height", "1000");
        settings->add("machine_nozzle_tip_outer_diameter", "1");
        settings->add("machine_width", "1000");
        settings->add("material_flow_layer_0", "100");
        settings->add("meshfix_maximum_travel_resolution", "0");
        settings->add("prime_tower_enable", "false");
        settings->add("prime_tower_mode", "normal");
        settings->add("prime_tower_flow", "108");
        settings->add("prime_tower_line_width", "0.48");
        settings->add("prime_tower_min_volume", "10");
        settings->add("prime_tower_size", "40");
        settings->add("raft_interface_layers", "1");
        settings->add("raft_surface_layers", "1");
        settings->add("raft_base_line_width", "0.401");
        settings->add("raft_base_acceleration", "5001");
        settings->add("raft_base_flow", "100");
        settings->add("raft_base_jerk", "5.1");
        settings->add("raft_base_speed", "51");
        settings->add("raft_base_thickness", "0.101");
        settings->add("raft_interface_acceleration", "5002");
        settings->add("raft_interface_flow", "100");
        settings->add("raft_interface_jerk", "5.2");
        settings->add("raft_interface_line_width", "0.402");
        settings->add("raft_interface_speed", "52");
        settings->add("raft_interface_thickness", "0.102");
        settings->add("raft_interface_layers", "3");
        settings->add("raft_surface_acceleration", "5003");
        settings->add("raft_surface_flow", "100");
        settings->add("raft_surface_jerk", "5.3");
        settings->add("raft_surface_line_width", "0.403");
        settings->add("raft_surface_speed", "53");
        settings->add("raft_surface_thickness", "0.103");
        settings->add("raft_surface_layers", "3");
        settings->add("retraction_amount", "8");
        settings->add("retraction_combing", "off");
        settings->add("retraction_count_max", "30");
        settings->add("retraction_enable", "false");
        settings->add("retraction_extra_prime_amount", "1");
        settings->add("retraction_extrusion_window", "10");
        settings->add("retraction_hop", "1.5");
        settings->add("retraction_hop_enabled", "false");
        settings->add("retraction_hop_only_when_collides", "false");
        settings->add("retraction_min_travel", "0");
        settings->add("retraction_prime_speed", "12");
        settings->add("retraction_retract_speed", "11");
        settings->add("skirt_brim_line_width", "0.47");
        settings->add("skirt_brim_material_flow", "107");
        settings->add("skirt_brim_speed", "57");
        settings->add("speed_prime_tower", "58");
        settings->add("speed_slowdown_layers", "1");
        settings->add("speed_support_bottom", "55");
        settings->add("speed_support_infill", "59");
        settings->add("speed_support_roof", "54");
        settings->add("speed_travel", "56");
        settings->add("support_bottom_extruder_nr", "0");
        settings->add("support_bottom_line_width", "0.405");
        settings->add("support_bottom_material_flow", "105");
        settings->add("support_infill_extruder_nr", "0");
        settings->add("support_line_width", "0.49");
        settings->add("support_material_flow", "109");
        settings->add("support_roof_extruder_nr", "0");
        settings->add("support_roof_line_width", "0.404");
        settings->add("support_roof_material_flow", "104");
        settings->add("support_top_distance", "200");
        settings->add("wall_line_count", "3");
        settings->add("wall_line_width_x", "0.3");
        settings->add("wall_line_width_0", "0.301");
        settings->add("travel_avoid_other_parts", "true");
        settings->add("travel_avoid_supports", "true");

        Application::getInstance().current_slice_->scene.extruders.emplace_back(0, settings); // Add an extruder train.

        // Set the fan speed layer time settings (since the LayerPlan constructor copies these).
        FanSpeedLayerTimeSettings fan_settings;
        fan_settings.cool_min_layer_time = settings->get<Duration>("cool_min_layer_time");
        fan_settings.cool_min_layer_time_fan_speed_max = settings->get<Duration>("cool_min_layer_time_fan_speed_max");
        fan_settings.cool_fan_speed_0 = settings->get<Ratio>("cool_fan_speed_0");
        fan_settings.cool_fan_speed_min = settings->get<Ratio>("cool_fan_speed_min");
        fan_settings.cool_fan_speed_max = settings->get<Ratio>("cool_fan_speed_max");
        fan_settings.cool_min_speed = settings->get<Velocity>("cool_min_speed");
        fan_settings.cool_fan_full_layer = settings->get<LayerIndex>("cool_fan_full_layer");
        fan_speed_layer_time_settings.push_back(fan_settings);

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

    void SetUp() override
    {
        layer_plan.addTravel_simple(Point2LL(0, 0)); // Make sure that it appears as if we have already done things in this layer plan. Just the standard case.
    }

    /*!
     * Cleaning up after a test is hardly necessary but just for neatness.
     */
    void TearDown() override
    {
        delete storage;
    }
};

// Test all combinations of these settings in parameterised tests.
std::vector<std::string> retraction_enable = { "false", "true" };
std::vector<std::string> hop_enable = { "false", "true" };
std::vector<std::string> combing = { "off", "all" };
std::vector<bool> is_long = { false, true }; // Is the travel move longer than retraction_min_travel.
std::vector<bool> is_long_combing = { false, true }; // Is the total travel distance longer than retraction_combing_max_distance.
enum AddTravelTestScene
{
    Open, // The travel move goes through open air. There's nothing in the entire layer.
    Inside, // The travel move goes through a part on the inside.
    Obstruction, // The travel move goes through open air, but there's something in the way that needs to be avoided.
    InsideObstruction, // The travel move goes through the inside of a part, but there's a hole in the way that needs to be avoided.
    OtherPart // The travel move goes from one part to another.
};
std::vector<AddTravelTestScene> scene = { Open, Inside, Obstruction, InsideObstruction, OtherPart };

/*!
 * Parameters for the AddTravelTest class.
 *
 * Instead of using a tuple for this, an explicit struct makes the code easier
 * to read since you can get individual parameters by name rather than using
 * std::get<4> or something.
 */
struct AddTravelParameters
{
    std::string retraction_enable;
    std::string hop_enable;
    std::string combing;
    bool is_long;
    bool is_long_combing;
    AddTravelTestScene scene;

    /*!
     * Unrolls the parameters.
     * \param parameters The parameters as received by testing::Combine().
     */
    AddTravelParameters(const std::tuple<std::string, std::string, std::string, bool, bool, AddTravelTestScene>& parameters)
    {
        retraction_enable = std::get<0>(parameters);
        hop_enable = std::get<1>(parameters);
        combing = std::get<2>(parameters);
        is_long = std::get<3>(parameters);
        is_long_combing = std::get<4>(parameters);
        scene = std::get<5>(parameters);
    }

    /*!
     * Return whether the travel move goes through open air (outside of parts).
     * \return Whether the travel move goes through open air (outside of parts).
     */
    bool throughOutside() const
    {
        return scene == AddTravelTestScene::Open || scene == AddTravelTestScene::Obstruction || scene == AddTravelTestScene::OtherPart;
    }

    /*!
     * Return whether the travel move is forced to penetrate any walls.
     * \return Whether the travel move is forced to penetrate any walls.
     */
    bool throughWalls() const
    {
        return scene == AddTravelTestScene::OtherPart;
    }
};

/*!
 * Parameterised testing class that combines many combinations of cases to test
 * travel moves in. The parameters are in the same order as above:
 * 1. retraction_enable
 * 2. hop_enable
 * 3. combing mode
 * 4. Long travel move.
 * 5. Long travel move (combing).
 * 6. Scene.
 */
class AddTravelTest : public LayerPlanTest, public testing::WithParamInterface<std::tuple<std::string, std::string, std::string, bool, bool, AddTravelTestScene>>
{
public:
    // Parameters to test with.
    AddTravelParameters parameters;

    // Some obstacles that can be placed in the scene.
    Polygon around_start_end; // Around both the start and end position.
    Polygon around_start; // Only around the start position.
    Polygon around_end; // Only around the end position.
    Polygon between; // Between the start and end position.
    Polygon between_hole; // Negative polygon between the start and end position (a hole).

    AddTravelTest()
        : parameters(std::make_tuple<std::string, std::string, std::string, bool, bool, AddTravelTestScene>("false", "false", "off", false, false, AddTravelTestScene::Open))
    {
        around_start_end.push_back(Point2LL(-100, -100));
        around_start_end.push_back(Point2LL(500100, -100));
        around_start_end.push_back(Point2LL(500100, 500100));
        around_start_end.push_back(Point2LL(-100, 500100));

        around_start.push_back(Point2LL(-100, -100));
        around_start.push_back(Point2LL(100, -100));
        around_start.push_back(Point2LL(100, 100));
        around_start.push_back(Point2LL(-100, 100));

        around_end.push_back(Point2LL(249900, 249900));
        around_end.push_back(Point2LL(250100, 249900));
        around_end.push_back(Point2LL(250100, 250100));
        around_end.push_back(Point2LL(249900, 249900));

        between.push_back(Point2LL(250000, 240000));
        between.push_back(Point2LL(260000, 240000));
        between.push_back(Point2LL(260000, 300000));
        between.push_back(Point2LL(250000, 300000));

        between_hole.push_back(Point2LL(250000, 240000));
        between_hole.push_back(Point2LL(250000, 300000));
        between_hole.push_back(Point2LL(260000, 300000));
        between_hole.push_back(Point2LL(260000, 240000));
    }

    /*!
     * Runs the actual test, adding a travel move to the layer plan with the
     * specified parameters.
     * \param parameters The parameter object provided to the test.
     * \return The resulting g-code path.
     */
    GCodePath run(const std::tuple<std::string, std::string, std::string, bool, bool, AddTravelTestScene>& combine_parameters)
    {
        parameters = AddTravelParameters(combine_parameters);
        settings->add("retraction_enable", parameters.retraction_enable);
        settings->add("retraction_hop_enabled", parameters.hop_enable);
        settings->add("retraction_combing", parameters.combing);
        settings->add("retraction_min_travel", parameters.is_long ? "1" : "10000"); // If disabled, give it a high minimum travel so we're sure that our travel move is shorter.
        storage->retraction_wipe_config_per_extruder[0].retraction_config.retraction_min_travel_distance
            = settings->get<coord_t>("retraction_min_travel"); // Update the copy that the storage has of this.
        settings->add("retraction_combing_max_distance", parameters.is_long_combing ? "1" : "10000");

        Shape slice_data;
        switch (parameters.scene)
        {
        case Open:
            layer_plan.setIsInside(false);
            layer_plan.was_inside_ = false;
            break;
        case Inside:
            slice_data.push_back(around_start_end);
            layer_plan.setIsInside(true);
            layer_plan.was_inside_ = true;
            break;
        case Obstruction:
            slice_data.push_back(between);
            layer_plan.setIsInside(false);
            layer_plan.was_inside_ = false;
            break;
        case InsideObstruction:
            slice_data.push_back(around_start_end);
            slice_data.push_back(between_hole);
            layer_plan.setIsInside(true);
            layer_plan.was_inside_ = true;
            break;
        case OtherPart:
            slice_data.push_back(around_start);
            slice_data.push_back(around_end);
            layer_plan.setIsInside(true);
            layer_plan.was_inside_ = true;
            break;
        }
        layer_plan.comb_boundary_minimum_ = slice_data;
        layer_plan.comb_boundary_preferred_ = slice_data; // We don't care about the combing accuracy itself, so just use the same for both.
        if (parameters.combing != "off")
        {
            layer_plan.comb_ = new Comb(
                *storage,
                100, // layer_nr
                layer_plan.comb_boundary_minimum_,
                layer_plan.comb_boundary_preferred_,
                20, // comb_boundary_offset
                5000, // travel_avoid_distance
                10 // comb_move_inside_distance
            );
        }
        else
        {
            layer_plan.comb_ = nullptr;
        }

        const Point2LL destination(500000, 500000);
        return layer_plan.addTravel(destination);
    }
};
// NOLINTEND(misc-non-private-member-variables-in-classes)

INSTANTIATE_TEST_SUITE_P(
    AllCombinations,
    AddTravelTest,
    testing::Combine(
        testing::ValuesIn(retraction_enable),
        testing::ValuesIn(hop_enable),
        testing::ValuesIn(combing),
        testing::ValuesIn(is_long),
        testing::ValuesIn(is_long_combing),
        testing::ValuesIn(scene)));

/*!
 * Test if there are indeed no retractions if retractions are disabled.
 */
TEST_P(AddTravelTest, NoRetractionIfDisabled)
{
    const GCodePath result = run(GetParam());

    if (parameters.retraction_enable == "false")
    {
        EXPECT_FALSE(result.retract) << "If retraction is disabled it should not retract.";
    }
}

/*!
 * Test if there are indeed no Z hops if they are disabled.
 */
TEST_P(AddTravelTest, NoHopIfDisabled)
{
    const GCodePath result = run(GetParam());

    if (parameters.hop_enable == "false")
    {
        EXPECT_FALSE(result.perform_z_hop) << "If Z hop is disabled it should not hop.";
    }
}

/*!
 * Test if there are no retractions if the travel move is short, regardless of
 * whether retractions are enabled or not.
 */
TEST_P(AddTravelTest, NoRetractionIfShort)
{
    const GCodePath result = run(GetParam());

    if (! parameters.is_long)
    {
        EXPECT_FALSE(result.retract) << "If the travel move is shorter than retraction_min_travel, it should not retract.";
    }
}

/*!
 * Tests that without combing we do a retraction (if enabled).
 */
TEST_P(AddTravelTest, NoCombingRetraction)
{
    const GCodePath result = run(GetParam());

    if (parameters.retraction_enable == "true" && parameters.combing == "off" && parameters.is_long)
    {
        EXPECT_TRUE(result.retract) << "If we don't do combing, we should always retract since we aren't even checking if any walls are crossed.";
    }
}

/*!
 * Tests that we don't retract for short combing moves.
 */
TEST_P(AddTravelTest, NoRetractionShortCombing)
{
    const GCodePath result = run(GetParam());

    if (parameters.combing != "off" && ! parameters.is_long_combing && ! parameters.throughOutside())
    {
        EXPECT_FALSE(result.retract) << "Combing move is shorter than the retraction_combing_max_distance, so it shouldn't retract.";
    }
}

/*!
 * Tests that we do retract for long combing moves (if enabled).
 */
TEST_P(AddTravelTest, RetractionLongCombing)
{
    const GCodePath result = run(GetParam());

    //  Combing is enabled              combing move is longer  not too short to not retract         retraction enabled
    if (parameters.combing != "off" && parameters.is_long_combing && parameters.is_long && parameters.retraction_enable == "true")
    {
        EXPECT_TRUE(result.retract) << "Combing move is longer than the retraction_combing_max_distance, so it should retract.";
    }
}

/*!
 * Tests that we always hop if retracting (if enabled), except for long combing
 * moves.
 */
TEST_P(AddTravelTest, HopWhenRetracting)
{
    const GCodePath result = run(GetParam());

    if (result.retract)
    {
        if (parameters.combing != "off" && parameters.is_long_combing && ! parameters.throughWalls() && ! parameters.throughOutside())
        {
            EXPECT_FALSE(result.perform_z_hop) << "If combing without hitting any walls, it should not hop, but if the combing move is long it might still retract.";
        }
        else if (parameters.hop_enable == "true")
        {
            EXPECT_TRUE(result.perform_z_hop) << "If hop is enabled and we retract, we must also hop.";
        }
        else
        {
            EXPECT_FALSE(result.perform_z_hop) << "Hop is disabled so even though we retract we will not hop.";
        }
    }
}

/*!
 * Tests that we make a retraction if combing is enabled but fails to find a
 * valid path.
 */
TEST_P(AddTravelTest, RetractIfCombingImpossible)
{
    const GCodePath result = run(GetParam());

    if (parameters.retraction_enable != "true" || ! parameters.is_long || parameters.combing == "off")
    {
        return; // Not interested if retraction is disabled, the move is too short to retract or it's not combing.
    }
    if (parameters.throughOutside())
    {
        EXPECT_TRUE(result.retract) << "If traveling through air, it should retract.";
    }
    else if (! parameters.is_long_combing)
    {
        EXPECT_FALSE(result.retract) << "If combing is possible, it should not retract (unless the travel move is too long).";
    }
}

/*!
 * Tests to verify that when there is no retraction, then there should also be no unretraction before the last travel
 * move in the path.
 */
TEST_P(AddTravelTest, NoUnretractBeforeLastTravelMoveIfNoPriorRetraction)
{
    const GCodePath result = run(GetParam());

    if (! result.retract)
    {
        EXPECT_FALSE(result.unretract_before_last_travel_move) << "If no retraction has been issued, then there should also be no unretraction before the last travel move.";
    }
}

class OverhangSpeedTest : public LayerPlanTest
{
};

/*!
 * Verifies that addExtrusionMove applies the override area's reduced speed_factor
 * when an overhang override area covers the whole move.
 *
 * Regression guard: masks were previously cleared prematurely inside preProcessInsets()
 * before endProcessInsets() drew the walls, causing speed_factor to always be 1.0.
 */
TEST_F(OverhangSpeedTest, SpeedFactorAppliedWhenMasksSet)
{
    // A huge override area covering the whole move means every point lands in the overhang zone
    // and receives the reduced speed_ratio.
    constexpr Ratio overhang_speed_ratio = 0.5_r;
    Shape overhang_region;
    overhang_region.emplace_back();
    overhang_region.back().emplace_back(-mmToInt(1000), -mmToInt(1000));
    overhang_region.back().emplace_back(mmToInt(1000), -mmToInt(1000));
    overhang_region.back().emplace_back(mmToInt(1000), mmToInt(1000));
    overhang_region.back().emplace_back(-mmToInt(1000), mmToInt(1000));

    const OverrideAreas overhang_areas{ OverrideArea{ overhang_region, PrintSegmentAttribute::Overhanging, nullptr, overhang_speed_ratio } };

    const GCodePathConfig config{
        .type = PrintFeatureType::OuterWall,
        .line_width = mmToInt(0.4),
        .layer_thickness = mmToInt(0.1),
        .flow = 1.0_r,
        .speed_derivatives = SpeedDerivatives{ Velocity{ 50.0 }, Acceleration{ 1000.0 }, Velocity{ 10.0 } },
    };

    // SetUp() placed last_planned_position at (0,0). Move somewhere entirely in the overhang zone.
    layer_plan.addExtrusionMove(Point3LL(mmToInt(10), 0, 0), config, overhang_areas, SpaceFillType::Lines);

    const auto& paths = layer_plan.extruder_plans_.back().paths_;
    const bool any_reduced = std::any_of(
        paths.begin(),
        paths.end(),
        [](const GCodePath& p)
        {
            return ! p.isTravelPath() && p.speed_factor < 1.0_r;
        });

    EXPECT_TRUE(any_reduced) << "Overhang speed_factor should be < 1.0 when masks are set";
}

/*!
 * Verifies that a move crossing from the supported region into the overhang zone is
 * split into two sub-paths: one at full speed and one at the reduced overhang speed.
 */
TEST_F(OverhangSpeedTest, SpeedFactorSplitAtOverhangBoundary)
{
    // supported_region: 20x20 mm square centred at origin — points inside get no override (full speed)
    // overhang_region: the rest of a huge area outside the square — gets speed_ratio = 0.5 (overhang)
    Shape supported_region;
    supported_region.emplace_back();
    supported_region.back().emplace_back(-mmToInt(10), -mmToInt(10));
    supported_region.back().emplace_back( mmToInt(10), -mmToInt(10));
    supported_region.back().emplace_back( mmToInt(10),  mmToInt(10));
    supported_region.back().emplace_back(-mmToInt(10),  mmToInt(10));

    Shape full_area;
    full_area.emplace_back();
    full_area.back().emplace_back(-mmToInt(1000), -mmToInt(1000));
    full_area.back().emplace_back(mmToInt(1000), -mmToInt(1000));
    full_area.back().emplace_back(mmToInt(1000), mmToInt(1000));
    full_area.back().emplace_back(-mmToInt(1000), mmToInt(1000));

    const Shape overhang_region = full_area.difference(supported_region);
    const OverrideAreas overhang_areas{ OverrideArea{ overhang_region, PrintSegmentAttribute::Overhanging, nullptr, 0.5_r } };

    const GCodePathConfig config{
        .type = PrintFeatureType::OuterWall,
        .line_width = mmToInt(0.4),
        .layer_thickness = mmToInt(0.1),
        .flow = 1.0_r,
        .speed_derivatives = SpeedDerivatives{ Velocity{ 50.0 }, Acceleration{ 1000.0 }, Velocity{ 10.0 } },
    };

    // Start at (0,0) inside the square. Move to (50mm,0,0), crossing the boundary at x=10mm.
    layer_plan.addExtrusionMove(Point3LL(mmToInt(50), 0, 0), config, overhang_areas, SpaceFillType::Lines);

    const auto& paths = layer_plan.extruder_plans_.back().paths_;
    bool found_full_speed = false;
    bool found_reduced_speed = false;
    for (const GCodePath& path : paths)
    {
        if (path.isTravelPath()) continue;
        if (path.speed_factor >= 1.0_r) found_full_speed = true;
        if (path.speed_factor < 1.0_r)  found_reduced_speed = true;
    }

    EXPECT_TRUE(found_full_speed)    << "Segment inside supported region should have full speed";
    EXPECT_TRUE(found_reduced_speed) << "Segment crossing into overhang should have reduced speed";
}

/*!
 * Parameters for the EarlyUnretractTest class.
 */
struct EarlyUnretractParameters
{
    std::string name; //!< The name of the test case.
    bool firmware_retract; //!< Whether the firmware handles the retractions.
    Ratio during_travel_ratio; //!< The ratio of the retraction and priming that is performed during the travel move.
    coord_t z_hop; //!< The height of the Z hop during the travel move, in micrometers.
    bool has_previous_travel; //!< Whether there is another retracted travel move right before the one that is tested.
    std::string expected_gcode; //!< The g-code that should be written from the unretraction up to the extrusion after the travel move.
};

/*!
 * Tests writing a travel move that is unretracted before its last segment.
 */
class EarlyUnretractTest : public LayerPlanTest, public testing::WithParamInterface<EarlyUnretractParameters>
{
public:
    /*!
     * Adds the settings that are required to write g-code, and applies the parameters.
     */
    void SetUp() override
    {
        LayerPlanTest::SetUp();

        settings->add("acceleration_enabled", "false");
        settings->add("acceleration_travel_enabled", "false");
        settings->add("build_volume_fan_nr", "0");
        settings->add("coasting_enable", "false");
        settings->add("cool_lift_head", "false");
        settings->add("flow_rate_extrusion_offset_factor", "0");
        settings->add("flow_rate_max_extrusion_offset", "0");
        settings->add("jerk_enabled", "false");
        settings->add("jerk_travel_enabled", "false");
        settings->add("machine_always_write_active_tool", "false");
        settings->add("machine_extruder_cooling_fan_number", "0");
        settings->add("machine_firmware_retract", GetParam().firmware_retract ? "true" : "false");
        settings->add("machine_gcode_flavor", "Marlin");
        settings->add("machine_heated_bed", "false");
        settings->add("machine_name", "Your favourite 3D printer");
        settings->add("machine_use_extruder_offset_to_offset_coords", "false");
        settings->add("material_bed_temp_prepend", "true");
        settings->add("material_diameter", "1.75");
        settings->add("ppr_enable", "false");
        settings->add("relative_extrusion", "true");
        settings->add("retract_at_layer_change", "false");
        settings->add("speed_z_hop", "10");
        for (const std::string axis : { "x", "y", "z", "e" })
        {
            settings->add("machine_max_feedrate_" + axis, "300");
            settings->add("machine_max_acceleration_" + axis, "3000");
        }
        settings->add("machine_acceleration", "3000");
        settings->add("machine_max_jerk_e", "5");
        settings->add("machine_max_jerk_xy", "20");
        settings->add("machine_max_jerk_z", "0.4");
        settings->add("machine_minimum_feedrate", "0");
        Settings& scene_settings = Application::getInstance().current_slice_->scene.settings;
        scene_settings.add("cool_during_extruder_switch", "unchanged");
        scene_settings.add("machine_scale_fan_speed_zero_to_one", "false");

        RetractionConfig& retraction_config = storage->retraction_wipe_config_per_extruder[0].retraction_config;
        retraction_config.prime_volume = 0.0;
        retraction_config.retract_during_travel = GetParam().during_travel_ratio;
        retraction_config.prime_during_travel = GetParam().during_travel_ratio;
        retraction_config.keep_retracting_during_travel = false;
        retraction_config.zHop = GetParam().z_hop;
    }

    void TearDown() override
    {
        Application::getInstance().communication_ = nullptr;
        LayerPlanTest::TearDown();
    }
};

INSTANTIATE_TEST_SUITE_P(
    RetractionTypes,
    EarlyUnretractTest,
    testing::Values(
        EarlyUnretractParameters{ .name = "Stationary",
                                  .firmware_retract = false,
                                  .during_travel_ratio = 0.0_r,
                                  .z_hop = 0,
                                  .has_previous_travel = false,
                                  .expected_gcode = "G1 F720 E8\nG0 F3360 X201 Y0.00\n;TYPE:WALL-OUTER\nG1 F3000 X201 Y10 E" },
        EarlyUnretractParameters{ .name = "DuringTravel",
                                  .firmware_retract = false,
                                  .during_travel_ratio = 0.5_r,
                                  .z_hop = 0,
                                  .has_previous_travel = false,
                                  .expected_gcode = "G1 F720 E4.21429\nG0 F3360 X201 Y0.00\n;TYPE:WALL-OUTER\nG1 F3000 X201 Y10 E" },
        EarlyUnretractParameters{ .name = "ZHop",
                                  .firmware_retract = false,
                                  .during_travel_ratio = 0.0_r,
                                  .z_hop = 1000,
                                  .has_previous_travel = false,
                                  .expected_gcode = "G1 F720 E8\nG0 F3360 X201 Y0.00\n;TYPE:WALL-OUTER\nG1 F600 Z10\nG1 F3000 X201 Y10 E" },
        EarlyUnretractParameters{ .name = "ZHopAfterTravel",
                                  .firmware_retract = false,
                                  .during_travel_ratio = 0.0_r,
                                  .z_hop = 1000,
                                  .has_previous_travel = true,
                                  .expected_gcode = "G1 F720 E8\nG0 F3360 X201 Y0.00\n;TYPE:WALL-OUTER\nG1 F600 Z10\nG1 F3000 X201 Y10 E" },
        EarlyUnretractParameters{ .name = "Firmware",
                                  .firmware_retract = true,
                                  .during_travel_ratio = 0.0_r,
                                  .z_hop = 0,
                                  .has_previous_travel = false,
                                  .expected_gcode = "G11\nG0 X201 Y0.00\n;TYPE:WALL-OUTER\nG1 F3000 X201 Y10 E" }),
    [](const testing::TestParamInfo<EarlyUnretractParameters>& info)
    {
        return info.param.name;
    });

/*!
 * Tests that the filament is not retracted again after it has been unretracted before the last segment of a travel move.
 */
TEST_P(EarlyUnretractTest, NoRetractionAfterUnretract)
{
    if (GetParam().has_previous_travel)
    {
        GCodePath& previous_travel = layer_plan.addTravel(Point2LL(mmToInt(100), 0));
        previous_travel.retract = true;
        previous_travel.perform_z_hop = GetParam().z_hop > 0;
    }

    GCodePath& travel = layer_plan.addTravel(Point2LL(mmToInt(200), 0));
    travel.points.emplace_back(mmToInt(201), 0, 0);
    travel.retract = true;
    travel.perform_z_hop = GetParam().z_hop > 0;
    travel.unretract_before_last_travel_move = true;

    const GCodePathConfig wall_config{
        .type = PrintFeatureType::OuterWall,
        .line_width = mmToInt(0.4),
        .layer_thickness = mmToInt(0.1),
        .flow = 1.0_r,
        .speed_derivatives = SpeedDerivatives{ Velocity{ 50.0 }, Acceleration{ 1000.0 }, Velocity{ 10.0 } },
    };
    layer_plan.addExtrusionMove(Point3LL(mmToInt(201), mmToInt(10), 0), wall_config, SpaceFillType::Lines);

    std::string written_gcode;
    const auto communication = std::make_shared<testing::NiceMock<MockCommunication>>();
    ON_CALL(*communication, sendGCodePart)
        .WillByDefault(
            [&written_gcode](const std::string& gcode_part)
            {
                written_gcode += gcode_part;
            });
    Application::getInstance().communication_ = communication;
    Application::getInstance().startThreadPool();

    GCodeExport gcode;
    constexpr size_t start_extruder = 0;
    gcode.preSetup(start_extruder);
    layer_plan.writeGCode(gcode);
    gcode.sendFinalGCode();

    EXPECT_THAT(written_gcode, testing::HasSubstr(GetParam().expected_gcode));
}

TEST(NozzleTempInsertTest, SortNozzleTempInsterts)
{
    std::vector<NozzleTempInsert> nozzle_temp_inserts{
        { .path_idx = 1, .extruder = 1, .temperature = 100., .wait = true }, { .path_idx = 2, .extruder = 1, .temperature = 110., .wait = false, .time_after_path_start = 2. },
        { .path_idx = 1, .extruder = 1, .temperature = 120., .wait = true }, { .path_idx = 5, .extruder = 1, .temperature = 130., .wait = false, .time_after_path_start = 1. },
        { .path_idx = 5, .extruder = 1, .temperature = 140., .wait = true }, { .path_idx = 2, .extruder = 1, .temperature = 150., .wait = false, .time_after_path_start = 1. },
    };
    std::stable_sort(nozzle_temp_inserts.begin(), nozzle_temp_inserts.end());
    EXPECT_EQ(nozzle_temp_inserts[0].temperature, 100.);
    EXPECT_EQ(nozzle_temp_inserts[1].temperature, 120.);
    EXPECT_EQ(nozzle_temp_inserts[2].temperature, 150.);
    EXPECT_EQ(nozzle_temp_inserts[3].temperature, 110.);
    EXPECT_EQ(nozzle_temp_inserts[4].temperature, 140.);
    EXPECT_EQ(nozzle_temp_inserts[5].temperature, 130.);
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
