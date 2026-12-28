// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "SliceDataStorage.h"

#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "Slice.h"
#include "types/geometry/AABB.h"
#include "types/geometry/Shape.h"
#include "utils/area_support.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;

/*
 * A printer with a bed of 233 x 215 mm, of which the second nozzle is mounted 18 mm to the right of the first.
 */
class MachineBorderTest : public testing::Test
{
public:
    void SetUp() override
    {
        constexpr size_t num_mesh_groups = 1;
        Application::getInstance().current_slice_ = std::make_shared<Slice>(num_mesh_groups);

        // The front-end sends these as global settings, so the mesh group only has them by inheritance.
        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.settings.add("machine_width", "233");
        scene.settings.add("machine_depth", "215");
        scene.settings.add("machine_height", "200");
        scene.settings.add("machine_shape", "rectangular");
        scene.settings.add("machine_center_is_zero", "false");
        scene.settings.add("machine_disallowed_areas", "[]");
        scene.settings.add("adhesion_type", "skirt");
        scene.settings.add("skirt_brim_extruder_nr", "-1");
        scene.settings.add("prime_blob_enable", "false");
        scene.settings.add("machine_nozzle_offset_y", "0");

        scene.extruders.emplace_back(0, &scene.settings);
        scene.extruders.back().settings_.add("machine_nozzle_offset_x", "0");
        scene.extruders.emplace_back(1, &scene.settings);
        scene.extruders.back().settings_.add("machine_nozzle_offset_x", "18");
    }

    /*
     * Get the bounding box of the machine border when both extruders are used.
     */
    static AABB getBorder(const std::string& nozzle_offsetting, const int extruder_nr)
    {
        Application::getInstance().current_slice_->scene.settings.add("nozzle_offsetting_for_disallowed_areas", nozzle_offsetting);
        SliceDataStorage storage;
        storage.skirt_brim[0].emplace_back();
        storage.skirt_brim[1].emplace_back();
        return AABB(storage.getMachineBorder(extruder_nr));
    }
};

TEST_F(MachineBorderTest, BorderIsLimitedToTheReachOfTheNozzles)
{
    const AABB first_extruder = getBorder("True", 0);
    EXPECT_EQ(first_extruder.min_, Point2LL(0, 0));
    EXPECT_EQ(first_extruder.max_, Point2LL(215000, 215000)) << "The second nozzle is at the right edge then, so the first can't go any further.";

    const AABB second_extruder = getBorder("True", 1);
    EXPECT_EQ(second_extruder.min_, Point2LL(18000, 0)) << "The first nozzle is at the left edge then, so the second can't go any further.";
    EXPECT_EQ(second_extruder.max_, Point2LL(233000, 215000));

    const AABB all_extruders = getBorder("True", -1);
    EXPECT_EQ(all_extruders.min_, Point2LL(18000, 0));
    EXPECT_EQ(all_extruders.max_, Point2LL(215000, 215000));
}

TEST_F(MachineBorderTest, BorderIsTheWholeBedWithoutNozzleOffsetting)
{
    for (const int extruder_nr : { -1, 0, 1 })
    {
        const AABB border = getBorder("False", extruder_nr);
        EXPECT_EQ(border.min_, Point2LL(0, 0)) << "extruder " << extruder_nr;
        EXPECT_EQ(border.max_, Point2LL(233000, 215000)) << "extruder " << extruder_nr;
    }
}

TEST_F(MachineBorderTest, ConicalSupportLeavesRoomForTheDraftShield)
{
    Settings& settings = Application::getInstance().current_slice_->scene.settings;
    settings.add("nozzle_offsetting_for_disallowed_areas", "True");
    settings.add("draft_shield_enabled", "True");
    settings.add("draft_shield_dist", "10");
    settings.add("skirt_brim_line_width", "0.4");
    settings.add("initial_layer_line_width_factor", "150");
    settings.add("skirt_gap", "3");
    settings.add("skirt_line_count", "1");
    settings.add("layer_height", "0.2");
    settings.add("support_infill_extruder_nr", "0");
    settings.add("support_conical_enabled", "True");
    settings.add("support_conical_angle", "30");
    settings.add("support_conical_min_width", "5");
    settings.add("support_join_distance", "0");
    settings.add("meshfix_maximum_resolution", "0.04");
    settings.add("meshfix_maximum_deviation", "0.02");
    settings.add("meshfix_maximum_extrusion_area_deviation", "2000");

    SliceDataStorage storage;
    storage.skirt_brim[0].emplace_back();
    storage.skirt_brim[1].emplace_back();
    Shape support = storage.getRawMachineBorder();
    const AABB bounds(utils::area_support::join(storage, {}, support));

    // Both nozzles must reach the shield, including its wider first layer.
    EXPECT_EQ(bounds.min_, Point2LL(28300, 10300));
    EXPECT_EQ(bounds.max_, Point2LL(204700, 204700));
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
