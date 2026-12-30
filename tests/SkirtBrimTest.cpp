// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "SkirtBrim.h"

#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SupportInfillPart.h"
#include "SupportLayer.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/SingleShape.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;

/*
 * A print without build plate adhesion, with a support of 10 x 10 mm that is printed with the second extruder.
 */
class SupportBrimTest : public testing::Test
{
public:
    std::unique_ptr<SliceDataStorage> storage;

    void SetUp() override
    {
        constexpr size_t num_mesh_groups = 1;
        Application::getInstance().current_slice_ = std::make_shared<Slice>(num_mesh_groups);

        Scene& scene = Application::getInstance().current_slice_->scene;
        scene.settings.add("machine_width", "200");
        scene.settings.add("machine_depth", "200");
        scene.settings.add("machine_height", "200");
        scene.settings.add("machine_center_is_zero", "false");
        scene.settings.add("adhesion_type", "none");
        scene.settings.add("skirt_brim_extruder_nr", "-1");
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("skirt_brim_line_width", "0.4");
        scene.settings.add("initial_layer_line_width_factor", "100");
        scene.settings.add("support_extruder_nr_layer_0", "1");
        scene.settings.add("support_infill_extruder_nr", "1");
        scene.settings.add("support_brim_enable", "true");
        scene.settings.add("support_brim_minimum_hole_area", "0");
        scene.settings.add("support_outer_brim_enable", "false");
        scene.settings.add("support_base_outside_width", "0");
        scene.settings.add("support_outside_base_height", "0");
        scene.extruders.emplace_back(0, &scene.settings);
        scene.extruders.emplace_back(1, &scene.settings);

        storage = std::make_unique<SliceDataStorage>();
        storage->support.supportLayers.resize(2);
        storage->support.generated = true;
    }

    /*
     * Put the support on the first layer.
     */
    void addSupport()
    {
        constexpr bool explicitly_closed = false;
        SingleShape square;
        square.push_back(Polygon({ { 0, 0 }, { 10000, 0 }, { 10000, 10000 }, { 0, 10000 } }, explicitly_closed));
        constexpr coord_t support_line_width = 400;
        constexpr bool use_fractional_config = false;
        storage->support.supportLayers[0].support_infill_parts.emplace_back(square, support_line_width, use_fractional_config);
    }

    void generateSupportBrim(const std::string& line_count)
    {
        Application::getInstance().current_slice_->scene.settings.add("support_brim_line_count", line_count);
        SkirtBrim(*storage).generateSupportBrim();
    }
};

TEST_F(SupportBrimTest, BrimThatReplacesAllSupportUsesTheSupportExtruder)
{
    addSupport();
    generateSupportBrim("20");
    ASSERT_FALSE(storage->support_brim.empty());
    ASSERT_TRUE(storage->support.supportLayers[0].support_infill_parts.empty()) << "A brim of 8 mm leaves nothing of a support of 10 mm.";

    EXPECT_EQ(storage->getExtrudersUsed(0), std::vector<bool>({ false, true })) << "Without its extruder the support brim isn't printed.";
    EXPECT_EQ(storage->getExtrudersUsed(1), std::vector<bool>({ false, false })) << "The brim is only on the first layer.";
}

TEST_F(SupportBrimTest, BrimAroundSupportInfillUsesTheSupportExtruder)
{
    addSupport();
    generateSupportBrim("3");
    ASSERT_FALSE(storage->support_brim.empty());
    ASSERT_FALSE(storage->support.supportLayers[0].support_infill_parts.empty());

    EXPECT_EQ(storage->getExtrudersUsed(0), std::vector<bool>({ false, true }));
}

TEST_F(SupportBrimTest, NoSupportOnTheFirstLayerDoesNotUseTheSupportExtruder)
{
    generateSupportBrim("20");
    EXPECT_EQ(storage->getExtrudersUsed(0), std::vector<bool>({ false, false }));
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
