// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "utils/raft.h" // The code under test.

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>

#include <gtest/gtest.h>

#include "Application.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SupportInfillPart.h"
#include "types/geometry/AABB.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "types/geometry/SingleShape.h"
#include "utils/area_support.h" // The support base determines how much raft is needed.

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*
 * A printer with a build plate of 200 x 200 mm, and support of 20 x 20 mm that needs a raft with a margin of 15 mm.
 */
class RaftTest : public testing::Test
{
public:
    void SetUp() override
    {
        Application::getInstance().startThreadPool();
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);
        Settings& settings = Application::getInstance().current_slice_->scene.settings;
        std::ifstream file(std::filesystem::path(__FILE__).parent_path().parent_path() / "test_default_settings.txt");
        ASSERT_TRUE(file);
        std::string line;
        while (std::getline(file, line))
        {
            const size_t separator = line.find('=');
            settings.add(line.substr(0, separator), line.substr(separator + 1));
        }
        settings.add("adhesion_type", "raft");
        settings.add("machine_width", "200");
        settings.add("machine_depth", "200");
        settings.add("machine_disallowed_areas", "[]");
        // These are not in the file with default settings.
        settings.add("support_base_inside_width", "4");
        settings.add("support_base_outside_width", "4");
        settings.add("support_inside_base_curve_magnitude", "4");
        settings.add("support_inside_base_height", "0.15");
        settings.add("support_outer_brim_enable", "false");
        settings.add("support_outside_base_curve_magnitude", "4");
        settings.add("support_outside_base_height", "0.15");
        Application::getInstance().current_slice_->scene.extruders.emplace_back(0, &settings);
    }

    void TearDown() override
    {
        Application::getInstance().current_slice_.reset();
    }

    /*
     * Generate the raft for support with its lower left corner at the given position in mm.
     */
    static void generateRaft(SliceDataStorage& storage, const double x, const double y)
    {
        const Point2LL corner(mmToInt(x), mmToInt(y));
        SingleShape outline;
        outline.push_back(Polygon({ corner, corner + Point2LL(20000, 0), corner + Point2LL(20000, 20000), corner + Point2LL(0, 20000) }, false));
        constexpr coord_t support_line_width = 400;
        constexpr bool use_fractional_config = false;
        storage.support.generated = true;
        storage.support.supportLayers.resize(1);
        storage.support.supportLayers.front().support_infill_parts.emplace_back(outline, support_line_width, use_fractional_config);

        area_support::generateSupportBase(storage);
        raft::generate(storage);
    }

    /*
     * Check the bounding boxes of all layers of the raft. The corners of the raft are rounded, which gives small rounding errors.
     */
    static void expectRaft(const SliceDataStorage& storage, const AABB& expected)
    {
        constexpr coord_t tolerance = 20;
        for (const Shape& outline : { storage.raft_base_outline, storage.raft_interface_outline, storage.raft_surface_outline })
        {
            const AABB raft(outline);
            EXPECT_NEAR(raft.min_.X, expected.min_.X, tolerance);
            EXPECT_NEAR(raft.min_.Y, expected.min_.Y, tolerance);
            EXPECT_NEAR(raft.max_.X, expected.max_.X, tolerance);
            EXPECT_NEAR(raft.max_.Y, expected.max_.Y, tolerance);
        }
    }
};

TEST_F(RaftTest, HasMarginAroundSupport)
{
    SliceDataStorage storage;
    generateRaft(storage, 90, 90);
    expectRaft(storage, AABB(Point2LL(75000, 75000), Point2LL(125000, 125000)));
}

TEST_F(RaftTest, StaysWithinBuildPlate)
{
    SliceDataStorage storage;
    generateRaft(storage, 5, 177);
    expectRaft(storage, AABB(Point2LL(0, 162000), Point2LL(40000, 200000)));
    EXPECT_TRUE(storage.raft_base_outline.difference(storage.getMachineBorder()).empty());
}

TEST_F(RaftTest, StaysBelowThePrint)
{
    SliceDataStorage storage;
    generateRaft(storage, 90, 190);
    expectRaft(storage, AABB(Point2LL(75000, 175000), Point2LL(125000, 210000)));
}

TEST_F(RaftTest, StaysBelowShields)
{
    // A part of the build plate can't be used, and the shields cross both that part and the edge of the build plate.
    Application::getInstance().current_slice_->scene.settings.add("machine_disallowed_areas", "[[[-50, -90], [-30, -90], [-30, -70], [-50, -70]]]");
    Shape shield;
    shield.push_back(Polygon({ Point2LL(60000, 160000), Point2LL(140000, 160000), Point2LL(140000, 205000), Point2LL(60000, 205000) }, false));
    const Shape shield_line = shield.offset(200).difference(shield.offset(-200));

    SliceDataStorage draft_shield_storage;
    draft_shield_storage.draft_protection_shield = shield;
    SliceDataStorage ooze_shield_storage;
    ooze_shield_storage.ooze_shield.push_back(shield);
    for (SliceDataStorage* storage : { &draft_shield_storage, &ooze_shield_storage })
    {
        generateRaft(*storage, 100, 170);
        for (const Shape& outline : { storage->raft_base_outline, storage->raft_interface_outline, storage->raft_surface_outline })
        {
            EXPECT_TRUE(shield_line.difference(outline).empty());
        }
    }
}

TEST_F(RaftTest, InnerSupportBaseNeedsNoExtraRoom)
{
    Application::getInstance().current_slice_->scene.settings.add("support_brim_enable", "true");
    SliceDataStorage storage;
    generateRaft(storage, 90, 90);
    expectRaft(storage, AABB(Point2LL(75000, 75000), Point2LL(125000, 125000)));
}

TEST_F(RaftTest, OuterSupportBaseNeedsExtraRoom)
{
    Application::getInstance().current_slice_->scene.settings.add("support_outer_brim_enable", "true");
    SliceDataStorage storage;
    generateRaft(storage, 90, 90);
    expectRaft(storage, AABB(Point2LL(71000, 71000), Point2LL(129000, 129000)));
}

TEST_F(RaftTest, OuterSupportBaseStaysWithinBuildPlate)
{
    Application::getInstance().current_slice_->scene.settings.add("support_outer_brim_enable", "true");
    SliceDataStorage storage;
    generateRaft(storage, 0, 180);
    expectRaft(storage, AABB(Point2LL(0, 161000), Point2LL(39000, 200000)));
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
