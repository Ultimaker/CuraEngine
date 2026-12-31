// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "../arcus/MockCommunication.h"
#include "Application.h"
#include "ExtruderTrain.h"
#include "Mesh.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "types/Coord_t.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "utils/area_support.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;
using namespace utils;

/*!
 * Tests whether normal support stays out of support blockers. The model is a plate that floats above the build plate.
 */
class SupportBlockerTest : public testing::Test
{
public:
    static constexpr size_t layer_count = 30; //!< The number of layers of the model.
    static constexpr size_t plate_layer = 20; //!< The lowest layer of the plate.
    static constexpr coord_t depth = 20000; //!< The size of the plate in the Y direction, in micrometers.

    void SetUp() override
    {
        Application& application = Application::getInstance();
        application.startThreadPool();
        application.communication_ = std::make_shared<testing::NiceMock<MockCommunication>>();
        application.current_slice_ = std::make_shared<Slice>(1);

        Scene& scene = application.current_slice_->scene;
        std::ifstream file(std::filesystem::path(__FILE__).parent_path().parent_path().append("test_default_settings.txt"));
        ASSERT_TRUE(file);
        for (std::string line; std::getline(file, line);)
        {
            const size_t separator = line.find('=');
            scene.settings.add(line.substr(0, separator), line.substr(separator + 1));
        }
        scene.settings.add("layer_height", "0.2");
        scene.settings.add("support_enable", "true");
        scene.settings.add("support_type", "everywhere");
        scene.settings.add("support_top_distance", "0");
        scene.settings.add("support_bottom_enable", "false");
        scene.settings.add("support_roof_enable", "false");
        scene.settings.add("support_join_distance", "0");
        scene.settings.add("support_offset", "0");
        scene.settings.add("support_use_towers", "false");
        scene.settings.add("support_wall_thickness", "0");

        scene.extruders.emplace_back(0, &scene.settings);
        scene.current_mesh_group = scene.mesh_groups.begin();
    }

    void TearDown() override
    {
        Application::getInstance().communication_ = nullptr;
        Application::getInstance().current_slice_ = nullptr;
    }

    static void setSetting(const std::string& key, const std::string& value)
    {
        Application::getInstance().current_slice_->scene.settings.add(key, value);
    }

    static Shape makeRectangle(const coord_t min_x, const coord_t max_x, const coord_t min_y = 0, const coord_t max_y = depth)
    {
        Shape result;
        Polygon& rectangle = result.newLine();
        rectangle.emplace_back(min_x, min_y);
        rectangle.emplace_back(max_x, min_y);
        rectangle.emplace_back(max_x, max_y);
        rectangle.emplace_back(min_x, max_y);
        return result;
    }

    //! Makes a support blocker that is a bit deeper than the plate.
    static Shape makeBlocker(const coord_t min_x, const coord_t max_x)
    {
        return makeRectangle(min_x, max_x, -5000, depth + 5000);
    }

    /*!
     * Generates support for the plate.
     * \param plate_width The size of the plate in the X direction.
     * \param blocker The area of the support blocker.
     * \param first_blocker_layer The lowest layer of the support blocker.
     * \param last_blocker_layer The highest layer of the support blocker.
     * \param forced The area where support is forced.
     * \return The support on each layer below the plate.
     */
    static std::vector<Shape> generateSupport(
        const coord_t plate_width,
        const Shape& blocker,
        const size_t first_blocker_layer = 0,
        const size_t last_blocker_layer = layer_count - 1,
        const Shape& forced = Shape())
    {
        Mesh mesh(Application::getInstance().current_slice_->scene.settings);
        SliceDataStorage storage;
        storage.print_layer_count = layer_count;
        storage.support.supportLayers.resize(layer_count);
        storage.meshes.push_back(std::make_shared<SliceMeshStorage>(&mesh, layer_count));
        for (size_t layer_idx = plate_layer; layer_idx < layer_count; layer_idx++)
        {
            SliceLayerPart& part = storage.meshes.front()->layers[layer_idx].parts.emplace_back();
            part.outline.push_back(makeRectangle(0, plate_width));
            part.print_outline = part.outline;
        }
        for (size_t layer_idx = first_blocker_layer; layer_idx <= last_blocker_layer; layer_idx++)
        {
            storage.support.supportLayers[layer_idx].anti_overhang = blocker;
        }
        storage.support.supportLayers[plate_layer].force_overhang = forced;

        area_support::generateOverhangAreas(storage);
        area_support::generateSupportAreas(storage);

        std::vector<Shape> support(plate_layer);
        for (size_t layer_idx = 0; layer_idx < plate_layer; layer_idx++)
        {
            for (const SupportInfillPart& part : storage.support.supportLayers[layer_idx].support_infill_parts)
            {
                support[layer_idx].push_back(part.outline_);
            }
        }
        return support;
    }
};

/*!
 * Tests that there is no support in a support blocker, no matter how narrow it is, and that everything next to it is supported.
 */
TEST_F(SupportBlockerTest, NoSupportInBlocker)
{
    constexpr coord_t plate_width = 40000;
    constexpr coord_t blocker_start = 15000;
    for (const std::string join_distance : { "0", "2", "4" })
    {
        for (const std::string horizontal_expansion : { "0", "0.8" })
        {
            setSetting("support_join_distance", join_distance);
            setSetting("support_offset", horizontal_expansion);
            for (const coord_t blocker_width : { 1000, 3000, 6000 })
            {
                const Shape blocker = makeBlocker(blocker_start, blocker_start + blocker_width);
                const Shape supported_area = makeRectangle(0, plate_width).difference(blocker);
                const std::vector<Shape> support = generateSupport(plate_width, blocker);
                for (size_t layer_idx = 0; layer_idx < plate_layer; layer_idx++)
                {
                    SCOPED_TRACE(
                        "Layer " + std::to_string(layer_idx) + ", join distance " + join_distance + ", horizontal expansion " + horizontal_expansion + ", blocker width "
                        + std::to_string(blocker_width));
                    EXPECT_NEAR(intToMm2(support[layer_idx].intersection(blocker).area()), 0, 0.1) << "Support in the blocker.";
                    EXPECT_NEAR(intToMm2(supported_area.difference(support[layer_idx]).area()), 0, 0.1) << "Support missing next to the blocker.";
                }
            }
        }
    }
}

/*!
 * Tests that a support blocker doesn't cut through the support of an overhang that is above the blocker.
 */
TEST_F(SupportBlockerTest, SupportFromAboveBlocker)
{
    setSetting("support_join_distance", "2");
    setSetting("support_offset", "0.8");
    for (const size_t last_blocker_layer : { plate_layer - 5, plate_layer - 1 })
    {
        for (const Shape& support : generateSupport(40000, makeBlocker(15000, 21000), 5, last_blocker_layer))
        {
            EXPECT_NEAR(intToMm2(makeRectangle(0, 40000).difference(support).area()), 0, 0.1);
        }
    }
}

/*!
 * Tests that support that is forced inside of a support blocker is still there.
 */
TEST_F(SupportBlockerTest, ForcedSupportInBlocker)
{
    const Shape forced = makeRectangle(15000, 18000);
    for (const Shape& support : generateSupport(40000, makeBlocker(10000, 25000), 0, layer_count - 1, forced))
    {
        EXPECT_NEAR(intToMm2(forced.difference(support).area()), 0, 0.1);
    }
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
