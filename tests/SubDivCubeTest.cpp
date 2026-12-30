// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "infill/SubDivCube.h"

#include <algorithm>
#include <cmath>
#include <filesystem>
#include <fstream>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <gtest/gtest.h>

#include "Application.h"
#include "Mesh.h"
#include "Scene.h"
#include "Slice.h"
#include "SliceLayer.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "types/Coord_t.h"
#include "types/geometry/AABB.h"
#include "types/geometry/OpenLinesSet.h"
#include "types/geometry/OpenPolyline.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace infill;
using namespace types::geometry;
using namespace types;

/*!
 * Tests cubic subdivision infill in slices with multiple meshes that have different infill settings.
 */
class SubDivCubeTest : public testing::Test
{
protected:
    void SetUp() override
    {
        Application::getInstance().current_slice_ = std::make_shared<Slice>(1);

        std::ifstream file(std::filesystem::path(__FILE__).parent_path().append("test_default_settings.txt"));
        for (std::string line; std::getline(file, line);)
        {
            const size_t separator = line.find('=');
            Application::getInstance().current_slice_->scene.settings.add(line.substr(0, separator), line.substr(separator + 1));
        }
    }

    void TearDown() override
    {
        Application::getInstance().current_slice_.reset();
    }

    /*!
     * Precompute the octree for a mesh in the shape of a block of 20x20x15mm.
     * \param infill_line_distance The infill line distance setting of the mesh, in millimeters.
     * \param infill_angles The infill line directions setting of the mesh.
     */
    static std::shared_ptr<SubDivCube> precomputeOctree(const std::string& infill_line_distance, const std::string& infill_angles)
    {
        constexpr size_t layer_count = 100;
        Mesh mesh(Application::getInstance().current_slice_->scene.settings);
        mesh.settings_.add("infill_line_distance", infill_line_distance);
        mesh.settings_.add("infill_angles", infill_angles);
        SliceMeshStorage storage(&mesh, layer_count);
        for (SliceLayer& layer : storage.layers)
        {
            layer.parts.emplace_back().infill_area.push_back(AABB({ 0, 0 }, { mmToInt(20), mmToInt(20) }).toPolygon());
        }
        SubDivCube::precomputeOctree(storage, Point2LL(mmToInt(10), mmToInt(10)));
        return storage.base_subdiv_cube;
    }

    /*!
     * Generate the infill lines halfway up the block, and get the Y coordinates of the ones that are parallel to the X axis, in ascending order.
     */
    static std::vector<coord_t> getLinesAlongX(SubDivCube& octree)
    {
        OpenLinesSet lines;
        octree.generateSubdivisionLines(mmToInt(7.5), lines);
        std::vector<coord_t> result;
        for (const OpenPolyline& line : lines)
        {
            const Point2LL direction = line.back() - line.front();
            if (std::abs(direction.X) > mmToInt(1) && std::abs(direction.Y) <= epsilon) // Leave out very short lines, since their direction is not exact.
            {
                result.push_back(line.front().Y);
            }
        }
        std::sort(result.begin(), result.end());
        return result;
    }

    /*!
     * Get the smallest distance between two lines that are next to each other.
     */
    static coord_t getLineSpacing(const std::vector<coord_t>& lines)
    {
        coord_t result = std::numeric_limits<coord_t>::max();
        for (size_t line_index = 1; line_index < lines.size(); line_index++)
        {
            const coord_t distance = lines[line_index] - lines[line_index - 1];
            if (distance > epsilon) // Otherwise the lines are behind each other.
            {
                result = std::min(result, distance);
            }
        }
        return result;
    }
};

TEST_F(SubDivCubeTest, EachMeshHasItsOwnDensity)
{
    const std::shared_ptr<SubDivCube> dense = precomputeOctree("1", "[ ]");
    const std::shared_ptr<SubDivCube> sparse = precomputeOctree("4", "[ ]");

    const coord_t dense_spacing = getLineSpacing(getLinesAlongX(*dense));
    const coord_t sparse_spacing = getLineSpacing(getLinesAlongX(*sparse));

    EXPECT_NEAR(sparse_spacing, dense_spacing * 4, epsilon * 4) << "The infill line distance is 4 times as large.";
}

TEST_F(SubDivCubeTest, EachMeshHasItsOwnDirection)
{
    const std::shared_ptr<SubDivCube> straight = precomputeOctree("4", "[0]"); // Lines in directions 0, 60 and 120.
    const std::shared_ptr<SubDivCube> rotated = precomputeOctree("4", "[30]"); // Lines in directions 30, 90 and 150.

    EXPECT_FALSE(getLinesAlongX(*straight).empty());
    EXPECT_TRUE(getLinesAlongX(*rotated).empty());
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
