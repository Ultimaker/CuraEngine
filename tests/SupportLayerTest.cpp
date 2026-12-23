// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "SupportLayer.h"

#include <gtest/gtest.h>

#include "types/Coord_t.h"
#include "types/geometry/AABB.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "types/geometry/SingleShape.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace types;

/*!
 * Tests whether all pieces get the properties of the original support part, if that is cut into many pieces.
 */
TEST(SupportLayerTest, ExcludeAreasKeepsPropertiesOfPart)
{
    constexpr coord_t line_width = 350;
    constexpr bool use_fractional_config = true;
    constexpr coord_t inset_width = 700;
    constexpr size_t piece_count = 20;
    constexpr coord_t piece_length = 10000;

    // A long part with a jagged edge. Every piece has a different number of points, so they take up different amounts of memory.
    Polygon edge;
    for (size_t piece = 0; piece < piece_count; piece++)
    {
        const coord_t piece_x = piece * piece_length;
        const size_t tooth_count = piece + 1;
        for (size_t tooth = 0; tooth < tooth_count; tooth++)
        {
            edge.emplace_back(piece_x + 1000 + tooth * 8000 / tooth_count, 5000);
            edge.emplace_back(piece_x + 1000 + (2 * tooth + 1) * 4000 / tooth_count, 4000);
        }
    }
    edge.emplace_back(piece_count * piece_length, 5000);
    edge.emplace_back(piece_count * piece_length, 10000);
    edge.emplace_back(0, 10000);
    SingleShape outline;
    outline.push_back(edge);
    SupportLayer layer;
    layer.support_infill_parts.emplace_back(outline, line_width, use_fractional_config, inset_width);

    Shape gaps;
    for (size_t gap = 1; gap < piece_count; gap++)
    {
        const coord_t gap_x = gap * piece_length;
        gaps.push_back(AABB({ gap_x - 500, -1000 }, { gap_x + 500, 11000 }).toPolygon());
    }
    layer.excludeAreasFromSupportInfillAreas(gaps, AABB(gaps));

    ASSERT_EQ(layer.support_infill_parts.size(), piece_count);
    for (const SupportInfillPart& part : layer.support_infill_parts)
    {
        EXPECT_EQ(part.support_line_width_, line_width);
        EXPECT_EQ(part.use_fractional_config_, use_fractional_config);
        EXPECT_EQ(part.inset_width_to_generate_, inset_width);
    }
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
