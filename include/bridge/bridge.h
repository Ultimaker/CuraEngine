// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <functional>
#include <optional>
#include <tuple>

#include "types/Coord_t.h"
#include "types/geometry/MixedLinesSet.h"
#include "types/geometry/Point2LL.h"

namespace curaengine::types::geometry
{
class AABB;
struct ExtrusionLine;
} // namespace curaengine::types::geometry

namespace curaengine::types::geometry
{
class Shape;
}

namespace curaengine
{
class SliceMeshStorage;
class SliceDataStorage;
class SupportLayer;
class LayerPlan;
template<class PathType>
class PathAdapter;
class Settings;
} // namespace curaengine

namespace curaengine::types
{
class AngleDegrees;
struct MeshPathConfigs;
} // namespace curaengine::types

namespace curaengine::bridge
{


/*!
 * \brief Computes the angle that lines have to take to bridge a certain shape
 * best.
 *
 * If the area should not be bridged, an angle of -1 is returned.
 * \param mesh The mesh being processed.
 * \param skin_outline The shape to fill with lines.
 * \param storage The slice data storage where to find objects that the bridge
 * could rest on in previous layers.
 * \param layer_nr The layer currently being printed.
 * \param bridge_layer The bridge layer number (1, 2 or 3).
 * \param support_layer Support that the bridge could rest on.
 * \param supported_regions Pre-computed regions that the support layer would
 * support.
 */
std::optional<types::AngleDegrees> bridgeAngle(
    const SliceMeshStorage& mesh,
    const types::geometry::Shape& skin_outline,
    const SliceDataStorage& storage,
    const unsigned layer_nr,
    const unsigned bridge_layer,
    const SupportLayer* support_layer,
    types::geometry::Shape& bridging_area);

/*!
 * @brief Make sure the bridging above infill (below skin) is properly printable by expanding the area below the skin so that the bridging would always provide anchoring points
 *        from the infill lines below
 * @param infill_contour The complete outer contour of the infill
 * @param infill_below_skin_area The infill area that should be printed as bridging
 * @param mesh The mesh being printed
 * @param get_infill_lines_below Callback invoked only when unsupported areas remain, returning the infill lines generated on layer_nr - 1 for \p mesh
 * @param layer_nr The current layer number
 * @return A new shape containing the expanded infill below skin area, and the angle to be used to generate bridging in this area
 */
std::tuple<types::geometry::Shape, types::AngleDegrees> makeBridgeOverInfillPrintable(
    const types::geometry::Shape& infill_contour,
    const types::geometry::Shape& infill_below_skin_area,
    const SliceMeshStorage& mesh,
    const std::function<types::geometry::MixedLinesSet()>& get_infill_lines_below,
    const unsigned layer_nr);

/*!
 * @brief Make sure the bridging above infill (below skin) is properly printable by expanding the area below the skin so that the bridging would always provide anchoring points
 *        from the infill lines below
 * @param infill_contour The complete outer contour of the infill
 * @param infill_below_skin_area The infill area that should be printed as bridging
 * @param mesh The mesh being printed
 * @param completed_layer_plan_below The plan of the layer just below that has been completed by now
 * @param layer_nr The current layer number
 * @return A new shape containing the expanded infill below skin area, and the angle to be used to generate bridging in this area
 */
std::tuple<types::geometry::Shape, types::AngleDegrees> makeBridgeOverInfillPrintable(
    const types::geometry::Shape& infill_contour,
    const types::geometry::Shape& infill_below_skin_area,
    const SliceMeshStorage& mesh,
    const LayerPlan* completed_layer_plan_below,
    const unsigned layer_nr);

} // namespace curaengine::bridge
