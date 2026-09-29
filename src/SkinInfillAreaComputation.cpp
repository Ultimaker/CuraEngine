// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "SkinInfillAreaComputation.h"

#include <cmath>

#include <range/v3/algorithm/all_of.hpp>
#include <range/v3/algorithm/equal.hpp>
#include <spdlog/spdlog.h>

#include "Application.h"
#include "ExtruderTrain.h"
#include "SkinPart.h"
#include "Slice.h"
#include "SliceDataStorage.h"
#include "SliceLayer.h"
#include "SliceLayerPart.h"
#include "SliceMeshStorage.h"
#include "WallToolPaths.h"
#include "infill/Infill.h"
#include "types/AngleRadians.h"
#include "types/EFillMethod.h"
#include "types/Ratio.h"
#include "types/geometry/Simplify.h"
#include "utils/math.h"
#include "utils/polygon_utils.h"

namespace curaengine
{
using namespace types::geometry;
using namespace infill;
using namespace types;
using namespace utils;

constexpr double min_area_size = 0.4 * 0.4;

namespace
{

/*!
 * Walk from \p start in \p direction until the stored layer thicknesses sum to \p required.
 * The walk includes \p start. A non-positive thickness, or a start outside the stack, needs no layers.
 */
size_t layersToReachThickness(const std::vector<SliceLayer>& layers, const LayerIndex start, const int direction, const coord_t required)
{
    if (required <= 0 || direction == 0 || layers.empty() || start < 0 || start >= static_cast<LayerIndex>(layers.size()))
    {
        return 0;
    }

    coord_t covered = 0;
    size_t count = 0;
    for (LayerIndex index = start; index >= 0 && index < static_cast<LayerIndex>(layers.size()); index += direction)
    {
        covered += layers[static_cast<size_t>(index.value)].thickness;
        ++count;
        if (covered >= required)
        {
            break;
        }
    }
    return count;
}

bool usesAdaptiveLayerHeights(const Settings& settings)
{
    return settings.get<bool>("adaptive_layer_height_enabled");
}

size_t topSkinLayerCount(const SliceMeshStorage& mesh, const LayerIndex layer_nr, const size_t configured_count)
{
    if (! usesAdaptiveLayerHeights(mesh.settings))
    {
        return configured_count;
    }
    const coord_t required = mesh.settings.get<coord_t>("top_thickness");
    if (required <= 0 || layer_nr < 0 || layer_nr >= static_cast<LayerIndex>(mesh.layers.size()))
    {
        return 0;
    }

    // calculateTopSkin probes layer_nr + count, so measure the layers above this one.
    coord_t covered = 0;
    for (LayerIndex index = layer_nr + 1; index < static_cast<LayerIndex>(mesh.layers.size()); ++index)
    {
        covered += mesh.layers[index].thickness;
        if (covered >= required)
        {
            return static_cast<size_t>((index - layer_nr).value);
        }
    }
    return mesh.layers.size() - static_cast<size_t>(layer_nr.value); // Probe past the top when the upper layers cannot cover the thickness.
}

size_t bottomSkinLayerCount(const SliceMeshStorage& mesh, const LayerIndex layer_nr, const size_t configured_count)
{
    if (! usesAdaptiveLayerHeights(mesh.settings))
    {
        return configured_count;
    }
    if (layer_nr <= 0)
    {
        return 0;
    }
    return layersToReachThickness(mesh.layers, layer_nr - 1, -1, mesh.settings.get<coord_t>("bottom_thickness"));
}

size_t initialBottomSkinLayerCount(const SliceMeshStorage& mesh, const size_t configured_count)
{
    if (! usesAdaptiveLayerHeights(mesh.settings))
    {
        return configured_count;
    }
    return layersToReachThickness(mesh.layers, 0, 1, mesh.settings.get<coord_t>("bottom_thickness"));
}

size_t topCapLayerCount(const SliceMeshStorage& mesh)
{
    if (mesh.layers.empty() || ! usesAdaptiveLayerHeights(mesh.settings))
    {
        return mesh.settings.get<size_t>("top_layers");
    }
    return layersToReachThickness(mesh.layers, static_cast<LayerIndex>(mesh.layers.size()) - 1, -1, mesh.settings.get<coord_t>("top_thickness"));
}

} // namespace

coord_t SkinInfillAreaComputation::getSkinLineWidth(const SliceMeshStorage& mesh, const LayerIndex& layer_nr)
{
    coord_t skin_line_width = mesh.settings.get<coord_t>("skin_line_width");
    if (layer_nr == 0)
    {
        const ExtruderTrain& train_skin = mesh.settings.get<ExtruderTrain&>("top_bottom_extruder_nr");
        skin_line_width *= train_skin.settings_.get<Ratio>("initial_layer_line_width_factor");
    }
    return skin_line_width;
}

SkinInfillAreaComputation::SkinInfillAreaComputation(const LayerIndex& layer_nr, SliceMeshStorage& mesh, bool process_infill)
    : layer_nr_(layer_nr)
    , mesh_(mesh)
    , bottom_layer_count_(mesh.settings.get<size_t>("bottom_layers"))
    , initial_bottom_layer_count_(mesh.settings.get<size_t>("initial_bottom_layers"))
    , top_layer_count_(mesh.settings.get<size_t>("top_layers"))
    , skin_line_width_(getSkinLineWidth(mesh, layer_nr))
    , no_small_gaps_heuristic_(mesh.settings.get<bool>("skin_no_small_gaps_heuristic"))
    , process_infill_(process_infill)
    , top_skin_preshrink_(mesh.settings.get<coord_t>("top_skin_preshrink"))
    , bottom_skin_preshrink_(mesh.settings.get<coord_t>("bottom_skin_preshrink"))
    , top_skin_expand_distance_(mesh.settings.get<coord_t>("top_skin_expand_distance"))
    , bottom_skin_expand_distance_(mesh.settings.get<coord_t>("bottom_skin_expand_distance"))
{
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * this function may only read/write the skin and infill from the *current* layer.
 */
Shape SkinInfillAreaComputation::getOutlineOnLayer(const SliceLayerPart& part_here, const LayerIndex layer2_nr)
{
    Shape result;
    if (layer2_nr >= static_cast<int>(mesh_.layers.size()))
    {
        return result;
    }
    const SliceLayer& layer2 = mesh_.layers[layer2_nr];
    for (const SliceLayerPart& part2 : layer2.parts)
    {
        if (part_here.boundaryBox.hit(part2.boundaryBox))
        {
            result.push_back(part2.outline);
        }
    }
    return result;
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * generateSkinAreas reads data from mesh.layers.parts[*].insets and writes to mesh.layers[n].parts[*].skin_parts
 * generateSkinInsets only read/writes the skin_parts from the current layer.
 *
 * generateSkins therefore reads (depends on) data from mesh.layers[*].parts[*].insets and writes mesh.layers[n].parts[*].skin_parts
 */
void SkinInfillAreaComputation::generateSkinsAndInfill()
{
    generateSkinAndInfillAreas();

    SliceLayer* layer = &mesh_.layers[layer_nr_];

    for (SliceLayerPart& part : layer->parts)
    {
        generateSkinRoofingFlooringFill(part);

        generateTopAndBottomMostSurfaces(part);
    }
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * generateSkinAreas reads data from mesh.layers[*].parts[*].insets and writes to mesh.layers[n].parts[*].skin_parts
 */
void SkinInfillAreaComputation::generateSkinAndInfillAreas()
{
    SliceLayer& layer = mesh_.layers[layer_nr_];

    const bool adaptive = usesAdaptiveLayerHeights(mesh_.settings);
    const bool want_top = adaptive ? mesh_.settings.get<coord_t>("top_thickness") > 0 : top_layer_count_ > 0;
    const bool want_bottom = adaptive ? mesh_.settings.get<coord_t>("bottom_thickness") > 0 : (bottom_layer_count_ > 0 || initial_bottom_layer_count_ > 0);
    if (! process_infill_ && ! want_top && ! want_bottom)
    {
        return;
    }

    for (SliceLayerPart& part : layer.parts)
    {
        generateSkinAndInfillAreas(part);
    }
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * generateSkinAreas reads data from mesh.layers[*].parts[*].insets and writes to mesh.layers[n].parts[*].skin_parts
 */
void SkinInfillAreaComputation::generateSkinAndInfillAreas(SliceLayerPart& part)
{
    const size_t top_layers_here = topSkinLayerCount(mesh_, layer_nr_, top_layer_count_);
    const size_t initial_bottom = initialBottomSkinLayerCount(mesh_, initial_bottom_layer_count_);
    const size_t bottom_layers_here = bottomSkinLayerCount(mesh_, layer_nr_, bottom_layer_count_);

    // Make a copy of the outline which we later intersect and union with the resized skins to ensure the resized skin isn't too large or removed completely.
    Shape top_skin;
    if (top_layers_here > 0)
    {
        top_skin = Shape(part.inner_area);
    }
    Shape bottom_skin;
    if (bottom_layers_here > 0 || layer_nr_ < LayerIndex(initial_bottom))
    {
        bottom_skin = Shape(part.inner_area);
    }

    calculateBottomSkin(part, bottom_skin);
    calculateTopSkin(part, top_skin);

    applySkinExpansion(part.inner_area, top_skin, bottom_skin);

    // Now combine the resized top skin and bottom skin.
    Shape skin = top_skin.unionPolygons(bottom_skin);

    skin.removeSmallAreas(min_area_size);
    // Create infill area irrespective if the infill is to be generated or not(would be used for bridging).
    part.infill_area = part.inner_area.difference(skin);

    applySkinFillSmallInfillGaps(skin, part.infill_area);

    if (process_infill_)
    { // process infill when infill density > 0
        // or when other infill meshes want to modify this infill
        generateInfill(part);
    }

    for (const SingleShape& skin_area_part : skin.splitIntoParts())
    {
        if (skin_area_part.empty())
        {
            continue;
        }
        part.skin_parts.emplace_back();
        part.skin_parts.back().outline = skin_area_part;
    }
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * this function may only read/write the skin and infill from the *current* layer.
 */
void SkinInfillAreaComputation::calculateBottomSkin(const SliceLayerPart& part, Shape& downskin)
{
    const size_t initial_bottom = initialBottomSkinLayerCount(mesh_, initial_bottom_layer_count_);
    const size_t bottom_layers_here = bottomSkinLayerCount(mesh_, layer_nr_, bottom_layer_count_);
    if (bottom_layers_here == 0 && initial_bottom == 0)
    {
        return; // downskin remains empty
    }
    if (layer_nr_ < LayerIndex(initial_bottom))
    {
        return; // don't subtract anything form the downskin
    }
    LayerIndex bottom_check_start_layer_idx{ std::max(LayerIndex{ 0 }, layer_nr_ - bottom_layers_here) };
    Shape not_air = getOutlineOnLayer(part, bottom_check_start_layer_idx);
    if (! no_small_gaps_heuristic_)
    {
        for (int downskin_layer_nr = bottom_check_start_layer_idx + 1; downskin_layer_nr < layer_nr_; downskin_layer_nr++)
        {
            not_air = not_air.intersection(getOutlineOnLayer(part, downskin_layer_nr));
        }
    }
    const double min_infill_area = mesh_.settings.get<double>("min_infill_area");
    if (min_infill_area > 0.0)
    {
        not_air.removeSmallAreas(min_infill_area);
    }
    downskin = downskin.difference(not_air); // skin overlaps with the walls
}

void SkinInfillAreaComputation::calculateTopSkin(const SliceLayerPart& part, Shape& upskin)
{
    const size_t top_layers_here = topSkinLayerCount(mesh_, layer_nr_, top_layer_count_);
    if (layer_nr_ > LayerIndex(mesh_.layers.size()) - top_layers_here || top_layers_here <= 0)
    {
        // If we're in the very top layers (less than top_layer_count from the top of the mesh) everything will be top skin anyway, so no need to generate infill. Just take the
        // original inner contour. If top_layer_count is 0, no need to calculate anything either.
        return;
    }

    Shape not_air = getOutlineOnLayer(part, layer_nr_ + top_layers_here);
    if (! no_small_gaps_heuristic_)
    {
        for (int upskin_layer_nr = layer_nr_ + 1; upskin_layer_nr < layer_nr_ + top_layers_here; upskin_layer_nr++)
        {
            not_air = not_air.intersection(getOutlineOnLayer(part, upskin_layer_nr));
        }
    }

    const double min_infill_area = mesh_.settings.get<double>("min_infill_area");
    if (min_infill_area > 0.0)
    {
        not_air.removeSmallAreas(min_infill_area);
    }

    upskin = upskin.difference(not_air); // skin overlaps with the walls
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * this function may only read/write the skin and infill from the *current* layer.
 */
void SkinInfillAreaComputation::applySkinExpansion(const Shape& original_outline, Shape& upskin, Shape& downskin)
{
    const coord_t min_width = mesh_.settings.get<coord_t>("min_skin_width_for_expansion") / 2;

    // Expand some areas of the skin for Skin Expand Distance.
    if (min_width > 0)
    {
        // This performs an opening operation by first insetting by the minimum width, then offsetting with the same width.
        // The expansion is only applied to that opened shape.
        if (bottom_skin_expand_distance_ != 0)
        {
            const Shape expanded = downskin.offset(-min_width).offset(min_width + bottom_skin_expand_distance_);
            // And then re-joined with the original part that was not offset, to retain parts smaller than min_width.
            downskin = downskin.unionPolygons(expanded);
        }
        if (top_skin_expand_distance_ != 0)
        {
            const Shape expanded = upskin.offset(-min_width).offset(min_width + top_skin_expand_distance_);
            upskin = upskin.unionPolygons(expanded);
        }
    }
    else // No need to pay attention to minimum width. Just expand.
    {
        if (bottom_skin_expand_distance_ != 0)
        {
            downskin = downskin.offset(bottom_skin_expand_distance_);
        }
        if (top_skin_expand_distance_ != 0)
        {
            upskin = upskin.offset(top_skin_expand_distance_);
        }
    }

    bool should_bottom_be_clipped = bottom_skin_expand_distance_ > 0;
    bool should_top_be_clipped = top_skin_expand_distance_ > 0;

    // Set miter limit for morphological open in order to fill in
    // "narrow point" features of polygons due to offsetting artifacts.
    //
    //                    --  <- cap due to miter limit
    //         offset    /  \    offset
    //    /\  =======>  /    \  =========>   __  <- same cap from previous
    //   /  \ outwards /      \  inwards    /  \    offset-miter artifact
    //
    // By setting the miter limit to a very high value the outward
    // offsetted polygon is longer "capped". Usually a downside of
    // setting the miter limit this high is that for arbitrary small angles
    // the offsetted polygon becomes arbitrary large. This is not an issue
    // as the final polygon is limited (intersected) with the original polygon.
    constexpr double miter_limit = 10000000.0;
    // Remove thin pieces of support for Skin Removal Width.
    if (bottom_skin_preshrink_ > 0 || (min_width == 0 && bottom_skin_expand_distance_ != 0))
    {
        downskin = downskin.offset(-bottom_skin_preshrink_ / 2, ClipperLib::jtMiter, miter_limit)
                       .offset(bottom_skin_preshrink_ / 2, ClipperLib::jtMiter, miter_limit)
                       .intersection(downskin);
        should_bottom_be_clipped = true; // Rounding errors can lead to propagation of errors. This could mean that skin goes beyond the original outline
    }
    if (top_skin_preshrink_ > 0 || (min_width == 0 && top_skin_expand_distance_ != 0))
    {
        upskin = upskin.offset(-top_skin_preshrink_ / 2, ClipperLib::jtMiter, miter_limit).offset(top_skin_preshrink_ / 2, ClipperLib::jtMiter, miter_limit);
        should_top_be_clipped = true; // Rounding errors can lead to propagation of errors. This could mean that skin goes beyond the original outline
    }

    if (should_bottom_be_clipped)
    {
        downskin = downskin.intersection(original_outline);
    }
    if (should_top_be_clipped)
    {
        upskin = upskin.intersection(original_outline);
    }
}

void SkinInfillAreaComputation::applySkinFillSmallInfillGaps(Shape& skin, Shape& infill) const
{
    // First do an opening to close the small gaps within the skin
    const coord_t opening_offset = skin_line_width_ * 2;
    const Shape opened_skin = skin.offset(opening_offset).offset(-opening_offset - epsilon);

    // Now extract the filled gaps by removing the initial skin
    const Shape filled_areas = opened_skin.difference(skin);
    // Only keep the filled gaps that overlap infill areas
    const Shape filled_areas_over_infill = filled_areas.intersection(infill).offset(epsilon);

    // Expand skin and shrink infill with the filled gaps
    skin = skin.unionPolygons(filled_areas_over_infill);
    infill = infill.difference(filled_areas_over_infill);
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * generateInfill read mesh.layers[n].parts[*].{insets,skin_parts,boundingBox} and write mesh.layers[n].parts[*].infill_area
 */
void SkinInfillAreaComputation::generateInfill(SliceLayerPart& part)
{
    // Generate infill everywhere where there wasn't any skin.
    part.infill_area.removeSmallAreas(min_area_size);
}

// No "xx_layer_count" as this is done per layer.
const std::unordered_map<std::string, std::string> roof_setting_floats{
    { "line_width", "roofing_line_width" },
    { "wall_0_material_flow", "wall_0_material_flow_roofing" },
    { "wall_x_material_flow", "wall_x_material_flow_roofing" },
    { "skin_material_flow", "roofing_material_flow" },
    { "speed_wall_0", "speed_wall_0_roofing" },
    { "speed_wall_x", "speed_wall_x_roofing" },
    { "speed_topbottom", "speed_roofing" },
    { "acceleration_wall_0", "acceleration_wall_0_roofing" },
    { "acceleration_wall_x", "acceleration_wall_x_roofing" },
    { "acceleration_topbottom", "acceleration_roofing" },
    { "jerk_wall_0", "jerk_wall_0_roofing" },
    { "jerk_wall_x", "jerk_wall_x_roofing" },
    { "jerk_topbottom", "jerk_roofing" },
};
const std::unordered_map<std::string, std::string> roof_setting_others{
    { "extruder_nr", "roofing_extruder_nr" },
    { "top_bottom_pattern", "roofing_pattern" },
    { "skin_monotonic", "roofing_monotonic" },
    { "skin_angles", "roofing_angles" },
};

// NOTE: These settings don't have 'flooring' equivalents (yet?). An empty set is fed into the function in case of flooring.
//       ("roofing_expansion" is missing here, as it has no bearing on wether we should merge or not)
const std::vector<std::string> roof_settings_zero_default{ "material_delta_temperature_roofing" };

// No "xx_layer_count" as this is done per layer.
const std::unordered_map<std::string, std::string> floor_setting_floats{
    { "line_width", "flooring_line_width" },
    { "wall_0_material_flow", "wall_0_material_flow_flooring" },
    { "wall_x_material_flow", "wall_x_material_flow_flooring" },
    { "skin_material_flow", "flooring_material_flow" },
    { "speed_wall_0", "speed_wall_0_flooring" },
    { "speed_wall_x", "speed_wall_x_flooring" },
    { "speed_topbottom", "speed_flooring" },
    { "acceleration_wall_0", "acceleration_wall_0_flooring" },
    { "acceleration_wall_x", "acceleration_wall_x_flooring" },
    { "acceleration_topbottom", "acceleration_flooring" },
    { "jerk_wall_0", "jerk_wall_0_flooring" },
    { "jerk_wall_x", "jerk_wall_x_flooring" },
    { "jerk_topbottom", "jerk_flooring" },
};
const std::unordered_map<std::string, std::string> floor_setting_others{
    { "extruder_nr", "flooring_extruder_nr" },
    { "top_bottom_pattern", "flooring_pattern" },
    { "skin_monotonic", "flooring_monotonic" },
    { "skin_angles", "flooring_angles" },
};

bool roofFloorSettingsEqual(
    const Settings& settings,
    const std::unordered_map<std::string, std::string>& setting_float_names,
    const std::unordered_map<std::string, std::string>& setting_other_names,
    const std::vector<std::string> settings_zero_default)
{
    const bool equal_floats = ranges::all_of(
        setting_float_names,
        [&settings](const auto& kvp)
        {
            return std::abs(settings.get<double>(kvp.second) - settings.get<double>(kvp.first)) < std::numeric_limits<double>::epsilon();
        });
    if (! equal_floats)
    {
        return false;
    }

    const bool all_zeros = ranges::all_of(
        settings_zero_default,
        [&settings](const auto& name)
        {
            return settings.get<double>(name) == 0.0;
        });
    if (! all_zeros)
    {
        return false;
    }

    constexpr auto extruder_nr = "extruder_nr";
    constexpr auto top_bottom_pattern = "top_bottom_pattern";
    constexpr auto skin_monotonic = "skin_monotonic";
    constexpr auto skin_angles = "skin_angles";
    if ((settings.get<int>(setting_other_names.at(extruder_nr)) >= 0 && settings.get<int>(setting_other_names.at(extruder_nr)) != settings.get<int>(extruder_nr))
        || settings.get<EFillMethod>(setting_other_names.at(top_bottom_pattern)) != settings.get<EFillMethod>(top_bottom_pattern)
        || settings.get<bool>(setting_other_names.at(skin_monotonic)) != settings.get<bool>(skin_monotonic)
        || ! ranges::equal(
            settings.get<std::vector<double>>(setting_other_names.at(skin_angles)),
            settings.get<std::vector<double>>(skin_angles),
            [](const double& a, const double& b)
            {
                return std::abs(b - a) < std::numeric_limits<double>::epsilon();
            }))
    {
        return false;
    }

    return true;
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * this function may only read/write the skin and infill from the *current* layer.
 */
void SkinInfillAreaComputation::generateSkinRoofingFlooringFill(SliceLayerPart& part)
{
    const size_t roofing_layer_count = std::min(mesh_.settings.get<size_t>("roofing_layer_count"), mesh_.settings.get<size_t>("top_layers"));
    const bool has_roofing = roofing_layer_count > 0 && ! roofFloorSettingsEqual(mesh_.settings, roof_setting_floats, roof_setting_others, roof_settings_zero_default);
    const size_t flooring_layer_count = std::min(mesh_.settings.get<size_t>("flooring_layer_count"), mesh_.settings.get<size_t>("bottom_layers"));
    const bool has_flooring = flooring_layer_count > 0 && ! roofFloorSettingsEqual(mesh_.settings, floor_setting_floats, floor_setting_others, {});
    const coord_t skin_overlap = mesh_.settings.get<coord_t>("skin_overlap_mm");
    const coord_t roofing_expansion = mesh_.settings.get<coord_t>("roofing_expansion");
    const coord_t top_bottom_skin_merge_distance = mesh_.settings.get<coord_t>("top_bottom_skin_merge_distance");

    const SliceDataStorage slice_data;
    const Shape build_plate = slice_data.getRawMachineBorder();

    const Shape filled_area_above = has_roofing ? generateFilledAreaAbove(part, roofing_layer_count) : build_plate;
    const Shape filled_area_below = has_flooring ? (generateFilledAreaBelow(part, flooring_layer_count).value_or(build_plate)) : build_plate;

    for (SkinPart& skin_part : part.skin_parts)
    {
        if (has_roofing)
        {
            const Shape below_inside = skin_part.outline.intersection(filled_area_below);
            skin_part.roofing_fill = below_inside.difference(filled_area_above);
            if (roofing_expansion > 0)
            {
                skin_part.roofing_fill = skin_part.roofing_fill.offset(roofing_expansion).intersection(below_inside);
            }
        }

        if (has_flooring)
        {
            const Shape above_inside = skin_part.outline.intersection(filled_area_above);
            skin_part.flooring_fill = above_inside.difference(filled_area_below);
        }

        skin_part.skin_fill = skin_part.outline.difference(skin_part.roofing_fill).intersection(filled_area_below);

        // In order to avoid thin areas, we allow merging skin into roofing/flooring, the first operation having a higher precedence.
        // Given the precedence, the ordering of the following operations matter, and also whether thin areas of the source are allowed to merge into the destination.
        if (top_bottom_skin_merge_distance > 0)
        {
            // Skin can grow over flooring and roofing given the top_bottom_skin_merge_distance.
            constexpr bool allow_thin_areas_grow = true;
            polygon_utils::mergeThinOverlap(top_bottom_skin_merge_distance, skin_part.skin_fill, skin_part.roofing_fill, allow_thin_areas_grow);
            polygon_utils::mergeThinOverlap(top_bottom_skin_merge_distance, skin_part.skin_fill, skin_part.flooring_fill, allow_thin_areas_grow);

            constexpr bool do_not_allow_thin_areas_grow = false;
            polygon_utils::mergeThinOverlap(top_bottom_skin_merge_distance, skin_part.roofing_fill, skin_part.skin_fill, do_not_allow_thin_areas_grow);
            polygon_utils::mergeThinOverlap(top_bottom_skin_merge_distance, skin_part.flooring_fill, skin_part.skin_fill, do_not_allow_thin_areas_grow);
        }

        // We remove offsets areas from roofing and flooring anywhere they overlap with skin_fill.
        // Otherwise, adjacent skin_fill and roofing/flooring would have doubled offset areas. Since they both offset into each other.
        skin_part.skin_fill = skin_part.skin_fill.offset(skin_overlap).difference(skin_part.roofing_fill).difference(skin_part.flooring_fill);
        skin_part.roofing_fill = skin_part.roofing_fill.offset(skin_overlap);
        skin_part.flooring_fill = skin_part.flooring_fill.offset(skin_overlap).difference(skin_part.roofing_fill);
    }
}

void SkinInfillAreaComputation::generateTopAndBottomMostSurfaces(SliceLayerPart& part)
{
    const Shape outline_above = getOutlineOnLayer(part, layer_nr_ + 1);
    part.top_most_surface = part.outline.difference(outline_above);

    if (layer_nr_ > 0)
    {
        const Shape outline_below = getOutlineOnLayer(part, layer_nr_ + 1);
        part.bottom_most_surface = part.outline.difference(outline_below);
    }
    else
    {
        part.bottom_most_surface = part.outline;
    }
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * this function may only read the skin and infill from the *current* layer.
 */
Shape SkinInfillAreaComputation::generateFilledAreaAbove(SliceLayerPart& part, size_t roofing_layer_count)
{
    Shape filled_area_above = getOutlineOnLayer(part, layer_nr_ + roofing_layer_count);
    if (! no_small_gaps_heuristic_)
    {
        for (int layer_nr_above = layer_nr_ + 1; layer_nr_above < layer_nr_ + roofing_layer_count; layer_nr_above++)
        {
            Shape outlines_above = getOutlineOnLayer(part, layer_nr_above);
            filled_area_above = filled_area_above.intersection(outlines_above);
        }
    }
    if (layer_nr_ > 0)
    {
        // if the skin has air below it then cutting it into regions could cause a region
        // to be wholely or partly above air and it may not be printable so restrict
        // the regions that have air above (the visible regions) to not include any area that
        // has air below (fixes https://github.com/Ultimaker/Cura/issues/2656)

        // set air_below to the skin area for the current layer that has air below it
        Shape air_below = getOutlineOnLayer(part, layer_nr_).difference(getOutlineOnLayer(part, layer_nr_ - 1));

        if (! air_below.empty())
        {
            // add the polygons that have air below to the no air above polygons
            filled_area_above = filled_area_above.unionPolygons(air_below);
        }
    }
    return filled_area_above;
}

/*
 * This function is executed in a parallel region based on layer_nr.
 * When modifying make sure any changes does not introduce data races.
 *
 * this function may only read the skin and infill from the *current* layer.
 */
std::optional<Shape> SkinInfillAreaComputation::generateFilledAreaBelow(SliceLayerPart& part, size_t flooring_layer_count)
{
    if (layer_nr_ < flooring_layer_count)
    {
        return std::nullopt;
    }

    const int lowest_flooring_layer = layer_nr_ - flooring_layer_count;
    Shape filled_area_below = getOutlineOnLayer(part, lowest_flooring_layer);

    if (! no_small_gaps_heuristic_)
    {
        const int next_lowest_flooring_layer = lowest_flooring_layer + 1;
        for (int layer_nr_below = next_lowest_flooring_layer; layer_nr_below < layer_nr_; layer_nr_below++)
        {
            Shape outlines_below = getOutlineOnLayer(part, layer_nr_below);
            filled_area_below = filled_area_below.intersection(outlines_below);
        }
    }
    return filled_area_below;
}

void SkinInfillAreaComputation::generateInfillSupport(SliceMeshStorage& mesh)
{
    const coord_t layer_height = mesh.settings.get<coord_t>("layer_height");
    const AngleRadians support_angle = mesh.settings.get<AngleRadians>("infill_support_angle");
    const double tan_angle = tan(support_angle) - 0.01; // The X/Y component of the support angle. 0.01 to make 90 degrees work too.
    const coord_t max_dist_from_lower_layer = tan_angle * layer_height; // Maximum horizontal distance that can be bridged.

    for (int layer_idx = mesh.layers.size() - 2; layer_idx >= 0; layer_idx--)
    {
        SliceLayer& layer = mesh.layers[layer_idx];
        SliceLayer& layer_above = mesh.layers[layer_idx + 1];

        Shape inside_above;
        Shape infill_above;
        for (SliceLayerPart& part_above : layer_above.parts)
        {
            inside_above.push_back(part_above.infill_area);
            infill_above.push_back(part_above.getOwnInfillArea());
        }

        for (SliceLayerPart& part : layer.parts)
        {
            const Shape& infill_area = part.infill_area;
            if (infill_area.empty())
            {
                continue;
            }

            const Shape unsupported = infill_area.offset(-max_dist_from_lower_layer);
            const Shape basic_overhang = unsupported.difference(inside_above);
            const Shape overhang_extented = basic_overhang.offset(max_dist_from_lower_layer + 50); // +50 for easier joining with support from layer above
            const Shape full_overhang = overhang_extented.difference(inside_above);
            const Shape infill_support = infill_above.unionPolygons(full_overhang);

            part.infill_area_own = infill_support.intersection(part.getOwnInfillArea());
        }
    }
}

void SkinInfillAreaComputation::generateGradualInfill(SliceMeshStorage& mesh)
{
    // no early-out for this function; it needs to initialize the [infill_area_per_combine_per_density]
    double layer_skip_count = 8; // skip every so many layers as to ignore small gaps in the model making computation more easy
    if (! mesh.settings.get<bool>("skin_no_small_gaps_heuristic"))
    {
        layer_skip_count = 1;
    }
    const coord_t gradual_infill_step_height = mesh.settings.get<coord_t>("gradual_infill_step_height");
    const size_t gradual_infill_step_layer_count
        = utils::round_divide(gradual_infill_step_height, mesh.settings.get<coord_t>("layer_height")); // The difference in layer count between consecutive density infill areas

    // make gradual_infill_step_height divisible by layer_skip_count
    double n_skip_steps_per_gradual_step
        = std::max(1.0, std::ceil(gradual_infill_step_layer_count / layer_skip_count)); // only decrease layer_skip_count to make it a divisor of gradual_infill_step_layer_count
    layer_skip_count = gradual_infill_step_layer_count / n_skip_steps_per_gradual_step;
    const size_t max_infill_steps = mesh.settings.get<size_t>("gradual_infill_steps");

    const LayerIndex mesh_min_layer = initialBottomSkinLayerCount(mesh, mesh.settings.get<size_t>("initial_bottom_layers"));
    const LayerIndex mesh_max_layer = LayerIndex(mesh.layers.size()) - 1 - topCapLayerCount(mesh);

    const Simplify simplifier(mesh.settings.get<ExtruderTrain&>("infill_extruder_nr").settings_);

    const auto infill_wall_count = mesh.settings.get<size_t>("infill_wall_line_count");
    const auto infill_wall_width = mesh.settings.get<coord_t>("infill_line_width");
    const auto is_connected = mesh.settings.get<bool>("zig_zaggify_infill") || mesh.settings.get<EFillMethod>("infill_pattern") == EFillMethod::ZigZag;
    for (LayerIndex layer_idx = 0; layer_idx < static_cast<LayerIndex>(mesh.layers.size()); layer_idx++)
    { // loop also over layers which don't contain infill cause of bottom_ and top_layer to initialize their infill_area_per_combine_per_density
        SliceLayer& layer = mesh.layers[layer_idx];

        for (SliceLayerPart& part : layer.parts)
        {
            assert((part.infill_area_per_combine_per_density.empty() && "infill_area_per_combine_per_density is supposed to be uninitialized"));

            const Shape& infill_area = Infill::generateWallToolPaths(
                part.infill_wall_toolpaths,
                part.getOwnInfillArea(),
                static_cast<coord_t>(infill_wall_count) * infill_wall_width,
                infill_wall_width,
                mesh.settings,
                layer_idx,
                SectionType::Skin);

            if (infill_area.empty() || layer_idx < mesh_min_layer || layer_idx > mesh_max_layer)
            { // initialize infill_area_per_combine_per_density empty
                part.infill_area_per_combine_per_density.emplace_back(); // create a new infill_area_per_combine
                part.infill_area_per_combine_per_density.back().emplace_back(); // put empty infill area in the newly constructed infill_area_per_combine
                // note: no need to copy part.infill_area, cause it's the empty vector anyway
                continue;
            }
            Shape less_dense_infill = infill_area; // one step less dense with each infill_step
            Shape sum_more_dense; // NOTE: Only used for zig-zag or connected fills.
            for (size_t infill_step = 0; infill_step < max_infill_steps; infill_step++)
            {
                LayerIndex min_layer = layer_idx + infill_step * gradual_infill_step_layer_count + static_cast<size_t>(layer_skip_count);
                LayerIndex max_layer = layer_idx + (infill_step + 1) * gradual_infill_step_layer_count;

                for (double upper_layer_idx = min_layer; upper_layer_idx <= max_layer; upper_layer_idx += layer_skip_count)
                {
                    if (upper_layer_idx >= mesh.layers.size())
                    {
                        less_dense_infill.clear();
                        break;
                    }
                    const SliceLayer& upper_layer = mesh.layers[static_cast<size_t>(upper_layer_idx)];
                    Shape relevent_upper_polygons;
                    for (const SliceLayerPart& upper_layer_part : upper_layer.parts)
                    {
                        if (! upper_layer_part.boundaryBox.hit(part.boundaryBox))
                        {
                            continue;
                        }
                        relevent_upper_polygons.push_back(upper_layer_part.getOwnInfillArea());
                    }
                    less_dense_infill = less_dense_infill.intersection(relevent_upper_polygons);
                }
                if (less_dense_infill.empty())
                {
                    break;
                }
                // add new infill_area_per_combine for the current density
                part.infill_area_per_combine_per_density.emplace_back();
                std::vector<Shape>& infill_area_per_combine_current_density = part.infill_area_per_combine_per_density.back();
                const Shape more_dense_infill = infill_area.difference(less_dense_infill);
                infill_area_per_combine_current_density.push_back(simplifier.polygon(more_dense_infill.difference(sum_more_dense)));
                if (is_connected)
                {
                    sum_more_dense = sum_more_dense.unionPolygons(more_dense_infill);
                }
            }
            part.infill_area_per_combine_per_density.emplace_back();
            std::vector<Shape>& infill_area_per_combine_current_density = part.infill_area_per_combine_per_density.back();
            infill_area_per_combine_current_density.push_back(simplifier.polygon(infill_area.difference(sum_more_dense)));
            part.infill_area_own = std::nullopt; // clear infill_area_own, it's not needed any more.
            assert(! part.infill_area_per_combine_per_density.empty() && "infill_area_per_combine_per_density is now initialized");
        }
    }
}

void SkinInfillAreaComputation::combineInfillLayers(SliceMeshStorage& mesh)
{
    const size_t top_cap = topCapLayerCount(mesh);
    if (mesh.layers.empty() || mesh.layers.size() - 1 < top_cap || mesh.settings.get<coord_t>("infill_line_distance") == 0) // No infill is even generated.
    {
        return;
    }

    const coord_t layer_height = mesh.settings.get<coord_t>("layer_height");
    const size_t amount = std::max(
        uint64_t(1),
        utils::round_divide(
            mesh.settings.get<coord_t>("infill_sparse_thickness"),
            std::max(layer_height, coord_t(1)))); // How many infill layers to combine to obtain the requested sparse thickness.
    if (amount <= 1) // If we must combine 1 layer, nothing needs to be combined. Combining 0 layers is invalid.
    {
        return;
    }

    /* We need to round down the layer index we start at to the nearest
    divisible index. Otherwise we get some parts that have infill at divisible
    layers and some at non-divisible layers. Those layers would then miss each
    other. */
    size_t bottom_most_layers = initialBottomSkinLayerCount(mesh, mesh.settings.get<size_t>("initial_bottom_layers"));
    LayerIndex min_layer = static_cast<LayerIndex>(bottom_most_layers + amount) - 1;
    min_layer -= min_layer % amount; // Round upwards to the nearest layer divisible by infill_sparse_combine.
    LayerIndex max_layer = static_cast<LayerIndex>(mesh.layers.size()) - 1 - top_cap;
    max_layer -= max_layer % amount; // Round downwards to the nearest layer divisible by infill_sparse_combine.
    for (LayerIndex layer_idx = min_layer; layer_idx <= max_layer; layer_idx += amount) // Skip every few layers, but extrude more.
    {
        SliceLayer* layer = &mesh.layers[layer_idx];
        for (size_t combine_count_here = 1; combine_count_here < amount; combine_count_here++)
        {
            if (layer_idx < static_cast<LayerIndex>(combine_count_here))
            {
                break;
            }

            LayerIndex lower_layer_idx = layer_idx - combine_count_here;
            if (lower_layer_idx < min_layer)
            {
                break;
            }
            SliceLayer* lower_layer = &mesh.layers[lower_layer_idx];
            for (SliceLayerPart& part : layer->parts)
            {
                for (unsigned int density_idx = 0; density_idx < part.infill_area_per_combine_per_density.size(); density_idx++)
                { // go over each density of gradual infill (these density areas overlap!)
                    std::vector<Shape>& infill_area_per_combine = part.infill_area_per_combine_per_density[density_idx];
                    Shape result;
                    for (SliceLayerPart& lower_layer_part : lower_layer->parts)
                    {
                        if (part.boundaryBox.hit(lower_layer_part.boundaryBox))
                        {
                            Shape intersection = infill_area_per_combine[combine_count_here - 1].intersection(lower_layer_part.infill_area).offset(-200).offset(200);
                            result.push_back(intersection); // add area to be thickened
                            infill_area_per_combine[combine_count_here - 1]
                                = infill_area_per_combine[combine_count_here - 1].difference(intersection); // remove thickened area from less thick layer here
                            unsigned int max_lower_density_idx = density_idx;
                            // Generally: remove only from *same density* areas on layer below
                            // If there are no same density areas, then it's ok to print them anyway
                            // Don't remove other density areas
                            if (density_idx == part.infill_area_per_combine_per_density.size() - 1)
                            {
                                // For the most dense areas on a given layer the density of that area is doubled.
                                // This means that - if the lower layer has more densities -
                                // all those lower density lines are included in the most dense of this layer.
                                // We therefore compare the most dense are on this layer with all densities
                                // of the lower layer with the same or higher density index
                                max_lower_density_idx = lower_layer_part.infill_area_per_combine_per_density.size() - 1;
                            }
                            for (size_t lower_density_idx = density_idx;
                                 lower_density_idx <= max_lower_density_idx && lower_density_idx < lower_layer_part.infill_area_per_combine_per_density.size();
                                 lower_density_idx++)
                            {
                                std::vector<Shape>& lower_infill_area_per_combine = lower_layer_part.infill_area_per_combine_per_density[lower_density_idx];
                                lower_infill_area_per_combine[0]
                                    = lower_infill_area_per_combine[0].difference(intersection); // remove thickened area from lower (single thickness) layer
                            }
                        }
                    }

                    infill_area_per_combine.push_back(result);
                }
            }
        }
    }
}

} // namespace curaengine
