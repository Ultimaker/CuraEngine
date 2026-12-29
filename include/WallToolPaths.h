// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#pragma once

#include "Settings.h"
#include "WallToolPathGenerator.h"
#include "types/SectionType.h"
#include "types/geometry/ExtrusionLine.h"
#include "types/geometry/Polygon.h"

namespace curaengine
{

/*! A class that creates the toolpaths given an outline, nominal bead width and maximum amount of walls */
class WallToolPaths
{
public:
    /*!
     * Constructor using settings that are based on the given main values. It should be used when dealing with non-outer-walls extrusions paths.
     * \param outline An outline of the area in which the ToolPaths are to be generated
     * \param nominal_bead_width The nominal bead width used in the generation of the toolpaths
     * \param inset_count The maximum number of parallel extrusion lines that make up the wall
     * \param wall_0_inset How far to inset the outer wall, to make it adhere better to other walls.
     * \param wall_x_inset How far to inset the inner walls, to make it adhere better to other walls.
     * \param settings The settings as provided by the user
     * \param layer_idx The index of the layer the extrusion belongs to
     * \param section_type The type of element being printed
     * \param generator Indicates whether to use Arachne to generate variable-line-width walls, or a naive insetting
     */
    WallToolPaths(
        const types::geometry::Shape& outline,
        const types::coord_t nominal_bead_width,
        const size_t inset_count,
        const types::coord_t wall_0_inset,
        const types::coord_t wall_x_inset,
        const Settings& settings,
        const int layer_idx,
        types::SectionType section_type,
        WallToolPathGenerator generator);

    /*!
     * Constructor using wall printing settings. It should be used when dealing with outer walls extrusions paths.
     * \param outline An outline of the area in which the ToolPaths are to be generated
     * \param bead_width_0 The bead width of the first wall used in the generation of the toolpaths
     * \param bead_width_x The bead width of the inner walls used in the generation of the toolpaths
     * \param inset_count The maximum number of parallel extrusion lines that make up the wall
     * \param wall_0_inset How far to inset the outer wall, to make it adhere better to other walls.
     * \param wall_x_inset How far to inset the inner walls, to make it adhere better to other walls.
     * \param settings The settings as provided by the user
     * \param layer_idx The index of the layer the extrusion belongs to
     * \param section_type The type of element being printed
     */
    WallToolPaths(
        const types::geometry::Shape& outline,
        const types::coord_t bead_width_0,
        const types::coord_t bead_width_x,
        const size_t inset_count,
        const types::coord_t wall_0_inset,
        const types::coord_t wall_x_inset,
        const Settings& settings,
        const int layer_idx,
        types::SectionType section_type);

    /*!
     * Generates the Toolpaths
     * \return A reference to the newly created ToolPaths. Binned by inset_idx.
     */
    const std::vector<types::geometry::VariableWidthLines>& generate();

    /*!
     * Gets the toolpaths, if this called before \p generate() it will first generate the Toolpaths
     * \return a reference to the toolpaths. Binned by inset_idx.
     */
    const std::vector<types::geometry::VariableWidthLines>& getToolPaths();

    /*!
     * Moves out the generated toolpaths, generating them first if needed.
     * Avoids deep-copying when the WallToolPaths instance is about to be discarded.
     */
    std::vector<types::geometry::VariableWidthLines> extractToolPaths();

    /*!
     * Alternate 'get', for when the vector that'll be inserted in already exists.
     * \param paths The already existing (or empty) paths these new toolpaths are pushed into. Binned by inset_idx.
     */
    void pushToolPaths(std::vector<types::geometry::VariableWidthLines>& paths);

    /*!
     * Compute the inner contour of the walls. This contour indicates where the walled area ends and its infill begins.
     * The inside can then be filled, e.g. with skin/infill for the walls of a part, or with a pattern in the case of
     * infill with extra infill walls.
     */
    void separateOutInnerContour();

    /*!
     * Gets the inner contour of the area which is inside of the generated tool
     * paths.
     *
     * If the walls haven't been generated yet, this will lazily call the
     * \p generate() function to generate the walls with variable width.
     * The resulting polygon will snugly match the inside of the variable-width
     * walls where the walls get limited by the LimitedBeadingStrategy to a
     * maximum wall count.
     * If there are no walls, the outline will be returned.
     * \return The inner contour of the generated walls.
     */
    const types::geometry::Shape& getInnerContour();

    /*!
     * Moves out the inner contour, generating walls first if needed.
     * Avoids deep-copying when the WallToolPaths instance is about to be discarded.
     */
    types::geometry::Shape extractInnerContour();

    /*!
     * Removes empty paths from the toolpaths
     * \param toolpaths the toolpaths binned by inset_idx generated with \p generate()
     * \return true if there are still paths left. If all toolpaths were removed it returns false
     */
    static bool removeEmptyToolPaths(std::vector<types::geometry::VariableWidthLines>& toolpaths);

protected:
    /*!
     * Stitch the polylines together and form closed polygons.
     *
     * Works on both toolpaths and inner contours simultaneously.
     *
     * \param stitch_distance The stitch distance to be used
     */
    static void stitchToolPaths(std::vector<types::geometry::VariableWidthLines>& toolpaths, const types::coord_t stitch_distance);

    /*!
     * Remove polylines shorter than half the smallest line width along that polyline, if that polyline isn't part of an outer wall.
     */
    static void removeSmallFillLines(std::vector<types::geometry::VariableWidthLines>& toolpaths);

    /*!
     * Simplifies the variable-width toolpaths by calling the simplify on every line in the toolpath using the provided
     * settings.
     * \param settings The settings as provided by the user
     */
    static void simplifyToolPaths(std::vector<types::geometry::VariableWidthLines>& toolpaths, const Settings& settings);

private:
    /*! Generates the toolpaths using the Arachne engine, which produces extrusions paths with variable line width */
    void generateArachne();

    /*! Generates the toolpaths using a naive inset, which produces extrusions paths with a fixed line width */
    void generateNaiveInset();

private:
    const types::geometry::Shape& outline_; //<! A reference to the outline polygon that is the designated area
    types::coord_t bead_width_0_; //<! The nominal or first extrusion line width with which libArachne generates its walls
    types::coord_t
        bead_width_x_; //<! The subsequently extrusion line width with which libArachne generates its walls if WallToolPaths was called with the nominal_bead_width Constructor
                       // this is the same as bead_width_0
    size_t inset_count_; //<! The maximum number of walls to generate
    types::coord_t wall_0_inset_; //<! How far to inset the outer wall. Should only be applied when printing the actual walls, not extra infill/skin/support walls.
    types::coord_t wall_x_inset_; //<! How far to inset the inner walls
    bool print_thin_walls_; //<! Whether to enable the widening beading meta-strategy for thin features
    types::coord_t
        min_feature_size_; //<! The minimum size of the features that can be widened by the widening beading meta-strategy. Features thinner than that will not be printed
    const types::AngleRadians wall_transition_angle_;
    const types::coord_t wall_transition_length_;
    const double min_even_wall_line_width_;
    const double wall_line_width_0_;
    const double min_odd_wall_line_width_;
    types::coord_t min_bead_width_; //<! The minimum bead size to use when widening thin model features with the widening beading meta-strategy
    const double wall_line_width_x_;
    const int wall_distribution_count_;
    const types::coord_t wall_transition_filter_distance_;
    const types::coord_t wall_transition_filter_deviation_;
    const types::coord_t stitch_distance_;
    bool toolpaths_generated_; //<! Are the toolpaths generated
    std::vector<types::geometry::VariableWidthLines> toolpaths_; //<! The generated toolpaths binned by inset_idx.
    types::geometry::Shape inner_contour_; //<! The inner contour of the generated toolpaths
    const Settings& settings_;
    int layer_idx_;
    types::SectionType section_type_;
    const WallToolPathGenerator generator_{ WallToolPathGenerator::Arachne };
};
} // namespace curaengine
