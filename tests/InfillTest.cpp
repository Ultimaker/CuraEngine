// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "infill/Infill.h"

#include <algorithm>
#include <filesystem>
#include <utility>

#include <fmt/format.h>
#include <scripta/logger.h>

#include <gtest/gtest.h>

#include "Application.h"
#include "ReadTestPolygons.h"
#include "Slicer.h"
#include "types/Coord_t.h"
#include "types/geometry/AABB.h"
#include "types/geometry/OpenPolyline.h"

// #define TEST_INFILL_SVG_OUTPUT
#ifdef TEST_INFILL_SVG_OUTPUT
#include <cstdlib>

#include "types/SVG.h"
#endif // TEST_INFILL_SVG_OUTPUT

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace types::geometry;
using namespace infill;
using namespace types;
using namespace utils;


coord_t getPatternMultiplier(const EFillMethod& pattern)
{
    switch (pattern)
    {
    case EFillMethod::Grid: // fallthrough
    case EFillMethod::Tetrahedral: // fallthrough
    case EFillMethod::QuarterCubic:
        return 2;
    case EFillMethod::Triangles: // fallthrough
    case EFillMethod::TriHexagon: // fallthrough
    case EFillMethod::Cubic: // fallthrough
    case EFillMethod::CubicSubdiv:
        return 3;
    default:
        return 1;
    }
}

// NOLINTBEGIN(misc-non-private-member-variables-in-classes)
struct InfillParameters
{
public:
    // Actual infill parameters:
    EFillMethod pattern;
    bool zig_zagify;
    bool connect_polygons;
    coord_t line_distance;

    std::string name;

    InfillParameters(const EFillMethod& pattern, const bool& zig_zagify, const bool& connect_polygons, const coord_t& line_distance)
        : pattern(pattern)
        , zig_zagify(zig_zagify)
        , connect_polygons(connect_polygons)
        , line_distance(line_distance)
    {
        name = fmt::format("InfillParameters_{:d}_{:d}_{:d}_{:d}", static_cast<int>(pattern), zig_zagify, connect_polygons, line_distance);
    }
};

class InfillTestParameters
{
public:
    bool valid; // <-- if the file isn't read (or anything else goes wrong with the setup) we can communicate it to the tests
    std::string fail_reason;

    // Parameters used to generate the infill:
    InfillParameters params;
    Shape outline_polygons;

    // Resulting infill:
    OpenLinesSet result_lines;
    Shape result_polygons;

    std::string name;

    InfillTestParameters()
        : valid(false)
        , fail_reason("Read of file with test polygons failed (see generateInfillTests), can't continue tests.")
        , params(InfillParameters(EFillMethod::None, false, false, 0))
        , name("UNNAMED")
    {
    }

    InfillTestParameters(const InfillParameters& params, const size_t& test_polygon_id, Shape outline_polygons, OpenLinesSet result_lines, Shape result_polygons)
        : valid(true)
        , fail_reason("__")
        , params(params)
        , outline_polygons(std::move(outline_polygons))
        , result_lines(std::move(result_lines))
        , result_polygons(std::move(result_polygons))
    {
        name = fmt::format(
            "InfillTestParameters_P{:d}_Z{:d}_C{:d}_L{:d}__{:d}",
            static_cast<int>(params.pattern),
            params.zig_zagify,
            params.connect_polygons,
            params.line_distance,
            test_polygon_id);
    }

    friend std::ostream& operator<<(std::ostream& os, const InfillTestParameters& params)
    {
        return os << params.name << "(" << (params.valid ? std::string("input OK") : params.fail_reason) << ")";
    }
};
// NOLINTEND(misc-non-private-member-variables-in-classes)


constexpr coord_t infill_line_width = 350;
constexpr coord_t infill_overlap = 0;
constexpr size_t infill_multiplier = 1;
const AngleDegrees fill_angle = 0.;
constexpr coord_t z = 100; // Future improvement: Also take an uneven layer, so we get the alternate.
constexpr coord_t shift = 0;
constexpr coord_t max_resolution = 10;
constexpr coord_t max_deviation = 5;
const std::vector<std::string> polygon_filenames = { std::filesystem::path(__FILE__).parent_path().append("resources/polygon_concave.txt").string(),
                                                     std::filesystem::path(__FILE__).parent_path().append("resources/polygon_concave_hole.txt").string(),
                                                     std::filesystem::path(__FILE__).parent_path().append("resources/polygon_square.txt").string(),
                                                     std::filesystem::path(__FILE__).parent_path().append("resources/polygon_square_hole.txt").string(),
                                                     std::filesystem::path(__FILE__).parent_path().append("resources/polygon_triangle.txt").string(),
                                                     std::filesystem::path(__FILE__).parent_path().append("resources/polygon_two_squares.txt").string() };

#ifdef TEST_INFILL_SVG_OUTPUT
void writeTestcaseSVG(const InfillTestParameters& params)
{
    constexpr int buff_size = 1024;
    char buff[buff_size];
    std::snprintf(buff, buff_size, "/tmp/%s.svg", params.name.c_str());
    const std::string filename(buff);

    AABB aabb(params.outline_polygons);

    SVG svgFile(filename.c_str(), aabb);
    svgFile.writePolygons(params.outline_polygons, SVG::Color::Blue);
    svgFile.nextLayer();
    svgFile.writePolylines(params.result_lines, SVG::Color::Red);
    svgFile.nextLayer();
    svgFile.writePolygons(params.result_polygons, SVG::Color::Magenta);
    // Note: SVG writes 'itself' when the object is destroyed.
}
#endif // TEST_INFILL_SVG_OUTPUT

InfillTestParameters generateInfillToTest(const InfillParameters& params, const size_t& test_polygon_id, const Shape& outline_polygons)
{
    auto layers = std::vector<SlicerLayer>(200, SlicerLayer{});
    scripta::setAll(layers);

    const EFillMethod pattern = params.pattern;
    const bool zig_zagify = params.zig_zagify;
    const bool connect_polygons = params.connect_polygons;
    const coord_t line_distance = params.line_distance;

    Infill infill(
        pattern,
        zig_zagify,
        connect_polygons,
        outline_polygons,
        infill_line_width,
        line_distance,
        infill_overlap,
        infill_multiplier,
        fill_angle,
        z,
        shift,
        max_resolution,
        max_deviation); // There are some optional parameters, but these will do for now (future improvement?).

    Settings infill_settings;
    std::vector<VariableWidthLines> result_paths;
    Shape result_polygons;
    OpenLinesSet result_lines;
    infill.generate(result_paths, result_polygons, result_lines, infill_settings, 1, SectionType::Infill, nullptr, nullptr);

    InfillTestParameters result = InfillTestParameters(params, test_polygon_id, outline_polygons, result_lines, result_polygons);
    return result;
}

std::vector<InfillTestParameters> generateInfillTests()
{
    constexpr bool dont_zig_zaggify = false;
    constexpr bool do_connect_polygons = true;
    constexpr bool dont_connect_polygons = false;

    std::vector<Shape> shapes;
    if (! readTestPolygons(polygon_filenames, shapes))
    {
        return { InfillTestParameters() }; // return an invalid singleton, that'll trip up the 'file read' assertion in the TEST_P's
    }

    /* Skip methods:
     *  - that require the SierpinskyInfillProvider class, since these test classes aren't equipped to handle that yet
     *    this can be considered a TODO for these testcases here, not in the methods themselves
     *    (these are; Cross, Cross-3D and Cubic-Subdivision)
     *  - Gyroid, honeycomb and octagon since they don't handle the 100% infill and related cases well
     *  - Concentric and ZigZag, since they now use a method that starts from an extra infill wall, which fail these tests (TODO!)
     */
    std::vector<EFillMethod> skip_methods = { EFillMethod::Concentric, EFillMethod::ZigZag,   EFillMethod::Cross,     EFillMethod::Cross3D, EFillMethod::CubicSubdiv,
                                              EFillMethod::Gyroid,     EFillMethod::Lightning, EFillMethod::Honeycomb, EFillMethod::Octagon };

    std::vector<EFillMethod> methods;
    for (int i_method = 0; i_method < static_cast<int>(EFillMethod::None); ++i_method)
    {
        const auto method = static_cast<EFillMethod>(i_method);
        if (std::find(skip_methods.begin(), skip_methods.end(), method) == skip_methods.end()) // Only use if not in skipped.
        {
            methods.push_back(method);
        }
    }

    std::vector<coord_t> line_distances = { 350, 400, 600, 800, 1200 };

    std::vector<InfillTestParameters> parameters_list;
    size_t test_polygon_id = 0;
    for (const Shape& polygons : shapes)
    {
        for (const EFillMethod& method : methods)
        {
            for (const coord_t& line_distance : line_distances)
            {
                parameters_list.push_back(generateInfillToTest(InfillParameters(method, dont_zig_zaggify, dont_connect_polygons, line_distance), test_polygon_id, polygons));
                parameters_list.push_back(generateInfillToTest(InfillParameters(method, dont_zig_zaggify, do_connect_polygons, line_distance), test_polygon_id, polygons));
                // parameters_list.push_back(generateInfillToTest(InfillParameters(method, do_zig_zaggify, dont_connect_polygons,
                // line_distance), test_polygon_id, polygons)); parameters_list.push_back(generateInfillToTest(InfillParameters(method,
                // do_zig_zaggify, do_connect_polygons, line_distance), test_polygon_id, polygons));
                //  TODO: Re-enable when the extra infill walls are fully debugged or the discrepancy in the tests is explained.
            }
        }
        ++test_polygon_id;
    }

    return parameters_list;
}

class InfillTest : public testing::TestWithParam<InfillTestParameters>
{
};

INSTANTIATE_TEST_SUITE_P(
    InfillTestcases,
    InfillTest,
    testing::ValuesIn(generateInfillTests()),
    [](const testing::TestParamInfo<InfillTestParameters>& info)
    {
        return info.param.name;
    });

TEST_P(InfillTest, TestInfillSanity)
{
    InfillTestParameters params = GetParam();

#ifdef TEST_INFILL_SVG_OUTPUT
    writeTestcaseSVG(params);
#endif // TEST_INFILL_SVG_OUTPUT

    ASSERT_TRUE(params.valid) << params.fail_reason;
    ASSERT_FALSE(params.result_polygons.empty() && params.result_lines.empty()) << "Infill should have been generated.";

    long double worst_case_zig_zag_added_area = 0;
    if (params.params.zig_zagify || params.params.pattern == EFillMethod::ZigZag)
    {
        worst_case_zig_zag_added_area = params.outline_polygons.length() * infill_line_width;
    }

    const double min_available_area = std::abs(params.outline_polygons.offset(static_cast<int>(-params.params.line_distance) / 2).area());
    const long double max_available_area = std::abs(params.outline_polygons.offset(static_cast<int>(params.params.line_distance) / 2).area()) + worst_case_zig_zag_added_area;
    const long double min_expected_infill_area = (min_available_area * static_cast<long double>(infill_line_width)) / params.params.line_distance;
    const long double max_expected_infill_area = (max_available_area * infill_line_width) / params.params.line_distance + worst_case_zig_zag_added_area;

    const long double out_infill_area
        = ((params.result_polygons.length() + params.result_lines.length()) * static_cast<long double>(infill_line_width)) / getPatternMultiplier(params.params.pattern);

    ASSERT_GT((coord_t)max_available_area, (coord_t)out_infill_area) << "Infill area should allways be less than the total area available.";
    ASSERT_GT((coord_t)out_infill_area, (coord_t)min_expected_infill_area) << "Infill area should be greater than the minimum area expected to be covered.";
    ASSERT_LT((coord_t)out_infill_area, (coord_t)max_expected_infill_area) << "Infill area should be less than the maximum area to be covered.";

    const coord_t maximum_error = 10_mu; // potential rounding error
    const Shape padded_shape_outline = params.outline_polygons.offset(infill_line_width / 2);
    constexpr bool restitch = false; // No need to restitch polylines - that would introduce stitching errors.
    ASSERT_LE(std::abs(padded_shape_outline.intersection(params.result_lines, restitch).length() - params.result_lines.length()), maximum_error)
        << "Infill (lines) should not be outside target polygon.";
    Shape result_polygon_lines = params.result_polygons;
    for (Polygon& poly : result_polygon_lines)
    {
        poly.push_back(poly.front());
    }
    ASSERT_LE(std::abs(padded_shape_outline.intersection(result_polygon_lines, restitch).length() - result_polygon_lines.length()), maximum_error)
        << "Infill (lines) should not be outside target polygon.";
}

/*!
 * Generate concentric infill.
 *
 * \param area The area to fill.
 * \param line_distance The distance between the lines.
 * \param removed_edge_width How much was removed from the edge of the area before.
 * \return The generated lines.
 */
VariableWidthLines generateConcentricLines(const Shape& area, const coord_t line_distance, const coord_t removed_edge_width)
{
    constexpr bool zig_zaggify = false;
    constexpr bool connect_polygons = false;
    constexpr size_t wall_count = 0;
    constexpr coord_t small_area_width = 0;
    constexpr bool skip_line_stitching = false;
    constexpr bool fill_gaps = true;
    constexpr bool connected_zigzags = false;
    constexpr bool use_endpieces = false;
    constexpr bool skip_some_zags = false;
    constexpr size_t zag_skip_count = 0;
    constexpr coord_t pocket_size = 0;
    Infill infill(
        EFillMethod::Concentric,
        zig_zaggify,
        connect_polygons,
        area,
        infill_line_width,
        line_distance,
        infill_overlap,
        infill_multiplier,
        fill_angle,
        z,
        shift,
        max_resolution,
        max_deviation,
        wall_count,
        small_area_width,
        Point2LL(),
        skip_line_stitching,
        fill_gaps,
        connected_zigzags,
        use_endpieces,
        skip_some_zags,
        zag_skip_count,
        pocket_size,
        removed_edge_width);

    Settings settings;
    settings.add("fill_outline_gaps", "false");
    settings.add("meshfix_fluid_motion_enabled", "false");
    settings.add("meshfix_maximum_deviation", "0.005");
    settings.add("meshfix_maximum_extrusion_area_deviation", "2000");
    settings.add("meshfix_maximum_resolution", "0.01");
    settings.add("min_bead_width", "0.3");
    settings.add("min_even_wall_line_width", "0.3");
    settings.add("min_feature_size", "0.1");
    settings.add("min_odd_wall_line_width", "0.3");
    settings.add("min_wall_line_width", "0.3");
    settings.add("wall_distribution_count", "1");
    settings.add("wall_line_width_0", "0.35");
    settings.add("wall_line_width_x", "0.35");
    settings.add("wall_transition_angle", "10");
    settings.add("wall_transition_filter_deviation", "0.1");
    settings.add("wall_transition_filter_distance", "100");
    settings.add("wall_transition_length", "0.4");

    std::vector<VariableWidthLines> toolpaths;
    Shape result_polygons;
    OpenLinesSet result_lines;
    constexpr int layer_index = 0;
    infill.generate(toolpaths, result_polygons, result_lines, settings, layer_index, SectionType::Support, nullptr, nullptr);

    VariableWidthLines lines;
    for (const VariableWidthLines& toolpath : toolpaths)
    {
        lines.insert(lines.end(), toolpath.begin(), toolpath.end());
    }
    return lines;
}

/*!
 * Tests whether concentric lines stay in place when the edge of the area was removed to make room for a support brim. Otherwise the lines on the next layer, which has no brim, are
 * printed over air.
 */
TEST(ConcentricInfillTest, LinesStayInPlaceWithoutEdge)
{
    Application::getInstance().startThreadPool();

    Shape area;
    area.push_back(AABB(Point2LL(0, 0), Point2LL(40000, 30000)).toPolygon());

    for (const coord_t line_distance : { 1000, 2000, 2667 })
    {
        const VariableWidthLines all_lines = generateConcentricLines(area, line_distance, 0);
        for (const coord_t removed_edge_width : { 350, 1200, 1750, 2000, 4000 })
        {
            SCOPED_TRACE(fmt::format("line distance {}, removed edge width {}", line_distance, removed_edge_width));
            const Shape remaining_area = area.offset(-removed_edge_width);

            std::vector<AABB> expected_lines;
            for (const ExtrusionLine& line : all_lines)
            {
                if (remaining_area.inside(line.front().p_, true))
                {
                    expected_lines.emplace_back(line.toPolygon());
                }
            }
            ASSERT_FALSE(expected_lines.empty());

            const VariableWidthLines lines = generateConcentricLines(remaining_area, line_distance, removed_edge_width);
            EXPECT_EQ(lines.size(), expected_lines.size());
            for (const AABB& expected_line : expected_lines)
            {
                const bool has_line = std::any_of(
                    lines.begin(),
                    lines.end(),
                    [&expected_line](const ExtrusionLine& line)
                    {
                        const AABB actual_line(line.toPolygon());
                        constexpr coord_t maximum_error = 20_mu; // Rounding error, which adds up per line.
                        return shorterThan(actual_line.min_ - expected_line.min_, maximum_error) && shorterThan(actual_line.max_ - expected_line.max_, maximum_error);
                    });
                EXPECT_TRUE(has_line) << "There should be a line from " << expected_line.min_ << " to " << expected_line.max_;
            }
        }
    }
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
