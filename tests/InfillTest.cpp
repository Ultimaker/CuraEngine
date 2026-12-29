// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "infill/Infill.h"

#include <filesystem>
#include <utility>

#include <fmt/format.h>
#include <scripta/logger.h>

#include <gtest/gtest.h>

#include "Mesh.h"
#include "ReadTestPolygons.h"
#include "SkinInfillAreaComputation.h"
#include "SliceMeshStorage.h"
#include "Slicer.h"
#include "types/Coord_t.h"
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


TEST(CombinedInfillTest, OnlyDiscardThinRemnantsAlongTheWall)
{
    Mesh mesh;
    mesh.settings_.add("cutting_mesh", "false");
    mesh.settings_.add("anti_overhang_mesh", "false");
    mesh.settings_.add("infill_mesh", "false");
    mesh.settings_.add("top_layers", "0");
    mesh.settings_.add("initial_bottom_layers", "0");
    mesh.settings_.add("layer_height", "0.2");
    mesh.settings_.add("infill_sparse_thickness", "0.4");
    mesh.settings_.add("infill_line_distance", "3");
    mesh.settings_.add("infill_line_width", "0.5");
    SliceMeshStorage storage(&mesh, 3);

    // The upper layer recedes 1 mm on the left and only 0.05 mm on the right.
    auto& lower = storage.layers[1].parts.emplace_back();
    lower.boundaryBox = AABB({ 0, 0 }, { 20300, 10000 });
    lower.inner_area.push_back(AABB({ 0, 0 }, { 20000, 10000 }).toPolygon());
    lower.inner_area.push_back(AABB({ 20100, 0 }, { 20300, 10000 }).toPolygon());
    // A slightly larger skin region above also leaves a thin ring in the interior.
    lower.infill_area = lower.inner_area.difference(AABB({ 4000, 4000 }, { 6000, 6000 }).toPolygon());
    // The same narrow strip also exists as a denser region before the layers are combined.
    const Shape dense_strip(AABB({ 19950, 0 }, { 20000, 10000 }).toPolygon());
    lower.infill_area_per_combine_per_density = { { dense_strip }, { lower.infill_area } };

    auto& upper = storage.layers[2].parts.emplace_back();
    upper.boundaryBox = AABB({ 1000, 0 }, { 19950, 10000 });
    upper.inner_area.push_back(upper.boundaryBox.toPolygon());
    upper.infill_area = upper.inner_area.difference(AABB({ 3900, 3900 }, { 6100, 6100 }).toPolygon());
    upper.infill_area_per_combine_per_density = { { upper.infill_area } };

    SkinInfillAreaComputation::combineInfillLayers(storage);

    EXPECT_TRUE(lower.infill_area_per_combine_per_density[0][0].inside({ 19975, 5000 }));
    const Shape& remaining = lower.infill_area_per_combine_per_density[1][0];
    EXPECT_FALSE(remaining.inside({ 19975, 5000 })); // Thin strip at the shared edge.
    EXPECT_TRUE(remaining.inside({ 500, 5000 })); // Room for normal infill.
    EXPECT_TRUE(remaining.inside({ 20200, 5000 })); // Separate thin island.
    EXPECT_TRUE(remaining.inside({ 3950, 5000 })); // Between the combined region and skin.
    EXPECT_FALSE(remaining.inside({ 10000, 5000 }));
    ASSERT_EQ(upper.infill_area_per_combine_per_density[0].size(), 2);
    EXPECT_TRUE(upper.infill_area_per_combine_per_density[0][1].inside({ 10000, 5000 }));
}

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

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
