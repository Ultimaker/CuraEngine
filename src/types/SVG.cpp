// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "types/SVG.h"

#include <sstream>

#include <range/v3/numeric/accumulate.hpp>
#include <range/v3/to_container.hpp>
#include <range/v3/view/c_str.hpp>
#include <range/v3/view/concat.hpp>
#include <range/v3/view/enumerate.hpp>
#include <range/v3/view/join.hpp>
#include <range/v3/view/take.hpp>
#include <range/v3/view/transform.hpp>
#include <spdlog/spdlog.h>

#include "arachne/SkeletalTrapezoidationGraph.h"
#include "types/geometry/ExtrusionLine.h"
#include "types/geometry/MixedLinesSet.h"
#include "types/geometry/OpenPolyline.h"
#include "types/geometry/Point2D.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/SingleShape.h"
#include "types/geometry/conversions/Point2D_Point2LL.h"
#include "utils/voronoi_utils.h"

namespace curaengine::types
{

using namespace types::geometry;
using namespace utils;
using namespace arachne;


std::string SVG::toString(const Color color)
{
    switch (color)
    {
    case SVG::Color::Black:
        return "black";
    case SVG::Color::White:
        return "white";
    case SVG::Color::Gray:
        return "gray";
    case SVG::Color::Red:
        return "red";
    case SVG::Color::Blue:
        return "blue";
    case SVG::Color::Green:
        return "green";
    case SVG::Color::Lime:
        return "lime";
    case SVG::Color::Orange:
        return "orange";
    case SVG::Color::Magenta:
        return "magenta";
    case SVG::Color::Yellow:
        return "yellow";
    case SVG::Color::Rainbow: // rainbow case should never be reached
        return "none";
    default:
        return "black";
    }
}

SVG::RgbColor SVG::toRgb(const Color color)
{
    switch (color)
    {
    case SVG::Color::White:
        return RgbColor(255, 255, 255);
    case SVG::Color::Gray:
        return RgbColor(128, 128, 128);
    case SVG::Color::Red:
        return RgbColor(255, 0, 0);
    case SVG::Color::Blue:
        return RgbColor(0, 0, 255);
    case SVG::Color::Green:
        return RgbColor(0, 255, 0);
    case SVG::Color::Lime:
        return RgbColor(191, 255, 0);
    case SVG::Color::Orange:
        return RgbColor(255, 165, 0);
    case SVG::Color::Magenta:
        return RgbColor(255, 0, 255);
    case SVG::Color::Yellow:
        return RgbColor(255, 255, 0);
    case SVG::Color::Black:
    case SVG::Color::Rainbow: // rainbow case should never be reached
        return RgbColor(0, 0, 0);
    }

    return RgbColor{};
}

std::string SVG::toString(const ColorObject& color)
{
    if (std::holds_alternative<Color>(color))
    {
        return toString(std::get<Color>(color));
    }

    if (std::holds_alternative<RgbColor>(color))
    {
        const RgbColor& rgb_color = std::get<RgbColor>(color);
        std::ostringstream ss;
        ss << "rgb(" << rgb_color.r << "," << rgb_color.g << "," << rgb_color.b << ")";
        return ss.str();
    }

    return "none";
}

std::string SVG::toString(const std::vector<int>& dash_array)
{
    if (dash_array.size() >= 2)
    {
        return dash_array
             | ranges::views::transform(
                   [](const int dash_array_part)
                   {
                       return std::to_string(dash_array_part);
                   })
             | ranges::views::join(ranges::views::c_str(",")) | ranges::to<std::string>();
    }

    return "none";
}

std::string SVG::toString(const FillRule fill_rule)
{
    switch (fill_rule)
    {
    case FillRule::NonZero:
        return "nonzero";
    case FillRule::EvenOdd:
        return "evenodd";
    case FillRule::None:
        break;
    }

    return "none";
}

void SVG::handleFlush(const bool flush) const
{
    if (flush)
    {
        fflush(out_);
    }
}


SVG::SVG(const std::string& filename, const AABB& aabb, const Point2LL& canvas_size, const ColorObject& background)
    : SVG(filename,
          aabb,
          std::min(
              static_cast<double>(canvas_size.x - canvas_size.x / 5 * 2) / static_cast<double>(aabb.max_.x - aabb.min_.x),
              static_cast<double>(canvas_size.y - canvas_size.y / 5) / static_cast<double>(aabb.max_.y - aabb.min_.y)),
          canvas_size,
          background)
{
}

SVG::SVG(const std::string& filename, const AABB& aabb, double scale, const ColorObject& background)
    : SVG(filename, aabb, scale, (aabb.max_ - aabb.min_) * scale, background)
{
}

SVG::SVG(const std::string& filename, const AABB& aabb, double scale, const Point2LL& canvas_size, const ColorObject& background)
    : aabb_(aabb)
    , aabb_size_(aabb.max_ - aabb.min_)
    , canvas_size_(canvas_size)
    , scale_(scale)
{
    output_is_html_ = strcmp(filename.c_str() + strlen(filename.c_str()) - 4, "html") == 0;
    out_ = fopen(filename.c_str(), "w");
    if (! out_)
    {
        spdlog::error("The file {} could not be opened for writing.", filename);
    }
    if (output_is_html_)
    {
        fprintf(out_, "<!DOCTYPE html><html><body>\n");
    }
    else
    {
        fprintf(out_, "<?xml version=\"1.0\" encoding=\"UTF-8\" standalone=\"no\"?>\n");
    }
    fprintf(out_, "<svg \n");
    fprintf(out_, "   xmlns=\"http://www.w3.org/2000/svg\"\n");
    fprintf(out_, "   xmlns:inkscape=\"http://www.inkscape.org/namespaces/inkscape\"\n");
    fprintf(out_, "   height=\"%f\"\n", scale_ * static_cast<double>(aabb_.max_.y - aabb_.min_.y));
    fprintf(out_, "   width=\"%f\"\n", scale_ * static_cast<double>(aabb_.max_.x - aabb_.min_.x));
    fprintf(out_, "   version=\"1.1\">\n");
    fprintf(out_, "  <g\n");
    fprintf(out_, "    inkscape:groupmode=\"layer\"\n");
    fprintf(out_, "    inkscape:label=\"layer%zu\"\n", layer_nr_);
    fprintf(out_, "    id=\"layer%zu\">\n", layer_nr_);

    if (! std::holds_alternative<std::monostate>(background))
    {
        std::string background_str = toString(background);
        fprintf(out_, "<rect width=\"100%%\" height=\"100%%\" fill=\"%s\"/>\n", background_str.c_str());
    }
}

SVG::~SVG()
{
    fprintf(out_, "  </g>\n");
    fprintf(out_, "</svg>\n");
    if (output_is_html_)
    {
        fprintf(out_, "</body></html>");
    }
    fclose(out_);
}

double SVG::getScale() const
{
    return scale_;
}

void SVG::nextLayer()
{
    fprintf(out_, "  </g>\n");
    layer_nr_++;
    fprintf(out_, "  <g\n");
    fprintf(out_, "    inkscape:groupmode=\"layer\"\n");
    fprintf(out_, "    inkscape:label=\"layer%zu\"\n", layer_nr_);
    fprintf(out_, "    id=\"layer%zu\">\n", layer_nr_);
}

Point2LL SVG::transform(const Point2LL& p) const
{
    return Point2LL(std::llrint(static_cast<double>(p.x - aabb_.min_.x) * scale_), std::llrint(static_cast<double>(aabb_.max_.y - p.y) * scale_));
}

Point2D SVG::transformF(const Point2LL& p) const
{
    return Point2D(static_cast<double>(p.x - aabb_.min_.x) * scale_, static_cast<double>(aabb_.max_.y - p.y) * scale_);
}

void SVG::writeComment(const std::string& comment) const
{
    fprintf(out_, "<!-- %s -->\n", comment.c_str());
}

void SVG::write(const Shape& shape, const VisualAttributes& visual_attributes, const bool flush) const
{
    write(static_cast<LinesSet<Polygon>>(shape), visual_attributes, flush, FillRule::EvenOdd);
}

template<class LineType>
void SVG::write(const LinesSet<LineType>& lines, const VisualAttributes& visual_attributes, const bool flush, const FillRule fill_rule) const
{
    if (visual_attributes.line.isDisplayed() || visual_attributes.surface.isDisplayed())
    {
        if (visual_attributes.line.isRainbow())
        {
            // Rainbow can't be displayed with a path, we have to draw the segments separately
            write(lines, { .surface = visual_attributes.surface, .vertices = visual_attributes.vertices }, false);

            VisualAttributes rainbow_line_attributes{ .line = visual_attributes.line };

            for (const LineType& line : lines)
            {
                size_t index = 0;
                for (auto iterator = line.beginSegments(); iterator != line.endSegments(); ++iterator)
                {
                    rainbow_line_attributes.line.color = makeRainbowColor(index, line.segmentsCount());
                    write((*iterator).start, (*iterator).end, rainbow_line_attributes, false);
                    index++;
                }
            }
        }
        else
        {
            bool first_path = true;
            for (const LineType& line : lines)
            {
                if (first_path)
                {
                    fprintf(out_, "<path ");
                    write(visual_attributes.surface, fill_rule);
                    fprintf(
                        out_,
                        R"( stroke="%s" stroke-width="%f" stroke-dasharray="%s" stroke-opacity="%f" stroke-linecap="round" d=")",
                        toString(visual_attributes.line.color).c_str(),
                        visual_attributes.line.width,
                        toString(visual_attributes.line.dash_array).c_str(),
                        visual_attributes.line.alpha);
                    first_path = false;
                }
                writePathPoints(line);
            }

            fprintf(out_, "\" />\n"); // Write the end of the tag.
        }
    }

    for (const LineType& line : lines)
    {
        write(static_cast<PointsSet>(line), visual_attributes.vertices, false);
    }

    handleFlush(flush);
}

template void SVG::write(const LinesSet<Polygon>& lines, const VisualAttributes& visual_attributes, const bool flush, const FillRule fill_rule) const;
template void SVG::write(const LinesSet<OpenPolyline>& lines, const VisualAttributes& visual_attributes, const bool flush, const FillRule fill_rule) const;
template void SVG::write(const LinesSet<ClosedPolyline>& lines, const VisualAttributes& visual_attributes, const bool flush, const FillRule fill_rule) const;

void SVG::write(const OpenPolyline& line, const VisualAttributes& visual_attributes, const bool flush) const
{
    write(LinesSet{ line }, visual_attributes, flush);
}

void SVG::write(const ClosedPolyline& line, const VisualAttributes& visual_attributes, const bool flush) const
{
    write(LinesSet{ line }, visual_attributes, flush);
}

void SVG::write(const MixedLinesSet& lines, const VisualAttributes& visual_attributes, const bool flush) const
{
    for (const PolylinePtr& line : lines)
    {
        if (auto open_polyline = dynamic_pointer_cast<OpenPolyline>(line))
        {
            write(*open_polyline, visual_attributes, false);
        }
        else if (auto closed_polyline = dynamic_pointer_cast<ClosedPolyline>(line))
        {
            write(*closed_polyline, visual_attributes, false);
        }
    }

    handleFlush(flush);
}

void SVG::write(const PointsSet& points, const VerticesAttributes& visual_attributes, const bool flush) const
{
    for (const Point2LL& point : points)
    {
        write(point, visual_attributes, false);
    }

    handleFlush(flush);
}

void SVG::write(const Point2LL& point, const VerticesAttributes& visual_attributes, const bool flush) const
{
    if (visual_attributes.isDisplayed())
    {
        Point2D transformed_point = transformF(point);
        fprintf(
            out_,
            "<circle cx=\"%f\" cy=\"%f\" r=\"%f\" stroke-width=\"0\" fill=\"%s\" />\n",
            static_cast<double>(transformed_point.x()),
            static_cast<double>(transformed_point.y()),
            static_cast<double>(visual_attributes.radius),
            toString(visual_attributes.color).c_str());

        if (visual_attributes.write_coords)
        {
            write(fmt::format("{},{}", point.x, point.y), point, visual_attributes, false);
        }
    }

    handleFlush(flush);
}

void SVG::write(const Point2LL& start, const Point2LL& end, const VisualAttributes& visual_attributes, const bool flush) const
{
    write(OpenPolyline({ start, end }), visual_attributes, flush);
}

void SVG::writeArrow(const Point2LL& a, const Point2LL& b, const ColorObject color, const double stroke_width, const double head_size) const
{
    const Point2D fa = transformF(a);
    const Point2D fb = transformF(b);
    const Point2D ab = fb - fa;
    const Point2D normal = Point2D(ab.y(), -ab.x()).vNormalized().value();
    const Point2D direction = ab.vNormalized().value();

    const Point2D tip = fb + normal * head_size - direction * head_size;
    const Point2D b_base = fb + normal * stroke_width - direction * stroke_width * 2.41f;
    const Point2D a_base = fa + normal * stroke_width;
    fprintf(
        out_,
        "<polygon fill=\"%s\" points=\"%f,%f %f,%f %f,%f %f,%f %f,%f\" />",
        toString(color).c_str(),
        static_cast<double>(fa.x()),
        static_cast<double>(fa.y()),
        static_cast<double>(fb.x()),
        static_cast<double>(fb.y()),
        static_cast<double>(tip.x()),
        static_cast<double>(tip.y()),
        static_cast<double>(b_base.x()),
        static_cast<double>(b_base.y()),
        static_cast<double>(a_base.x()),
        static_cast<double>(a_base.y()));
}

void SVG::write(const std::string& text, const Point2LL& p, const VerticesAttributes& vertices_attributes, const bool flush) const
{
    const Point2D transformed_point = transformF(p);
    fprintf(
        out_,
        "<text x=\"%f\" y=\"%f\" style=\"font-size: %fpx;\" fill=\"%s\">%s</text>\n",
        transformed_point.x(),
        transformed_point.y(),
        vertices_attributes.font_size * scale_,
        toString(vertices_attributes.color).c_str(),
        text.c_str());

    handleFlush(flush);
}

void SVG::write(const SkeletalTrapezoidationGraph& graph, const STVisualAttributes& visual_attributes, const bool flush) const
{
    const size_t start_edges_count = ranges::accumulate(
        graph.edges_,
        0,
        [](int total, const STHalfEdge& edge)
        {
            return total + (edge.prev_ == nullptr ? 1 : 0);
        });

    std::set<const STHalfEdge*> drawn_edges;
    std::set<const STHalfEdgeNode*> drawn_nodes;

    for (const auto& [index, edge] : graph.edges_ | ranges::views::enumerate)
    {
        if (edge.prev_ != nullptr)
        {
            continue;
        }

        STVisualAttributes loop_visual_attributes = visual_attributes;
        if (loop_visual_attributes.line.isRainbow())
        {
            loop_visual_attributes.line.color = makeRainbowColor(index, start_edges_count);
        }

        const STHalfEdge* current_edge = &edge;
        while (current_edge != nullptr)
        {
            if (! drawn_edges.contains(current_edge))
            {
                write(*current_edge, loop_visual_attributes, false, drawn_nodes);

                STVisualAttributes twin_visual_attributes = loop_visual_attributes;
                twin_visual_attributes.line = LineAttributes::hidden();
                if (current_edge->twin_)
                {
                    write(*current_edge->twin_, twin_visual_attributes, false, drawn_nodes);
                }

                if (! visual_attributes.edges_arrows)
                {
                    drawn_edges.emplace(current_edge);
                    drawn_edges.emplace(current_edge->twin_);
                }

                if (visual_attributes.beads_count.isDisplayed())
                {
                    drawn_nodes.emplace(current_edge->from_);
                    drawn_nodes.emplace(current_edge->to_);
                }
            }

            current_edge = current_edge->next_;
        }
    }

    handleFlush(flush);
}

void SVG::write(const STHalfEdge& edge, const STVisualAttributes& visual_attributes, const bool flush, const std::set<const STHalfEdgeNode*>& drawn_nodes) const
{
    if (visual_attributes.beads_count.isDisplayed())
    {
        if (! drawn_nodes.contains(edge.from_))
        {
            write(std::to_string(edge.from_->data_.bead_count_), edge.from_->p_, visual_attributes.beads_count, false);
        }
        if (! drawn_nodes.contains(edge.to_))
        {
            write(std::to_string(edge.to_->data_.bead_count_), edge.to_->p_, visual_attributes.beads_count, false);
        }
    }

    if (visual_attributes.junctions.isDisplayed() && edge.data_.hasExtrusionJunctions())
    {
        std::shared_ptr<LineJunctions> junctions = edge.data_.getExtrusionJunctions();
        for (const ExtrusionJunction& junction : *junctions)
        {
            write(junction.p_, visual_attributes.junctions);
        }
    }

    if (! visual_attributes.edges_arrows)
    {
        write(edge.from_->p_, edge.to_->p_, visual_attributes, flush);
        return;
    }

    const std::optional<Point2D> direction = types::geometry::conversions::toPoint2D(Point2LL(edge.to_->p_ - edge.from_->p_)).vNormalized();
    if (! direction.has_value())
    {
        spdlog::warn("Invalid half edge, skipping");
        return;
    }

    const Point2D radial = direction->rotated90CCW();
    const Point2LL delta_radial = types::geometry::conversions::toPoint2LL(radial * (visual_attributes.line.width * 0.65 / scale_));
    const Point2LL size_reduction_axial = types::geometry::conversions::toPoint2LL(direction.value() * (visual_attributes.line.width * 4.0 / scale_));

    OpenPolyline edge_half_arrow;
    edge_half_arrow.push_back(edge.from_->p_ + size_reduction_axial + delta_radial);
    edge_half_arrow.push_back(edge.to_->p_ - size_reduction_axial + delta_radial);

    const Point2LL tip_delta = types::geometry::conversions::toPoint2LL(-(direction.value() - radial) * (visual_attributes.line.width * 1.5 / scale_));
    edge_half_arrow.push_back(edge_half_arrow.back() + tip_delta);

    write(edge_half_arrow, visual_attributes, flush);
}

void SVG::write(const std::vector<VariableWidthLines>& paths, const SurfaceAttributes& visual_attributes, const bool flush) const
{
    for (const VariableWidthLines& lines : paths)
    {
        write(lines, visual_attributes, false);
    }

    handleFlush(flush);
}

void SVG::write(const VariableWidthLines& lines, const SurfaceAttributes& visual_attributes, const bool flush) const
{
    for (const ExtrusionLine& line : lines)
    {
        write(line, visual_attributes, false);
    }

    handleFlush(flush);
}

void SVG::write(const ExtrusionLine& line, const SurfaceAttributes& visual_attributes, const bool flush) const
{
    constexpr double minimum_line_width = 10; // Always have some width, otherwise some lines become completely invisible.
    if (line.junctions_.empty()) // Only draw lines that have at least 2 junctions, otherwise they are degenerate.
    {
        return;
    }
    ExtrusionJunction start_vertex = line.junctions_[0];
    for (size_t index = 1; index < line.junctions_.size(); ++index)
    {
        ExtrusionJunction end_vertex = line.junctions_[index];

        // Compute the corners of the trapezoid for this variable-width line segment.
        const Point2LL direction_vector = end_vertex.p_ - start_vertex.p_;
        const Point2LL direction_left = types::geometry::turn90CCW(direction_vector);
        const Point2LL direction_right = -direction_left; // Opposite of left.
        const Point2D start_left
            = transformF(start_vertex.p_ + types::geometry::normal(direction_left, std::llrint(std::max(minimum_line_width, static_cast<double>(start_vertex.w_) / 2.0))));
        const Point2D start_right
            = transformF(start_vertex.p_ + types::geometry::normal(direction_right, std::llrint(std::max(minimum_line_width, static_cast<double>(start_vertex.w_) / 2.0))));
        const Point2D end_left
            = transformF(end_vertex.p_ + types::geometry::normal(direction_left, std::llrint(std::max(minimum_line_width, static_cast<double>(end_vertex.w_) / 2.0))));
        const Point2D end_right
            = transformF(end_vertex.p_ + types::geometry::normal(direction_right, std::llrint(std::max(minimum_line_width, static_cast<double>(end_vertex.w_) / 2.0))));

        fprintf(out_, "<polygon ");
        write(visual_attributes);
        fprintf(
            out_,
            " points=\"%f,%f %f,%f %f,%f %f,%f\" />\n",
            static_cast<double>(start_left.x()),
            static_cast<double>(start_left.y()),
            static_cast<double>(start_right.x()),
            static_cast<double>(start_right.y()),
            static_cast<double>(end_right.x()),
            static_cast<double>(end_right.y()),
            static_cast<double>(end_left.x()),
            static_cast<double>(end_left.y()));

        start_vertex = end_vertex; // For the next line segment.
    }

    handleFlush(flush);
}

void SVG::write(const SurfaceAttributes& visual_attributes, const FillRule fill_rule) const
{
    fprintf(out_, R"(fill="%s" fill-opacity="%f" fill-rule="%s")", toString(visual_attributes.color).c_str(), visual_attributes.alpha, toString(fill_rule).c_str());
}

void SVG::write(const LineAttributes& visual_attributes) const
{
    fprintf(
        out_,
        R"(stroke="%s" stroke-width="%f" stroke-dasharray="%s" stroke-opacity="%f" stroke-linecap="round")",
        toString(visual_attributes.color).c_str(),
        visual_attributes.width,
        toString(visual_attributes.dash_array).c_str(),
        visual_attributes.alpha);
}

void SVG::writeCoordinateGrid(const coord_t grid_size, const VisualAttributes& visual_attributes, const bool flush) const
{
    constexpr double dist_from_edge = 0.05; // As fraction of image width or height.
    const coord_t min_x = aabb_.min_.x - (aabb_.min_.x % grid_size);
    const coord_t min_y = aabb_.min_.y - (aabb_.min_.y % grid_size);

    for (coord_t x = min_x; x < aabb_.max_.x; x += grid_size)
    {
        write(Point2LL(x, aabb_.min_.y), Point2LL(x, aabb_.max_.y), visual_attributes);
        std::stringstream ss;
        ss << intToMm(x);
        write(
            ss.str(),
            Point2LL(static_cast<long long>(x), std::llrint(static_cast<double>(aabb_.min_.y) + static_cast<double>(aabb_.max_.y - aabb_.min_.y) * dist_from_edge)),
            visual_attributes.vertices,
            false);
    }
    for (coord_t y = min_y; y < aabb_.max_.y; y += grid_size)
    {
        write(Point2LL(aabb_.min_.x, y), Point2LL(aabb_.max_.y, y), visual_attributes);
        std::stringstream ss;
        ss << intToMm(y);
        write(
            ss.str(),
            Point2LL(std::llrint(static_cast<double>(aabb_.min_.x) + static_cast<double>(aabb_.max_.x - aabb_.min_.x) * dist_from_edge), static_cast<long long>(y)),
            visual_attributes.vertices,
            false);
    }

    handleFlush(flush);
}

template<>
void SVG::write(const boost::polygon::voronoi_edge<voronoi_utils::voronoi_data_t>& edge, const DiagramVisualAttributes& visual_attributes, const bool flush) const
{
    if (edge.is_infinite())
    {
        return;
    }

    const auto& v0 = edge.vertex0();
    const auto& v1 = edge.vertex1();

    if (v0 == nullptr || v1 == nullptr)
    {
        return;
    }

    const Point2LL p0 = voronoi_utils::p(v0);
    const Point2LL p1 = voronoi_utils::p(v1);

    STHalfEdge half_edge = { SkeletalTrapezoidationEdge() };
    STHalfEdgeNode from(SkeletalTrapezoidationJoint(), p0);
    STHalfEdgeNode to(SkeletalTrapezoidationJoint(), p1);
    half_edge.from_ = &from;
    half_edge.to_ = &to;

    write(half_edge, visual_attributes, flush);
}

template<>
void SVG::write(const boost::polygon::voronoi_cell<voronoi_utils::voronoi_data_t>& cell, const DiagramVisualAttributes& visual_attributes, const bool flush) const
{
    const voronoi_utils::vd_t::edge_type* start_edge = cell.incident_edge();
    if (! start_edge)
    {
        return;
    }

    Polygon cell_polygon;

    const voronoi_utils::vd_t::edge_type* current_edge = start_edge;
    do
    {
        if (current_edge->is_finite())
        {
            if (visual_attributes.line.isDisplayed() || visual_attributes.vertices.isDisplayed())
            {
                write(*current_edge, visual_attributes, false);
            }

            if (visual_attributes.surface.isDisplayed())
            {
                const auto& v1 = current_edge->vertex1();
                if (v1 != nullptr)
                {
                    cell_polygon.push_back(voronoi_utils::p(v1));
                }
            }
        }
        current_edge = current_edge->next();
    } while (current_edge && current_edge != start_edge);

    if (cell_polygon.isValid())
    {
        VisualAttributes cell_surface_attributes;
        cell_surface_attributes.surface = visual_attributes.surface;
        write(cell_polygon, cell_surface_attributes, false);
    }

    handleFlush(flush);
}

template<>
void SVG::write(const voronoi_utils::vd_t& voronoi_diagram, const DiagramVisualAttributes& visual_attributes, const bool flush) const
{
    for (const auto& [index, cell] : voronoi_diagram.cells() | ranges::views::enumerate)
    {
        DiagramVisualAttributes cell_visual_attributes = visual_attributes;
        if (cell_visual_attributes.line.isRainbow())
        {
            cell_visual_attributes.line.color = makeRainbowColor(index, voronoi_diagram.cells().size());
        }

        write(cell, cell_visual_attributes, false);
    }

    handleFlush(flush);
}

void SVG::writePathPoints(const Polyline& line) const
{
    bool first_segment = true;
    const bool has_closing_segment = line.hasClosingSegment();
    const auto before_last_iterator = std::next(line.endSegments(), -1);
    for (auto iterator = line.beginSegments(); iterator != line.endSegments(); ++iterator)
    {
        if (first_segment)
        {
            const Point2D transformed_start = transformF((*iterator).start);
            fprintf(out_, "M%f %f ", transformed_start.x(), transformed_start.y());
            first_segment = false;
        }

        if (! has_closing_segment || iterator != before_last_iterator)
        {
            const Point2D transformed_end = transformF((*iterator).end);
            fprintf(out_, "L%f,%f ", static_cast<double>(transformed_end.x()), static_cast<double>(transformed_end.y()));
        }
    }

    if (has_closing_segment)
    {
        fprintf(out_, "Z ");
    }
}

SVG::RgbColor SVG::makeRainbowColor(const size_t index, const size_t elementsCount)
{
    RgbColor color;
    color.r = index * 255 / elementsCount;
    color.g = (index * 255 * 11 / elementsCount) % (255 * 2);
    if (color.g > 255)
    {
        color.g = 255 * 2 - color.g;
    }
    color.b = (index * 255 * 5 / elementsCount) % (255 * 2);
    if (color.b > 255)
    {
        color.b = 255 * 2 - color.b;
    }

    return color;
}

} // namespace curaengine::types
