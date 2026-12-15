// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "types/geometry/ClosedPolyline.h"

#include <range/v3/algorithm/all_of.hpp>
#include <range/v3/algorithm/rotate.hpp>

#include "types/geometry/OpenPolyline.h"

namespace curaengine::types::geometry
{

size_t ClosedPolyline::segmentsCount() const
{
    if (explicitly_closed_)
    {
        return size() >= 3 ? size() - 1 : 0;
    }
    return size() >= 2 ? size() : 0;
}

bool ClosedPolyline::isValid() const
{
    return size() >= (explicitly_closed_ ? 4 : 3);
}

void ClosedPolyline::addPath(Clipper& clipper, Clipper2Lib::PathType poly_typ) const
{
    if (! isExplicitlyClosed())
    {
        // Non-surface closed polylines are to be given explicitly closed to clipper, so make it closed
        Clipper2Lib::Path64 closed_path = getPoints();
        closed_path.push_back(getPoints().front());
        clipper.AddPath(closed_path, poly_typ, true);
    }
    else
    {
        clipper.AddPath(getPoints(), poly_typ, true);
    }
}

bool ClosedPolyline::inside(const Point2LL& p, bool border_result) const
{
    const Clipper2Lib::PointInPolygonResult res = Clipper2Lib::PointInPolygon(p, getPoints());
    if (res == Clipper2Lib::PointInPolygonResult::IsOn)
    {
        return border_result;
    }
    return res == Clipper2Lib::PointInPolygonResult::IsInside;
}

bool ClosedPolyline::inside(const Clipper2Lib::Path64& polygon) const
{
    return ranges::all_of(
        *this,
        [&polygon](const auto& point)
        {
            return Clipper2Lib::PointInPolygon(point, polygon) != Clipper2Lib::PointInPolygonResult::IsOutside;
        });
}

OpenPolyline ClosedPolyline::toPseudoOpenPolyline() const
{
    OpenPolyline open_polyline(getPoints());
    if (hasClosingSegment())
    {
        open_polyline.push_back(open_polyline.getPoints().front());
    }
    return open_polyline;
}

void ClosedPolyline::shiftVerticesToStartPoint(const size_t start_index)
{
    if (! isValid() || start_index == 0 || start_index >= size())
    {
        return;
    }

    if (explicitly_closed_)
    {
        getPoints().erase(getPoints().end() - 1);
    }

    ranges::rotate(getPoints(), getPoints().begin() + start_index);

    if (explicitly_closed_)
    {
        insert(end(), getPoints().front());
    }
}

} // namespace curaengine::types::geometry
