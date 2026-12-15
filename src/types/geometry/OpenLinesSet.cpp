// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "types/geometry/OpenLinesSet.h"

#include "types/geometry/Shape.h"

namespace curaengine::types::geometry
{

OpenLinesSet::OpenLinesSet(Clipper2Lib::Paths64&& paths)
{
    reserve(paths.size());
    for (Clipper2Lib::Path64& path : paths)
    {
        emplace_back(std::move(path));
    }
}

void OpenLinesSet::addSegment(const Point2LL& from, const Point2LL& to)
{
    emplace_back(std::initializer_list<Point2LL>{ from, to });
}

void OpenLinesSet::split(const size_t line_index, const size_t point_index)
{
    if (line_index >= size())
    {
        return;
    }

    OpenPolyline& line = at(line_index);
    if (! line.isValid() || point_index == 0 || point_index >= line.size() - 1) // Can't split at start or end
    {
        return;
    }

    OpenPolyline tail(Clipper2Lib::Path64(std::make_move_iterator(line.begin() + point_index), std::make_move_iterator(line.end())));
    line.resize(point_index + 1);
    line[point_index] = tail.front(); // The move may have left the point in an indeterminate state, so we need to assign it back
    insert(begin() + line_index + 1, std::move(tail));
}

[[nodiscard]] OpenLinesSet OpenLinesSet::difference(const Shape& other) const
{
    if (empty())
    {
        return {};
    }
    if (other.empty())
    {
        return *this;
    }

    Clipper2Lib::Paths64 closed_paths;
    Clipper2Lib::Paths64 result_paths;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    other.addPaths(clipper, Clipper2Lib::PathType::Clip);
    clipper.Execute(Clipper2Lib::ClipType::Difference, Clipper2Lib::FillRule::EvenOdd, closed_paths, result_paths);

    return OpenLinesSet(std::move(result_paths));
}

} // namespace curaengine::types::geometry
