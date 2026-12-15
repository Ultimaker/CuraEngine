// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "types/geometry/ClosedLinesSet.h"

#include "types/geometry/MixedLinesSet.h"
#include "types/geometry/OpenPolyline.h"
#include "types/geometry/Shape.h"

namespace curaengine::types::geometry
{

MixedLinesSet ClosedLinesSet::intersection(const Shape& shape) const
{
    if (empty() || shape.empty())
    {
        return {};
    }

    // Open paths can only be subjects with Clipper2
    Clipper2Lib::Paths64 closed_paths;
    Clipper2Lib::Paths64 open_paths;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    shape.addPaths(clipper, Clipper2Lib::PathType::Clip);
    clipper.Execute(Clipper2Lib::ClipType::Intersection, Clipper2Lib::FillRule::EvenOdd, closed_paths, open_paths);

    return MixedLinesSet(std::move(open_paths), std::move(closed_paths));
}

[[nodiscard]] MixedLinesSet ClosedLinesSet::difference(const Shape& shape) const
{
    if (empty())
    {
        return {};
    }
    if (shape.empty())
    {
        return MixedLinesSet(*this);
    }

    Clipper2Lib::Paths64 closed_paths;
    Clipper2Lib::Paths64 open_paths;
    Clipper clipper;
    addPaths(clipper, Clipper2Lib::PathType::Subject);
    shape.addPaths(clipper, Clipper2Lib::PathType::Clip);
    clipper.Execute(Clipper2Lib::ClipType::Difference, Clipper2Lib::FillRule::EvenOdd, closed_paths, open_paths);

    return MixedLinesSet(std::move(open_paths), std::move(closed_paths));
}

} // namespace curaengine::types::geometry
