// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#pragma once

#include <memory>

#include "types/Coord_t.h"

namespace curaengine::types::geometry
{

class ClosedPolyline;
class ClosedLinesSet;
class OpenLinesSet;
class OpenPolyline;
class Polygon;
class Polyline;
class Shape;

using PolylinePtr = std::shared_ptr<Polyline>;
using OpenPolylinePtr = std::shared_ptr<OpenPolyline>;

template<class LineType>
class LinesSet;

/*!
 * \brief Convenience definition for a container that can hold any type of polyline.
 * \sa https://github.com/Ultimaker/CuraEngine/wiki/Geometric-Base-Types#mixedlinesset
 */
class MixedLinesSet : public std::vector<PolylinePtr>
{
public:
    MixedLinesSet() = default;

    MixedLinesSet(const ClosedLinesSet& lines);

    MixedLinesSet(Clipper2Lib::Paths64&& polylines, Clipper2Lib::Paths64&& polygons);

    /*!
     * \brief Computes the offset of all the polylines contained in the set. The polylines may
     *        be of different types, and polylines are polygons are treated differently.
     * \param distance The distance to increase the polylines from, or decrase if negative
     * \param join_type The type of tip joint to be used (for open polylines only)
     * \return A shape containing the offsetted polylines. This may contain many unjoined polygons,
     *         but no overlapping ones.
     */
    [[nodiscard]] Shape offset(types::coord_t distance, Clipper2Lib::JoinType join_type = Clipper2Lib::JoinType::Miter, double miter_limit = 1.2) const;

    MixedLinesSet intersection(const Shape& shape) const;

    MixedLinesSet difference(const Shape& shape) const;

    /*! @brief Adds a copy of the given polyline to the set */
    void push_back(const OpenPolyline& line);

    /*! @brief Adds a copy of the given polyline to the set */
    void push_back(const ClosedPolyline& line);

    /*! @brief Adds a copy of the given polyline to the set */
    void push_back(const Polygon& line);

    /*! @brief Adds a copy of the given polyline to the set */
    void push_back(OpenPolyline&& line);

    /*! @brief Adds a copy of the given polyline to the set */
    void push_back(ClosedPolyline&& line);

    /*! @brief Adds the given shared pointer to the set. The pointer reference count will be incremeted but no data is actually copied. */
    void push_back(const OpenPolylinePtr& line);

    /*! @brief Adds the given shared pointer to the set. The pointer reference count will be incremeted but no data is actually copied. */
    void push_back(const PolylinePtr& line);

    /*! @brief Adds a copy of all the polygons contained in the set */
    void push_back(const LinesSet<Polygon>& lines_set);

    void push_back(LinesSet<Polygon>&& lines_set);

    /*! @brief Adds a copy of all the polylines contained in the set */
    void push_back(const OpenLinesSet& lines_set);

    /*! @brief Adds a copy of all the polylines contained in the set */
    void push_back(OpenLinesSet&& lines_set);

    /*! @brief Adds a copy of all the polylines contained in the set */
    void push_back(const ClosedLinesSet& lines_set);

    /*! @brief Adds a copy of all the polylines contained in the set */
    void push_back(ClosedLinesSet&& lines_set);

    void push_back(const MixedLinesSet& lines_set);

    void push_back(MixedLinesSet&& lines_set);

    /*! \brief Computes the total length of all the polylines in the set */
    [[nodiscard]] types::coord_t length() const;
};

} // namespace curaengine::types::geometry
