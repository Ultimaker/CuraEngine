// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <cassert>
#include <functional>
#include <utility>

#include "types/geometry/Point2LL.h"

namespace curaengine::types::geometry
{

/*!
 * Helper class to calculate coordinates on a square grid, and providing some
 * utility functions to process grids.
 *
 * Doesn't contain any data, except cell size. The purpose is only to
 * automatically generate coordinates on a grid, and automatically feed them to
 * functions.
 * The grid is theoretically infinite (bar integer limits).
 */
class SquareGrid
{
public:
    /*! \brief Constructs a grid with the specified cell size.
     * \param[in] cell_size The size to use for a cell (square) in the grid.
     */
    SquareGrid(const coord_t cell_size);

    /*!
     * Get the cell size this grid was created for.
     */
    coord_t getCellSize() const;

    using GridPoint = types::geometry::Point2LL;
    using grid_coord_t = coord_t;

    /*! \brief Process cells along a line indicated by \p line using a templated callable without std::function overhead. */
    template<typename Func>
    bool processLineCellsTemplate(const std::pair<types::geometry::Point2LL, types::geometry::Point2LL>& line, Func&& process_cell_func) const
    {
        auto to_grid_coord = [this](const coord_t coord) -> grid_coord_t
        {
            return coord / cell_size_;
        };
        auto to_lower_coord = [this](const grid_coord_t grid_coord) -> coord_t
        {
            return grid_coord * cell_size_;
        };
        auto nonzero_sign = [](const grid_coord_t z) -> grid_coord_t
        {
            return (z >= 0) - (z < 0);
        };

        types::geometry::Point2LL start = line.first;
        types::geometry::Point2LL end = line.second;
        if (end.X < start.X)
        { // make sure X increases between start and end
            std::swap(start, end);
        }

        const GridPoint start_cell(to_grid_coord(start.X), to_grid_coord(start.Y));
        const GridPoint end_cell(to_grid_coord(end.X), to_grid_coord(end.Y));
        const coord_t y_diff = end.Y - start.Y;
        const grid_coord_t y_dir = nonzero_sign(y_diff);

        /* This line drawing algorithm iterates over the range of Y coordinates, and
        for each Y coordinate computes the range of X coordinates crossed in one
        unit of Y. These ranges are rounded to be inclusive, so effectively this
        creates a "fat" line, marking more cells than a strict one-cell-wide path.*/
        grid_coord_t x_cell_start = start_cell.X;
        for (grid_coord_t cell_y = start_cell.Y; cell_y * y_dir <= end_cell.Y * y_dir; cell_y += y_dir)
        { // for all Y from start to end
            // nearest y coordinate of the cells in the next row
            const coord_t nearest_next_y = to_lower_coord(cell_y + ((nonzero_sign(cell_y) == y_dir || cell_y == 0) ? y_dir : coord_t(0)));
            grid_coord_t x_cell_end; // the X coord of the last cell to include from this row
            if (y_diff == 0)
            {
                x_cell_end = end_cell.X;
            }
            else
            {
                const coord_t area = (end.X - start.X) * (nearest_next_y - start.Y);
                // corresponding_x: the x coordinate corresponding to nearest_next_y
                coord_t corresponding_x = start.X + area / y_diff;
                x_cell_end = to_grid_coord(corresponding_x + ((corresponding_x < 0) && ((area % y_diff) != 0)));
                if (x_cell_end < start_cell.X)
                { // process at least one cell!
                    x_cell_end = x_cell_start;
                }
            }

            for (grid_coord_t cell_x = x_cell_start; cell_x <= x_cell_end; ++cell_x)
            {
                GridPoint grid_loc(cell_x, cell_y);
                if (! process_cell_func(grid_loc))
                {
                    return false;
                }
                if (grid_loc == end_cell)
                {
                    return true;
                }
            }
            // TODO: this causes at least a one cell overlap for each row, which
            // includes extra cells when crossing precisely on the corners
            // where positive slope where x > 0 and negative slope where x < 0
            x_cell_start = x_cell_end;
        }
        assert(false && "We should have returned already before here!");
        return false;
    }

    /*! \brief Process cells within \p radius of \p query_pt using a templated callable without std::function overhead. */
    template<typename Func>
    bool processNearbyTemplate(const types::geometry::Point2LL& query_pt, coord_t radius, Func&& process_func) const
    {
        const types::geometry::Point2LL min_loc(query_pt.X - radius, query_pt.Y - radius);
        const types::geometry::Point2LL max_loc(query_pt.X + radius, query_pt.Y + radius);

        const GridPoint min_grid(min_loc.X / cell_size_, min_loc.Y / cell_size_);
        const GridPoint max_grid(max_loc.X / cell_size_, max_loc.Y / cell_size_);

        for (coord_t grid_y = min_grid.Y; grid_y <= max_grid.Y; ++grid_y)
        {
            for (coord_t grid_x = min_grid.X; grid_x <= max_grid.X; ++grid_x)
            {
                GridPoint grid_pt(grid_x, grid_y);
                if (! process_func(grid_pt))
                {
                    return false;
                }
            }
        }
        return true;
    }

    /*! \brief Process cells along a line indicated by \p line.
     *
     * \param line The line along which to process cells.
     * \param process_func Processes each cell. ``process_func(elem)`` is called
     * for each cell. Processing stops if function returns false.
     * \return Whether we need to continue processing after this function.
     */
    bool processLineCells(const std::pair<types::geometry::Point2LL, types::geometry::Point2LL> line, const std::function<bool(GridPoint)>& process_cell_func);

    /*! \brief Process cells along a line indicated by \p line.
     *
     * \param line The line along which to process cells
     * \param process_func Processes each cell. ``process_func(elem)`` is called
     * for each cell. Processing stops if function returns false.
     * \return Whether we need to continue processing after this function.
     */
    bool processLineCells(const std::pair<types::geometry::Point2LL, types::geometry::Point2LL> line, const std::function<bool(GridPoint)>& process_cell_func) const;

    /*!
     * Process all cells in an axis-aligned right triangle.
     *
     * The triangle processed by this function is defined by a diagonal line and
     * an additional vertex on the left-hand side of it (or right-hand side if
     * \p to_the_right is set to ``true``).
     *
     *  to
     *  |^           The "extra" vertex is always placed in the position
     *  | \          (to.x, from.y), which is to the left of the vector going
     *  |  \         from ``from`` to ``to``.
     *  |   \        It is pictured as ``x`` in this drawing.
     *  x----from
     *
     * The matched cells are inclusive, meaning that an edge case (a cell with
     * coordinates exactly on an edge of the triangle will be processed too.
     * The given \p process_cell_func is called repeatedly for each grid cell,
     * and given the new cell coordinate every time.
     * \param from A vertex (real coordinates) forming one corner of the
     * triangle.
     * \param to A vertex (real coordinates) forming another corner of the
     * triangle.
     * \param to_the_right Whether we need to fill in the triangle on the left
     * side of the given vector (``false``) or the right side (``true``).
     * \param process_cell_func A function that takes a grid coordinate as input
     * and does something at that coordinate. Note that the grid coordinate is
     * a cell index, not the same coordinate system as the input points. The
     * function returns ``true`` if we need to continue processing, or ``false``
     * if we need to stop. This return value can be used, for instance, if we're
     * looking through a region to find a candidate cell and want to stop when a
     * good candidate has been found.
     * \return Whether we need to continue processing after this function.
     */
    bool processAxisAlignedTriangle(const types::geometry::Point2LL from, const types::geometry::Point2LL to, const std::function<bool(GridPoint)>& process_cell_func) const;
    bool processAxisAlignedTriangle(
        const types::geometry::Point2LL from,
        const types::geometry::Point2LL to,
        bool to_the_right,
        const std::function<bool(GridPoint)>& process_cell_func) const;

    /*! \brief Process cells that might contain sought after points.
     *
     * Processes cells that might be within a square with twice \p radius as
     * width, centered around \p query_pt.
     * May process elements that are up to radius + cell_size from query_pt.
     * \param query_pt The point to search around.
     * \param radius The search radius.
     * \param process_func Processes each cell. ``process_func(loc)`` is called
     * for each cell coord within range. Processing stops if function returns
     * ``false``.
     * \return Whether we need to continue processing after this function.
     */
    bool processNearby(const types::geometry::Point2LL& query_pt, coord_t radius, const std::function<bool(const GridPoint&)>& process_func) const;

    /*! \brief Compute the grid coordinates of a point.
     * \param point The actual location.
     * \return The grid coordinates that correspond to \p point.
     */
    GridPoint toGridPoint(const types::geometry::Point2LL& point) const;

    /*! \brief Compute the grid coordinate of a real space coordinate.
     * \param coord The actual location.
     * \return The grid coordinate that corresponds to \p coord.
     */
    grid_coord_t toGridCoord(const coord_t& coord) const;

    /*! \brief Compute the lowest point in a grid cell.
     * The lowest point is the point in the grid cell closest to the origin.
     *
     * \param location The grid location.
     * \return The print space coordinates that correspond to \p location.
     */
    types::geometry::Point2LL toLowerCorner(const GridPoint& location) const;

    /*! \brief Compute the lowest coord in a grid cell.
     * The lowest point is the point in the grid cell closest to the origin.
     *
     * \param grid_coord The grid coordinate.
     * \return The print space coordinate that corresponds to \p grid_coord.
     */
    coord_t toLowerCoord(const grid_coord_t& grid_coord) const;

protected:
    /*! \brief The cell (square) size. */
    coord_t cell_size_;

    /*!
     * Compute the sign of a number.
     *
     * The number 0 will result in a positive sign (1).
     * \param z The number to find the sign of.
     * \return 1 if the number is positive or 0, or -1 if the number is
     * negative.
     */
    grid_coord_t nonzeroSign(const grid_coord_t z) const;
};

} // namespace curaengine::types::geometry
