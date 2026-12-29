// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <limits>
#include <memory>
#include <utility>
#include <vector>

#include "types/LayerIndex.h"
#include "types/geometry/AABB.h"
#include "types/geometry/PartsView.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/SingleShape.h"
#include "utils/polygon_utils.h"

namespace curaengine
{
class ExtruderTrain;
class SliceDataStorage;
} // namespace curaengine

namespace curaengine::routing
{

class CombPath;
class CombPaths;


/*!
 * \brief Class for generating a full combing actions from a travel move from a start
 * point to an end point.
 *
 * A single Comb object is used for each layer.
 *
 * Comb::calc is the main function of this class.
 *
 * Typical output: A combing path to the boundary of the polygon + a move
 * through air avoiding other parts in the layer + a combing path from the
 * boundary of the ending polygon to the end point. Each of these three is a
 * CombPath; the first and last are within Comb::boundary_inside while the
 * middle is outside of Comb::boundary_outside. Between these there is a little
 * gap where the nozzle crosses the boundary of an object approximately
 * perpendicular to its boundary.
 *
 * As an optimization, the combing paths inside are calculated on specifically
 * those SingleShapes within which to comb, while the boundary_outside isn't
 * split into outside parts, because generally there is only one outside part;
 * encapsulated holes occur less often.
 */
class Comb
{
    friend class LinePolygonsCrossings;

private:
    struct PartsCache
    {
        struct AssembledPart
        {
            types::geometry::SingleShape shape;
            std::vector<types::geometry::AABB> poly_aabbs;
            bool initialized = false;
        };

        std::vector<std::pair<size_t, size_t>> poly_to_part; //!< Maps polygon index in boundary to { part_idx, boundary_poly_idx }
        std::vector<types::geometry::AABB> boundary_aabbs; //!< Per-polygon bounding boxes for the full boundary Shape
        std::vector<AssembledPart> assembled_parts; //!< Lazily assembled SingleShape and per-polygon AABBs per part

        void initialize(const types::geometry::Shape& boundary, const types::geometry::PartsView& parts_view);
        size_t getPartContaining(size_t poly_idx, size_t* boundary_poly_idx = nullptr) const;
        const AssembledPart& getAssembledPart(size_t part_idx, const types::geometry::PartsView& parts_view);
    };

    /*!
     * A crossing from the inside boundary to the outside boundary.
     *
     * 'dest' is either the startPoint or the endpoint of a whole combing move.
     */
    class Crossing
    {
    public:
        bool dest_is_inside_; //!< Whether the startPoint or endPoint is inside the inside boundary
        types::geometry::Point2LL
            in_or_mid_; //!< The point on the inside boundary, or in between the inside and outside boundary if the start/end point isn't inside the inside boudary
        types::geometry::Point2LL out_; //!< The point on the outside boundary
        const PartsCache::AssembledPart* dest_part_
            = nullptr; //!< Cached assembled inside-boundary SingleShape in which the dest_point lies. (only initialized when Crossing::dest_is_inside holds)
        std::optional<const types::geometry::Polygon*>
            dest_crossing_poly_; //!< The polygon of the part in which dest_point lies, which will be crossed (often will be the outside polygon)
        const types::geometry::Shape& boundary_inside_; //!< The inside boundary as in \ref Comb::boundary_inside
        const types::geometry::LocToLineGrid& inside_loc_to_line_; //!< The loc to line grid \ref Comb::inside_loc_to_line

        /*!
         * Simple constructor
         *
         * \param dest_point Either the eventual startPoint or the eventual endPoint of this combing move.
         * \param dest_is_inside Whether the startPoint or endPoint is inside the inside boundary.
         * \param dest_part_idx The index into Comb:partsView_inside of the part in which the \p dest_point is.
         * \param dest_part_boundary_crossing_poly_idx The index in \p boundary_inside of the polygon of the part in which dest_point lies, which will be crossed (often will be the
         * outside polygon). \param boundary_inside The boundary within which to comb.
         */
        Crossing(
            const types::geometry::Point2LL& dest_point,
            const bool dest_is_inside,
            const unsigned int dest_part_idx,
            const unsigned int dest_part_boundary_crossing_poly_idx,
            const types::geometry::Shape& boundary_inside,
            const types::geometry::LocToLineGrid& inside_loc_to_line);

        /*!
         * Find the not-outside location (Combing::in_or_mid) of the crossing between to the outside boundary
         *
         * \param partsView_inside Structured indices onto Comb::boundary_inside which shows which polygons belong to which part.
         * \param parts_cache Cached part lookup and lazily assembled parts for \p partsView_inside.
         * \param close_to[in] Try to get a crossing close to this point
         */
        void findCrossingInOrMid(const types::geometry::PartsView& partsView_inside, PartsCache& parts_cache, const types::geometry::Point2LL close_to);

        /*!
         * Find the outside location (Combing::out)
         *
         * \param outside The outside boundary polygons.
         * \param close_to A point to get closer to when there are multiple
         * candidates on the outside boundary which are almost equally close to
         * the `Crossing::in_or_mid`.
         * \param fail_on_unavoidable_obstacles When moving over other parts is
         * unavoidable, stop calculation early and return false.
         * \param comber[in] The combing calculator which has references to the
         * offsets and boundaries to use in combing.
         */
        bool findOutside(
            const ExtruderTrain& train,
            const types::geometry::Shape& outside,
            const types::geometry::Point2LL close_to,
            const bool fail_on_unavoidable_obstacles,
            Comb& comber);

    private:
        const types::geometry::Point2LL dest_point_; //!< Either the eventual startPoint or the eventual endPoint of this combing move
        unsigned int dest_part_idx_; //!< The index into Comb:partsView_inside of the part in which the \p dest_point is.

        /*!
         * Find the best crossing from some inside polygon to the outside boundary.
         *
         * The detour from \p estimated_start to \p estimated_end is minimized.
         *
         * \param outside The outside boundary polygons
         * \param from From which inside boundary the crossing to the outside starts or ends
         * \param estimated_start The one point to which to stay close when evaluating crossings which cross about the same distance
         * \param estimated_end The other point to which to stay close when evaluating crossings which cross about the same distance
         * \param comber[in] The combing calculator which has references to the offsets and boundaries to use in combing.
         * \return A pair of which the first is the crossing point on the inside boundary and the second the crossing point on the outside boundary
         */
        std::shared_ptr<std::pair<types::geometry::ClosestPointPolygon, types::geometry::ClosestPointPolygon>> findBestCrossing(
            const ExtruderTrain& train,
            const types::geometry::Shape& outside,
            const types::geometry::Polygon& from,
            const types::geometry::Point2LL estimated_start,
            const types::geometry::Point2LL estimated_end,
            Comb& comber);
    };


    const SliceDataStorage& storage_; //!< The storage from which to compute the outside boundary, when needed.
    const types::LayerIndex layer_nr_; //!< The layer number for the layer for which to compute the outside boundary, when needed.

    const types::coord_t travel_avoid_distance_; //!<
    const types::coord_t offset_from_outlines_; //!< Offset from the boundary of a part to the comb path. (nozzle width / 2)
    const types::coord_t
        max_moveInside_distance2_; //!< Maximal distance of a point to the Comb::boundary_inside which is still to be considered inside. (very sharp corners not allowed :S)
    const types::coord_t max_move_inside_distance_enlarged2_; //!< Enlarged distance for moving points inside, useful when checking for points that are likely to be close to the
                                                              //!< limit and should be accepted
    static constexpr types::coord_t max_move_inside_enlarge_distance_ = 250; //!< Distance to enlarge the move_inside distance with for specific cases with on-border issues
    const types::coord_t
        offset_from_inside_to_outside_; //!< The sum of the offsets for the inside and outside boundary Comb::offset_from_outlines and Comb::offset_from_outlines_outside
    const types::coord_t max_crossing_dist2_; //!< The maximal distance by which to cross the in_between area between inside and outside
    static const types::coord_t max_moveOutside_distance2_ = std::numeric_limits<types::coord_t>::max(); //!< Any point which is not inside should be considered outside.
    static constexpr types::coord_t offset_dist_to_get_from_on_the_polygon_to_outside_ = 40; //!< in order to prevent on-boundary vs crossing boundary confusions (precision thing)
    static constexpr types::coord_t offset_extra_start_end_ = 100; //!< Distance to move start point and end point toward eachother to extra avoid collision with the boundaries.

    types::geometry::Shape boundary_inside_minimum_; //!< The boundary within which to comb. (Will be reordered by the partsView_inside_minimum)
    types::geometry::Shape boundary_inside_optimal_; //!< The boundary within which to comb. (Will be reordered by the partsView_inside_optimal)
    const types::geometry::PartsView parts_view_inside_minimum_; //!< Structured indices onto boundary_inside_minimum which shows which polygons belong to which part.
    const types::geometry::PartsView parts_view_inside_optimal_; //!< Structured indices onto boundary_inside_optimal which shows which polygons belong to which part.
    PartsCache parts_cache_minimum_; //!< Cached part lookups, assembled parts, and per-polygon AABBs for boundary_inside_minimum_.
    PartsCache parts_cache_optimal_; //!< Cached part lookups, assembled parts, and per-polygon AABBs for boundary_inside_optimal_.
    std::unique_ptr<types::geometry::LocToLineGrid> inside_loc_to_line_minimum_; //!< The SparsePointGridInclusive mapping locations to line segments of the inner boundary.
    std::unique_ptr<types::geometry::LocToLineGrid> inside_loc_to_line_optimal_; //!< The SparsePointGridInclusive mapping locations to line segments of the inner boundary.
    std::unordered_map<size_t, types::geometry::Shape>
        boundary_outside_; //!< The boundary outside of which to stay to avoid collision with other layer parts. This is a pointer cause we
                           //!< only compute it when we move outside the boundary (so not when there is only a single part in the layer)
    std::unordered_map<size_t, std::vector<types::geometry::AABB>> boundary_outside_aabbs_; //!< Per-polygon AABBs for boundary_outside_, lazily computed on demand.
    std::unordered_map<size_t, types::geometry::Shape> model_boundary_; //!< The boundary of the model itself
    std::unordered_map<size_t, std::unique_ptr<types::geometry::LocToLineGrid>>
        outside_loc_to_line_; //!< The SparsePointGridInclusive mapping locations to line segments of the outside boundary.
    std::unordered_map<size_t, std::unique_ptr<types::geometry::LocToLineGrid>>
        model_boundary_loc_to_line_; //!< The SparsePointGridInclusive mapping locations to line segments of the model boundary
    types::coord_t move_inside_distance_; //!< When using comb_boundary_inside_minimum for combing it tries to move points inside by this amount after calculating the path to move
                                          //!< it from the border a bit.

    /*!
     * Get the SparsePointGridInclusive mapping locations to line segments of the outside boundary. Calculate it when it hasn't been calculated yet.
     */
    types::geometry::LocToLineGrid& getOutsideLocToLine(const ExtruderTrain& train);

    /*!
     * Get the boundary_outside, which is an offset from the outlines of all meshes in the layer. Calculate it when it hasn't been calculated yet.
     */
    types::geometry::Shape& getBoundaryOutside(const ExtruderTrain& train);

    /*!
     * Get per-polygon AABBs for boundary_outside for \p train. Calculate them when they haven't been calculated yet.
     */
    const std::vector<types::geometry::AABB>& getBoundaryOutsideAABBs(const ExtruderTrain& train);

    /*!
     * Get the SparsePointGridInclusive mapping locations to line segments of the model boundary. Calculate it when it hasn't been calculated yet.
     */
    types::geometry::LocToLineGrid& getModelBoundaryLocToLine(const ExtruderTrain& train);

    /*!
     * Get the boundary_outside, which is an offset from the outlines of all meshes in the layer. Calculate it when it hasn't been calculated yet.
     */
    types::geometry::Shape& getModelBoundary(const ExtruderTrain& train);

    /*!
     * Move the startPoint or endPoint inside when it should be inside
     * \param is_inside[in] Whether the \p dest_point should be inside
     * \param inside_loc_to_line[in] A SparseGrid mapping locations to line segments of \p polygons
     * \param dest_point[in,out] The point to move
     * \param start_inside_poly[out] The polygon in which the point has been moved
     * \param max_move_inside_distance_squared[in] A specific maximum tolerated (squared) distance to move inside the boundaries, or nullopt to use the global one
     * \return Whether we have moved the point inside
     */
    bool moveInside(
        types::geometry::Shape& boundary_inside,
        const std::vector<types::geometry::AABB>& boundary_aabbs,
        bool is_inside,
        types::geometry::LocToLineGrid* inside_loc_to_line,
        types::geometry::Point2LL& dest_point,
        size_t& start_inside_poly,
        const std::optional<types::coord_t>& max_move_inside_distance_squared = std::nullopt);

    void moveCombPathInside(
        const types::geometry::Shape& boundary_inside,
        const types::geometry::Shape& boundary_inside_optimal,
        const CombPath& comb_path_input,
        CombPath& comb_path_output);

public:
    /*!
     * Initialises the combing areas for every mesh in the layer (not support).
     *
     * \warning \ref Comb::calc changes the order of polygons in
     * \p Comb::comb_boundary_inside
     *
     * \param storage Where the layer polygon data is stored.
     * \param layer_nr The number of the layer for which to generate the combing
     * areas.
     * \param comb_boundary_inside_optimal The better comb boundary within which
     * to comb within layer parts.
     * \param comb_boundary_inside_minimum The minimum comb boundary within
     * which to comb within layer parts.
     * \param offset_from_outlines The offset from the outline polygon, to
     * create the combing boundary in case there is no second wall.
     * \param travel_avoid_distance The distance by which to avoid other layer
     * parts when travelling through air.
     * \param move_inside_distance When using comb_boundary_inside_minimum for
     * combing it tries to move points inside by this amount after calculating
     * the path to move it from the border a bit.
     */
    Comb(
        const SliceDataStorage& storage,
        const types::LayerIndex layer_nr,
        const types::geometry::Shape& comb_boundary_inside_minimum,
        const types::geometry::Shape& comb_boundary_inside_optimal,
        types::coord_t offset_from_outlines,
        types::coord_t travel_avoid_distance,
        types::coord_t move_inside_distance);

    /*!
     * \brief Calculate the comb paths (if any), one for each polygon combed
     * alternated with travel paths.
     *
     * \warning Changes the order of polygons in \ref Comb::comb_boundary_inside
     * \param perform_z_hops Whether to Z hop when retracted.
     * \param perform_z_hops_only_when_collides Whether to Z hop only over printed parts.
     * \param train Extruder train, for settings and extruder-nr. NOTE: USe for travel settings and 'extruder-nr' only, don't use for z-hop/retraction/wipe settings, as that should
     *              also be settable per mesh!
     * \param startPoint Where to start moving from.
     * \param endPoint Where to move to.
     * \param[out] combPoints The points along the combing path, excluding the \p startPoint (?) and \p endPoint.
     * \param startInside Whether we want to start inside the comb boundary.
     * \param endInside Whether we want to end up inside the comb boundary.
     * \param[out] unretract_before_last_travel_move Whether we should unretract before the last travel move when travelling because of combing. If the endpoint of a
     *                                               travel path changes with combing, then it means that an outer wall is involved, which means that we should then unretract
     *                                               before the last travel move to that wall to avoid any blips being introduced due to the unretraction.
     * \param[out] do_retracted_move Indicates if the travel move should be done retracted. When the combing works in degraded mode, i.e. close the walls, it is better to still
     *                               retract to avoid oozing over the external walls.
     * \return Whether combing has succeeded; otherwise a retraction is needed.
     */
    bool calc(
        bool perform_z_hops,
        bool perform_z_hops_only_when_collides,
        const ExtruderTrain& train,
        types::geometry::Point2LL startPoint,
        types::geometry::Point2LL endPoint,
        CombPaths& combPaths,
        bool startInside,
        bool endInside,
        types::coord_t max_comb_distance_ignored,
        bool& unretract_before_last_travel_move,
        bool& do_retracted_move);
};

} // namespace curaengine::routing
