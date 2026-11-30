// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <memory>
#include <optional>
#include <vector>

#include "types/Coord_t.h"
#include "types/geometry/Point2LL.h"
#include "types/scoring/ScoringCriterion.h"

namespace curaengine::types::scoring
{

/*!
 * Criterion that will give a score according to the distance from the position of the element to the closest of some target positions. Closer elements will get
 * a higher score. The score can either be bounded, which means that it decreases linearly to reach 0 at a maximum distance, or unbounded, which means that it decreases
 * smoothly without ever reaching 0. All the distances are in micrometers.
 * The criterion is created with the make* methods, which make explicit which kind of score is used.
 * The code is in the cpp file, so this class can only be used with the types of elements that are instantiated at the end of it.
 * \tparam T The type of the elements that are scored, which must have a position (see getElementPosition())
 */
template<typename T>
class DistanceScoringCriterion : public ScoringCriterion<T>
{
public:
    enum class DistanceType
    {
        Euclidian, // Classic euclidian distance between the points
        XOnly, // Only difference on X coordinate
        YOnly, // Only difference on Y coordinate
    };

    static constexpr DistanceType default_distance_type{ DistanceType::Euclidian };
    static constexpr double default_distance_divider{ 20000.0 }; // 20 mm

private:
    const std::vector<types::geometry::Point2LL> target_positions_;
    const DistanceType distance_type_;

    /*!
     * Divider for the unbounded score, which is 1 / (1 + distance / divider). The divider should be set so that the minimum encountered
     * distance gives a score very close to 1.0, and a medium-far distance gives a score close to 0.5
     */
    const double distance_divider_;

    /*!
     * If set, the score is bounded: it is 1 on a target, then decreases linearly down to 0 at this distance and beyond
     */
    const std::optional<types::coord_t> max_distance_;

    DistanceScoringCriterion(
        const std::vector<types::geometry::Point2LL>& target_positions,
        const DistanceType distance_type,
        const double distance_divider,
        const std::optional<types::coord_t>& max_distance);

public:
    /*!
     * Makes a criterion with an unbounded score, which is 1 / (1 + distance / distance_divider)
     * \param target_position The position the elements should be close to
     * \param distance_type The way the distance is measured
     * \param distance_divider The divider of the distance in the score formula, which must be strictly positive
     */
    static std::shared_ptr<DistanceScoringCriterion> makeUnbounded(
        const types::geometry::Point2LL& target_position,
        const DistanceType distance_type = default_distance_type,
        const double distance_divider = default_distance_divider);

    /*!
     * Makes a criterion with an unbounded score, the distance being the one to the closest of the target positions
     * \param target_positions The positions the elements should be close to
     * \see makeUnbounded()
     */
    static std::shared_ptr<DistanceScoringCriterion> makeUnbounded(
        const std::vector<types::geometry::Point2LL>& target_positions,
        const DistanceType distance_type = default_distance_type,
        const double distance_divider = default_distance_divider);

    /*!
     * Makes a criterion with a bounded score, which is 1 on the target, and decreases linearly to reach 0 at the maximum distance
     * \param target_position The position the elements should be close to
     * \param max_distance The distance from which the score is 0, which must be strictly positive
     * \param distance_type The way the distance is measured
     */
    static std::shared_ptr<DistanceScoringCriterion>
        makeBounded(const types::geometry::Point2LL& target_position, const types::coord_t max_distance, const DistanceType distance_type = default_distance_type);

    /*!
     * Makes a criterion with a bounded score, the distance being the one to the closest of the target positions
     * \param target_positions The positions the elements should be close to
     * \see makeBounded()
     */
    static std::shared_ptr<DistanceScoringCriterion>
        makeBounded(const std::vector<types::geometry::Point2LL>& target_positions, const types::coord_t max_distance, const DistanceType distance_type = default_distance_type);

    double computeScore(const T& element) const override;

private:
    double scoreFromDistance(const double distance) const;
};

} // namespace curaengine::types::scoring
