// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "types/scoring/DistanceScoringCriterion.h"

#include <algorithm>
#include <cassert>
#include <cmath>

#include "seam/SeamCandidate.h"
#include "types/scoring/ElementPosition.h"


namespace curaengine::types::scoring
{

using namespace types;
using namespace types::geometry;
using namespace utils;

template<typename T>
DistanceScoringCriterion<T>::DistanceScoringCriterion(
    const std::vector<Point2LL>& target_positions,
    const DistanceType distance_type,
    const double distance_divider,
    const std::optional<coord_t>& max_distance)
    : target_positions_(target_positions)
    , distance_type_(distance_type)
    , distance_divider_(distance_divider)
    , max_distance_(max_distance)
{
}

template<typename T>
std::shared_ptr<DistanceScoringCriterion<T>>
    DistanceScoringCriterion<T>::makeUnbounded(const Point2LL& target_position, const DistanceType distance_type, const double distance_divider)
{
    return makeUnbounded(std::vector<Point2LL>{ target_position }, distance_type, distance_divider);
}

template<typename T>
std::shared_ptr<DistanceScoringCriterion<T>>
    DistanceScoringCriterion<T>::makeUnbounded(const std::vector<Point2LL>& target_positions, const DistanceType distance_type, const double distance_divider)
{
    assert(distance_divider > 0.0 && "The distance divider must be strictly positive");
    return std::shared_ptr<DistanceScoringCriterion>(new DistanceScoringCriterion(target_positions, distance_type, distance_divider, std::nullopt));
}

template<typename T>
std::shared_ptr<DistanceScoringCriterion<T>> DistanceScoringCriterion<T>::makeBounded(const Point2LL& target_position, const coord_t max_distance, const DistanceType distance_type)
{
    return makeBounded(std::vector<Point2LL>{ target_position }, max_distance, distance_type);
}

template<typename T>
std::shared_ptr<DistanceScoringCriterion<T>>
    DistanceScoringCriterion<T>::makeBounded(const std::vector<Point2LL>& target_positions, const coord_t max_distance, const DistanceType distance_type)
{
    assert(max_distance > 0 && "The maximum distance must be strictly positive");
    return std::shared_ptr<DistanceScoringCriterion>(new DistanceScoringCriterion(target_positions, distance_type, default_distance_divider, max_distance));
}

template<typename T>
double DistanceScoringCriterion<T>::computeScore(const T& element) const
{
    const Point2LL& candidate_position = getElementPosition(element);
    double score{ 0.0 };

    for (const Point2LL& target_pos : target_positions_)
    {
        double distance = 0.0;
        switch (distance_type_)
        {
        case DistanceType::Euclidian:
            // Use actual (non-squared) distance to ensure a proper scoring distribution
            distance = std::sqrt(vSize2f(candidate_position - target_pos));
            break;
        case DistanceType::XOnly:
            distance = std::abs(static_cast<double>(candidate_position.X - target_pos.X));
            break;
        case DistanceType::YOnly:
            distance = std::abs(static_cast<double>(candidate_position.Y - target_pos.Y));
            break;
        }

        score = std::max(score, scoreFromDistance(distance));
    }

    return score;
}

template<typename T>
double DistanceScoringCriterion<T>::scoreFromDistance(const double distance) const
{
    if (max_distance_.has_value())
    {
        return std::max(0.0, 1.0 - distance / static_cast<double>(max_distance_.value()));
    }

    // Use reciprocal function to normalize distance score decreasingly
    return 1.0 / (1.0 + (distance / distance_divider_));
}

template class DistanceScoringCriterion<seam::SeamCandidate>;
template class DistanceScoringCriterion<Point2LL>;

} // namespace curaengine::types::scoring
