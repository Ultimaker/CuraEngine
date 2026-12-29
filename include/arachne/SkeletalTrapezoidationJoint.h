// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <limits>
#include <utility>

#include "beading_strategy/BeadingStrategy.h"

namespace curaengine::arachne
{

class SkeletalTrapezoidationJoint
{
    using Beading = beading_strategy::BeadingStrategy::Beading;

public:
    static constexpr types::coord_t removed_distance_sentinel = std::numeric_limits<types::coord_t>::min();

    struct BeadingPropagation
    {
        Beading beading_;
        types::coord_t dist_to_bottom_source_;
        types::coord_t dist_from_top_source_;
        bool is_upward_propagated_only_;
        BeadingPropagation(const Beading& beading)
            : beading_(beading)
            , dist_to_bottom_source_(0)
            , dist_from_top_source_(0)
            , is_upward_propagated_only_(false)
        {
        }
        BeadingPropagation(Beading&& beading)
            : beading_(std::move(beading))
            , dist_to_bottom_source_(0)
            , dist_from_top_source_(0)
            , is_upward_propagated_only_(false)
        {
        }
    };

    types::coord_t distance_to_boundary_;
    types::coord_t bead_count_;
    double transition_ratio_; //! The distance near the skeleton to leave free because this joint is in the middle of a transition, as a fraction of the inner bead width of the
                              //! bead at the higher transition.
    SkeletalTrapezoidationJoint()
        : distance_to_boundary_(-1)
        , bead_count_(-1)
        , transition_ratio_(0)
    {
    }

    bool isRemoved() const
    {
        return distance_to_boundary_ == removed_distance_sentinel;
    }
    void markRemoved()
    {
        distance_to_boundary_ = removed_distance_sentinel;
    }

    bool hasBeading() const
    {
        return beading_ != nullptr;
    }
    void setBeading(BeadingPropagation* storage)
    {
        beading_ = storage;
    }
    BeadingPropagation* getBeading() const
    {
        return beading_;
    }

private:
    BeadingPropagation* beading_{ nullptr };
};

} // namespace curaengine::arachne
