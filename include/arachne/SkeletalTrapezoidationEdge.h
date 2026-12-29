// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#pragma once

#include <cassert>
#include <cstdint>
#include <list>
#include <vector>

#include "types/geometry/ExtrusionJunction.h"

namespace curaengine::arachne
{

class SkeletalTrapezoidationEdge
{
private:
    enum class Central : int8_t
    {
        Unknown = -1,
        No = 0,
        Yes = 1
    };

    static constexpr uint8_t flag_removed = 1U << 0;
    static constexpr uint8_t flag_has_transitions = 1U << 1;
    static constexpr uint8_t flag_has_extrusion_junctions = 1U << 2;
    static constexpr uint8_t flag_quad_processed = 1U << 3;
    static constexpr uint8_t flag_odd_passed = 1U << 4;

public:
    /*!
     * Representing the location along an edge where the anchor position of a transition should be placed.
     */
    struct TransitionMiddle
    {
        types::coord_t pos_; // Position along edge as measure from edge.from.p
        int lower_bead_count_;
        types::coord_t feature_radius_; // The feature radius at which this transition is placed
        TransitionMiddle(types::coord_t pos, int lower_bead_count, types::coord_t feature_radius)
            : pos_(pos)
            , lower_bead_count_(lower_bead_count)
            , feature_radius_(feature_radius)
        {
        }
    };

    /*!
     * Represents the location along an edge where the lower or upper end of a transition should be placed.
     */
    struct TransitionEnd
    {
        types::coord_t pos_; // Position along edge as measure from edge.from.p, where the edge is always the half edge oriented from lower to higher R
        int lower_bead_count_;
        bool is_lower_end_; // Whether this is the ed of the transition with lower bead count
        TransitionEnd(types::coord_t pos, int lower_bead_count, bool is_lower_end)
            : pos_(pos)
            , lower_bead_count_(lower_bead_count)
            , is_lower_end_(is_lower_end)
        {
        }
    };

    enum class EdgeType : int8_t
    {
        Normal = 0, // from voronoi diagram
        ExtraVd = 1, // introduced to voronoi diagram in order to make the gMAT
        TransitionEnd = 2 // introduced to voronoi diagram in order to make the gMAT
    };
    EdgeType type_;

    SkeletalTrapezoidationEdge()
        : SkeletalTrapezoidationEdge(EdgeType::Normal)
    {
    }
    SkeletalTrapezoidationEdge(const EdgeType& type)
        : type_(type)
        , is_central(Central::Unknown)
    {
    }

    bool isCentral() const
    {
        assert(is_central != Central::Unknown);
        return is_central == Central::Yes;
    }
    void setIsCentral(bool b)
    {
        is_central = b ? Central::Yes : Central::No;
    }
    bool centralIsSet() const
    {
        return is_central != Central::Unknown;
    }

    bool isRemoved() const
    {
        return (flags_ & flag_removed) != 0U;
    }
    void markRemoved()
    {
        flags_ |= flag_removed;
    }

    bool isQuadProcessed() const
    {
        return (flags_ & flag_quad_processed) != 0U;
    }
    void markQuadProcessed()
    {
        flags_ |= flag_quad_processed;
    }
    void clearQuadProcessed()
    {
        flags_ &= static_cast<uint8_t>(~flag_quad_processed);
    }

    bool isOddPassed() const
    {
        return (flags_ & flag_odd_passed) != 0U;
    }
    void markOddPassed()
    {
        flags_ |= flag_odd_passed;
    }
    void clearOddPassed()
    {
        flags_ &= static_cast<uint8_t>(~flag_odd_passed);
    }

    bool hasTransitions(bool ignore_empty = false) const
    {
        return (flags_ & flag_has_transitions) != 0U && (ignore_empty || ! primary_ptr_.transitions_->empty());
    }
    void setTransitions(std::list<TransitionMiddle>* storage)
    {
        flags_ &= static_cast<uint8_t>(~(flag_has_transitions | flag_has_extrusion_junctions));
        primary_ptr_.transitions_ = storage;
        if (storage != nullptr)
        {
            flags_ |= flag_has_transitions;
        }
    }
    std::list<TransitionMiddle>* getTransitions()
    {
        return (flags_ & flag_has_transitions) != 0U ? primary_ptr_.transitions_ : nullptr;
    }

    bool hasTransitionEnds(bool ignore_empty = false) const
    {
        return transition_ends_ != nullptr && (ignore_empty || ! transition_ends_->empty());
    }
    void setTransitionEnds(std::list<TransitionEnd>* storage)
    {
        transition_ends_ = storage;
    }
    std::list<TransitionEnd>* getTransitionEnds()
    {
        return transition_ends_;
    }

    bool hasExtrusionJunctions(bool ignore_empty = false) const
    {
        return (flags_ & flag_has_extrusion_junctions) != 0U && (ignore_empty || ! primary_ptr_.extrusion_junctions_->empty());
    }
    void setExtrusionJunctions(types::geometry::LineJunctions* storage)
    {
        flags_ &= static_cast<uint8_t>(~(flag_has_transitions | flag_has_extrusion_junctions));
        primary_ptr_.extrusion_junctions_ = storage;
        if (storage != nullptr)
        {
            flags_ |= flag_has_extrusion_junctions;
        }
    }
    types::geometry::LineJunctions* getExtrusionJunctions() const
    {
        return (flags_ & flag_has_extrusion_junctions) != 0U ? primary_ptr_.extrusion_junctions_ : nullptr;
    }

    Central is_central; //! whether the edge is significant; whether the source segments have a sharp angle; -1 is unknown

private:
    uint8_t flags_{ 0 };
    // transitions_ is only live during generateTransitioningRibs() and extrusion_junctions_ only during generateSegments().
    union PrimaryStorage
    {
        std::list<TransitionMiddle>* transitions_;
        types::geometry::LineJunctions* extrusion_junctions_;
        constexpr PrimaryStorage()
            : transitions_(nullptr)
        {
        }
    } primary_ptr_;
    std::list<TransitionEnd>* transition_ends_{ nullptr };
};


} // namespace curaengine::arachne
