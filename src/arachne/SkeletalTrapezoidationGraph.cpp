// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "arachne/SkeletalTrapezoidationGraph.h"

#include <spdlog/spdlog.h>

#include "arachne/STHalfEdge.h"
#include "arachne/STHalfEdgeNode.h"
#include "utils/linear_alg_2d.h"
#include "utils/macros.h"

namespace curaengine::arachne
{
using namespace types::geometry;
using namespace types;
using namespace utils;

void SkeletalTrapezoidationGraph::collapseSmallEdges(coord_t snap_dist)
{
    auto should_collapse = [snap_dist](node_t* a, node_t* b)
    {
        return types::geometry::shorterThan(a->p_ - b->p_, snap_dist);
    };

    bool any_edges_removed = false;
    for (auto edge_it = edges_.begin(); edge_it != edges_.end(); ++edge_it)
    {
        if (edge_it->data_.isRemoved() || edge_it->prev_)
        {
            continue;
        }

        edge_t* quad_start = &*edge_it;
        edge_t* quad_end = quad_start;
        while (quad_end->next_)
            quad_end = quad_end->next_;
        edge_t* quad_mid = (quad_start->next_ == quad_end) ? nullptr : quad_start->next_;

        if (quad_mid && should_collapse(quad_mid->from_, quad_mid->to_))
        {
            assert(quad_mid->twin_);
            if (! quad_mid->twin_)
            {
                run_once(
                    [&]
                    {
                        spdlog::warn("Encountered quad edge without a twin.");
                    });
                continue; // Prevent accessing unallocated memory.
            }
            int count = 0;
            for (edge_t* edge_from_3 = quad_end; edge_from_3 && edge_from_3 != quad_mid->twin_; edge_from_3 = edge_from_3->twin_->next_)
            {
                edge_from_3->from_ = quad_mid->from_;
                edge_from_3->twin_->to_ = quad_mid->from_;
                if (++count > 1000)
                {
                    break;
                }
            }

            // o-o > collapse top
            // | |
            // | |
            // | |
            // o o
            if (quad_mid->from_->incident_edge_ == quad_mid)
            {
                if (quad_mid->twin_->next_)
                {
                    quad_mid->from_->incident_edge_ = quad_mid->twin_->next_;
                }
                else
                {
                    quad_mid->from_->incident_edge_ = quad_mid->prev_->twin_;
                }
            }

            quad_mid->to_->data_.markRemoved();

            quad_mid->prev_->next_ = quad_mid->next_;
            quad_mid->next_->prev_ = quad_mid->prev_;
            quad_mid->twin_->next_->prev_ = quad_mid->twin_->prev_;
            quad_mid->twin_->prev_->next_ = quad_mid->twin_->next_;

            quad_mid->twin_->data_.markRemoved();
            quad_mid->data_.markRemoved();
            any_edges_removed = true;
        }

        //  o-o
        //  | | > collapse sides
        //  o o
        if (should_collapse(quad_start->from_, quad_end->to_) && should_collapse(quad_start->to_, quad_end->from_))
        { // Collapse start and end edges and remove whole cell

            quad_start->twin_->to_ = quad_end->to_;
            quad_end->to_->incident_edge_ = quad_end->twin_;
            if (quad_end->from_->incident_edge_ == quad_end)
            {
                if (quad_end->twin_->next_)
                {
                    quad_end->from_->incident_edge_ = quad_end->twin_->next_;
                }
                else
                {
                    quad_end->from_->incident_edge_ = quad_end->prev_->twin_;
                }
            }
            quad_start->from_->data_.markRemoved();

            quad_start->twin_->twin_ = quad_end->twin_;
            quad_end->twin_->twin_ = quad_start->twin_;
            quad_start->data_.markRemoved();
            quad_end->data_.markRemoved();
            any_edges_removed = true;
        }
        // If only one side had collapsable length then the cell on the other side of that edge has to collapse
        // if we would collapse that one edge then that would change the quad_start and/or quad_end of neighboring cells
        // this is to do with the constraint that !prev == !twin.next
    }

    if (any_edges_removed)
    {
        edges_.remove_if(
            [](const edge_t& edge)
            {
                return edge.data_.isRemoved();
            });
    }
}

void SkeletalTrapezoidationGraph::makeRib(edge_t*& prev_edge, Point2LL start_source_point, Point2LL end_source_point)
{
    Point2LL p = linear_alg_2d::getClosestOnLine(prev_edge->to_->p_, start_source_point, end_source_point);
    coord_t dist = types::geometry::vSize(prev_edge->to_->p_ - p);
    prev_edge->to_->data_.distance_to_boundary_ = dist;
    assert(dist >= 0);

    nodes_.emplace_front(SkeletalTrapezoidationJoint(), p);
    node_t* node = &nodes_.front();
    node->data_.distance_to_boundary_ = 0;

    edges_.emplace_front(SkeletalTrapezoidationEdge(SkeletalTrapezoidationEdge::EdgeType::ExtraVd));
    edge_t* forth_edge = &edges_.front();
    edges_.emplace_front(SkeletalTrapezoidationEdge(SkeletalTrapezoidationEdge::EdgeType::ExtraVd));
    edge_t* back_edge = &edges_.front();

    prev_edge->next_ = forth_edge;
    forth_edge->prev_ = prev_edge;
    forth_edge->from_ = prev_edge->to_;
    forth_edge->to_ = node;
    forth_edge->twin_ = back_edge;
    back_edge->twin_ = forth_edge;
    back_edge->from_ = node;
    back_edge->to_ = prev_edge->to_;
    node->incident_edge_ = back_edge;

    prev_edge = back_edge;
}

std::pair<SkeletalTrapezoidationGraph::edge_t*, SkeletalTrapezoidationGraph::edge_t*> SkeletalTrapezoidationGraph::insertRib(edge_t& edge, node_t* mid_node)
{
    edge_t* edge_before = edge.prev_;
    edge_t* edge_after = edge.next_;
    node_t* node_before = edge.from_;
    node_t* node_after = edge.to_;

    Point2LL p = mid_node->p_;

    std::pair<Point2LL, Point2LL> source_segment = getSource(edge);
    Point2LL px = linear_alg_2d::getClosestOnLineSegment(p, source_segment.first, source_segment.second);
    coord_t dist = types::geometry::vSize(p - px);
    assert(dist > 0);
    mid_node->data_.distance_to_boundary_ = dist;
    mid_node->data_.transition_ratio_ = 0; // Both transition end should have rest = 0, because at the ends a whole number of beads fits without rest

    nodes_.emplace_back(SkeletalTrapezoidationJoint(), px);
    node_t* source_node = &nodes_.back();
    source_node->data_.distance_to_boundary_ = 0;

    edge_t* first = &edge;
    edges_.emplace_back(SkeletalTrapezoidationEdge());
    edge_t* second = &edges_.back();
    edges_.emplace_back(SkeletalTrapezoidationEdge(SkeletalTrapezoidationEdge::EdgeType::TransitionEnd));
    edge_t* outward_edge = &edges_.back();
    edges_.emplace_back(SkeletalTrapezoidationEdge(SkeletalTrapezoidationEdge::EdgeType::TransitionEnd));
    edge_t* inward_edge = &edges_.back();

    if (edge_before)
    {
        edge_before->next_ = first;
    }
    first->next_ = outward_edge;
    outward_edge->next_ = nullptr;
    inward_edge->next_ = second;
    second->next_ = edge_after;

    if (edge_after)
    {
        edge_after->prev_ = second;
    }
    second->prev_ = inward_edge;
    inward_edge->prev_ = nullptr;
    outward_edge->prev_ = first;
    first->prev_ = edge_before;

    first->to_ = mid_node;
    outward_edge->to_ = source_node;
    inward_edge->to_ = mid_node;
    second->to_ = node_after;

    first->from_ = node_before;
    outward_edge->from_ = mid_node;
    inward_edge->from_ = source_node;
    second->from_ = mid_node;

    node_before->incident_edge_ = first;
    mid_node->incident_edge_ = outward_edge;
    source_node->incident_edge_ = inward_edge;
    if (edge_after)
    {
        node_after->incident_edge_ = edge_after;
    }

    first->data_.setIsCentral(true);
    outward_edge->data_.setIsCentral(false); // TODO verify this is always the case.
    inward_edge->data_.setIsCentral(false);
    second->data_.setIsCentral(true);

    outward_edge->twin_ = inward_edge;
    inward_edge->twin_ = outward_edge;

    first->twin_ = nullptr; // we don't know these yet!
    second->twin_ = nullptr;

    assert(second->prev_->from_->data_.distance_to_boundary_ == 0);

    return std::make_pair(first, second);
}

SkeletalTrapezoidationGraph::edge_t* SkeletalTrapezoidationGraph::insertNode(edge_t* edge, Point2LL mid, coord_t mide_node_bead_count)
{
    edge_t* last_edge_replacing_input = edge;

    nodes_.emplace_back(SkeletalTrapezoidationJoint(), mid);
    node_t* mid_node = &nodes_.back();

    edge_t* twin = last_edge_replacing_input->twin_;
    last_edge_replacing_input->twin_ = nullptr;
    twin->twin_ = nullptr;
    std::pair<edge_t*, edge_t*> left_pair = insertRib(*last_edge_replacing_input, mid_node);
    std::pair<edge_t*, edge_t*> right_pair = insertRib(*twin, mid_node);
    edge_t* first_edge_replacing_input = left_pair.first;
    last_edge_replacing_input = left_pair.second;
    edge_t* first_edge_replacing_twin = right_pair.first;
    edge_t* last_edge_replacing_twin = right_pair.second;

    first_edge_replacing_input->twin_ = last_edge_replacing_twin;
    last_edge_replacing_twin->twin_ = first_edge_replacing_input;
    last_edge_replacing_input->twin_ = first_edge_replacing_twin;
    first_edge_replacing_twin->twin_ = last_edge_replacing_input;

    mid_node->data_.bead_count_ = mide_node_bead_count;

    return last_edge_replacing_input;
}

std::pair<Point2LL, Point2LL> SkeletalTrapezoidationGraph::getSource(const edge_t& edge)
{
    const edge_t* from_edge = &edge;
    while (from_edge->prev_)
    {
        from_edge = from_edge->prev_;
    }

    const edge_t* to_edge = &edge;
    while (to_edge->next_)
    {
        to_edge = to_edge->next_;
    }

    return std::make_pair(from_edge->from_->p_, to_edge->to_->p_);
}

} // namespace curaengine::arachne
