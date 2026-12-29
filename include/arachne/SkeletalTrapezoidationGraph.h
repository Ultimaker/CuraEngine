// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#pragma once

#include <deque>
#include <list>

#include "arachne/STHalfEdge.h"
#include "arachne/STHalfEdgeNode.h"
#include "types/Coord_t.h"
#include "types/geometry/Point2LL.h"

namespace curaengine::arachne
{

class SkeletalTrapezoidationGraph
{
    using edge_t = STHalfEdge;
    using node_t = STHalfEdgeNode;

public:
    std::list<edge_t> edges_;
    std::deque<node_t> nodes_;

    /*!
     * If an edge is too small, collapse it and its twin and fix the surrounding edges to ensure a consistent graph.
     *
     * Don't collapse support edges, unless we can collapse the whole quad.
     *
     * o-,
     * |  "-o
     * |    | > Don't collapse this edge only.
     * o    o
     */
    void collapseSmallEdges(types::coord_t snap_dist = 5);

    void makeRib(edge_t*& prev_edge, types::geometry::Point2LL start_source_point, types::geometry::Point2LL end_source_point);

    /*!
     * Insert a node into the graph and connect it to the input polygon using ribs
     *
     * \return the last edge which replaced [edge], which points to the same [to] node
     */
    edge_t* insertNode(edge_t* edge, types::geometry::Point2LL mid, types::coord_t mide_node_bead_count);

    /*!
     * Return the first and last edge of the edges replacing \p edge pointing to the same node
     */
    std::pair<edge_t*, edge_t*> insertRib(edge_t& edge, node_t* mid_node);

private:
    std::pair<types::geometry::Point2LL, types::geometry::Point2LL> getSource(const edge_t& edge);
};

} // namespace curaengine::arachne
