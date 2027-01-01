// Copyright (c) 2027 CuraEngine contributors
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "arachne/SkeletalTrapezoidation.h"

#include <gtest/gtest.h>

#include "beading_strategy/DistributedBeadingStrategy.h"

namespace curaengine::arachne
{
namespace
{
using namespace types;

class TestTrapezoidation : public SkeletalTrapezoidation
{
public:
    using SkeletalTrapezoidation::filterCentral;
    using SkeletalTrapezoidation::SkeletalTrapezoidation;
};

class CentralChainTest : public testing::Test
{
protected:
    beading_strategy::DistributedBeadingStrategy strategy_{ 400, 400, AngleRadians{ 1.0 }, Ratio{ 0.5 }, Ratio{ 0.5 }, 2 };
    TestTrapezoidation trap_{ types::geometry::MendedShape{}, strategy_, AngleRadians{ 1.0 }, 800, 100, 50, 400, 0, SectionType::Wall };

    STHalfEdgeNode& node(coord_t x, coord_t y, coord_t radius)
    {
        SkeletalTrapezoidationJoint joint;
        joint.distance_to_boundary_ = radius;
        return trap_.graph_.nodes_.emplace_back(joint, types::geometry::Point2LL{ x, y });
    }

    // Insert an outgoing half-edge into the circular list around its origin.
    static void attach(STHalfEdge& edge)
    {
        auto*& first = edge.from_->incident_edge_;
        if (! first)
        {
            first = &edge;
        }
        auto* incoming = first->twin_;
        edge.twin_->next_ = incoming->next_ ? incoming->next_ : &edge;
        edge.twin_->next_->prev_ = edge.twin_;
        incoming->next_ = &edge;
        edge.prev_ = incoming;
    }

    STHalfEdge& connect(STHalfEdgeNode& a, STHalfEdgeNode& b, bool central = true)
    {
        SkeletalTrapezoidationEdge data;
        data.setIsCentral(central);
        auto& edge = trap_.graph_.edges_.emplace_back(data);
        auto& twin = trap_.graph_.edges_.emplace_back(data);
        edge.from_ = twin.to_ = &a;
        edge.to_ = twin.from_ = &b;
        edge.twin_ = &twin;
        twin.twin_ = &edge;
        attach(edge);
        attach(twin);
        return edge;
    }

    static void expectCentral(const STHalfEdge& edge, bool expected)
    {
        EXPECT_EQ(edge.data_.isCentral(), expected);
        EXPECT_EQ(edge.twin_->data_.isCentral(), expected);
    }
};

TEST_F(CentralChainTest, RemovesEntirePlateauAtLimitWhenItHasAnAscent)
{
    auto& a = node(0, 0, 200);
    auto& b = node(8, 0, 200);
    auto& c = node(20, 0, 200);
    auto& ab = connect(a, b);
    auto& bc = connect(b, c);
    auto& ascent = connect(c, node(60, 0, 230), false);

    trap_.filterCentral(20);
    expectCentral(ab, false);
    expectCentral(bc, false);
    expectCentral(ascent, false);
}

TEST_F(CentralChainTest, PreservesWholeChainAboveLimit)
{
    auto& a = node(0, 0, 200);
    auto& b = node(8, 0, 200);
    auto& c = node(21, 0, 200);
    auto& ab = connect(a, b);
    auto& bc = connect(b, c);
    connect(c, node(61, 0, 230), false);

    trap_.filterCentral(20);
    expectCentral(ab, true);
    expectCentral(bc, true);
}

TEST_F(CentralChainTest, PreservesBothSidesOfLocalMaximum)
{
    auto& a = node(0, 0, 200);
    auto& b = node(8, 0, 201);
    auto& c = node(16, 0, 200);
    auto& ab = connect(a, b);
    auto& bc = connect(b, c);

    trap_.filterCentral(20);
    expectCentral(ab, true);
    expectCentral(bc, true);
}

TEST_F(CentralChainTest, PreservesFlatMaximum)
{
    auto& edge = connect(node(0, 0, 200), node(8, 0, 200));
    trap_.filterCentral(20);
    expectCentral(edge, true);
}

TEST_F(CentralChainTest, PreservesJunctionEvenWithShortArms)
{
    auto& center = node(0, 0, 200);
    auto& a = node(5, 0, 201);
    auto& b = node(-9, 0, 201);
    auto& c = node(0, 15, 201);
    auto& first = connect(center, a);
    auto& second = connect(center, b);
    auto& third = connect(center, c);
    connect(a, node(45, 0, 231), false);
    connect(b, node(-49, 0, 231), false);
    connect(c, node(0, 55, 231), false);

    trap_.filterCentral(20);
    expectCentral(first, true);
    expectCentral(second, true);
    expectCentral(third, true);
}

TEST_F(CentralChainTest, PreservesFlatCycleAndItsTail)
{
    auto& a = node(0, 0, 200);
    auto& b = node(6, 0, 200);
    auto& c = node(3, 5, 200);
    auto& ab = connect(a, b);
    auto& bc = connect(b, c);
    auto& ca = connect(c, a);
    auto& tail = connect(a, node(-4, 0, 199));

    trap_.filterCentral(20);
    expectCentral(ab, true);
    expectCentral(bc, true);
    expectCentral(ca, true);
    expectCentral(tail, true);
}
} // namespace
} // namespace curaengine::arachne
