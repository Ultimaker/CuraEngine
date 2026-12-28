// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include <array>
#include <google/protobuf/message.h>
#include <memory>
#include <numbers>

#include <gtest/gtest.h>

#include "FffProcessor.h"
#include "MockSocket.h"
#include "communication/ArcusCommunicationPrivate.h"
#include "types/Coord_t.h"
#include "types/LayerIndex.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "utils/string.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace communication;
using namespace types::geometry;
using namespace types;
using namespace utils;

/*
 * Test fixtures for an arcus communication class and some polygons to try
 * sending over the socket.
 */
class ArcusCommunicationTest : public testing::Test
{
public:
    std::string ip;
    MockSocket* socket;
    ArcusCommunication* ac;

    // From PolygonConnectorTest
    Polygon test_square;
    Polygon test_square2; // larger and more to the right
    Polygon test_triangle;
    Polygon test_circle;
    Polygon test_convex_shape;
    Shape test_shapes; // all above polygons

    void SetUp() override
    {
        ip = "0.0.0.0";
        socket = new MockSocket();
        ac = new ArcusCommunication();
        ac->setSocketMock(socket);

        // from: PolygonConnectorTest
        test_square.emplace_back(0, 0);
        test_square.emplace_back(1000, 0);
        test_square.emplace_back(1000, 1000);
        test_square.emplace_back(0, 1000);
        test_shapes.push_back(test_square);

        test_square2.emplace_back(1100, 1500);
        test_square2.emplace_back(2000, 1500);
        test_square2.emplace_back(2000, -500);
        test_square2.emplace_back(1100, -500);
        test_shapes.push_back(test_square2);

        test_triangle.emplace_back(0, 2100);
        test_triangle.emplace_back(500, 1100);
        test_triangle.emplace_back(1500, 2100);
        test_shapes.push_back(test_triangle);

        for (double a = 0; a < 1.0; a += .05)
        {
            test_circle.push_back(Point2LL(2050, 2050) + Point2LL(std::cos(a * 2 * std::numbers::pi) * 500, std::sin(a * 2 * std::numbers::pi) * 500));
        }
        test_shapes.push_back(test_circle);

        test_convex_shape.emplace_back(-300, 0);
        test_convex_shape.emplace_back(-100, 500);
        test_convex_shape.emplace_back(-100, 600);
        test_convex_shape.emplace_back(-200, 1000);
        test_convex_shape.emplace_back(-500, 1500);
        test_convex_shape.emplace_back(-1500, 1500);
        test_convex_shape.emplace_back(-1500, 1500);
        test_convex_shape.emplace_back(-1600, 1100);
        test_convex_shape.emplace_back(-700, 200);
        test_shapes.push_back(test_convex_shape);
    }

    void setObjectCount(const size_t count)
    {
        ac->private_data->object_count = count;
    }

    void TearDown() override
    {
        delete ac;
        ac = nullptr;
    }
};

TEST_F(ArcusCommunicationTest, SendGCodePartTest)
{
    // Before there is g-code, no messages should be sent if we were to flush.
    ASSERT_TRUE(socket->sent_messages.empty());

    // Input some 'g-code' to flush.
    // Multi-line to see flushing behaviour.
    const std::string test_gcode = "This Fibonacci joke is as bad as the last two you heard combined.\n"
                                   "It's pretty cool how the Chinese made a language entirely out of tattoos.";

    // Call the function we're testing. This time it should give us a message.
    ac->sendGCodePart(test_gcode);

    ASSERT_EQ(size_t(1), socket->sent_messages.size());
    const ::cura::proto::GCodeLayer* message = dynamic_cast<::cura::proto::GCodeLayer*>(socket->sent_messages.back().get());
    EXPECT_EQ(test_gcode, message->data());
}

TEST_F(ArcusCommunicationTest, HasSlice)
{
    EXPECT_TRUE(ac->hasSlice());
    ac->private_data->slice_count = 1;
    EXPECT_FALSE(ac->hasSlice()) << "Can't slice more than once.";
}

TEST_F(ArcusCommunicationTest, SendFinishedSlicingTest)
{
    ac->sendFinishedSlicing();
    EXPECT_EQ(size_t(1), socket->sent_messages.size());
}

TEST_F(ArcusCommunicationTest, SendLayerComplete)
{
    const LayerIndex layer_nr = 10;
    constexpr coord_t layer_z = 20;
    constexpr coord_t layer_thickness = 30;
    ac->sendLayerComplete(layer_nr, layer_z, layer_thickness);
    const std::shared_ptr<::cura::proto::LayerOptimized> message = ac->private_data->getOptimizedLayerById(layer_nr);
    EXPECT_EQ(static_cast<google::protobuf::int32>(layer_nr), message->id()) << "getOptimizedLayerById() must return a layer with the correct ID.";
    EXPECT_EQ(static_cast<float>(layer_z), message->height());
    EXPECT_EQ(static_cast<float>(layer_thickness), message->thickness());
}

TEST_F(ArcusCommunicationTest, SequentialObjectsHaveDistinctRaftLayers)
{
    setObjectCount(2);
    // Both objects have a raft at -2, an unprinted air gap at -1 and a model starting at 0.
    ac->sendLayerComplete(-2, 300, 300);
    ac->sendLayerComplete(0, 700, 200);
    ac->sendLayerComplete(1, 900, 200);
    ac->sendOptimizedLayerData();
    EXPECT_TRUE(socket->sent_messages.empty());

    ac->sendLayerComplete(-2, 300, 300);
    ac->sendLayerComplete(0, 700, 200);
    ac->sendOptimizedLayerData();

    constexpr std::array expected_heights{ 300.0f, 700.0f, 900.0f, 300.0f, 700.0f };
    ASSERT_EQ(socket->sent_messages.size(), expected_heights.size());
    std::array<float, expected_heights.size()> heights{};
    for (const auto& message : socket->sent_messages)
    {
        const auto* layer = dynamic_cast<const ::cura::proto::LayerOptimized*>(message.get());
        ASSERT_NE(layer, nullptr);
        heights.at(layer->id()) = layer->height();
    }
    EXPECT_EQ(heights, expected_heights);
}

TEST_F(ArcusCommunicationTest, SendProgress)
{
    setObjectCount(2); // If there are two objects, all progress should get halved.

    ac->sendProgress(10);
    ASSERT_EQ(size_t(1), socket->sent_messages.size());
    auto* message = dynamic_cast<::cura::proto::Progress*>(socket->sent_messages.back().get());
    EXPECT_EQ(float(5), message->amount());

    ac->sendProgress(50);
    ASSERT_EQ(size_t(2), socket->sent_messages.size());
    message = dynamic_cast<::cura::proto::Progress*>(socket->sent_messages.back().get());
    EXPECT_EQ(float(25), message->amount());
}

} // namespace curaengine
// NOLINTEND(*-magic-numbers)
