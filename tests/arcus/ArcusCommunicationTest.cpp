// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include <google/protobuf/message.h>
#include <memory>
#include <numbers>

#include <gtest/gtest.h>

#include "Application.h"
#include "FffProcessor.h"
#include "MeshGroup.h"
#include "MockSocket.h"
#include "Slice.h"
#include "communication/arcus/ArcusCommunication.h"
#include "communication/arcus/PathCompiler.h"
#include "types/Coord_t.h"
#include "types/LayerIndex.h"
#include "types/geometry/Polygon.h"
#include "types/geometry/Shape.h"
#include "utils/string.h"

// NOLINTBEGIN(*-magic-numbers)
namespace curaengine
{
using namespace communication::arcus;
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

    void TearDown() override
    {
        delete ac;
        ac = nullptr;
    }

    /*
     * Make the front-end send the given messages to the engine.
     */
    void receive(std::initializer_list<std::shared_ptr<google::protobuf::Message>> messages)
    {
        for (const auto& message : messages)
        {
            socket->pushMessageToReceivedQueue(message);
        }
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
    auto slice = std::make_shared<::cura::proto::Slice>();
    slice->mutable_global_settings()->add_settings()->set_name("machine_extruder_count");
    slice->mutable_global_settings()->mutable_settings(0)->set_value("1");

    receive({ slice, std::make_shared<::cura::proto::MeshGroup>(), std::make_shared<::cura::proto::StartSlice>() });
    EXPECT_TRUE(ac->hasSlice()) << "A slice is ready to be computed after the StartSlice message.";
    EXPECT_TRUE(socket->received_messages.empty());
}

TEST_F(ArcusCommunicationTest, HasSliceWithoutSlice)
{
    receive({ std::make_shared<::cura::proto::StartSlice>() });
    EXPECT_FALSE(ac->hasSlice()) << "Nothing can be sliced if no Slice message has been received.";
}

TEST_F(ArcusCommunicationTest, HasSliceOnlyOnce)
{
    ac->slice_count_ = 1;
    receive({ std::make_shared<::cura::proto::Slice>(), std::make_shared<::cura::proto::StartSlice>() });
    EXPECT_FALSE(ac->hasSlice()) << "Can't slice more than once.";
    EXPECT_EQ(size_t(2), socket->received_messages.size()) << "No message must be read once the slice has been done.";
}

TEST_F(ArcusCommunicationTest, HasSliceSocketClosed)
{
    EXPECT_FALSE(ac->hasSlice()) << "The engine must stop when the socket is closed.";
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
    const ::cura::proto::LayerOptimized* message = ac->path_compiler->getOptimizedLayerById(layer_nr);
    EXPECT_EQ(static_cast<google::protobuf::int32>(layer_nr), message->id()) << "getOptimizedLayerById() must return a layer with the correct ID.";
    EXPECT_EQ(static_cast<float>(layer_z), message->height());
    EXPECT_EQ(static_cast<float>(layer_thickness), message->thickness());
}

TEST_F(ArcusCommunicationTest, SendProgress)
{
    Application::getInstance().current_slice_ = std::make_shared<Slice>();
    Application::getInstance().current_slice_->scene.appendMeshGroup(std::make_shared<MeshGroup>());
    Application::getInstance().current_slice_->scene.appendMeshGroup(std::make_shared<MeshGroup>()); // If there are two mesh groups, all progress should get halved.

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
