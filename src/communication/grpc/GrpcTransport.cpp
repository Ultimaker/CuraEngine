// Copyright (c) 2022 Ultimaker B.V.
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "communication/grpc/GrpcTransport.h"

#include <chrono>
#include <exception>
#include <fstream>
#include <type_traits>
#include <utility>

#include <boost/asio/as_tuple.hpp>
#include <boost/asio/co_spawn.hpp>
#include <boost/asio/detached.hpp>
#include <boost/asio/experimental/awaitable_operators.hpp>
#include <boost/asio/steady_timer.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <boost/asio/use_future.hpp>
#include <spdlog/spdlog.h>

#include "communication/grpc/GrpcEnvironment.h"
#include "types/LayerIndex.h"


using namespace std::chrono_literals;
namespace proto = cura::proto;
namespace ba = boost::asio;

namespace curaengine::communication::grpc
{

GrpcTransport::GrpcTransport(const std::string& endpoint, const ::grpc::ChannelArguments& arguments)
    : channel_(::grpc::CreateCustomChannel(endpoint, ::grpc::InsecureChannelCredentials(), arguments))
    , stub_(proto::CuraEngineCommunication::NewStub(channel_))
    , send_queue_(grpc_context_.get_executor(), environment::getQueueSize(environment::send_queue_size_variable, default_send_queue_buffer_size))
    , receive_queue_(grpc_context_.get_executor(), environment::getQueueSize(environment::receive_queue_size_variable, default_receive_queue_buffer_size))
{
}

bool GrpcTransport::connect()
{
    bool const connected = channel_->WaitForConnected(std::chrono::system_clock::now() + 10s);
    if (connected)
    {
        grpc_thread_ = std::thread(
            [this]
            {
                ba::co_spawn(grpc_context_, runStream(), ba::detached);
                grpc_context_.run();
            });
    }

    return connected;
}

template<typename Message>
bool GrpcTransport::sendMessage(Message&& message)
{
    proto::CuraEngineMessage envelope;

    if constexpr (std::is_same_v<Message, proto::Progress>)
    {
        *envelope.mutable_progress() = std::move(message);
    }
    else if constexpr (std::is_same_v<Message, proto::Layer>)
    {
        *envelope.mutable_layer() = std::move(message);
    }
    else if constexpr (std::is_same_v<Message, proto::LayerOptimized>)
    {
        *envelope.mutable_layer_optimized() = std::move(message);
    }
    else if constexpr (std::is_same_v<Message, proto::GCodeLayer>)
    {
        *envelope.mutable_gcode_layer() = std::move(message);
    }
    else if constexpr (std::is_same_v<Message, proto::SliceUUID>)
    {
        *envelope.mutable_slice_uuid() = std::move(message);
    }
    else if constexpr (std::is_same_v<Message, proto::PrintTimeMaterialEstimates>)
    {
        *envelope.mutable_print_time_material_estimates() = std::move(message);
    }
    else if constexpr (std::is_same_v<Message, proto::InitialExtruder>)
    {
        *envelope.mutable_initial_extruder() = std::move(message);
    }
    else if constexpr (std::is_same_v<Message, proto::SlicingFinished>)
    {
        *envelope.mutable_slicing_finished() = std::move(message);
    }
    else
    {
        static_assert(sizeof(Message) == 0, "Unsupported Cura gRPC output message type");
    }

    // Push the envelope to the queue and wait until it has been actually added (but not yet written)
    return ! send_queue_.send(std::move(envelope));
}

template bool GrpcTransport::sendMessage<proto::Progress>(proto::Progress&&);
template bool GrpcTransport::sendMessage<proto::Layer>(proto::Layer&&);
template bool GrpcTransport::sendMessage<proto::LayerOptimized>(proto::LayerOptimized&&);
template bool GrpcTransport::sendMessage<proto::GCodeLayer>(proto::GCodeLayer&&);
template bool GrpcTransport::sendMessage<proto::SliceUUID>(proto::SliceUUID&&);
template bool GrpcTransport::sendMessage<proto::PrintTimeMaterialEstimates>(proto::PrintTimeMaterialEstimates&&);
template bool GrpcTransport::sendMessage<proto::InitialExtruder>(proto::InitialExtruder&&);
template bool GrpcTransport::sendMessage<proto::SlicingFinished>(proto::SlicingFinished&&);

std::optional<proto::CuraClientMessage> GrpcTransport::takeNextMessage()
{
    proto::CuraClientMessage received_message;
    if (receive_queue_.receive(received_message))
    {
        return std::nullopt;
    }

    return received_message;
}

ba::awaitable<void> GrpcTransport::handleIncomingMessages(RPC& rpc)
{
    while (true)
    {
        proto::CuraClientMessage incoming_message;
        if (! co_await rpc.read(incoming_message, ba::use_awaitable))
        {
            if (receive_queue_.is_open()) // Means the communication channel was not intentionally closed
            {
                spdlog::error("Error when reading incoming gRPC message");
            }
            shutdown();
            co_return;
        }

        const boost::system::error_code queue_error = co_await receive_queue_.asyncSend(std::move(incoming_message));
        if (queue_error)
        {
            // The queue has been closed, which means we should stop
            co_return;
        }
    }
}

ba::awaitable<void> GrpcTransport::handleSendingMessages(RPC& rpc)
{
    while (true)
    {
        proto::CuraEngineMessage outgoing_message;
        const boost::system::error_code queue_error = co_await send_queue_.asyncReceive(outgoing_message);
        if (queue_error)
        {
            // The queue has been closed, which means we should stop
            co_return;
        }

        if (! co_await rpc.write(outgoing_message, ba::use_awaitable))
        {
            if (send_queue_.is_open()) // Means the communication channel was not intentionally closed
            {
                spdlog::error("Error when sending gRPC message");
            }
            shutdown();
            co_return;
        }
    }
}

ba::awaitable<void> GrpcTransport::runStream()
{
    using ba::use_awaitable;
    using namespace ba::experimental::awaitable_operators;

    RPC rpc{ grpc_context_ };
    {
        std::lock_guard<std::mutex> lock(active_context_mutex_);
        client_context_ = &rpc.context();
    }

    if (! co_await rpc.start(*stub_, use_awaitable))
    {
        spdlog::error("Error when starting gRPC streaming");
        shutdown();
        co_return;
    }

    // Spawns the read and write coroutines independently and wait until they are both completed
    co_await (handleIncomingMessages(rpc) && handleSendingMessages(rpc));

    // Make sure everything is stopped and unblocked, whatever the reason why the coroutines have ended
    shutdown();

    const ::grpc::Status status = co_await rpc.finish(use_awaitable);
    if (! status.ok() && status.error_code() != ::grpc::StatusCode::CANCELLED)
    {
        spdlog::warn("Cura gRPC stream ended unexpectedly: {}", status.error_message());
    }
}

void GrpcTransport::shutdown()
{
    // Close the queues first, which wakes up any waiting coroutine and marks the stop as intentional
    send_queue_.close();
    receive_queue_.close();

    // Then cancel the pending read/write operations. The context is forgotten afterwards, since the RPC object that owns it is about to be destroyed
    {
        std::lock_guard<std::mutex> lock(active_context_mutex_);
        if (client_context_)
        {
            client_context_->TryCancel();
            client_context_ = nullptr;
        }
    }
}

void GrpcTransport::stop()
{
    shutdown();

    // Wait until send and read loops have completed
    if (grpc_thread_.joinable())
    {
        grpc_thread_.join();
    }
}


} // namespace curaengine::communication::grpc
