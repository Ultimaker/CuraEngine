// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <grpcpp/grpcpp.h>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>

#include <agrpc/asio_grpc.hpp>
#include <boost/asio/awaitable.hpp>

#include "Cura.grpc.pb.h"
#include "communication/grpc/AsyncQueue.h"

namespace curaengine::communication::grpc
{

/*!
 * Class that handles the asynchronous sending and receiving of protobuf messages through a gRPC communication channel
 */
class GrpcTransport
{
public:
    /*!
     * Constructor, which immediately tries to connect to the given endpoint
     * @param endpoint The endpoint to connect to, which should be something like "127.0.0.1:49674"
     * @param arguments Extra arguments to be used for the channel
     */
    GrpcTransport(const std::string& endpoint, const ::grpc::ChannelArguments& arguments);

    /*!
     * Makes sures the communication channel is properly connected and start the messages receiving and sending thread
     * @return True if the communication channel is properly connected
     */
    bool connect();

    /*!
     * Send a message to the remote server
     * @param message The message to be sent
     * @return True if the message could be sent, false otherwise
     * @note The message is not sent immediately but pushed to the queue for later sending
     */
    template<typename Message>
    bool sendMessage(Message&& message);

    /*!
     * Blocks until a message has been received and returns it
     * @return The received message, or is nullopt if no more message can be received
     */
    std::optional<::cura::proto::CuraClientMessage> takeNextMessage();

    /*! Gently stop the communication with the remote gRPC server */
    void stop();

private:
    using RPC = agrpc::ClientRPC<&::cura::proto::CuraEngineCommunication::Stub::PrepareAsyncCommunicate>;

    // The queues are asynchronous producer/consumer queues. If their buffer happen to be full, they will block until the message can be finally added,
    // so there is no data loss anyway, but the buffer size should be fine-tuned to be large enough to allow a smooth messages stream without overwhelming the memory.
    // Those are the default sizes, which can be overridden using the CURA_GRPC_SEND_QUEUE_SIZE and CURA_GRPC_RECEIVE_QUEUE_SIZE environment variables.
    static constexpr size_t default_send_queue_buffer_size
        = 8; // Sent messages can take a large amount of memory, and sending them is very fast, so we keep the buffer size very low.
    static constexpr size_t default_receive_queue_buffer_size = 2; // Received messages can be huge (contain a whole 3D model), so keep the buffer even smaller.

    /*!
     * Stops all the communication immediately: cancels the pending gRPC operations and closes the queues, which unblocks any caller of sendMessage() and takeNextMessage().
     * Can safely be called several times and from any thread.
     */
    void shutdown();

    /*! Main coroutine that handles the sending and receiving of messages */
    boost::asio::awaitable<void> runStream();

    /*! Secondary coroutine that handles the receiving of messages when there are some available */
    boost::asio::awaitable<void> handleIncomingMessages(RPC& rpc);

    /*! Secondary coroutine that handles the sending of messages when there are some available */
    boost::asio::awaitable<void> handleSendingMessages(RPC& rpc);

    std::shared_ptr<::grpc::Channel> channel_; //!< The gPRC communication channel
    std::unique_ptr<::cura::proto::CuraEngineCommunication::Stub> stub_; //!< The object that connects the channel with the protobuf service
    agrpc::GrpcContext grpc_context_; //!< The asio-gRPC event pump that runs the data transmission and waking up of coroutines
    std::thread grpc_thread_; //!< The thread in which the gRPC communication is processed
    std::mutex active_context_mutex_; //!< Mutex around the client_context_ variable
    ::grpc::ClientContext* client_context_{ nullptr }; //!< The context that contains the current connection to the server
    //!< The asynchronous producer/consumer queue containing the messages to be sent
    AsyncQueue<::cura::proto::CuraEngineMessage> send_queue_;
    //!< The asynchronous producer/consumer queue containing the received messages
    AsyncQueue<::cura::proto::CuraClientMessage> receive_queue_;
};

} // namespace curaengine::communication::grpc
