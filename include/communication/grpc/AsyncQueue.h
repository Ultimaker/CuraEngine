// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <cstddef>
#include <utility>

#include <boost/asio/any_io_executor.hpp>
#include <boost/asio/as_tuple.hpp>
#include <boost/asio/awaitable.hpp>
#include <boost/asio/experimental/concurrent_channel.hpp>
#include <boost/asio/use_awaitable.hpp>
#include <boost/asio/use_future.hpp>
#include <boost/system/error_code.hpp>

namespace curaengine::communication::grpc
{

/*!
 * Asynchronous producer/consumer queue (backed by an Asio concurrent channel), which can be used both from regular threads (blocking operations) and from coroutines running in the
 * gRPC context (awaitable operations). All the operations first try to complete immediately, and only wait if the queue is full (when sending) or empty (when receiving).
 * @tparam T The type of the values stored in the queue
 */
template<typename T>
class AsyncQueue
{
public:
    using Error = boost::system::error_code;

    /*!
     * Constructor
     * @param executor The executor on which the waiting operations will be completed
     * @param buffer_size The maximum number of values stored in the queue, if it is full then sending operations wait for some room
     */
    AsyncQueue(const boost::asio::any_io_executor& executor, const size_t buffer_size)
        : queue_(executor, buffer_size)
    {
    }

    /*!
     * Pushes a value to the queue, blocking the calling thread until it has been added if the queue is full
     * @note Must not be called from the thread that runs the gRPC context, see asyncSend()
     * @return The error code, which is set if the queue has been closed
     */
    Error send(T&& value)
    {
        if (queue_.try_send(Error{}, std::move(value)))
        {
            return {};
        }

        const auto [error] = queue_.async_send(Error{}, std::move(value), boost::asio::as_tuple(boost::asio::use_future)).get();
        return error;
    }

    /*!
     * Retrieves a value from the queue, blocking the calling thread until there is one if the queue is empty
     * @note Must not be called from the thread that runs the gRPC context, see asyncReceive()
     * @param value The variable that receives the value
     * @return The error code, which is set if the queue has been closed
     */
    Error receive(T& value)
    {
        Error error;
        if (tryReceive(error, value))
        {
            return error;
        }

        auto [receive_error, received_value] = queue_.async_receive(boost::asio::as_tuple(boost::asio::use_future)).get();
        if (! receive_error)
        {
            value = std::move(received_value);
        }
        return receive_error;
    }

    /*! Awaitable equivalent of send(), to be used from coroutines */
    boost::asio::awaitable<Error> asyncSend(T value)
    {
        if (queue_.try_send(Error{}, std::move(value)))
        {
            co_return Error{};
        }

        const auto [error] = co_await queue_.async_send(Error{}, std::move(value), boost::asio::as_tuple(boost::asio::use_awaitable));
        co_return error;
    }

    /*! Awaitable equivalent of receive(), to be used from coroutines. The given variable must stay valid until the operation is completed. */
    boost::asio::awaitable<Error> asyncReceive(T& value)
    {
        Error error;
        if (tryReceive(error, value))
        {
            co_return error;
        }

        auto [receive_error, received_value] = co_await queue_.async_receive(boost::asio::as_tuple(boost::asio::use_awaitable));
        if (! receive_error)
        {
            value = std::move(received_value);
        }
        co_return receive_error;
    }

    /*! Closes the queue, which wakes up all the pending operations with an error. Can be called several times and from any thread. */
    void close()
    {
        queue_.close();
    }

    /*! @return False if the queue has been closed */
    bool is_open() const
    {
        return queue_.is_open();
    }

private:
    /*! Immediately retrieves a value if there is one available, returns false if not */
    bool tryReceive(Error& error, T& value)
    {
        return queue_.try_receive(
            [&error, &value](const Error& receive_error, T received_value)
            {
                error = receive_error;
                value = std::move(received_value);
            });
    }

    boost::asio::experimental::concurrent_channel<void(Error, T)> queue_;
};

} // namespace curaengine::communication::grpc
