// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <cstddef>
#include <optional>
#include <string>

#include <grpcpp/grpcpp.h>

namespace curaengine::communication::grpc::environment
{

/*!
 * Environment variables that allow to fine-tune the gRPC transport without rebuilding anything, in order to compare the performance of different settings.
 * They are all optional, when one is not defined the default value is used. The engine inherits the environment of Cura, so defining them once before starting Cura is enough
 * to apply the same values on both sides of the communication. See the README.md of the Cura protocol for the full list.
 *
 * Variables that map to a gRPC channel argument (e.g. CURA_GRPC_HTTP2_LOOKAHEAD_BYTES) are applied by applyChannelArguments(), the other ones are read explicitly.
 */

/*! Name of the variable that sets the maximum size of the messages, in bytes */
inline constexpr const char* max_message_size_variable = "CURA_GRPC_MAX_MESSAGE_SIZE";

/*! Name of the variable that sets the maximum number of messages waiting to be sent to the front-end */
inline constexpr const char* send_queue_size_variable = "CURA_GRPC_SEND_QUEUE_SIZE";

/*! Name of the variable that sets the maximum number of received messages waiting to be processed */
inline constexpr const char* receive_queue_size_variable = "CURA_GRPC_RECEIVE_QUEUE_SIZE";

/*!
 * Reads an integer from an environment variable
 * @param name The name of the environment variable
 * @return The value, or nullopt if the variable is not defined or is not a valid non-negative integer (in which case a warning is logged)
 */
std::optional<long long> getInteger(const std::string& name);

/*!
 * Reads the size of a queue from an environment variable
 * @param name The name of the environment variable
 * @param default_size The size to use if the variable is not defined or not valid
 */
size_t getQueueSize(const std::string& name, size_t default_size);

/*! Sets the gRPC channel arguments that are defined in the environment variables */
void applyChannelArguments(::grpc::ChannelArguments& arguments);

} // namespace curaengine::communication::grpc::environment
