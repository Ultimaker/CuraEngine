// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "communication/grpc/GrpcEnvironment.h"

#include <array>
#include <cerrno>
#include <cstdlib>

#include <grpc/impl/channel_arg_names.h>
#include <spdlog/details/os.h>
#include <spdlog/spdlog.h>

namespace curaengine::communication::grpc::environment
{

namespace
{

struct ChannelArgumentVariable
{
    const char* variable; //!< The name of the environment variable
    const char* argument; //!< The name of the gRPC channel argument that is set from the variable
};

// Keep this list in sync with the one in Uranium/UM/Backend/GrpcBackendServer.py, so that both sides of the communication can be tuned the same way
constexpr std::array channel_argument_variables = {
    ChannelArgumentVariable{ "CURA_GRPC_HTTP2_LOOKAHEAD_BYTES", GRPC_ARG_HTTP2_STREAM_LOOKAHEAD_BYTES },
    ChannelArgumentVariable{ "CURA_GRPC_HTTP2_BDP_PROBE", GRPC_ARG_HTTP2_BDP_PROBE },
    ChannelArgumentVariable{ "CURA_GRPC_HTTP2_WRITE_BUFFER_SIZE", GRPC_ARG_HTTP2_WRITE_BUFFER_SIZE },
    ChannelArgumentVariable{ "CURA_GRPC_HTTP2_MAX_FRAME_SIZE", GRPC_ARG_HTTP2_MAX_FRAME_SIZE },
    ChannelArgumentVariable{ "CURA_GRPC_TCP_READ_CHUNK_SIZE", GRPC_ARG_TCP_READ_CHUNK_SIZE },
    ChannelArgumentVariable{ "CURA_GRPC_TCP_MIN_READ_CHUNK_SIZE", GRPC_ARG_TCP_MIN_READ_CHUNK_SIZE },
    ChannelArgumentVariable{ "CURA_GRPC_TCP_MAX_READ_CHUNK_SIZE", GRPC_ARG_TCP_MAX_READ_CHUNK_SIZE },
    ChannelArgumentVariable{ "CURA_GRPC_TCP_RECEIVE_BUFFER_SIZE", GRPC_ARG_TCP_RECEIVE_BUFFER_SIZE },
    ChannelArgumentVariable{ "CURA_GRPC_MINIMAL_STACK", GRPC_ARG_MINIMAL_STACK },
};

} // namespace

std::optional<long long> getInteger(const std::string& name)
{
    const std::string text = spdlog::details::os::getenv(name.c_str());
    if (text.empty())
    {
        return std::nullopt;
    }

    char* end = nullptr;
    errno = 0;
    const long long value = std::strtoll(text.c_str(), &end, 10);
    if (errno != 0 || end == text.c_str() || *end != '\0' || value < 0)
    {
        spdlog::warn("Ignoring the environment variable {}, '{}' is not a valid non-negative integer", name, text);
        return std::nullopt;
    }

    return value;
}

size_t getQueueSize(const std::string& name, const size_t default_size)
{
    if (const auto value = getInteger(name))
    {
        spdlog::info("Using {} = {}", name, *value);
        return static_cast<size_t>(*value);
    }

    return default_size;
}

void applyChannelArguments(::grpc::ChannelArguments& arguments)
{
    if (const auto value = getInteger(max_message_size_variable))
    {
        spdlog::info("Using {} = {}", max_message_size_variable, *value);
        arguments.SetMaxReceiveMessageSize(static_cast<int>(*value));
        arguments.SetMaxSendMessageSize(static_cast<int>(*value));
    }

    for (const auto& [variable, argument] : channel_argument_variables)
    {
        if (const auto value = getInteger(variable))
        {
            spdlog::info("Using {} = {} for the gRPC channel argument {}", variable, *value, argument);
            arguments.SetInt(argument, static_cast<int>(*value));
        }
    }
}

} // namespace curaengine::communication::grpc::environment
