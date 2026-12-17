// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher

#include "communication/arcus/Listener.h"

#include <Arcus/Error.h>

#include <spdlog/spdlog.h>

namespace curaengine::communication::arcus
{

void Listener::stateChanged(Arcus::SocketState)
{
    // Do nothing.
}

void Listener::messageReceived()
{
    // Do nothing.
}

void Listener::error(const Arcus::Error& error)
{
    if (error.getErrorCode() == Arcus::ErrorCode::Debug)
    {
        spdlog::debug("{}", error.getErrorMessage());
    }
    else
    {
        spdlog::error("{}", error.getErrorMessage());
    }
}

} // namespace curaengine::communication::arcus
