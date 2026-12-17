// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#pragma once

#include <Arcus/SocketListener.h>

namespace curaengine::communication::arcus
{

/*
 * Extension of Arcus' ``SocketListener`` class to specialise the message
 * handling for CuraEngine.
 */
class Listener : public Arcus::SocketListener
{
public:
    /*
     * Changes the ``stateChanged`` signal to do nothing.
     */
    void stateChanged(Arcus::SocketState) override;

    /*
     * Changes the ``messageReceived`` signal to do nothing.
     */
    void messageReceived() override;

    /*
     * Log an error when we get one from libArcus.
     */
    void error(const Arcus::Error& error) override;
};

} // namespace curaengine::communication::arcus
