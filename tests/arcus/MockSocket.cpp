// Copyright (c) 2026 UltiMaker
// CuraEngine is released under the terms of the AGPLv3 or higher.

#include "MockSocket.h"

namespace curaengine
{

MockSocket::MockSocket() = default;

void MockSocket::connect(const std::string& address, uint16_t port)
{ /* Do nothing. */
}
void MockSocket::listen(const std::string& address, uint16_t port)
{ /* Do nothing. */
}
void MockSocket::close()
{ /* Do nothing. */
}
void MockSocket::reset()
{ /* Do nothing. */
}

bool MockSocket::sendMessage(Arcus::MessagePtr message)
{
    sent_messages.push_back(message);
    return true;
}

Arcus::MessagePtr MockSocket::takeNextMessage()
{
    if (received_messages.empty())
    {
        return nullptr; // Like a real socket that has been closed
    }

    Arcus::MessagePtr result = received_messages.front();
    received_messages.pop_front();
    return result;
}

void MockSocket::pushMessageToReceivedQueue(Arcus::MessagePtr message)
{
    received_messages.push_back(message);
}

Arcus::MessagePtr MockSocket::popMessageFromSendQueue()
{
    Arcus::MessagePtr result = sent_messages.front();
    sent_messages.pop_front();
    return result;
}

} // namespace curaengine
