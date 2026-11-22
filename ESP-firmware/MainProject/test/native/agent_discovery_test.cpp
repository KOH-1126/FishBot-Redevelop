#include "AgentDiscovery.hpp"
#include <cassert>
#include <cstring>

int main() {
    uint8_t request[AgentDiscovery::requestSize];
    AgentDiscovery::request(request, 0, 0x12345678);
    const uint8_t expected[] = {'F', 'B', 'R', 'Q', 1, 0, 0x12, 0x34, 0x56, 0x78};
    assert(std::memcmp(request, expected, sizeof(expected)) == 0);
    uint8_t reply[] = {'F', 'B', 'R', 'A', 1, 0, 0x12, 0x34, 0x56, 0x78, 0x22, 0xb8};
    uint16_t port = 9999;
    assert(AgentDiscovery::reply(reply, sizeof(reply), 0, 0x12345678, port));
    assert(port == 8888);
    port = 9999;
    assert(!AgentDiscovery::reply(reply, sizeof(reply)-1, 0, 0x12345678, port));
    assert(!AgentDiscovery::reply(reply, sizeof(reply)+1, 0, 0x12345678, port));
    assert(!AgentDiscovery::reply(reply, sizeof(reply), 1, 0x12345678, port));
    assert(!AgentDiscovery::reply(reply, sizeof(reply), 0, 0x12345679, port));
    assert(!AgentDiscovery::reply(reply, sizeof(reply), 0, 0, port));
    assert(port == 9999); // Failed replies must not replace the selected port.
    reply[4] = 2;
    assert(!AgentDiscovery::reply(reply, sizeof(reply), 0, 0x12345678, port));
    reply[4] = 1;
    reply[0] = 'X';
    assert(!AgentDiscovery::reply(reply, sizeof(reply), 0, 0x12345678, port));
    reply[0] = 'F';
    reply[10] = reply[11] = 0;
    assert(!AgentDiscovery::reply(reply, sizeof(reply), 0, 0x12345678, port));
    reply[10] = 0x49; reply[11] = 0xc8;
    assert(AgentDiscovery::reply(reply, sizeof(reply), 0, 0x12345678, port));
    assert(port == 18888); // No hard-coded Agent data port in the reply parser.
}
