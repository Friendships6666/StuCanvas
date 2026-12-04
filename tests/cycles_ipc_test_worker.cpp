#include "../src/cycles_ipc_protocol.h"

#include <chrono>
#include <csignal>
#include <sys/socket.h>
#include <thread>
#include <unistd.h>

int main() {
    using namespace stucanvas::cycles_ipc;
    constexpr int socket = 3;
    RenderRequestHeader request{};
    if (::recv(socket, &request, sizeof(request), MSG_WAITALL) != sizeof(request) ||
        request.magic != kIpcMagic || request.version != kIpcVersion) return 1;
    if (request.samples == 1U) {
        ::kill(::getppid(), SIGUSR1);
        for (;;) ::pause();
    }

    RenderReply reply{};
    reply.status = kStatusGpuUnavailable;
    if (request.samples == 4U) {
        reply.status = 0U;
        reply.activeDeviceKind = 3U; // Deliberate non-GPU reply from a test worker.
        reply.width = request.width;
        reply.height = request.height;
    }
    if (request.samples == 2U) {
        const auto* bytes = reinterpret_cast<const char*>(&reply);
        // Each fragment arrives before the per-read timeout, but not within a single overall deadline.
        for (std::size_t offset = 0; offset < sizeof(reply); ++offset) {
            if (::send(socket, bytes + offset, 1, MSG_NOSIGNAL) != 1) break;
            std::this_thread::sleep_for(std::chrono::milliseconds(100));
        }
    } else if (::send(socket, &reply, sizeof(reply), MSG_NOSIGNAL) != sizeof(reply)) {
        return 1;
    }
    return 0;
}
