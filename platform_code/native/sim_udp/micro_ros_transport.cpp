// POSIX UDP4 custom transport for Sim MCU (PlatformIO `platform = native`).
// Connects to `micro_ros_agent udp4` (default 127.0.0.1:8888, overridable via
// arguments or SIM_MCU_AGENT_IP / SIM_MCU_AGENT_PORT environment variables).
#include <Arduino.h>
#include <micro_ros_platformio.h>

#include <arpa/inet.h>
#include <cerrno>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

namespace {

struct SimUdpTransportCtx {
    int fd = -1;
    struct sockaddr_in agent_addr{};
};

SimUdpTransportCtx g_sim_udp_ctx;

}  // namespace

extern "C" {

bool platformio_transport_open(struct uxrCustomTransport *transport)
{
    auto *ctx = static_cast<SimUdpTransportCtx *>(transport->args);
    ctx->fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (ctx->fd < 0) {
        std::fprintf(stderr, "[sim_mcu] socket() failed: %s\n", std::strerror(errno));
        return false;
    }
    return true;
}

bool platformio_transport_close(struct uxrCustomTransport *transport)
{
    auto *ctx = static_cast<SimUdpTransportCtx *>(transport->args);
    if (ctx->fd >= 0) {
        ::close(ctx->fd);
        ctx->fd = -1;
    }
    return true;
}

size_t platformio_transport_write(
    struct uxrCustomTransport *transport,
    const uint8_t *buf,
    size_t len,
    uint8_t *err)
{
    auto *ctx = static_cast<SimUdpTransportCtx *>(transport->args);
    ssize_t sent = ::sendto(
        ctx->fd, buf, len, 0,
        reinterpret_cast<const struct sockaddr *>(&ctx->agent_addr),
        sizeof(ctx->agent_addr));
    if (sent < 0) {
        if (err) *err = 1;
        return 0;
    }
    if (err) *err = 0;
    return static_cast<size_t>(sent);
}

size_t platformio_transport_read(
    struct uxrCustomTransport *transport,
    uint8_t *buf,
    size_t len,
    int timeout,
    uint8_t *err)
{
    auto *ctx = static_cast<SimUdpTransportCtx *>(transport->args);
    struct pollfd pfd{};
    pfd.fd = ctx->fd;
    pfd.events = POLLIN;
    int rv = ::poll(&pfd, 1, timeout);
    if (rv <= 0) {
        if (err) *err = (rv < 0) ? 1 : 0;
        return 0;
    }
    ssize_t recvd = ::recvfrom(ctx->fd, buf, len, 0, nullptr, nullptr);
    if (recvd < 0) {
        if (err) *err = 1;
        return 0;
    }
    if (err) *err = 0;
    return static_cast<size_t>(recvd);
}

}  // extern "C"

void set_microros_sim_transports(const char *agent_ip, uint16_t agent_port)
{
    const char *ip = agent_ip;
    if (!ip || !ip[0]) {
        ip = std::getenv("SIM_MCU_AGENT_IP");
    }
    if (!ip || !ip[0]) {
        ip = "127.0.0.1";
    }

    int port = agent_port;
    if (port <= 0) {
        const char *port_str = std::getenv("SIM_MCU_AGENT_PORT");
        port = (port_str && port_str[0]) ? std::atoi(port_str) : 8888;
    }

    std::memset(&g_sim_udp_ctx.agent_addr, 0, sizeof(g_sim_udp_ctx.agent_addr));
    g_sim_udp_ctx.agent_addr.sin_family = AF_INET;
    g_sim_udp_ctx.agent_addr.sin_port = htons(static_cast<uint16_t>(port));
    ::inet_pton(AF_INET, ip, &g_sim_udp_ctx.agent_addr.sin_addr);

    std::fprintf(stderr, "[sim_mcu] UDP4 transport -> %s:%d\n", ip, port);
    rmw_uros_set_custom_transport(
        false,
        &g_sim_udp_ctx,
        platformio_transport_open,
        platformio_transport_close,
        platformio_transport_write,
        platformio_transport_read);
}
