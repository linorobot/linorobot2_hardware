#ifndef SIM_MCU_MICRO_ROS_PLATFORMIO_H
#define SIM_MCU_MICRO_ROS_PLATFORMIO_H

#include <Arduino.h>
#include <rmw_microros/rmw_microros.h>
#include <uxr/client/profile/transport/custom/custom_transport.h>

#include <arpa/inet.h>
#include <cerrno>
#include <cstdlib>
#include <cstring>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

struct micro_ros_agent_locator
{
    IPAddress address;
    uint16_t port;
};

namespace sim_mcu_udp
{
inline int &sock_fd()
{
    static int fd = -1;
    return fd;
}
inline struct sockaddr_in &peer_addr()
{
    static struct sockaddr_in addr{};
    return addr;
}
inline IPAddress envAgentIP()
{
    IPAddress ip(127, 0, 0, 1);
    const char *s = std::getenv("SIM_MCU_AGENT_IP");
    if (s && *s) ip.fromString(s);
    return ip;
}
inline uint16_t envAgentPort()
{
    const char *s = std::getenv("SIM_MCU_AGENT_PORT");
    if (s && *s)
    {
        int p = std::atoi(s);
        if (p > 0 && p <= 65535) return (uint16_t)p;
    }
    return 8888;
}
}  // namespace sim_mcu_udp

#ifndef AGENT_IP
#define AGENT_IP (sim_mcu_udp::envAgentIP())
#endif
#ifndef AGENT_PORT
#define AGENT_PORT (sim_mcu_udp::envAgentPort())
#endif

extern "C" {

inline bool platformio_transport_open(struct uxrCustomTransport * /*transport*/)
{
    int &fd = sim_mcu_udp::sock_fd();
    if (fd >= 0) { ::close(fd); fd = -1; }
    fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC, 0);
    if (fd < 0) return false;
    IPAddress ip = sim_mcu_udp::envAgentIP();
    uint16_t port = sim_mcu_udp::envAgentPort();
    struct sockaddr_in &dst = sim_mcu_udp::peer_addr();
    std::memset(&dst, 0, sizeof(dst));
    dst.sin_family = AF_INET;
    dst.sin_addr.s_addr = ip.asNetworkOrder();
    dst.sin_port = htons(port);
    return true;
}

inline bool platformio_transport_close(struct uxrCustomTransport * /*transport*/)
{
    int &fd = sim_mcu_udp::sock_fd();
    if (fd >= 0) { ::close(fd); fd = -1; }
    return true;
}

inline size_t platformio_transport_write(
    struct uxrCustomTransport * /*transport*/,
    const uint8_t *buf, size_t len, uint8_t *errcode)
{
    int fd = sim_mcu_udp::sock_fd();
    if (fd < 0) { *errcode = 1; return 0; }
    const struct sockaddr_in &dst = sim_mcu_udp::peer_addr();
    ssize_t n = ::sendto(fd, buf, len, 0, (const struct sockaddr *)&dst, sizeof(dst));
    if (n < 0) { *errcode = 1; return 0; }
    *errcode = 0;
    return (size_t)n;
}

inline size_t platformio_transport_read(
    struct uxrCustomTransport * /*transport*/,
    uint8_t *buf, size_t len, int timeout, uint8_t *errcode)
{
    int fd = sim_mcu_udp::sock_fd();
    if (fd < 0) { *errcode = 1; return 0; }
    struct pollfd pfd{};
    pfd.fd = fd;
    pfd.events = POLLIN;
    int r = ::poll(&pfd, 1, timeout);
    if (r <= 0) { *errcode = 0; return 0; }
    ssize_t n = ::recvfrom(fd, buf, len, 0, nullptr, nullptr);
    if (n < 0) { *errcode = 1; return 0; }
    *errcode = 0;
    return (size_t)n;
}

}  // extern "C"

#endif
