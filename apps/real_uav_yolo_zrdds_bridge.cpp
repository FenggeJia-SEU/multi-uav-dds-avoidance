#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <winsock2.h>
#include <ws2tcpip.h>
#include <windows.h>

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstdlib>
#include <iostream>
#include <limits>
#include <memory>
#include <stdexcept>
#include <string>

#include "multi_uav/communication/ZrddsCommunication.hpp"
#include "multi_uav/platform/RealUavRuntimeDefaults.hpp"
#include "multi_uav/platform/RealUavUdpObjectDetectionIngress.hpp"

namespace
{
std::atomic<bool> running(true);

BOOL WINAPI consoleHandler(DWORD signal)
{
    if (signal == CTRL_C_EVENT || signal == CTRL_BREAK_EVENT ||
        signal == CTRL_CLOSE_EVENT)
    {
        running.store(false);
        return TRUE;
    }
    return FALSE;
}

struct Options
{
    std::uint32_t domain_id =
        multi_uav::platform::kDefaultRealUavDdsDomainId;
    multi_uav::core::UavId source_id = 0;
    std::string listen_address = "0.0.0.0";
    std::uint16_t listen_port = 15011;
    std::string trusted_sender_address;
};

std::uint64_t parseUnsigned(const std::string& text, const char* name)
{
    std::size_t parsed = 0;
    unsigned long long value = 0;
    try { value = std::stoull(text, &parsed, 10); }
    catch (const std::exception&) { throw std::runtime_error(std::string("invalid ") + name); }
    if (parsed != text.size()) throw std::runtime_error(std::string("invalid ") + name);
    return static_cast<std::uint64_t>(value);
}

void usage()
{
    std::cout
        << "Validated YOLO UDP -> ZRDDS OBJECT_DETECTION bridge.\n\n"
        << "Options:\n"
        << "  --source-id <uint32>          camera/UAV identity (required)\n"
        << "  --trusted-sender <IPv4>       Raspberry Pi address (required)\n"
        << "  --domain-id <0..230>          DDS domain (default 80)\n"
        << "  --listen-address <IPv4>       bind address (default 0.0.0.0)\n"
        << "  --listen-port <1..65535>      UDP port (default 15011)\n"
        << "  --help                        show this message\n";
}

Options parseOptions(int argc, char** argv)
{
    Options result;
    for (int index = 1; index < argc; ++index)
    {
        const std::string argument(argv[index]);
        if (argument == "--help") { usage(); std::exit(0); }
        if (index + 1 >= argc) throw std::runtime_error("missing value for " + argument);
        const std::string value(argv[++index]);
        if (argument == "--listen-address") result.listen_address = value;
        else if (argument == "--trusted-sender") result.trusted_sender_address = value;
        else
        {
            const std::uint64_t parsed = parseUnsigned(value, argument.c_str());
            if (argument == "--source-id")
            {
                if (parsed == 0 || parsed > (std::numeric_limits<std::uint32_t>::max)())
                    throw std::runtime_error("--source-id must be a non-zero uint32");
                result.source_id = static_cast<multi_uav::core::UavId>(parsed);
            }
            else if (argument == "--domain-id")
            {
                if (parsed > multi_uav::platform::kMaximumRealUavDdsDomainId)
                    throw std::runtime_error("--domain-id must be in [0, 230]");
                result.domain_id = static_cast<std::uint32_t>(parsed);
            }
            else if (argument == "--listen-port")
            {
                if (parsed == 0 || parsed > 65535)
                    throw std::runtime_error("--listen-port must be in [1, 65535]");
                result.listen_port = static_cast<std::uint16_t>(parsed);
            }
            else throw std::runtime_error("unknown option: " + argument);
        }
    }
    if (result.source_id == 0) throw std::runtime_error("--source-id is required");
    if (result.trusted_sender_address.empty())
        throw std::runtime_error("--trusted-sender is required");
    return result;
}

multi_uav::core::TimestampMs wallClockMs()
{
    return static_cast<multi_uav::core::TimestampMs>(
        std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::system_clock::now().time_since_epoch()).count());
}
}

int main(int argc, char** argv)
{
    SOCKET handle = INVALID_SOCKET;
    bool winsock_started = false;
    std::unique_ptr<multi_uav::communication::ZrddsCommunication> endpoint;
    try
    {
        const Options options = parseOptions(argc, argv);
        WSADATA data;
        if (WSAStartup(MAKEWORD(2, 2), &data) != 0)
            throw std::runtime_error("WSAStartup failed");
        winsock_started = true;
        handle = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
        if (handle == INVALID_SOCKET) throw std::runtime_error("UDP socket creation failed");
        DWORD timeout_ms = 200;
        setsockopt(handle, SOL_SOCKET, SO_RCVTIMEO,
            reinterpret_cast<const char*>(&timeout_ms), sizeof(timeout_ms));
        sockaddr_in local = {};
        local.sin_family = AF_INET;
        local.sin_port = htons(options.listen_port);
        if (InetPtonA(AF_INET, options.listen_address.c_str(), &local.sin_addr) != 1)
            throw std::runtime_error("invalid listen IPv4 address");
        in_addr trusted = {};
        if (InetPtonA(AF_INET, options.trusted_sender_address.c_str(), &trusted) != 1)
            throw std::runtime_error("invalid trusted-sender IPv4 address");
        if (bind(handle, reinterpret_cast<const sockaddr*>(&local), sizeof(local)) == SOCKET_ERROR)
            throw std::runtime_error("UDP bind failed");

        endpoint.reset(new multi_uav::communication::ZrddsCommunication(options.domain_id));
        if (!endpoint->start(options.source_id))
            throw std::runtime_error("ZRDDS start failed");
        multi_uav::platform::RealUavUdpObjectDetectionIngressConfig config;
        config.expected_source_id = options.source_id;
        multi_uav::platform::RealUavUdpObjectDetectionIngress ingress(
            config, *endpoint);
        SetConsoleCtrlHandler(consoleHandler, TRUE);
        std::cout << "[YOLO-BRIDGE] listening=" << options.listen_address << ':'
                  << options.listen_port << " trusted_sender="
                  << options.trusted_sender_address << " source="
                  << options.source_id << " domain=" << options.domain_id
                  << " command_output=disabled" << std::endl;
        std::uint64_t accepted = 0;
        std::uint64_t rejected = 0;
        char buffer[1024];
        while (running.load())
        {
            sockaddr_in remote = {};
            int remote_size = sizeof(remote);
            const int received = recvfrom(handle, buffer, sizeof(buffer), 0,
                reinterpret_cast<sockaddr*>(&remote), &remote_size);
            if (received == SOCKET_ERROR)
            {
                const int error = WSAGetLastError();
                if (error == WSAETIMEDOUT || error == WSAEWOULDBLOCK) continue;
                throw std::runtime_error("UDP receive failed");
            }
            if (remote.sin_family != AF_INET || remote.sin_addr.s_addr != trusted.s_addr)
            {
                ++rejected;
                continue;
            }
            const auto status = ingress.processDatagram(
                buffer, static_cast<std::size_t>(received), wallClockMs());
            if (status == multi_uav::platform::RealUavUdpObjectDetectionIngressStatus::Accepted)
                ++accepted;
            else
            {
                ++rejected;
                if (rejected == 1 || rejected % 100 == 0)
                    std::cerr << "[YOLO-BRIDGE] rejected="
                              << multi_uav::platform::toString(status)
                              << " total=" << rejected << std::endl;
            }
        }
        endpoint->stop();
        endpoint.reset();
        closesocket(handle);
        WSACleanup();
        std::cout << "[YOLO-BRIDGE] stopped accepted=" << accepted
                  << " rejected=" << rejected << std::endl;
        return 0;
    }
    catch (const std::exception& error)
    {
        if (endpoint) endpoint->stop();
        if (handle != INVALID_SOCKET) closesocket(handle);
        if (winsock_started) WSACleanup();
        std::cerr << "[YOLO-BRIDGE] " << error.what() << std::endl;
        usage();
        return 2;
    }
}
