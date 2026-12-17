// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#include "BridgeClient.hpp"
#include "bridge/BridgeTransport.hpp"

#include <string_view>
#include <system_error>

void BridgeClient::CreateConnection() {
    Socket fd = socket(AF_UNIX, SOCK_STREAM, 0);
    if (fd == InvalidSocket) {
        int err = GetLastSocketError();
        throw std::system_error(err, std::system_category(), "socket() failed");
    }

    struct sockaddr_un addr{
        .sun_family = AF_UNIX,
    };

    auto try_socket_path = [&](const std::u8string_view& path) {
        // Unix sockets in the abstract namespace start with a null character
        auto display_path = path.starts_with(u8'\0') ? path.substr(1) : path;
        //! @todo I don't like this cast, but it should (?) be safe when outputting to UTF-8 sink
        logger_->Debug("Trying to connect to socket '{}'", reinterpret_cast<const char*>(display_path.data()));

        if (path.size() > std::size(addr.sun_path) - 1) {
            throw std::runtime_error("Socket path too long to fit in sun_path");
        }
        std::ranges::fill(addr.sun_path, '\0');
        memcpy(addr.sun_path, path.data(), path.size());

        int ret = connect(fd, reinterpret_cast<const struct sockaddr*>(&addr), offsetof(decltype(addr), sun_path) + path.size());
        if (ret == SocketError) {
            int err = GetLastSocketError();
            throw std::system_error(err, std::system_category(), "connect() failed");
        }

        //! @todo I don't like this cast, but it should (?) be safe when outputting to UTF-8 sink
        logger_->Info("Connected to '{}'", reinterpret_cast<const char*>(display_path.data()));

        ret = SetNonBlocking(fd);
        if (ret == SocketError) {
            int err = GetLastSocketError();
            logger_->Warn("Failed to set socket into non-blocking mode: {}", std::error_code(err, std::system_category()).message());
        }
    };

#ifdef __linux__
    try {
        // Try abstract path first.
        constexpr char8_t socket_name[] = u8"\0" SLIMEVR_RPC_SOCKET_NAME;
        try_socket_path({ socket_name, std::size(socket_name) - 1 });
    } catch (std::exception& e) {
        logger_->Debug("Failed to connect to abstract socket: {}", e.what());
        // Then try filesystem-backed path.
        try {
            try_socket_path(GetSocketPath().u8string());
        } catch (...) {
            CloseSocket(fd);
            throw;
        }
    }
#else
    try {
        try_socket_path(GetSocketPath().u8string());
    } catch (...) {
        CloseSocket(fd);
        throw;
    }
#endif

    // Success
    fd_ = fd;
}
