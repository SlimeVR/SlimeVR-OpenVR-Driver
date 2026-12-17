// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#include "BridgeTransport.hpp"
#include "Endianness.hpp"
#include "Paths.hpp"
#include "Threading.hpp"

#include <chrono>
#include <solarxr_protocol/generated/all_generated.h>
#include <system_error>

#ifdef _WIN32
#include <winerror.h>
#endif

using namespace std::chrono_literals;
namespace fs = std::filesystem;

void BridgeTransport::Stop() {
    if (!thread_.joinable() && !reconnect_thread_.joinable())
        return;
    logger_->Info("Bridge is stopping");
    StopAsync();
    thread_ = std::jthread();
    reconnect_thread_ = std::jthread();
}

void BridgeTransport::StopAsync() {
    thread_.request_stop();
    reconnect_thread_.request_stop();
    cv_.notify_all();
}

fs::path BridgeTransport::GetSocketPath() {
    std::vector<fs::path> paths = {};

    if (const char* dir_override = std::getenv("SLIMEVR_SOCKET_DIR")) {
        paths.push_back(fs::path(dir_override) / SLIMEVR_RPC_SOCKET_NAME);
    }

#ifndef _WIN32
    if (const char* xdg_runtime = std::getenv("XDG_RUNTIME_DIR")) {
        paths.push_back(fs::path(xdg_runtime) / SLIMEVR_RPC_SOCKET_NAME);
    }
    paths.push_back(Paths::GetDataPath() / SLIMEVR_RPC_SOCKET_NAME);
#endif

    std::error_code ec;
    for (auto path : paths) {
        if (fs::exists(path, ec)
#ifdef _WIN32
            || ec.value() == ERROR_CANT_ACCESS_FILE // Windows moment???
#endif
        ) {
            return path;
        }
    }

    return Paths::GetTempPath() / SLIMEVR_RPC_SOCKET_NAME;
}

void BridgeTransport::OnRecv(std::span<uint8_t> event) {
    if (!message_callback_)
        return;

    auto bundle = flatbuffers::GetRoot<solarxr_protocol::MessageBundle>(event.data());

    if (auto data_feed_msgs = bundle->data_feed_msgs()) {
        for (auto msg : *data_feed_msgs) {
            logger_->Trace("Got message DataFeedMessage::{}", EnumNameDataFeedMessage(msg->message_type()));
            message_callback_(msg);
        }
    }
    if (auto rpc_msgs = bundle->rpc_msgs()) {
        for (auto msg : *rpc_msgs) {
            logger_->Debug("Got message RpcMessage::{}", EnumNameRpcMessage(msg->message_type()));
            message_callback_(msg);
        }
    }
    if (auto driver_msgs = bundle->driver_msgs()) {
        for (auto msg : *driver_msgs) {

            // rate-limit SkeletonUpdate logs because they're annoying while debugging ..
            if (msg->message_type() == solarxr_protocol::driver_protocol::DriverMessage::SkeletonUpdate) {
                using namespace std::chrono_literals;

                static std::chrono::steady_clock::time_point last_skeleton_update_time{};
                const auto now = std::chrono::steady_clock::now();
                if (now - last_skeleton_update_time >= 1s) {
                    logger_->Trace("Got message DriverMessage::{} (logging rate-limited)", EnumNameDriverMessage(msg->message_type()));
                    last_skeleton_update_time = now;
                }
            } else {
                logger_->Trace("Got message DriverMessage::{}", EnumNameDriverMessage(msg->message_type()));
            }
            message_callback_(msg);
        }
    }
}

void BridgeTransport::Start() {
    thread_ = std::jthread([this](std::stop_token stop) { return RunThread(stop); });
}

void BridgeTransport::RunThread(std::stop_token stop) {
    std::vector<uint8_t> data;
    data.reserve(0x10000);

    Threading::SetThisThreadName("Bridge RX");

    // Kick off connection.
    ResetConnection();

    while (!stop.stop_requested()) {
        std::shared_lock fd_lock(fd_mutex_);

        if (fd_ == InvalidSocket) [[unlikely]] {
            cv_.wait(fd_lock, stop, [this] { return fd_ != InvalidSocket; });
            if (stop.stop_requested())
                break;
        }

        try {
            ptrdiff_t ret = Poll(fd_, 1ms);
            if (ret == 0) [[likely]] {
                // No data on the socket after timeout
                continue;
            }

            uint32_t msg_len;
            ret = ReadFully(fd_, stop, &msg_len, sizeof(msg_len));
            if (ret == 0) [[unlikely]] {
                throw std::runtime_error("EOF");
            }

            msg_len = ConvertEndianness<std::endian::little>(msg_len);
            // If we get something bigger than this, something's probably up
            if (msg_len > 0x40000) [[unlikely]] {
                throw std::runtime_error(std::format("Got too large message ({} bytes)", msg_len));
            }

            const uint32_t unwrapped_len = msg_len - 4;
            data.reserve(unwrapped_len);

            ret = ReadFully(fd_, stop, data.data(), unwrapped_len);
            if (ret == 0) [[unlikely]] {
                throw std::runtime_error("EOF");
            }

            OnRecv({ data.data(), unwrapped_len });
        } catch (Cancelled&) {
            continue;
        } catch (std::exception& e) {
            logger_->Error("Error on socket: {}", e.what());
            fd_lock.unlock();
            ResetConnection();
        }
    }

    CloseConnectionHandles();
}

void BridgeTransport::ResetConnection() {
    CloseConnectionHandles();

    reconnect_thread_ = std::jthread([this](std::stop_token stop) {
        Threading::SetThisThreadName("Bridge reconnect");

        while (!stop.stop_requested()) {
            try {
                std::unique_lock fd_lock(fd_mutex_);
                CreateConnection();
                assert(fd_ != InvalidSocket);

                cv_.notify_all();

                // connect callback may call a function that needs to block on the fd
                fd_lock.unlock();
                OnConnect();

                return;
            } catch (std::system_error& e) {
                if (last_error_ != e.code()) {
                    logger_->Error("Error when trying to connect: {}", e.what());
                    last_error_ = e.code();
                }
            } catch (std::exception& e) {
                logger_->Error("Error when trying to connect: {}", e.what());
            }

            std::this_thread::sleep_for(100ms);
        }
    });
}

void BridgeTransport::CloseConnectionHandles() {
    std::unique_lock fd_lock(fd_mutex_);
    if (fd_ == InvalidSocket)
        return;

    CloseSocket(fd_);
    OnDisconnect();
    fd_ = InvalidSocket;
}

void BridgeTransport::SendMessage(const flatbuffers::FlatBufferBuilder& fbb) {
    std::shared_lock fd_lock(fd_mutex_);
    if (fd_ == InvalidSocket) [[unlikely]]
        return;

    std::lock_guard write_lock(write_mutex_);

    if (fbb.GetSize() + 4 > std::numeric_limits<uint32_t>::max()) [[unlikely]] {
        logger_->Warn("Skipping send of message (wrapped size larger than 32-bit unsigned integer limit)");
        return;
    }

    const uint32_t size = static_cast<uint32_t>(fbb.GetSize());
    const uint32_t le_wrapped_size = ConvertEndianness<std::endian::little>(size + 4);

    try {
        WriteFully(fd_, &le_wrapped_size, sizeof(le_wrapped_size));
        WriteFully(fd_, fbb.GetBufferPointer(), size);
    } catch (std::exception& e) {
        logger_->Error("Failed to write message: {}", e.what());
    }
}
