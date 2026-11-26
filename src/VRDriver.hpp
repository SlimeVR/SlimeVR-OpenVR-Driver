// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#pragma once
#define NOMINMAX

#include <atomic>
#include <chrono>
#include <filesystem>
#include <memory>
#include <mutex>
#include <optional>
#include <unordered_map>
#include <vector>

#include <openvr_driver.h>

#include <IVRDevice.hpp>

#include <simdjson.h>
#include <solarxr_protocol/generated/all_generated.h>

#include "CoordinateUtils.hpp"
#include "Hooking.hpp"
#include "Logger.hpp"
#include "bridge/BridgeClient.hpp"

namespace SlimeVRDriver {

typedef std::variant<std::monostate, std::string, int, float, bool> SettingsValue;

struct DeviceData {
    bool blacklisted{ false };

    bool sent_add_message{ false };
    solarxr_protocol::datatypes::BodyPart role{ solarxr_protocol::datatypes::BodyPart::NONE };

    std::atomic_uint16_t tracker_id{};
    solarxr_protocol::datatypes::TrackerStatus status{ solarxr_protocol::datatypes::TrackerStatus::DISCONNECTED };
    float last_battery_percentage{ -1.f };
    std::chrono::steady_clock::time_point battery_sent_at{};
};

struct BatteryInfo {
    uint8_t level;
    bool charging;
};

class VRDriver : protected vr::IServerTrackedDeviceProvider {
public:
    // Inherited via IServerTrackedDeviceProvider
    virtual vr::EVRInitError Init(vr::IVRDriverContext* pDriverContext) override;
    virtual void Cleanup() override;
    virtual const char* const* GetInterfaceVersions() override;
    virtual void RunFrame() override;
    virtual bool ShouldBlockStandbyMode() override;
    virtual void EnterStandby() override;
    virtual void LeaveStandby() override;
    virtual ~VRDriver() = default;

    std::vector<std::shared_ptr<IVRDevice>> GetDevices();
    const std::vector<vr::VREvent_t>& GetOpenVREvents();
    std::chrono::milliseconds GetLastFrameTime();
    bool AddDevice(std::shared_ptr<IVRDevice> device);
    SettingsValue GetSettingsValue(std::string key);

    std::optional<UniverseTranslation> GetCurrentUniverse();

private:
    // set to true if initialisation is done, or we're exiting
    // if we're exiting, this will be true and stop tokens will be signaled
    std::atomic_flag steamvr_init_guard_ = ATOMIC_FLAG_INIT;
    // set to true when we have a valid driver connection (handshake was successful), or we're exiting, see above
    std::atomic_flag driver_connection_active_ = ATOMIC_FLAG_INIT;
    std::stop_source stop_source_;

    std::jthread pose_request_thread_;
    void RunPoseRequestThread(std::stop_token stop);

    // Flags to tell hooking to re-calculate hand bone to raw pose offset
    //! @todo Make this less ugly
    bool calculate_raw_pose_offset_next_skeleton_frame_[2]{};
    // Helper to queue up re-enabling of controller tracking fallback, since we do it when DriverSettingsResponse is received
    //! @todo Maybe revisit this later to see if there's a better mechanism..
    void FireDriverSettingsRequest();

    uint64_t body_part_mask_ = 0;
    void OnBridgeMessage(const solarxr_protocol::data_feed::DataFeedMessageHeader* msg);
    void OnBridgeMessage(const solarxr_protocol::rpc::RpcMessageHeader* msg);
    void OnBridgeMessage(const solarxr_protocol::driver_protocol::DriverMessageHeader* msg);
    void OnBridgeMessage(BridgeTransport::MessageHeader&& message);

    solarxr_protocol::datatypes::BodyPart GetRoleForDevice(vr::TrackedDeviceIndex_t index) const;

    std::shared_ptr<Hooking> hooking_ = nullptr;
    std::shared_ptr<BridgeClient> bridge_ = nullptr;
    std::shared_ptr<Logger> logger_ = std::make_shared<Logger>("slimevr-openvr-driver.log");

    std::mutex devices_mutex_;
    std::vector<std::shared_ptr<IVRDevice>> devices_;
    std::unordered_map<solarxr_protocol::datatypes::BodyPart, std::shared_ptr<IVRDevice>> devices_by_role_;
    std::shared_ptr<IVRDevice> GetDevice(solarxr_protocol::datatypes::BodyPart body_part) {
        std::lock_guard lock(devices_mutex_);
        return devices_by_role_.contains(body_part) ? devices_by_role_.at(body_part) : nullptr;
    }

    std::vector<vr::VREvent_t> openvr_events_;

    std::chrono::milliseconds frame_timing_ = std::chrono::milliseconds(16);
    std::chrono::steady_clock::time_point last_frame_time_ = std::chrono::steady_clock::now();
    std::string settings_key_ = "driver_slimevr";

    // Server may send us BoneBatteryUpdate before we create a device, we store them in this map for later when adding devices.
    std::unordered_map<solarxr_protocol::datatypes::BodyPart, BatteryInfo> queued_bone_battery_{};
    std::array<DeviceData, vr::k_unMaxTrackedDeviceCount> feeder_devices_{};

    simdjson::ondemand::parser json_parser_;
    std::optional<std::filesystem::path> default_chap_path_ = std::nullopt;
    // std::map<int, UniverseTranslation> universes;

    vr::ETrackedPropertyError last_universe_error_;
    std::optional<std::pair<uint64_t, UniverseTranslation>> current_universe_ = std::nullopt;
    std::optional<UniverseTranslation> SearchUniverse(const simdjson::padded_string& json, uint64_t target);
    std::optional<UniverseTranslation> SearchUniverses(uint64_t target);
};

} // namespace SlimeVRDriver
