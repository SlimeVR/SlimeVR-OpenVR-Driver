// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
// SPDX-FileCopyrightText: (c) 2026 Sapphire <imsapphire0@gmail.com>
#pragma once

#include <atomic>
#include <chrono>
#include <memory>
#include <mutex>
#include <thread>

#include <linalg.h>
#include <openvr_driver.h>
#include <solarxr_protocol/generated/all_generated.h>

//! Raw function signature of @ref vr::IVRServerDriverHost::TrackedDevicePoseUpdated
using IVRServerDriverHost_TrackedDevicePoseUpdated_t = void(vr::IVRServerDriverHost* _this, uint32_t unWhichDevice, const vr::DriverPose_t& newPose, uint32_t unPoseStructSize);
//! Position of @ref vr::IVRServerDriverHost::TrackedDevicePoseUpdated in the vtable
constexpr uintptr_t IVRServerDriverHost_TrackedDevicePoseUpdated_VtableIdx = 1;

class Logger;
class Hooking {
private:
    // So hooks can access this class
    static inline Hooking* instance_;

#define MAKE_HOOK(CLASS, FUNCTION, RETURN_TYPE, ...)                      \
    static RETURN_TYPE CLASS##_##FUNCTION(vr::CLASS* _this, __VA_ARGS__); \
    CLASS##_##FUNCTION##_t* og_##CLASS##_##FUNCTION##_;

    void** driver_host_vtable;
    MAKE_HOOK(IVRServerDriverHost, TrackedDevicePoseUpdated, void, uint32_t, const vr::DriverPose_t&, uint32_t);

    std::atomic_bool controller_tracking_fallback_enabled_ = false;
    // Used in VRDriver when a reset is taking place
    std::atomic_bool temp_disable_controller_tracking_fallback_ = false;
    std::atomic_uint64_t ignored_trackers_ = 0;

    struct Pose {
        linalg::vec<double, 3> pos;
        linalg::vec<double, 4> rot;
    };
    struct HandState {
        vr::TrackedDeviceIndex_t device_index_ = vr::k_unTrackedDeviceIndexInvalid;
        // The interface the driver used to update the device pose, nullptr if not taking over
        vr::IVRServerDriverHost* iface_;
        std::chrono::steady_clock::time_point lost_since_;
        //! Used for interpolation to the new pose. If we're taking over because the device lost tracking, this is @ref std::nullopt.
        std::optional<Pose> last_device_pose_;
        Pose bone_pose_;
        std::optional<Pose> offset_;

        HandState() { ClearWorkingData(); }

        void ClearWorkingData() {
            iface_ = nullptr;
            lost_since_ = {};
            last_device_pose_.reset();
        }

        //! @ref offset_ must not be @ref std::nullopt.
        Pose GetRawFromBone() const {
            assert(offset_);

            auto rot = linalg::normalize(linalg::qmul(bone_pose_.rot, offset_->rot));
            auto hand_pos = bone_pose_.pos + linalg::qrot(rot, offset_->pos);

            return { hand_pos, rot };
        }
    };

    // Protects the below members.
    std::mutex mutex_;
    HandState left_state_, right_state_;

    std::jthread worker_;

#undef MAKE_HOOK

    std::shared_ptr<Logger> logger_;

private:
    void RunWorker(std::stop_token stop);

public:
    /**
     * @brief Initialise hooks.
     *
     * @throws std::system_error error when setting up hooks
     */
    Hooking(std::shared_ptr<Logger> logger, vr::IVRDriverContext* context) noexcept(false);
    ~Hooking();

    bool ControllerTrackingFallbackEnabled() const {
        return controller_tracking_fallback_enabled_;
    }
    /**
     * @brief Control whether we will override tracking of lost controllers.
     */
    void SetControllerTrackingFallbackEnabled(bool enabled) {
        bool prev = controller_tracking_fallback_enabled_.exchange(enabled);
        //! @todo Ensure this is thread-safe
        if (enabled && !prev) {
            // Just enabled, spawn thread.
            worker_ = std::jthread([this](std::stop_token stop) { return RunWorker(stop); });
        } else if (!enabled && prev) {
            worker_.request_stop();
        }
    }

    void TempDisableControllerTrackingFallback(bool disable) {
        temp_disable_controller_tracking_fallback_ = disable;
        temp_disable_controller_tracking_fallback_.notify_one();
    }

    /**
     * @brief Update hand pose used for controller tracking fallback for @a body_part.
     */
    void UpdateHandPose(solarxr_protocol::datatypes::BodyPart body_part, solarxr_protocol::datatypes::math::Vec3f pos, solarxr_protocol::datatypes::math::Quat rot);
    /**
     * @brief Update hand bone to raw pose offset for @a body_part.
     */
    void UpdateOffset(solarxr_protocol::datatypes::BodyPart body_part, linalg::vec<double, 3> pos, linalg::vec<double, 4> rot);
    /**
     * @brief Clear saved fallback offsets and working data.
     */
    void ClearControllerTrackingFallbackData();

    /**
     * @brief Notify hooks that they should ignore tracker @a tracker_id.
     */
    void TrackerAdded(uint32_t tracker_id);
};
