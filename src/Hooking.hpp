// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
// SPDX-FileCopyrightText: (c) 2026 Sapphire <imsapphire0@gmail.com>
#pragma once

#include <atomic>
#include <memory>
#include <mutex>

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

    MAKE_HOOK(IVRServerDriverHost, TrackedDevicePoseUpdated, void, uint32_t, const vr::DriverPose_t&, uint32_t);

    std::atomic_bool controller_tracking_fallback_enabled_ = false;
    std::atomic_uint64_t ignored_trackers_ = 0;

    struct Pose {
        linalg::vec<double, 3> pos;
        linalg::vec<double, 4> rot;
    };

    std::mutex mutex_;
    Pose left_pose_, right_pose_;
    std::optional<Pose> left_offset_, right_offset_;

#undef MAKE_HOOK

    std::shared_ptr<Logger> logger_;

public:
    /**
     * @brief Initialise hooks.
     *
     * @throws std::system_error error when setting up hooks
     */
    Hooking(std::shared_ptr<Logger> logger, vr::IVRDriverContext* context) noexcept(false);

    bool ControllerTrackingFallbackEnabled() const {
        return controller_tracking_fallback_enabled_;
    }
    /**
     * @brief Control whether we will override tracking of lost controllers.
     */
    void SetControllerTrackingFallbackEnabled(bool enabled) {
        controller_tracking_fallback_enabled_ = enabled;
    }

    /**
     * @brief Update hand pose used for controller tracking fallback.
     */
    void UpdateHandPose(solarxr_protocol::datatypes::BodyPart body_part, solarxr_protocol::datatypes::math::Vec3f pos, solarxr_protocol::datatypes::math::Quat rot);
    /**
     * @brief Update hand bone to raw pose offset.
     */
    void UpdateOffset(solarxr_protocol::datatypes::BodyPart body_part, linalg::vec<double, 3> pos, linalg::vec<double, 4> rot);

    /**
     * @brief Notify that one of our trackers were added, so hooks can ignore it.
     */
    void TrackerAdded(uint32_t tracker_id);

    ~Hooking();
};