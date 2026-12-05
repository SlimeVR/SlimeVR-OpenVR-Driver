// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
// SPDX-FileCopyrightText: (c) 2026 Sapphire <imsapphire0@gmail.com>
#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <optional>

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
    std::atomic<double> takeover_deadzone_meters_ = 0.20;
    std::atomic_bool takeover_interpolation_ = false;
    std::atomic<double> takeover_interpolation_range_meters_ = 0.50;

    std::atomic_uint64_t ignored_trackers_ = 0;

    using Vec3 = linalg::vec<double, 3>;
    using Quat = linalg::vec<double, 4>;
    struct Pose {
        Vec3 pos;
        Quat rot{ 0.0, 0.0, 0.0, 1.0 };
    };
    struct HandState {
        vr::TrackedDeviceIndex_t device_index_ = vr::k_unTrackedDeviceIndexInvalid;
        // The interface the driver used to update the device pose, nullptr if not taking over
        vr::IVRServerDriverHost* iface_;
        //! Used for interpolation to the new pose, and for calibration of @ref offset_.
        //! If the device has never had a valid pose, this is @ref std::nullopt.
        std::optional<Pose> last_device_pose_;
        Pose bone_pose_;
        std::optional<Pose> offset_;

        HandState() { ClearWorkingData(); }

        /**
         * @brief Clear the stored working data for this hand, e.g. when the active controller
         *        has changed.
         */
        void ClearWorkingData() {
            iface_ = nullptr;
            last_device_pose_.reset();
        }

        //! @ref offset_ must not be @ref std::nullopt.
        Pose GetRawFromBone() const {
            assert(offset_);

            auto rot = linalg::normalize(linalg::qmul(bone_pose_.rot, offset_->rot));
            auto hand_pos = bone_pose_.pos + linalg::qrot(rot, offset_->pos);

            return { hand_pos, rot };
        }

        /**
         * @brief Submit overriden pose for the device if applicable.
         *
         * @param linear_velocity Linear velocity from the hand tracker.
         * @param angular_velocity Angular velocity from the hand tracker.
         */
        void ApplyPoseOverride(std::optional<Vec3> linear_velocity, std::optional<Vec3> angular_velocity) const;
    };

    // Protects the below members.
    std::mutex mutex_;
    HandState left_state_, right_state_;

#undef MAKE_HOOK

    std::shared_ptr<Logger> logger_;

public:
    /**
     * @brief Initialise hooks.
     *
     * @throws std::system_error error when setting up hooks
     */
    Hooking(std::shared_ptr<Logger> logger, vr::IVRDriverContext* context) noexcept(false);
    ~Hooking();

    /**
     * @brief Run per-frame tasks, e.g. refreshing device indices of active controllers.
     */
    void RunFrame();

    bool ControllerTrackingFallbackEnabled() const {
        return controller_tracking_fallback_enabled_;
    }

    /**
     * @brief Notify that some driver settings have been changed.
     */
    void SettingsUpdated(const solarxr_protocol::rpc::DriverSettingsResponse& new_settings);

    /**
     * @brief Update hand pose used for controller tracking fallback for @a body_part.
     */
    void UpdateHandPose(solarxr_protocol::datatypes::BodyPart body_part, Vec3 pos, Quat rot, std::optional<Vec3> linear_velocity, std::optional<Vec3> angular_velocity);
    /**
     * @brief Request to update hand bone to raw pose offset for @a body_part,
     *        using the latest device and bone poses submitted with @ref UpdateHandPose.
     */
    void UpdateOffset(solarxr_protocol::datatypes::BodyPart body_part);
    /**
     * @brief Clear saved fallback offsets and working data.
     */
    void ClearControllerTrackingFallbackData();

    /**
     * @brief Notify hooks that they should ignore tracker @a tracker_id.
     */
    void TrackerAdded(uint32_t tracker_id);
};
