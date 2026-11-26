// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#pragma once

#include <atomic>
#include <memory>
#include <string>

#include "IVRDevice.hpp"
#include <openvr_driver.h>
#include <solarxr_protocol/generated/all_generated.h>

#include "Hooking.hpp"
#include "Logger.hpp"

namespace SlimeVRDriver {

class TrackerDevice : public IVRDevice {
public:
    TrackerDevice(std::shared_ptr<Logger> logger, std::shared_ptr<Hooking> hooking, std::string serial, solarxr_protocol::datatypes::BodyPart body_part);
    ~TrackerDevice() = default;

    // Inherited via IVRDevice
    virtual solarxr_protocol::datatypes::BodyPart GetBodyPart() override;
    virtual std::string GetSerial() override;
    virtual void Update() override;
    virtual vr::TrackedDeviceIndex_t GetDeviceIndex() override;
    virtual DeviceType GetDeviceType() override;
    virtual void UpdatePose(const solarxr_protocol::datatypes::math::Quat* orientation,
                            const solarxr_protocol::datatypes::math::Vec3f* position,
                            const solarxr_protocol::datatypes::math::Vec3f* linear_velocity,
                            const solarxr_protocol::datatypes::math::Vec3f* angular_velocity) override;
    virtual void UpdateStatus(solarxr_protocol::datatypes::TrackerStatus status) override;
    virtual void UpdateBattery(float battery_percentage, bool charging) override;

    // Inherited via ITrackedDeviceServerDriver
    virtual vr::EVRInitError Activate(uint32_t unObjectId) override;
    virtual void Deactivate() override;
    virtual void EnterStandby() override;
    virtual void* GetComponent(const char* pchComponentNameAndVersion) override;
    virtual void DebugRequest(const char* pchRequest, char* pchResponseBuffer, uint32_t unResponseBufferSize) override;

private:
    std::shared_ptr<Logger> logger_;
    std::shared_ptr<Hooking> hooking_;

    std::atomic<vr::TrackedDeviceIndex_t> device_index_ = vr::k_unTrackedDeviceIndexInvalid;
    std::string serial_;

    solarxr_protocol::datatypes::BodyPart body_part_;

    solarxr_protocol::datatypes::TrackerStatus status_ = solarxr_protocol::datatypes::TrackerStatus::DISCONNECTED;
    vr::DriverPose_t last_pose_ = IVRDevice::MakeDefaultPose();

    bool did_vibrate_ = false;
    float vibrate_anim_state_ = 0.f;

    vr::VRInputComponentHandle_t haptic_component_ = 0;
    vr::VRInputComponentHandle_t system_click_component_ = 0;
    vr::VRInputComponentHandle_t system_touch_component_ = 0;
};

} // namespace SlimeVRDriver
