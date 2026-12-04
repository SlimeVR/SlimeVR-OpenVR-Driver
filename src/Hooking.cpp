// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
// SPDX-FileCopyrightText: (c) 2026 Sapphire <imsapphire0@gmail.com>
#include "Hooking.hpp"
#include "DriverFactory.hpp"
#include "Logger.hpp"
#include "PreciseSleeper.hpp"
#include "Threading.hpp"

#include <atomic>
#include <chrono>
#include <functional>
#include <numbers>
#include <system_error>
#include <utility>

#ifdef _WIN32
#define WIN32_LEAN_AND_MEAN
#define NOMINMAX
#include <Windows.h>
#else // !defined(_WIN32)
#include <type_traits>

#include <sys/mman.h>
#include <unistd.h>
#endif // !defined(_WIN32)

//! Enable this if you need to debug the application of pose transformations in the TrackedDevicePoseUpdated hook.
//! When enabled, does some hackery to directly use our computed standing pose as the override pose for the device.
constexpr bool DEBUGGING_POSE_TRANSFORMS = false;
constexpr auto WORKER_THREAD_INTERVAL = std::chrono::milliseconds(2);

// Utilities internal to this TU.
namespace {

#ifdef _WIN32
void UnprotectVtable(void** vtable, std::function<void()> callback) {
    // OpenVR's interfaces shouldn't have too large vtables, this should be safe.
    constexpr size_t vtable_size = 64 * sizeof(*vtable);

#define WIN32_CHECK(R)                                                                     \
    do {                                                                                   \
        if (R == 0) {                                                                      \
            throw std::system_error(GetLastError(), std::system_category(), #R " failed"); \
        }                                                                                  \
    } while (false);

    DWORD old_protect, _dummy;
    // VirtualProtect changes the protection of the whole page the memory address is in,
    // so no need to compute page size and do alignment ourselves!
    WIN32_CHECK(VirtualProtect(vtable, vtable_size, PAGE_READWRITE, &old_protect));
    callback();
    WIN32_CHECK(VirtualProtect(vtable, vtable_size, old_protect, &_dummy));

#undef WIN32_CHECK
}

#else  // !defined(_WIN32)
long GetPageSize() {
    long page_size = sysconf(_SC_PAGESIZE);
    if (page_size == -1) {
        throw std::system_error(errno, std::system_category(), "sysconf(_SC_PAGESIZE) failed");
    }

    return page_size;
}
template <typename T>
    requires(std::is_pointer_v<T>)
T AlignPointer(T p) {
    uintptr_t addr = reinterpret_cast<uintptr_t>(p);
    return reinterpret_cast<T>(addr - (addr % GetPageSize()));
}

void UnprotectVtable(void** vtable, std::function<void()> callback) {
    const long page_size = GetPageSize();
    void** aligned = AlignPointer(vtable);
    mprotect(aligned, page_size, PROT_READ | PROT_WRITE);
    callback();
    mprotect(aligned, page_size, PROT_READ | PROT_EXEC);
}
#endif // !defined(_WIN32)

template <typename T>
    requires std::is_arithmetic_v<T>
inline T Clamp(T val, T min, T max) {
    return std::max(min, std::min(val, max));
}

template <typename T>
    requires std::is_floating_point_v<T>
inline T RemapClamped(T from, T from_min, T from_max, T to_min, T to_max) {
    return to_min + Clamp(((from - from_min) / (from_max - from_min)), T{}, T{ 1.0 }) * (to_max - to_min);
}

}; // namespace

#define CALL_ORIGINAL(FUNC_NAME, ...) instance_->og_##FUNC_NAME##_(__VA_ARGS__)

void Hooking::IVRServerDriverHost_TrackedDevicePoseUpdated(vr::IVRServerDriverHost* _this, uint32_t unWhichDevice, const vr::DriverPose_t& newPose, uint32_t unPoseStructSize) {
    if constexpr (DEBUGGING_POSE_TRANSFORMS) {
        // Mess with the pose on purpose for debugging.
        if (unWhichDevice == 1 || unWhichDevice == 2) {
            instance_->logger_->Trace("[Hooking] Tampering with pose of device {}", unWhichDevice);
            auto& pose_mut = const_cast<vr::DriverPose_t&>(newPose);
            pose_mut.qWorldFromDriverRotation = linalg::qmul(linalg::rotation_quat({ 1.0, 0.0, 0.0 }, (35.0 * std::numbers::pi) / 180.0), Quat(newPose.qWorldFromDriverRotation));
            pose_mut.vecWorldFromDriverTranslation[1] += 0.1;
        }
    }

    if (unWhichDevice == vr::k_unTrackedDeviceIndex_Hmd || unWhichDevice == vr::k_unTrackedDeviceIndexInvalid
        || unPoseStructSize < sizeof(vr::DriverPose_t)
        || !instance_->controller_tracking_fallback_enabled_.load(std::memory_order_relaxed)
        || instance_->ignored_trackers_ & (static_cast<uint64_t>(1) << unWhichDevice) //
    ) {
        // short-circuit
        return CALL_ORIGINAL(IVRServerDriverHost_TrackedDevicePoseUpdated, _this, unWhichDevice, newPose, unPoseStructSize);
    }

    if constexpr (DEBUGGING_POSE_TRANSFORMS) {
        instance_->logger_->Trace("IVRServerDriverHost::TrackedDevicePoseUpdated({:p}, {}, {{\n"
                                  "\t.qWorldFromDriverRotation = {{{}, {}, {}, {}}},\n"
                                  "\t.vecWorldFromDriverTranslation = {{{}, {}, {}}},\n"
                                  "\t.qDriverFromHeadRotation = {{{}, {}, {}, {}}},\n"
                                  "\t.vecDriverFromHeadTranslation = {{{}, {}, {}}},\n"
                                  "\t.result = {},\n"
                                  "\t.poseIsValid = {},\n"
                                  "}}, {})",
                                  static_cast<void*>(_this), unWhichDevice,
                                  newPose.qWorldFromDriverRotation.w, newPose.qWorldFromDriverRotation.x, newPose.qWorldFromDriverRotation.y, newPose.qWorldFromDriverRotation.z,
                                  newPose.vecWorldFromDriverTranslation[0], newPose.vecWorldFromDriverTranslation[1], newPose.vecWorldFromDriverTranslation[2],
                                  newPose.qDriverFromHeadRotation.w, newPose.qDriverFromHeadRotation.x, newPose.qDriverFromHeadRotation.y, newPose.qDriverFromHeadRotation.z,
                                  newPose.vecDriverFromHeadTranslation[0], newPose.vecDriverFromHeadTranslation[1], newPose.vecDriverFromHeadTranslation[2],
                                  std::to_underlying(newPose.result),
                                  newPose.poseIsValid,
                                  unPoseStructSize);
    }

    // Scoped so we unlock the mutex earlier.
    {
        //! @todo Mutex lock on every call may not be good for performance...
        std::lock_guard lock(instance_->mutex_);
        const bool is_left = unWhichDevice == instance_->left_state_.device_index_;
        const bool is_right = unWhichDevice == instance_->right_state_.device_index_;
        HandState* const state = is_left ? &instance_->left_state_ : is_right ? &instance_->right_state_
                                                                              : nullptr;

        if constexpr (DEBUGGING_POSE_TRANSFORMS) {
            if (state)
                state->offset_.emplace(Vec3{}, Quat{ 0.0, 0.0, 0.0, 1.0 });
        }

        if (state) {
            std::optional<Pose> pose;
            if (newPose.deviceIsConnected && newPose.poseIsValid && newPose.result == vr::TrackingResult_Running_OK) {
                auto head_rotation = Quat(newPose.qRotation);
                auto driver_rotation = linalg::qmul(head_rotation, Quat(newPose.qDriverFromHeadRotation));
                //! @todo Apply driver->world rotation correctly. I haven't figured out how SteamVR applies it yet.
                // auto world_rotation = linalg::qmul(driver_rotation, Quat(newPose.qWorldFromDriverRotation));
                auto world_rotation = driver_rotation;

                auto world_position = Vec3(newPose.vecPosition) + linalg::qrot(head_rotation, Vec3(newPose.vecDriverFromHeadTranslation))
                    + Vec3(newPose.vecWorldFromDriverTranslation); //! @todo not correct with newPose.qWorldFromDriverRotation != IDENTITY
                if (auto universe = SlimeVRDriver::GetDriver()->GetCurrentUniverse()) {
                    //! @todo Reduce amount of conversions?
                    vr::HmdQuaternion_t q = world_rotation;
                    vr::HmdVector3_t p = world_position;
                    universe->Apply(p, q);
                    world_position = p;
                    world_rotation = q;
                }

                pose.emplace(world_position, world_rotation);
                state->last_device_pose_ = *pose;
                if constexpr (DEBUGGING_POSE_TRANSFORMS)
                    state->bone_pose_ = *pose;
            }

            if (state->offset_) {
                auto hand_pose = state->GetRawFromBone();

                // Unconditionally do it if the pose is not valid, or debugging pose transforms.
                bool should_takeover = DEBUGGING_POSE_TRANSFORMS || !pose;
                double diff_m_sq = -1.0;
                double deadzone_m = instance_->takeover_deadzone_meters_.load(std::memory_order_relaxed);

                // Otherwise, if the pose is valid, check if it diverges from the hand bone by a lot.
                if (!should_takeover) {
                    // pose is guaranteed to be valid
                    diff_m_sq = abs(linalg::length2(hand_pose.pos - pose->pos));
                    should_takeover = diff_m_sq > (deadzone_m * deadzone_m);
                }

                bool already_performing_takeover = state->iface_ != nullptr;
                if (should_takeover != already_performing_takeover) {
                    // The device has either regained good enough tracking, or just lost tracking / diverged enough.
                    if (should_takeover) {
                        if (diff_m_sq != -1.0) {
                            instance_->logger_->Info("[Hooking::TrackedDevicePoseUpdated] Now overriding tracking for {} (pose difference exceeded allowed range {} > {}^2)", unWhichDevice, diff_m_sq, deadzone_m);
                        } else if (!pose) {
                            instance_->logger_->Info("[Hooking::TrackedDevicePoseUpdated] Now overriding tracking for {} (tracking lost)", unWhichDevice);
                        } else {
                            instance_->logger_->Info("[Hooking::TrackedDevicePoseUpdated] Now overriding tracking for {}", unWhichDevice);
                        }
                        state->iface_ = _this;
                    } else {
                        instance_->logger_->Info("[Hooking::TrackedDevicePoseUpdated] No longer overriding tracking for {}", unWhichDevice);
                        state->iface_ = nullptr;
                    }
                }

                if (should_takeover) {
                    return;
                }
            }
        }
    }

END:
    return CALL_ORIGINAL(IVRServerDriverHost_TrackedDevicePoseUpdated, _this, unWhichDevice, newPose, unPoseStructSize);
}

void Hooking::RunWorker(std::stop_token stop) {
    Threading::SetThisThreadName("Hooking worker");

    PreciseSleeper sleeper;

    while (!stop.stop_requested()) {
        const auto begin = std::chrono::steady_clock::now();

        if (controller_tracking_fallback_enabled_.load(std::memory_order_relaxed)) {
            std::lock_guard lock(mutex_);

            vr::TrackedDeviceIndex_t left_device_index = vr::k_unTrackedDeviceIndexInvalid;
            int32_t left_priority = std::numeric_limits<int32_t>::min();
            vr::TrackedDeviceIndex_t right_device_index = vr::k_unTrackedDeviceIndexInvalid;
            int32_t right_priority = std::numeric_limits<int32_t>::min();

            {
                auto* properties = vr::VRProperties();
                vr::ETrackedPropertyError prop_err;

                // Build list of candidate controllers for later sorting based on priority.
                for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
                    if (ignored_trackers_ & static_cast<uint64_t>(1) << i)
                        continue;

                    vr::PropertyContainerHandle_t container = properties->TrackedDeviceToPropertyContainer(i);
                    if (container == vr::k_ulInvalidPropertyContainer)
                        continue;

                    int32_t device_class = properties->GetInt32Property(container, vr::Prop_DeviceClass_Int32, &prop_err);
                    if (prop_err != vr::TrackedProp_Success)
                        continue;

                    if (device_class != vr::TrackedDeviceClass_Controller) {
                        // Mark it as ignored so we don't touch the device anywhere.
                        ignored_trackers_ |= static_cast<uint64_t>(1) << i;
                        continue;
                    }

                    int32_t role = properties->GetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, &prop_err);
                    if (prop_err != vr::TrackedProp_Success)
                        continue;
                    int32_t priority = properties->GetInt32Property(container, vr::Prop_ControllerHandSelectionPriority_Int32);
                    // We don't check for error on this one, it's fine to fail as it will default to priority 0.

                    if (role == vr::TrackedControllerRole_LeftHand && priority > left_priority) {
                        left_device_index = i;
                        left_priority = priority;
                    } else if (role == vr::TrackedControllerRole_RightHand && priority > right_priority) {
                        right_device_index = i;
                        right_priority = priority;
                    }
                }
            }

            for (auto* state : { &left_state_, &right_state_ }) {
                const bool is_left = state == &left_state_;
                const vr::TrackedDeviceIndex_t new_device_index = is_left ? left_device_index : right_device_index;
                if (state->device_index_ != new_device_index) {
                    logger_->Info("[Hooking::RunWorker] Device index for {} hand changed to {}, resetting working data and offset", is_left ? "left" : "right", new_device_index);
                    state->device_index_ = new_device_index;
                    state->offset_.reset();
                    state->ClearWorkingData();
                    continue;
                }

                if (state->iface_ && state->offset_) {
                    Pose pose = state->GetRawFromBone();

                    if (takeover_interpolation_.load(std::memory_order_relaxed) && state->last_device_pose_) {
                        const double deadzone_m = takeover_deadzone_meters_.load(std::memory_order_relaxed);
                        const double deadzone_m_sq = deadzone_m * deadzone_m;
                        const double range_m = takeover_interpolation_range_meters_.load(std::memory_order_relaxed);
                        const double range_m_sq = range_m * range_m;
                        const double diff_m_sq = abs(linalg::length2(pose.pos - state->last_device_pose_->pos));
                        if (diff_m_sq < range_m_sq) {
                            const double t = diff_m_sq / range_m_sq;

                            // Remap so t=0 is at deadzone, t=1 is at the end of deadzone, instead of snapping
                            // somewhere inbetween after deadzone
                            // https://github.com/SlimeVR/SlimeVR-Server/blob/6232492ffbc3d5affc11600b588d40b8ebe4734e/server/core/src/main/java/com/jme3/math/FastMath.kt#L680
                            const double min = deadzone_m_sq / range_m_sq;
                            // const double t_mapped = Clamp(((t - min) / (range_m_sq - min)), 0.0, 1.0);
                            const double t_mapped = RemapClamped(t, min, 1.0, 0.0, 1.0);
                            logger_->Trace("[Hooking::RunWorker] Interpolating at t_mapped={} (diff_m_sq={:.4f}, deadzone_m_sq={:.4f} t={} min={:.4f}) for {}", t_mapped, diff_m_sq, deadzone_m_sq, t, min, state->device_index_);
                            pose.pos = linalg::lerp(state->last_device_pose_->pos, pose.pos, t_mapped);
                            pose.rot = linalg::qslerp(state->last_device_pose_->rot, pose.rot, t_mapped);
                        }
                    }

                    vr::DriverPose_t override_pose{
                        .qWorldFromDriverRotation = {
                            .w = 1.0,
                        },
                        .qDriverFromHeadRotation = {
                            .w = 1.0,
                        },
                        .vecPosition = { pose.pos.x, pose.pos.y, pose.pos.z },
                        .qRotation = pose.rot,
                        .result = vr::TrackingResult_Running_OK,
                        .poseIsValid = true,
                        .deviceIsConnected = true,
                    };
                    if (auto universe = SlimeVRDriver::GetDriver()->GetCurrentUniverse()) {
                        override_pose.vecWorldFromDriverTranslation[0] = -universe->translation.v[0];
                        override_pose.vecWorldFromDriverTranslation[1] = -universe->translation.v[1];
                        override_pose.vecWorldFromDriverTranslation[2] = -universe->translation.v[2];

                        override_pose.qWorldFromDriverRotation.w = cos(universe->yaw / 2);
                        override_pose.qWorldFromDriverRotation.x = 0.0;
                        override_pose.qWorldFromDriverRotation.y = sin(universe->yaw / 2);
                        override_pose.qWorldFromDriverRotation.z = 0.0;
                    }

                    // logger_->Trace("[Hooking::RunWorker] Submitting override pose for device {}", state.device_index_);
                    og_IVRServerDriverHost_TrackedDevicePoseUpdated_(state->iface_, state->device_index_, override_pose, sizeof(override_pose));
                }
            }
        }

        const auto end = std::chrono::steady_clock::now();
        const auto elapsed = end - begin;
        if (elapsed < WORKER_THREAD_INTERVAL) {
            sleeper.SleepFor(WORKER_THREAD_INTERVAL - elapsed);
        } else {
            logger_->Warn("[Hooking::RunWorker] Uh oh, tick took more than {}!", WORKER_THREAD_INTERVAL);
        }
    }
}

// This makes an assumption that the vtable will always be at the start of the object,
// but that's a pretty safe assumption given this works on MSVC (Windows) and GCC (Linux).
#define HOOK_AND_STORE_OG(FUNC_NAME, VTABLE_REF) \
    og_##FUNC_NAME##_                            \
        = std::exchange(*reinterpret_cast<FUNC_NAME##_t**>(&VTABLE_REF[FUNC_NAME##_VtableIdx]), &FUNC_NAME)

Hooking::Hooking(std::shared_ptr<Logger> logger, vr::IVRDriverContext* context)
    : logger_(logger) {
    assert(!instance_);

    vr::IVRServerDriverHost* driver_host = vr::VRServerDriverHost();
    driver_host_vtable = *reinterpret_cast<void***>(driver_host);

    UnprotectVtable(driver_host_vtable,
                    [&] { HOOK_AND_STORE_OG(IVRServerDriverHost_TrackedDevicePoseUpdated, driver_host_vtable); });

    instance_ = this;
}
Hooking::~Hooking() {
    logger_->Info("[Hooking] Shutting down");
    worker_ = std::jthread();
    instance_ = nullptr;

    //! @todo Do this more dynamically
    logger_->Info("[Hooking] Disabling hooks");
    UnprotectVtable(driver_host_vtable, [&] {
        driver_host_vtable[IVRServerDriverHost_TrackedDevicePoseUpdated_VtableIdx] = reinterpret_cast<void*>(og_IVRServerDriverHost_TrackedDevicePoseUpdated_);
    });
    logger_->Info("[Hooking] Shutdown done");
}

void Hooking::SettingsUpdated(const solarxr_protocol::rpc::DriverSettingsResponse& new_settings) {
    logger_->Info("[Hooking] Updating settings");

    bool controller_tracking_fallback_enabled = new_settings.controller_tracking_fallback();
    bool prev_enabled = controller_tracking_fallback_enabled_.exchange(controller_tracking_fallback_enabled);
    //! @todo Ensure this is thread-safe
    if (controller_tracking_fallback_enabled && !prev_enabled) {
        // Just enabled, spawn thread.
        worker_ = std::jthread([this](std::stop_token stop) { return RunWorker(stop); });
    } else if (!controller_tracking_fallback_enabled && prev_enabled) {
        worker_.request_stop();
    }

    takeover_deadzone_meters_.store(new_settings.controller_tracking_fallback_pose_deadzone(), std::memory_order_relaxed);
    takeover_interpolation_.store(new_settings.controller_tracking_fallback_interpolation(), std::memory_order_relaxed);
    takeover_interpolation_range_meters_.store(new_settings.controller_tracking_fallback_interpolation_range(), std::memory_order_relaxed);

    logger_->Info("[Hooking] New settings: \n"
                  "\tcontroller_tracking_fallback = {}\n"
                  "\ttakeover_deadzone_meters = {}\n"
                  "\ttakeover_interpolation = {}\n"
                  "\ttakeover_interpolation_range_meters = {}",
                  controller_tracking_fallback_enabled_.load(),
                  takeover_deadzone_meters_.load(),
                  takeover_interpolation_.load(),
                  takeover_interpolation_range_meters_.load());
}

void Hooking::UpdateHandPose(solarxr_protocol::datatypes::BodyPart body_part, Vec3 pos, Quat rot) {
    if constexpr (DEBUGGING_POSE_TRANSFORMS) {
        logger_->Trace("[Hooking] Ignoring hand pose update for {} when debugging pose transforms", EnumNameBodyPart(body_part));
        return;
    }

    using solarxr_protocol::datatypes::BodyPart;
    assert(body_part == BodyPart::LEFT_HAND || body_part == BodyPart::RIGHT_HAND);

    std::lock_guard lock(mutex_);
    HandState& state = body_part == BodyPart::LEFT_HAND ? left_state_ : right_state_;
    state.bone_pose_ = { pos, rot };
}
void Hooking::UpdateOffset(solarxr_protocol::datatypes::BodyPart body_part) {
    if constexpr (DEBUGGING_POSE_TRANSFORMS) {
        logger_->Trace("[Hooking] Ignoring hand bone->raw offset update request for {} when debugging pose transforms", EnumNameBodyPart(body_part));
        return;
    }

    using solarxr_protocol::datatypes::BodyPart;
    assert(body_part == BodyPart::LEFT_HAND || body_part == BodyPart::RIGHT_HAND);

    std::lock_guard lock(mutex_);
    HandState& state = body_part == BodyPart::LEFT_HAND ? left_state_ : right_state_;
    if (!state.last_device_pose_) {
        logger_->Warn("[Hooking] Not updating hand bone->raw offset for {} as the controller device doesn't have a last good pose", EnumNameBodyPart(body_part));
        return;
    }

    auto pos_offset = linalg::qrot(linalg::qinv(state.last_device_pose_->rot), state.last_device_pose_->pos - state.bone_pose_.pos);
    auto rot_offset = linalg::qmul(state.last_device_pose_->rot, linalg::qinv(state.bone_pose_.rot));
    state.offset_.emplace(pos_offset, rot_offset);
    logger_->Info("[Hooking] Got hand bone->raw offset for {}: pos={{{}, {}, {}}}, rot={{{}, {}, {}, {}}}", EnumNameBodyPart(body_part),
                  pos_offset.x, pos_offset.y, pos_offset.z, rot_offset.w, rot_offset.x, rot_offset.y, rot_offset.z);
}
void Hooking::ClearControllerTrackingFallbackData() {
    std::lock_guard lock(mutex_);
    for (HandState* state : { &left_state_, &right_state_ }) {
        state->offset_.reset();
    }
    logger_->Info("[Hooking] Cleared hand bone->raw offsets");
}

void Hooking::TrackerAdded(uint32_t tracker_id) {
    ignored_trackers_ |= static_cast<uint64_t>(1) << tracker_id;
}
