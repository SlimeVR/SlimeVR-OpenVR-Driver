// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
// SPDX-FileCopyrightText: (c) 2026 Sapphire <imsapphire0@gmail.com>
#include "Hooking.hpp"
#include "DriverFactory.hpp"
#include "Logger.hpp"
#include "PreciseSleeper.hpp"
#include "Threading.hpp"

#include <algorithm>
#include <functional>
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

constexpr double MAX_POSITION_DIVERGENCE_BEFORE_TAKEOVER_SQUARED = 0.15 * 0.15;
constexpr auto TAKEOVER_INTERPOLATION_PERIOD = std::chrono::milliseconds(250);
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

}; // namespace

#define CALL_ORIGINAL(FUNC_NAME, ...) instance_->og_##FUNC_NAME##_(__VA_ARGS__)

void Hooking::IVRServerDriverHost_TrackedDevicePoseUpdated(vr::IVRServerDriverHost* _this, uint32_t unWhichDevice, const vr::DriverPose_t& newPose, uint32_t unPoseStructSize) {
    if (unWhichDevice == vr::k_unTrackedDeviceIndex_Hmd || unWhichDevice == vr::k_unTrackedDeviceIndexInvalid
        || unPoseStructSize < sizeof(vr::DriverPose_t)
        || !instance_->controller_tracking_fallback_enabled_
        || instance_->temp_disable_controller_tracking_fallback_
        || instance_->ignored_trackers_ & (static_cast<uint64_t>(1) << unWhichDevice) //
    ) {
        // short-circuit
        return CALL_ORIGINAL(IVRServerDriverHost_TrackedDevicePoseUpdated, _this, unWhichDevice, newPose, unPoseStructSize);
    }

    // Scoped so we unlock the mutex earlier.
    {
        //! @todo Mutex lock on every call may not be good for performance...
        std::lock_guard lock(instance_->mutex_);
        const bool is_left = unWhichDevice == instance_->left_state_.device_index_;
        const bool is_right = unWhichDevice == instance_->right_state_.device_index_;
        HandState* const state = is_left ? &instance_->left_state_ : is_right ? &instance_->right_state_
                                                                              : nullptr;

        if (state && state->offset_) {
            auto universe = SlimeVRDriver::GetDriver()->GetCurrentUniverse();
            auto hand_pose = state->GetRawFromBone();
            bool pose_valid = newPose.deviceIsConnected && newPose.poseIsValid && newPose.result == vr::TrackingResult_Running_OK;

            /**
             * @todo Is this how we apply the transforms? Should we be applying these transforms
             * before applying the universe transform below, should we only apply the universe
             * transformation or none at all? I'm not sure how to properly bring this pose into standing space.
             */
            auto new_rotation = pose_valid ? linalg::qmul<double>({ newPose.qRotation }, { newPose.qWorldFromDriverRotation }) : linalg::vec<double, 4>{ 0.0, 0.0, 0.0, 1.0 };
            auto new_position = pose_valid ? linalg::vec<double, 3>(newPose.vecPosition) + linalg::vec<double, 3>(newPose.vecWorldFromDriverTranslation) : linalg::vec<double, 3>{};
            if (pose_valid && universe) {
                //! @todo Reduce amount of conversions?
                vr::HmdQuaternion_t q = new_rotation;
                vr::HmdVector3_t p = new_position;
                universe->Apply(p, q);
                new_position = p;
                new_rotation = q;
            }

            // Unconditionally do it if the pose is not valid.
            bool should_takeover = !pose_valid;
            double diff = -1.0;

            // Otherwise, if the pose is valid, check if it diverges from the hand bone by a lot.
            if (!should_takeover) {
                diff = abs(linalg::length2(new_position - hand_pose.pos));
                should_takeover = diff > MAX_POSITION_DIVERGENCE_BEFORE_TAKEOVER_SQUARED;
            }

            bool already_performing_takeover = state->iface_ != nullptr;
            if (should_takeover != already_performing_takeover) {
                // The device has either regained good enough tracking, or just lost tracking / diverged enough.
                if (should_takeover) {
                    if (diff == -1.0) {
                        instance_->logger_->Info("[Hooking::TrackedDevicePoseUpdated] Now overriding tracking for {} (lost tracking)", unWhichDevice);
                    } else {
                        instance_->logger_->Info("[Hooking::TrackedDevicePoseUpdated] Now overriding tracking for {} (pose difference exceeded allowed range {} > {})", unWhichDevice, diff, MAX_POSITION_DIVERGENCE_BEFORE_TAKEOVER_SQUARED);
                    }
                    state->iface_ = _this;
                    state->lost_since_ = std::chrono::steady_clock::now();
                    if (pose_valid) {
                        state->last_device_pose_ = { new_position, new_rotation };
                    }
                } else {
                    instance_->logger_->Info("[Hooking::TrackedDevicePoseUpdated] No longer overriding tracking for {}", unWhichDevice);
                    state->ClearWorkingData();
                }
            }

            if (should_takeover) {
                return;
            }
        }
    }

END:
#if 0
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
#endif
    return CALL_ORIGINAL(IVRServerDriverHost_TrackedDevicePoseUpdated, _this, unWhichDevice, newPose, unPoseStructSize);
}

struct ControllerCandidate {
    vr::TrackedDeviceIndex_t index_;
    vr::ETrackedControllerRole role_;
    int32_t priority_;

    std::string Display() const {
        return std::format("ControllerCandidate {{.index_ = {:>6}, .role_ = {}, .priority_ = {:>8}}}", index_, std::to_underlying(role_), priority_);
    }
};

void Hooking::RunWorker(std::stop_token stop) {
    Threading::SetThisThreadName("Hooking worker");

    std::vector<ControllerCandidate> candidates; //!< For later use, to avoid allocations in the loop.
    candidates.reserve(vr::k_unMaxTrackedDeviceCount);

    PreciseSleeper sleeper;

    while (!stop.stop_requested()) {
        temp_disable_controller_tracking_fallback_.wait(true);

        const auto begin = std::chrono::steady_clock::now();

        // Scoped so we drop the mutex before sleep.
        {
            std::lock_guard lock(mutex_);

            vr::TrackedDeviceIndex_t left_device_index = vr::k_unTrackedDeviceIndexInvalid;
            vr::TrackedDeviceIndex_t right_device_index = vr::k_unTrackedDeviceIndexInvalid;

            {
                auto* properties = vr::VRProperties();
                vr::ETrackedPropertyError prop_err;

                // Build list of candidate controllers for later sorting based on priority.
                candidates.clear();
                for (vr::TrackedDeviceIndex_t i = 0; i < vr::k_unMaxTrackedDeviceCount; i++) {
                    if (ignored_trackers_ & static_cast<uint64_t>(1) << i)
                        continue;

                    vr::PropertyContainerHandle_t container = properties->TrackedDeviceToPropertyContainer(i);
                    if (container == vr::k_ulInvalidPropertyContainer)
                        continue;

                    int32_t device_class = properties->GetInt32Property(container, vr::Prop_DeviceClass_Int32, &prop_err);
                    if (prop_err != vr::TrackedProp_Success)
                        continue;
                    int32_t role = properties->GetInt32Property(container, vr::Prop_ControllerRoleHint_Int32, &prop_err);
                    if (prop_err != vr::TrackedProp_Success)
                        continue;
                    int32_t priority = properties->GetInt32Property(container, vr::Prop_ControllerHandSelectionPriority_Int32);
                    // We don't check for error on this one, it's fine to fail as it will default to priority 0.

                    if (device_class == vr::TrackedDeviceClass_Controller && (role == vr::TrackedControllerRole_LeftHand || role == vr::TrackedControllerRole_RightHand)) {
                        candidates.emplace_back(i, static_cast<vr::ETrackedControllerRole>(role), priority);
                    }
                }

                //! Sort the candidates.
                std::ranges::sort(candidates, [](const ControllerCandidate& a, ControllerCandidate& b) {
                    //! Sort left before right.
                    if (a.role_ != b.role_) {
                        return a.role_ == vr::TrackedControllerRole_LeftHand;
                    }

                    //! Sort by priority, higher first as per the comment on @ref vr::Prop_ControllerHandSelectionPriority_Int32.
                    return a.priority_ > b.priority_;
                });
                if (logger_->GetLogLevel() >= LogLevel::Trace) {
                    logger_->Trace("[Hooking::RunWorker] Got candidate controllers: ");
                    for (const auto& candidate : candidates) {
                        logger_->Trace("[Hooking::RunWorker] \t{}", candidate.Display());
                    }
                }

                if (const auto left = std::ranges::find(candidates, vr::TrackedControllerRole_LeftHand, &ControllerCandidate::role_); left != candidates.cend())
                    left_device_index = left->index_;
                if (const auto right = std::ranges::find(candidates, vr::TrackedControllerRole_RightHand, &ControllerCandidate::role_); right != candidates.cend())
                    right_device_index = right->index_;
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
                    const Pose pose = state->GetRawFromBone();

                    /**
                     * @todo Re-enable when it's working better, right now the rotation interpolation
                     *       starts flipped 180deg, and the position interpolation starts at the tail
                     *       of the controller, somehow?
                     */
#if 0
                    if (state.last_device_pose_) {
                        auto now = std::chrono::steady_clock::now();
                        auto time_since_loss = std::chrono::duration_cast<std::chrono::milliseconds>(now - state.lost_since_);
                        if (time_since_loss < TAKEOVER_INTERPOLATION_PERIOD) {
                            const double t = static_cast<double>(time_since_loss.count()) / static_cast<double>(TAKEOVER_INTERPOLATION_PERIOD.count());
                            logger_->Trace("[Hooking::RunWorker] Interpolating from sample {} ago (t={}) for {}", time_since_loss, t, state.device_index_);
                            pose.pos = linalg::lerp(state.last_device_pose_->pos, pose.pos, t);
                            pose.rot = linalg::qslerp(state.last_device_pose_->rot, pose.rot, t);
                        }
                    }
#endif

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

void Hooking::UpdateHandPose(solarxr_protocol::datatypes::BodyPart body_part, solarxr_protocol::datatypes::math::Vec3f pos, solarxr_protocol::datatypes::math::Quat rot) {
    using solarxr_protocol::datatypes::BodyPart;
    assert(body_part == BodyPart::LEFT_HAND || body_part == BodyPart::RIGHT_HAND);

    std::lock_guard lock(mutex_);
    HandState& state = body_part == BodyPart::LEFT_HAND ? left_state_ : right_state_;
    state.bone_pose_ = { pos, rot };
}
void Hooking::UpdateOffset(solarxr_protocol::datatypes::BodyPart body_part, linalg::vec<double, 3> pos, linalg::vec<double, 4> rot) {
    using solarxr_protocol::datatypes::BodyPart;
    assert(body_part == BodyPart::LEFT_HAND || body_part == BodyPart::RIGHT_HAND);

    std::lock_guard lock(mutex_);
    HandState& state = body_part == BodyPart::LEFT_HAND ? left_state_ : right_state_;
    state.offset_.emplace(pos, rot);
    logger_->Info("[Hooking] Got hand bone->raw offset for {}: pos={{{}, {}, {}}}, rot={{{}, {}, {}, {}}}", EnumNameBodyPart(body_part), pos.x, pos.y, pos.z, rot.w, rot.x, rot.y, rot.z);
}
void Hooking::ClearControllerTrackingFallbackData() {
    std::lock_guard lock(mutex_);
    for (HandState* state : { &left_state_, &right_state_ }) {
        state->offset_.reset();
        state->ClearWorkingData();
    }
    logger_->Info("[Hooking] Cleared hand bone->raw offsets and working data");
}

void Hooking::TrackerAdded(uint32_t tracker_id) {
    ignored_trackers_ |= static_cast<uint64_t>(1) << tracker_id;
}
