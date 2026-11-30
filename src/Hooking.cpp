// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
// SPDX-FileCopyrightText: (c) 2026 Sapphire <imsapphire0@gmail.com>
#include "Hooking.hpp"
#include "DriverFactory.hpp"
#include "Logger.hpp"
#include "solarxr_protocol/generated/all_generated.h"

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

#define CALL_ORIGINAL(FUNC_NAME, ...) Hooking::instance_->og_##FUNC_NAME##_(__VA_ARGS__)

void Hooking::IVRServerDriverHost_TrackedDevicePoseUpdated(vr::IVRServerDriverHost* _this, uint32_t unWhichDevice, const vr::DriverPose_t& newPose, uint32_t unPoseStructSize) {
    if (unWhichDevice == vr::k_unTrackedDeviceIndex_Hmd
        || unPoseStructSize < sizeof(vr::DriverPose_t)
        || !Hooking::instance_->controller_tracking_fallback_enabled_
        || Hooking::instance_->ignored_trackers_ & (static_cast<uint64_t>(1) << unWhichDevice) //
    ) {
        // short-circuit
        return CALL_ORIGINAL(IVRServerDriverHost_TrackedDevicePoseUpdated, _this, unWhichDevice, newPose, unPoseStructSize);
    }

    /**
     * @todo Proper check if these are the active controllers, this is bad :sob:
     * @todo Maybe check props? May be costly though, perhaps we should handle
             updating the pose elsewhere instead of in the hook
     */
    if (unWhichDevice == 1 || unWhichDevice == 2) {
        std::lock_guard lock(Hooking::instance_->mutex_);

        Pose& pose = unWhichDevice == 1 ? Hooking::instance_->left_pose_ : Hooking::instance_->right_pose_;
        std::optional<Pose>& offset = unWhichDevice == 1 ? Hooking::instance_->left_offset_ : Hooking::instance_->right_offset_;
        if (!offset)
            goto END;

        auto universe = SlimeVRDriver::GetDriver()->GetCurrentUniverse();
        auto hand_pos = pose.pos + offset->pos;
        auto hand_rot = qmul(pose.rot, offset->rot);

        // Unconditionally do it if the pose is not valid.
        bool do_pose_offset = !newPose.deviceIsConnected || !newPose.poseIsValid || newPose.result != vr::TrackingResult_Running_OK;

        // Otherwise, if the pose is valid, check if it diverges from the hand bone by a lot.
        if (!do_pose_offset) {
            //! @todo offset into standing, then check divergence
            //! @todo only do stuff if offsets are initialised
            linalg::vec<double, 4> new_rotation(newPose.qRotation.x, newPose.qRotation.y, newPose.qRotation.z, newPose.qRotation.w);
            new_rotation = qmul(
                new_rotation,
                linalg::vec<double, 4>(newPose.qWorldFromDriverRotation.x, newPose.qWorldFromDriverRotation.y, newPose.qWorldFromDriverRotation.z, newPose.qWorldFromDriverRotation.w) //
            );
            linalg::vec<double, 3> new_position(
                newPose.vecPosition[0] + newPose.vecWorldFromDriverTranslation[0],
                newPose.vecPosition[1] + newPose.vecWorldFromDriverTranslation[1],
                newPose.vecPosition[2] + newPose.vecWorldFromDriverTranslation[2]);

            if (universe) {
                //! @todo get rid of all the conversions.. i hate this
                vr::HmdQuaternion_t q{
                    .w = new_rotation.w,
                    .x = new_rotation.x,
                    .y = new_rotation.y,
                    .z = new_rotation.z,
                };
                vr::HmdVector3_t p{
                    .v = { static_cast<float>(new_position.x), static_cast<float>(new_position.y), static_cast<float>(new_position.z) },
                };
                universe->Apply(p, q);
                new_position = { p.v[0], p.v[1], p.v[2] };
                new_rotation = { q.x, q.y, q.z, q.w };
            }

            double diff = abs(length(new_position - hand_pos));
            do_pose_offset = diff > 0.02f;
            if (do_pose_offset) {
                instance_->logger_->Debug("[TrackedDevicePoseUpdated] Overriding tracking for {}: difference ({}) exceeds allowed range", unWhichDevice, diff);
            }
        }

        if (do_pose_offset) {
            // Override the pose.
            vr::DriverPose_t override_pose{
                .qWorldFromDriverRotation = {
                    .w = 1.0,
                },
                .qDriverFromHeadRotation = {
                    .w = 1.0,
                },
                .vecPosition = { hand_pos.x, hand_pos.y, hand_pos.z },
                .qRotation = { hand_rot.w, hand_rot.x, hand_rot.y, hand_rot.z },
                .result = vr::TrackingResult_Running_OK,
                .poseIsValid = true,
                .deviceIsConnected = true,
            };
            if (universe) {
                override_pose.vecWorldFromDriverTranslation[0] = -universe->translation.v[0];
                override_pose.vecWorldFromDriverTranslation[1] = -universe->translation.v[1];
                override_pose.vecWorldFromDriverTranslation[2] = -universe->translation.v[2];

                override_pose.qWorldFromDriverRotation.w = cos(universe->yaw / 2);
                override_pose.qWorldFromDriverRotation.x = 0.0;
                override_pose.qWorldFromDriverRotation.y = sin(universe->yaw / 2);
                override_pose.qWorldFromDriverRotation.z = 0.0;
            }

            return CALL_ORIGINAL(IVRServerDriverHost_TrackedDevicePoseUpdated, _this, unWhichDevice, override_pose, sizeof(override_pose));
        }
    }

END:
#ifndef NDEBUG
    instance_->logger_->Trace("IVRServerDriverHost::TrackedDevicePoseUpdated({:p}, {}, {{\n"
                              "\t.result = {},\n"
                              "\t.poseIsValid = {},\n"
                              "}}, {})",
                              static_cast<void*>(_this),
                              unWhichDevice, std::to_underlying(newPose.result), newPose.poseIsValid, unPoseStructSize);
#endif
    return CALL_ORIGINAL(IVRServerDriverHost_TrackedDevicePoseUpdated, _this, unWhichDevice, newPose, unPoseStructSize);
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
    void** driver_host_vtable = *reinterpret_cast<void***>(driver_host);

    UnprotectVtable(driver_host_vtable,
                    [&] { HOOK_AND_STORE_OG(IVRServerDriverHost_TrackedDevicePoseUpdated, driver_host_vtable); });

    instance_ = this;
}
Hooking::~Hooking() {
    instance_ = nullptr;
}

void Hooking::UpdateHandPose(solarxr_protocol::datatypes::BodyPart body_part, solarxr_protocol::datatypes::math::Vec3f pos, solarxr_protocol::datatypes::math::Quat rot) {
    using solarxr_protocol::datatypes::BodyPart;
    assert(body_part == BodyPart::LEFT_HAND || body_part == BodyPart::RIGHT_HAND);

    std::lock_guard lock(mutex_);
    decltype(left_pose_)& pose = body_part == BodyPart::LEFT_HAND ? left_pose_ : right_pose_;
    pose.pos = { pos.x(), pos.y(), pos.z() };
    pose.rot = { rot.x(), rot.y(), rot.z(), rot.w() };
}
void Hooking::UpdateOffset(solarxr_protocol::datatypes::BodyPart body_part, linalg::vec<float, 3> pos, linalg::vec<double, 4> rot) {
    using solarxr_protocol::datatypes::BodyPart;
    assert(body_part == BodyPart::LEFT_HAND || body_part == BodyPart::RIGHT_HAND);

    std::lock_guard lock(mutex_);
    std::optional<Pose>& offset = body_part == BodyPart::LEFT_HAND ? left_offset_ : right_offset_;
    offset.emplace(pos, rot);
    logger_->Info("Got hand bone->raw offset for {}", solarxr_protocol::datatypes::EnumNameBodyPart(body_part));
}

void Hooking::TrackerAdded(uint32_t tracker_id) {
    ignored_trackers_ |= static_cast<uint64_t>(1) << tracker_id;
}