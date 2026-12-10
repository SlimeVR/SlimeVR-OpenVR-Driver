// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#pragma once

#include <cmath>
#include <linalg.h>
#include <nlohmann/json_fwd.hpp>
#include <openvr_driver.h>
#include <solarxr_protocol/generated/all_generated.h>

// Calculates quaternion (qw,qx,qy,qz) representing the rotation.
// From https://github.com/Omnifinity/OpenVR-Tracking-Example/blob/e409b6936a63e5cb430151abad1d349d803382fe/OpenVR%20Tracking%20Example/OpenVRTrackingExample.cpp#L538
inline vr::HmdQuaternion_t GetRotation(const vr::HmdMatrix34_t& matrix) {
    vr::HmdQuaternion_t q;

    q.w = sqrt(fmax(0, 1 + matrix.m[0][0] + matrix.m[1][1] + matrix.m[2][2])) / 2;
    q.x = sqrt(fmax(0, 1 + matrix.m[0][0] - matrix.m[1][1] - matrix.m[2][2])) / 2;
    q.y = sqrt(fmax(0, 1 - matrix.m[0][0] + matrix.m[1][1] - matrix.m[2][2])) / 2;
    q.z = sqrt(fmax(0, 1 - matrix.m[0][0] - matrix.m[1][1] + matrix.m[2][2])) / 2;
    q.x = copysign(q.x, matrix.m[2][1] - matrix.m[1][2]);
    q.y = copysign(q.y, matrix.m[0][2] - matrix.m[2][0]);
    q.z = copysign(q.z, matrix.m[1][0] - matrix.m[0][1]);
    return q;
}

// Extracts position (x,y,z).
// From https://github.com/Omnifinity/OpenVR-Tracking-Example/blob/e409b6936a63e5cb430151abad1d349d803382fe/OpenVR%20Tracking%20Example/OpenVRTrackingExample.cpp#L552
inline vr::HmdVector3_t GetPosition(const vr::HmdMatrix34_t& matrix) {
    vr::HmdVector3_t vector;

    vector.v[0] = matrix.m[0][3];
    vector.v[1] = matrix.m[1][3];
    vector.v[2] = matrix.m[2][3];

    return vector;
}

class UniverseTranslation {
public:
    // TODO: do we want to store this differently?
    vr::HmdVector3_t translation;
    float yaw;

    void Apply(vr::HmdVector3_t& pos, vr::HmdQuaternion_t& q);
};

void from_json(const nlohmann::json& j, UniverseTranslation& t);

// implicit conversion between vr::HmdQuaternion_t and vec<double, 4>
template <>
struct linalg::converter<linalg::vec<double, 4>, vr::HmdQuaternion_t> {
    linalg::vec<double, 4> operator()(const vr::HmdQuaternion_t& q) { return { q.x, q.y, q.z, q.w }; }
};
template <>
struct linalg::converter<vr::HmdQuaternion_t, linalg::vec<double, 4>> {
    vr::HmdQuaternion_t operator()(const linalg::vec<double, 4>& q) { return { q.w, q.x, q.y, q.z }; }
};

// implicit conversion between vr::HmdVector3_t and vec<double, 3>
template <>
struct linalg::converter<linalg::vec<double, 3>, vr::HmdVector3_t> {
    linalg::vec<double, 3> operator()(const vr::HmdVector3_t& p) { return { p.v[0], p.v[1], p.v[2] }; }
};
template <>
struct linalg::converter<vr::HmdVector3_t, linalg::vec<double, 3>> {
    vr::HmdVector3_t operator()(const linalg::vec<double, 3>& p) { return { static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z) }; }
};

// implicit conversion between solarxr_protocol::datatypes::math::Quat and vec<double, 4>
template <>
struct linalg::converter<linalg::vec<double, 4>, solarxr_protocol::datatypes::math::Quat> {
    linalg::vec<double, 4> operator()(const solarxr_protocol::datatypes::math::Quat& q) { return { q.x(), q.y(), q.z(), q.w() }; }
};
template <>
struct linalg::converter<solarxr_protocol::datatypes::math::Quat, linalg::vec<double, 4>> {
    solarxr_protocol::datatypes::math::Quat operator()(const linalg::vec<double, 4>& q) { return { static_cast<float>(q.x), static_cast<float>(q.y), static_cast<float>(q.z), static_cast<float>(q.w) }; }
};

// implicit conversion between solarxr_protocol::datatypes::math::Vec3f and vec<float, 3>
template <>
struct linalg::converter<linalg::vec<double, 3>, solarxr_protocol::datatypes::math::Vec3f> {
    linalg::vec<double, 3> operator()(const solarxr_protocol::datatypes::math::Vec3f& v) { return { v.x(), v.y(), v.z() }; }
};
template <>
struct linalg::converter<solarxr_protocol::datatypes::math::Vec3f, linalg::vec<double, 3>> {
    solarxr_protocol::datatypes::math::Vec3f operator()(const linalg::vec<double, 3>& p) { return { static_cast<float>(p.x), static_cast<float>(p.y), static_cast<float>(p.z) }; }
};
