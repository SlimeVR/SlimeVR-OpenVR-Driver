// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#include "CoordinateUtils.hpp"

UniverseTranslation UniverseTranslation::Parse(simdjson::ondemand::object& obj) {
    UniverseTranslation res;
    int iii = 0;
    for (auto component : obj["translation"]) {
        if (iii > 2) {
            break; // TODO: 4 components in a translation vector? should this be an error?
        }
        res.translation.v[iii] = static_cast<float>(component.get_double());
        iii += 1;
    }
    res.yaw = static_cast<float>(obj["yaw"].get_double());

    return res;
}
void UniverseTranslation::Apply(vr::HmdVector3_t& pos, vr::HmdQuaternion_t& q) {
    pos.v[0] += translation.v[0];
    pos.v[1] += translation.v[1];
    pos.v[2] += translation.v[2];

    // rotate by quaternion w = cos(-trans.yaw / 2), x = 0, y = sin(-trans.yaw / 2), z = 0
    auto tmp_w = cos(-yaw / 2);
    auto tmp_y = sin(-yaw / 2);
    auto new_w = tmp_w * q.w - tmp_y * q.y;
    auto new_x = tmp_w * q.x + tmp_y * q.z;
    auto new_y = tmp_w * q.y + tmp_y * q.w;
    auto new_z = tmp_w * q.z - tmp_y * q.x;

    q.w = new_w;
    q.x = new_x;
    q.y = new_y;
    q.z = new_z;

    // rotate point on the xz plane by -trans.yaw radians
    // this is equivilant to the quaternion multiplication, after applying the double angle formula.
    float tmp_sin = sin(-yaw);
    float tmp_cos = cos(-yaw);
    auto pos_x = pos.v[0] * tmp_cos + pos.v[2] * tmp_sin;
    auto pos_z = pos.v[0] * -tmp_sin + pos.v[2] * tmp_cos;

    pos.v[0] = pos_x;
    pos.v[2] = pos_z;
}
