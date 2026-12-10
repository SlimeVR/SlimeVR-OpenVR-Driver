// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#pragma once

#include <nlohmann/json_fwd.hpp>
#include <openvr_driver.h>

class UniverseTranslation {
public:
    // TODO: do we want to store this differently?
    vr::HmdVector3_t translation;
    float yaw;

    void Apply(vr::HmdVector3_t& pos, vr::HmdQuaternion_t& q);
};

void from_json(const nlohmann::json& j, UniverseTranslation& t);
