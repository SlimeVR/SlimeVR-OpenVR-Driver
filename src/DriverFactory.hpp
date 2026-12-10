// SPDX-License-Identifier: MIT OR Apache-2.0
// SPDX-FileCopyrightText: (c) 2026 Eiren Rain and SlimeVR Contributors
#pragma once

#include <memory>

#include <openvr_driver.h>

#include "VRDriver.hpp"

#if defined(_WIN32)
#define SVR_C_EXPORT extern "C" __declspec(dllexport)
#elif defined(__GNUC__) || defined(COMPILER_GCC) || defined(__APPLE__)
#define SVR_C_EXPORT extern "C" __attribute__((visibility("default")))
#else
#define SVR_C_EXPORT extern "C"
#endif

SVR_C_EXPORT void* HmdDriverFactory(const char* interface_name, int* return_code);

namespace SlimeVRDriver {
std::shared_ptr<SlimeVRDriver::VRDriver> GetDriver();
}