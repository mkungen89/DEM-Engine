// SPDX-License-Identifier: BSD-3-Clause
#pragma once
#if defined(_WIN32)
#define BRIDGE_API extern "C" __declspec(dllexport)
#else
#define BRIDGE_API extern "C" __attribute__((visibility("default")))
#endif
