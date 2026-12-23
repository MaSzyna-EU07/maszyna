/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// GLM as the whole game has it: the one place its switches are set, for the code built with the precompiled header (stdafx.h) and
// for the libraries built without it (eu07_trees). a library with other switches would have its own definitions of the inline
// functions of GLM beside those of the game, two bodies under one name, of which the linker keeps either

#if defined(__aarch64__) || defined(__arm64__)
#define GLM_FORCE_NEON
#elif defined(__AVX2__) // set by /arch:AVX2 or -mavx2 (ENABLE_AVX2); without it GLM falls back to SSE2
#define GLM_FORCE_AVX2
#endif
#define GLM_FORCE_SWIZZLE
#define GLM_ENABLE_EXPERIMENTAL
#define GLM_FORCE_CTOR_INIT
#ifdef _MSC_VER
#define GLM_FORCE_INLINE
#endif
#define GLM_FORCE_INTRINSICS
#include <glm/glm.hpp>
