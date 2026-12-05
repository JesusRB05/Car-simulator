# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The Car Simulator contributors
#
# Overlay of vcpkg's x64-linux triplet. The only change is for ktx: on the CI
# runners its SSE kernels are compiled without -msse4.1 and stop with
# "#error Please check your compiler options", so the Basis SSE path is off.
set(VCPKG_TARGET_ARCHITECTURE x64)
set(VCPKG_CRT_LINKAGE dynamic)
set(VCPKG_LIBRARY_LINKAGE static)
set(VCPKG_CMAKE_SYSTEM_NAME Linux)

if(PORT STREQUAL "ktx")
    list(APPEND VCPKG_CMAKE_CONFIGURE_OPTIONS "-DBASISU_SUPPORT_SSE=OFF")
endif()
