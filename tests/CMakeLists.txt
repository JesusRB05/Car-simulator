# SPDX-License-Identifier: GPL-3.0-or-later
# Copyright (C) 2026 The Car Simulator contributors
find_package(meshoptimizer CONFIG REQUIRED)

add_executable(sim_tests
    test_main.cpp
    test_collision.cpp
    test_core.cpp
    test_modding.cpp
    test_catalog.cpp
    test_composition.cpp
    test_fingerprint.cpp
    test_modinstaller.cpp
    test_modmeta.cpp
    test_packagewriter.cpp
    test_physics.cpp
    test_render_math.cpp
    test_scripting.cpp
    test_vehicle.cpp
    test_drive.cpp
    test_manoeuvres.cpp
    test_performance.cpp
    test_dynamics.cpp
    test_crash.cpp
    test_input.cpp
    test_plugins.cpp
    test_vfs.cpp
    test_content.cpp
    test_carvisual.cpp
    test_gltf.cpp
    test_trackmodel.cpp
    test_barriers.cpp
    test_setup.cpp
    test_laptimer.cpp
    test_audio.cpp
    # The drive scene and the content catalogs live in the app; their
    # simulation half is render-free and tested directly.
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/CarAudio.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/Json.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/LapTimer.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/MeshLods.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/Obstacles.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/Track.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/TrackCollisionMesh.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/TrackLayout.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/drive/TrackModel.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/session/CarCatalog.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/session/CarLoader.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/session/CarSetup.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/session/SetupManager.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/session/CarRig.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/session/TrackCatalog.cpp
    ${CMAKE_SOURCE_DIR}/apps/sim/src/session/TrackLoader.cpp)

target_include_directories(sim_tests PRIVATE . ${CMAKE_SOURCE_DIR}/apps/sim/src)

# The content tests mount the real content/ and mods/ trees, so they need to
# know where the repository root is at build time.
file(TO_CMAKE_PATH "${CMAKE_SOURCE_DIR}" _sim_source_dir)
target_compile_definitions(sim_tests PRIVATE SIM_SOURCE_DIR="${_sim_source_dir}")

target_link_libraries(sim_tests
    PRIVATE
        sim::core
        sim::asset
        sim::audio
        sim::input
        sim::modding
        sim::physics
        sim::plugin_api
        sim::render
        sim::scripting
        sim::vfs
        sim::vehicle
        meshoptimizer::meshoptimizer
        doctest::doctest)

sim_configure_target(sim_tests)

add_test(NAME sim_tests COMMAND sim_tests)
# Generous timeout: the Lua sandbox tests must never hang on a runaway script.
set_tests_properties(sim_tests PROPERTIES TIMEOUT 300)

# Standalone determinism probe: prints the `stateHash` of a fixed joint scene, of
# a fixed contact scene and of a full car manoeuvre after a fixed number of
# steps. CI compares the lines between Windows and Linux to pin cross-platform
# bit-for-bit reproducibility (joints, collisions and the assembled vehicle).
add_executable(sim_determinism determinism.cpp)
target_link_libraries(sim_determinism PRIVATE sim::physics sim::vehicle)
sim_configure_target(sim_determinism)
add_test(NAME sim_determinism COMMAND sim_determinism)

# Headless offscreen GPU smoke tests. They need a Vulkan ICD (SwiftShader
# locally, Mesa lavapipe in CI) supplied through VK_ICD_FILENAMES. Enable with
# -DSIM_ENABLE_GPU_TESTS=ON and run with `ctest -L gpu`.
option(SIM_ENABLE_GPU_TESTS "Register headless offscreen GPU smoke tests" OFF)
set(SIM_VULKAN_ICD "" CACHE FILEPATH "Vulkan ICD JSON used by the headless GPU tests")

if(SIM_ENABLE_GPU_TESTS)
    set(_shot "${CMAKE_BINARY_DIR}/screenshots")
    file(MAKE_DIRECTORY "${_shot}")

    add_test(NAME sim_headless_default
             COMMAND $<TARGET_FILE:sim> --headless --frames 2 --screenshot "${_shot}/default.png" --scene default)
    add_test(NAME sim_headless_resize
             COMMAND $<TARGET_FILE:sim> --headless --frames 4 --resize 2 --screenshot "${_shot}/resize.png" --scene default)
    add_test(NAME sim_headless_validation
             COMMAND $<TARGET_FILE:sim> --headless --frames 2 --validation --screenshot "${_shot}/validation.png" --scene default)

    # Contact sheet: one labelled mosaic of every scene, for human review.
    add_test(NAME sim_contact_sheet
             COMMAND $<TARGET_FILE:sim> --headless --contact-sheet "${_shot}/contact_sheet.png"
                     --render-tests-sheet "${_shot}/render_tests_sheet.png")

    # Golden-image regression + semantic (projected pixel) checks per scene.
    # Approved references live in tests/golden/<driver>/, keyed by the Vulkan
    # driver that produced them (lavapipe in CI, SwiftShader as an alternative).
    # While a reference has not been approved yet, the verification test returns
    # exit code 77 and ctest reports it as SKIPPED (neither pass nor fail).
    set(SIM_GOLDEN_DRIVER "lavapipe" CACHE STRING "Vulkan driver whose golden references are used")
    set(_golden "${CMAKE_SOURCE_DIR}/tests/golden/${SIM_GOLDEN_DRIVER}")
    set(_candidates "${CMAKE_SOURCE_DIR}/screenshots/golden_candidates")
    # Static render-test scenes (fixed cameras, no physics) and physics scenes
    # (deterministically stepped 1.5 s before capture, overlay included).
    set(_render_scenes default grid pyramid ramp orbit tower checker rows)
    set(_physics_scenes drop oscillator pendulum double_pendulum chain dzhanibekov gyro masses)
    set(_scenes ${_render_scenes} ${_physics_scenes})
    set(_golden_tests "")
    foreach(_scene IN LISTS _scenes)
        set(_test "sim_golden_${_scene}")
        add_test(NAME ${_test}
                 COMMAND $<TARGET_FILE:sim> --headless --frames 2 --width 640 --height 360
                         --scene ${_scene} --verify-golden --golden-dir "${_golden}" --semantic)
        set_tests_properties(${_test} PROPERTIES SKIP_RETURN_CODE 77)
        list(APPEND _golden_tests ${_test})
    endforeach()

    # The instanced debug-draw overlay (ground grid + world axes on the `grid`
    # scene) has its own reference so a regression in the instancing pipeline is
    # caught. No semantic probes: the overlay is decorative.
    add_test(NAME sim_golden_debug_overlay
             COMMAND $<TARGET_FILE:sim> --headless --frames 2 --width 640 --height 360
                     --scene grid --debug-draw --verify-golden --golden-dir "${_golden}")
    set_tests_properties(sim_golden_debug_overlay PROPERTIES SKIP_RETURN_CODE 77)
    list(APPEND _golden_tests sim_golden_debug_overlay)

    # Absolute screen-orientation test: the `orientation` harness scene keeps
    # its off-axis boxes and horizon check enabled even while the golden
    # references are still pending approval, so the RHI viewport flip and the
    # winding convention stay pinned by a test that always runs.
    add_test(NAME sim_semantics_orientation
             COMMAND $<TARGET_FILE:sim> --headless --frames 1 --width 640 --height 360
                     --scene orientation --semantic)
    set(_gpu_tests sim_headless_default sim_headless_resize sim_headless_validation sim_contact_sheet ${_golden_tests}
                   sim_semantics_orientation)
    set_tests_properties(${_gpu_tests} PROPERTIES LABELS gpu WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}")

    # Regenerate golden candidates for the selected driver (run manually after
    # intentional changes). Candidates go to screenshots/golden_candidates/,
    # never to tests/golden/: they are only committed once a human approves
    # them. Approval = copying the candidate into tests/golden/<driver>/.
    #   cmake --build <build> --target update_golden
    add_custom_target(update_golden
        COMMAND ${CMAKE_COMMAND} -E echo "Regenerating golden candidates into ${_candidates}"
        WORKING_DIRECTORY "${CMAKE_SOURCE_DIR}"
        VERBATIM)
    foreach(_scene IN LISTS _scenes)
        add_custom_command(TARGET update_golden POST_BUILD
            COMMAND $<TARGET_FILE:sim> --headless --frames 1 --width 640 --height 360
                    --scene ${_scene} --update-golden --golden-dir "${_candidates}" --semantic
            VERBATIM)
    endforeach()
    add_custom_command(TARGET update_golden POST_BUILD
        COMMAND $<TARGET_FILE:sim> --headless --frames 1 --width 640 --height 360
                --scene grid --debug-draw --update-golden --golden-dir "${_candidates}"
        VERBATIM)
    add_custom_command(TARGET update_golden POST_BUILD
        COMMAND $<TARGET_FILE:sim> --headless --frames 1 --width 640 --height 360
                --scene orientation --update-golden --golden-dir "${_candidates}" --semantic
        VERBATIM)
    if(SIM_VULKAN_ICD)
        # The Vulkan loader on Windows rejects forward slashes in the ICD path.
        file(TO_NATIVE_PATH "${SIM_VULKAN_ICD}" _icd_native)
        set_tests_properties(${_gpu_tests} PROPERTIES ENVIRONMENT "VK_ICD_FILENAMES=${_icd_native}")
    endif()
endif()
