cmake_minimum_required(VERSION 3.16)
project(EdgeVisionPocket VERSION 0.0.1 LANGUAGES CXX)

option(POCKET_ENABLE_X5_SDK "Enable RDK X5 HBN/DNN C++ targets" OFF)

set(POCKET_PLATFORM host CACHE STRING "Native build platform: host or x5")
set_property(CACHE POCKET_PLATFORM PROPERTY STRINGS host x5)
set(POCKET_SANITIZER none CACHE STRING "Sanitizer: none, address or thread")
set_property(CACHE POCKET_SANITIZER PROPERTY STRINGS none address thread)

if(POCKET_PLATFORM STREQUAL "x5")
    if(NOT CMAKE_SYSTEM_NAME STREQUAL "Linux" OR
       NOT CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64)$")
        message(FATAL_ERROR "The x5 profile requires Linux/aarch64")
    endif()
elseif(NOT POCKET_PLATFORM STREQUAL "host")
    message(FATAL_ERROR "POCKET_PLATFORM must be host or x5")
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
if(MSVC)
    add_compile_options(/W4 /WX /utf-8)
else()
    add_compile_options($<$<COMPILE_LANGUAGE:CXX>:-Wall>
                        $<$<COMPILE_LANGUAGE:CXX>:-Wextra>
                        $<$<COMPILE_LANGUAGE:CXX>:-Werror>)
endif()
if(NOT POCKET_SANITIZER STREQUAL "none")
    if(MSVC OR NOT POCKET_SANITIZER MATCHES "^(address|thread)$")
        message(FATAL_ERROR "Choose address or thread with GCC/Clang")
    endif()
    add_compile_options(-fsanitize=${POCKET_SANITIZER} -fno-omit-frame-pointer)
    add_link_options(-fsanitize=${POCKET_SANITIZER})
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux" AND CMAKE_SYSTEM_PROCESSOR STREQUAL "x86_64"
       AND CMAKE_CXX_COMPILER_ID STREQUAL "GNU")
        # Stabilize the sanitizer executable's load address on high-ASLR hosts.
        add_compile_options(-fno-pie)
        add_link_options(-no-pie)
    endif()
endif()

message(STATUS "Pocket P1-B: ${POCKET_PLATFORM}, ${CMAKE_SYSTEM_PROCESSOR}, ${POCKET_SANITIZER}")
find_package(Threads REQUIRED)
add_library(pocket_system STATIC src/system/power_thermal_sampler.cpp src/system/power_governor.cpp
    src/system/energy_budget.cpp src/common/incident_recorder.cpp)
target_include_directories(pocket_system PUBLIC src)

add_library(pocket_record STATIC src/record/record_policy.cpp)
target_include_directories(pocket_record PUBLIC src)
target_link_libraries(pocket_record PUBLIC Threads::Threads)

add_library(pocket_yolo_postprocess STATIC src/inference/yolo_postprocess.cpp
    src/inference/yolo_pose_postprocess.cpp)
target_include_directories(pocket_yolo_postprocess PUBLIC src)

add_library(pocket_modes STATIC src/modes/shoot_mode.cpp)
target_include_directories(pocket_modes PUBLIC src)

add_library(pocket_tracking STATIC src/tracking/byte_tracker.cpp src/tracking/subject_selector.cpp
    src/tracking/appearance_reid.cpp
    src/tracking/track_eval.cpp)
target_include_directories(pocket_tracking PUBLIC src)
target_link_libraries(pocket_tracking PUBLIC Threads::Threads)

add_library(pocket_imaging STATIC src/composition/framing_anchor.cpp src/quality/sharpness.cpp
    src/quality/focus_bench.cpp src/stabilization/horizon_estimator.cpp
    src/quality/color_pipeline.cpp src/quality/isp_3a.cpp src/quality/iq_evaluator.cpp
    src/quality/frame_analysis_cache.cpp)
target_include_directories(pocket_imaging PUBLIC src)
target_link_libraries(pocket_yolo_postprocess PUBLIC pocket_imaging pocket_tracking)

add_library(pocket_extensions STATIC src/focus/af_controller.cpp src/eis/eis_stabilizer.cpp
    src/interaction/gesture_record.cpp)
target_include_directories(pocket_extensions PUBLIC src)
target_link_libraries(pocket_extensions PUBLIC pocket_imaging pocket_tracking)

set(pocket_nominal_calibration
    "${CMAKE_CURRENT_SOURCE_DIR}/configs/calibration/nominal_imx415_fl28_640x360.yaml")
add_library(pocket_servo STATIC src/calibration/camera_model.cpp src/calibration/calibration_loader.cpp
    src/control/visual_servo.cpp src/control/servo_bench.cpp)
target_include_directories(pocket_servo PUBLIC src)
target_compile_definitions(pocket_servo PRIVATE POCKET_NOMINAL_CALIBRATION_PATH="${pocket_nominal_calibration}")
target_link_libraries(pocket_servo PRIVATE pocket_imaging pocket_tracking)

add_library(pocket_core STATIC src/replay.cpp src/gimbal/codec.cpp)
target_include_directories(pocket_core PUBLIC src)

add_library(pocket_app_core STATIC src/app/pocket_orchestrator.cpp)
target_include_directories(pocket_app_core PUBLIC src)
target_link_libraries(pocket_app_core PUBLIC pocket_modes pocket_tracking pocket_imaging
    pocket_servo pocket_record)

add_executable(pocket_p_bench src/app/p_bench.cpp)
target_link_libraries(pocket_p_bench PRIVATE pocket_app_core pocket_extensions pocket_yolo_postprocess)

add_executable(pocket_replay src/main.cpp)
target_compile_definitions(pocket_replay PRIVATE POCKET_PLATFORM="${POCKET_PLATFORM}")
target_link_libraries(pocket_replay PRIVATE pocket_core)

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
    add_executable(pocket_p7b_bench src/app/p7b_bench.cpp)
    target_link_libraries(pocket_p7b_bench PRIVATE pocket_core pocket_tracking pocket_app_core util)

    add_executable(pocket_uart src/gimbal/uart_worker.cpp)
    target_link_libraries(pocket_uart PRIVATE pocket_core)
    if(POCKET_PLATFORM STREQUAL "x5" AND POCKET_SANITIZER STREQUAL "none")
        target_compile_definitions(pocket_uart PRIVATE POCKET_X5_HOLD)
    endif()
endif()

if(POCKET_ENABLE_X5_SDK)
    if(NOT POCKET_PLATFORM STREQUAL "x5")
        message(FATAL_ERROR "POCKET_ENABLE_X5_SDK requires the x5 platform profile")
    endif()
    enable_language(C)
    set(x5_sdk_samples "/app/multimedia_samples" CACHE PATH "X5 multimedia SDK samples")
    set(x5_sensors "${x5_sdk_samples}/vp_sensors")
    find_path(x5_dnn_include dnn/hb_dnn.h REQUIRED)
    find_path(x5_hbn_include hbn_api.h REQUIRED)
    find_library(x5_dnn dnn REQUIRED)
    foreach(lib IN ITEMS cam vpf hbmem multimedia)
        find_library(x5_${lib} ${lib} HINTS /usr/hobot/lib REQUIRED)
    endforeach()
    if(NOT EXISTS "${x5_sensors}/vp_sensors.c")
        message(FATAL_ERROR "X5 vendor sensor configurations missing from ${x5_sensors}")
    endif()
    file(GLOB sensor_configs CONFIGURE_DEPENDS "${x5_sensors}/*/*.c")
    add_library(pocket_x5_sensors STATIC "${x5_sensors}/vp_sensors.c" ${sensor_configs})
    target_include_directories(pocket_x5_sensors SYSTEM PUBLIC "${x5_sensors}"
        "${x5_hbn_include}" /usr/hobot/include /usr/hobot/include/HAL)

    add_executable(pocket_vision_bench src/app/vision_bench.cpp src/media/x5_camera.cpp
        src/inference/bpu_yolo.cpp)
    target_include_directories(pocket_vision_bench SYSTEM PRIVATE "${x5_dnn_include}")
    target_link_libraries(pocket_vision_bench PRIVATE pocket_yolo_postprocess pocket_tracking
        pocket_x5_sensors "${x5_cam}" "${x5_vpf}" "${x5_hbmem}" "${x5_dnn}")

    add_executable(pocket_p7a_capture src/app/p7a_capture.cpp src/media/x5_camera.cpp)
    target_link_libraries(pocket_p7a_capture PRIVATE pocket_imaging pocket_x5_sensors
        "${x5_cam}" "${x5_vpf}" "${x5_hbmem}")

    add_executable(pocket_isp_probe src/app/isp_probe.cpp src/media/x5_camera.cpp src/media/x5_isp_backend.cpp)
    target_link_libraries(pocket_isp_probe PRIVATE pocket_imaging pocket_x5_sensors
        "${x5_cam}" "${x5_vpf}" "${x5_hbmem}")

    add_executable(pocket_video_eval src/app/video_eval.cpp src/inference/bpu_yolo.cpp src/inference/bpu_yolo_pose.cpp)
    target_include_directories(pocket_video_eval SYSTEM PRIVATE "${x5_dnn_include}")
    target_link_libraries(pocket_video_eval PRIVATE pocket_yolo_postprocess pocket_tracking
        pocket_imaging pocket_servo "${x5_dnn}" "${x5_hbmem}")

    target_sources(pocket_p7b_bench PRIVATE src/media/x5_camera.cpp src/inference/bpu_yolo.cpp)
    target_compile_definitions(pocket_p7b_bench PRIVATE POCKET_HAS_X5_SDK=1)
    target_include_directories(pocket_p7b_bench SYSTEM PRIVATE "${x5_dnn_include}")
    target_link_libraries(pocket_p7b_bench PRIVATE pocket_yolo_postprocess pocket_x5_sensors
        "${x5_cam}" "${x5_vpf}" "${x5_hbmem}" "${x5_dnn}")

    add_executable(pocket_record_bench src/app/record_bench.cpp src/media/x5_camera.cpp
        src/inference/bpu_yolo.cpp src/record/vpu_recorder.cpp)
    target_compile_definitions(pocket_record_bench PRIVATE POCKET_HAS_X5_SDK=1)
    target_include_directories(pocket_record_bench SYSTEM PRIVATE "${x5_dnn_include}")
    target_link_libraries(pocket_record_bench PRIVATE pocket_record pocket_yolo_postprocess pocket_imaging
        pocket_tracking pocket_x5_sensors "${x5_cam}" "${x5_vpf}" "${x5_hbmem}" "${x5_dnn}"
        "${x5_multimedia}")

    add_executable(pocket_app src/app/pocket_app.cpp src/media/x5_camera.cpp
        src/inference/bpu_yolo.cpp src/record/vpu_recorder.cpp)
    target_compile_definitions(pocket_app PRIVATE POCKET_HAS_X5_SDK=1)
    target_include_directories(pocket_app SYSTEM PRIVATE "${x5_dnn_include}")
    target_link_libraries(pocket_app PRIVATE pocket_app_core pocket_core pocket_yolo_postprocess pocket_extensions pocket_imaging
        pocket_x5_sensors "${x5_cam}" "${x5_vpf}" "${x5_hbmem}" "${x5_dnn}" "${x5_multimedia}" util)

    find_package(JPEG REQUIRED)
    add_executable(pocket_studio_bridge src/app/studio_bridge.cpp src/media/x5_camera.cpp
        src/media/x5_isp_backend.cpp src/inference/bpu_yolo.cpp src/inference/bpu_yolo_pose.cpp
        src/record/vpu_recorder.cpp)
    target_compile_definitions(pocket_studio_bridge PRIVATE POCKET_HAS_X5_SDK=1)
    target_include_directories(pocket_studio_bridge SYSTEM PRIVATE "${x5_dnn_include}")
    target_link_libraries(pocket_studio_bridge PRIVATE pocket_record pocket_yolo_postprocess
        pocket_tracking pocket_imaging pocket_extensions pocket_servo pocket_system pocket_x5_sensors
        "${x5_cam}" "${x5_vpf}" "${x5_hbmem}"
        "${x5_dnn}" "${x5_multimedia}" JPEG::JPEG)
endif()

include(CTest)
if(BUILD_TESTING)
    add_executable(test_power_thermal_sampler tests/system/test_power_thermal_sampler.cpp)
    target_link_libraries(test_power_thermal_sampler PRIVATE pocket_system)
    add_test(NAME power_thermal_sampler COMMAND test_power_thermal_sampler)

    add_executable(test_power_governor tests/system/test_power_governor.cpp)
    target_link_libraries(test_power_governor PRIVATE pocket_system)
    add_test(NAME power_governor COMMAND test_power_governor)

    add_executable(test_energy_budget tests/system/test_energy_budget.cpp)
    target_link_libraries(test_energy_budget PRIVATE pocket_system)
    add_test(NAME energy_budget COMMAND test_energy_budget)

    add_executable(test_incident_recorder tests/common/test_incident_recorder.cpp)
    target_link_libraries(test_incident_recorder PRIVATE pocket_system)
    add_test(NAME incident_recorder COMMAND test_incident_recorder)

    add_executable(test_frame_pool tests/common/test_frame_pool.cpp)
    target_link_libraries(test_frame_pool PRIVATE pocket_record)
    add_test(NAME frame_pool COMMAND test_frame_pool)

    add_executable(test_fault_and_latency tests/fault/test_fault_and_latency.cpp)
    target_link_libraries(test_fault_and_latency PRIVATE pocket_modes pocket_tracking pocket_core)
    add_test(NAME fault_and_latency COMMAND test_fault_and_latency)

    add_executable(test_tracker_identity tests/identity/test_tracker_identity.cpp)
    target_link_libraries(test_tracker_identity PRIVATE pocket_tracking)
    add_test(NAME tracker_identity COMMAND test_tracker_identity)

    add_executable(test_subject_selector tests/tracking/test_subject_selector.cpp)
    target_link_libraries(test_subject_selector PRIVATE pocket_tracking)
    add_test(NAME subject_selector COMMAND test_subject_selector)

    add_executable(test_appearance_reid tests/tracking/test_appearance_reid.cpp)
    target_link_libraries(test_appearance_reid PRIVATE pocket_tracking)
    add_test(NAME appearance_reid COMMAND test_appearance_reid)

    add_executable(test_track_eval tests/identity/test_track_eval.cpp)
    target_link_libraries(test_track_eval PRIVATE pocket_tracking)
    add_test(NAME track_eval COMMAND test_track_eval)

    add_executable(test_visual_servo tests/servo/test_visual_servo.cpp)
    target_link_libraries(test_visual_servo PRIVATE pocket_servo pocket_tracking)
    add_test(NAME visual_servo COMMAND test_visual_servo)

    add_executable(test_calibration_and_p4 tests/calibration/test_calibration_and_p4.cpp)
    target_link_libraries(test_calibration_and_p4 PRIVATE pocket_servo)
    add_test(NAME calibration_and_p4 COMMAND test_calibration_and_p4 "${pocket_nominal_calibration}")

    add_executable(test_horizon_and_focus tests/stabilization/test_horizon_and_focus.cpp)
    target_link_libraries(test_horizon_and_focus PRIVATE pocket_app_core)
    add_test(NAME horizon_and_focus COMMAND test_horizon_and_focus)

    add_executable(test_p8_extensions tests/extensions/test_p8_extensions.cpp)
    target_link_libraries(test_p8_extensions PRIVATE pocket_extensions)
    add_test(NAME p8_extensions COMMAND test_p8_extensions)

    add_executable(test_composition_quality tests/composition/test_composition_quality.cpp)
    target_link_libraries(test_composition_quality PRIVATE pocket_imaging)
    add_test(NAME composition_quality COMMAND test_composition_quality)

    add_executable(test_color_and_3a tests/quality/test_color_and_3a.cpp)
    target_link_libraries(test_color_and_3a PRIVATE pocket_imaging)
    add_test(NAME color_and_3a COMMAND test_color_and_3a)

    add_executable(test_frame_analysis_cache tests/quality/test_frame_analysis_cache.cpp)
    target_link_libraries(test_frame_analysis_cache PRIVATE pocket_imaging)
    add_test(NAME frame_analysis_cache COMMAND test_frame_analysis_cache)

    add_executable(test_isp_controller tests/quality/test_isp_controller.cpp)
    target_include_directories(test_isp_controller PRIVATE src)
    add_test(NAME isp_controller COMMAND test_isp_controller)

    add_executable(test_color_pipeline tests/quality/test_color_pipeline.cpp)
    target_link_libraries(test_color_pipeline PRIVATE pocket_imaging)
    add_test(NAME color_pipeline COMMAND test_color_pipeline)

    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        find_package(Python3 COMPONENTS Interpreter REQUIRED)
        add_test(NAME p7b_bench_smoke COMMAND "${Python3_EXECUTABLE}" -B -c [=[
import csv
from pathlib import Path
import subprocess
import sys
import tempfile

with tempfile.TemporaryDirectory(prefix='p7b-smoke-') as out:
    bench = sys.argv[1]
    ab = Path(out) / 'ab'
    faults = Path(out) / 'faults'
    subprocess.run([bench, '--mode', 'ab', '--duration', '2', '--rounds', '1',
                    '--out', str(ab)], check=True)
    subprocess.run([bench, '--mode', 'faults', '--trials', '2', '--out', str(faults)], check=True)
    with (ab / 'latency.csv').open() as report:
        rows = list(csv.DictReader(report))
        assert len(rows) == 4 and all(int(row['frames_produced']) == 60 and
            int(row['frames_processed']) > 0 and int(row['tx_frames']) > 0 and
            int(row['frames_produced']) == int(row['frames_processed']) +
            int(row['overwritten_or_dropped']) + int(row['in_flight_remaining']) for row in rows), rows
    with (faults / 'fault.csv').open() as report:
        rows = list(csv.DictReader(report))
        assert len(rows) == 12 and all(row['passed'] == '1' and row['post_revoke_nonzero'] == '0'
            and row['recovered_state'] == 'OBSERVE' for row in rows), rows
]=] $<TARGET_FILE:pocket_p7b_bench>)
        set_tests_properties(p7b_bench_smoke PROPERTIES TIMEOUT 45)

        add_executable(test_gate tests/pty/test_gate.cpp)
        target_link_libraries(test_gate PRIVATE pocket_core)
        add_test(NAME gate COMMAND test_gate)
        add_test(NAME uart_worker COMMAND "${Python3_EXECUTABLE}" -B
            "${CMAKE_CURRENT_SOURCE_DIR}/tests/pty/test_worker.py" $<TARGET_FILE:pocket_uart>)
        if(POCKET_SANITIZER STREQUAL "address")
            # X5 ASan/LSan process teardown alone takes ~5.5s per subprocess.
            set_tests_properties(uart_worker PROPERTIES TIMEOUT 120 ENVIRONMENT "POCKET_ASAN=1")
        else()
            set_tests_properties(uart_worker PROPERTIES TIMEOUT 60)
        endif()
        add_executable(test_xf tests/pty/test_xf.cpp)
        target_link_libraries(test_xf PRIVATE pocket_core util)
        foreach(case IN ITEMS fixtures fragments modes pty)
            add_test(NAME xf_${case} COMMAND test_xf
                "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/xf-packets.tsv" "${case}")
            set_tests_properties(xf_${case} PROPERTIES TIMEOUT 8)
        endforeach()
    endif()
    add_executable(test_replay tests/test_replay.cpp)
    target_link_libraries(test_replay PRIVATE pocket_core)
    set(samples "${CMAKE_CURRENT_SOURCE_DIR}/tests/fixtures/uart-motion.log")
    foreach(case IN ITEMS missing_config unknown_axis calibration_mismatch simulation bad_sample)
        add_test(NAME ${case} COMMAND test_replay ${case} "${samples}")
    endforeach()
    add_test(NAME replay_cli COMMAND pocket_replay "${samples}")
    set_tests_properties(replay_cli PROPERTIES
        PASS_REGULAR_EXPRESSION "frames=6 simulated_span_ms=50 serial_open_attempts=0 motion_commands=0")
    # A non-zero exit from the sanitizer runtime is not an expected rejection.
    add_test(NAME missing_file COMMAND "${CMAKE_COMMAND}"
        "-DAPP=$<TARGET_FILE:pocket_replay>" "-DINPUT=${samples}.absent"
        -P "${CMAKE_CURRENT_SOURCE_DIR}/tests/missing_file.cmake")

    add_executable(test_yolo_postprocess tests/inference/test_yolo_postprocess.cpp)
    target_link_libraries(test_yolo_postprocess PRIVATE pocket_yolo_postprocess pocket_tracking)
    add_test(NAME yolo_postprocess COMMAND test_yolo_postprocess)

    add_executable(test_yolo_pose_postprocess tests/inference/test_yolo_pose_postprocess.cpp)
    target_link_libraries(test_yolo_pose_postprocess PRIVATE pocket_yolo_postprocess)
    add_test(NAME yolo_pose_postprocess COMMAND test_yolo_pose_postprocess)

    add_executable(test_record_and_snapshot tests/record/test_record_and_snapshot.cpp)
    target_link_libraries(test_record_and_snapshot PRIVATE pocket_record)
    if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
        target_sources(test_record_and_snapshot PRIVATE src/record/vpu_recorder.cpp)
        target_compile_definitions(test_record_and_snapshot PRIVATE POCKET_TEST_VPU_ENCODER)
    endif()
    add_test(NAME record_and_snapshot COMMAND test_record_and_snapshot)

    add_executable(test_pocket_orchestrator tests/app/test_pocket_orchestrator.cpp)
    target_link_libraries(test_pocket_orchestrator PRIVATE pocket_app_core)
    add_test(NAME pocket_orchestrator COMMAND test_pocket_orchestrator)
    if(POCKET_SANITIZER STREQUAL "thread")
        # X5 Debug (-O0) TSan instruments the 3x 640x360 Y-plane sharpness scans.
        set_tests_properties(pocket_orchestrator PROPERTIES TIMEOUT 60)
    endif()
endif()
