cmake_minimum_required(VERSION 3.20)
project(ApexBenchLTS LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)
set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

function(apexbench_set_warnings target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /permissive-)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
    endif()
endfunction()

find_package(Threads REQUIRED)

add_library(apexbench_core STATIC
    src/drivetrain.cpp
    src/io.cpp
    src/io_import.cpp
    src/io_track.cpp
    src/sector_analysis.cpp
    src/solver.cpp
    src/sweep.cpp
    src/sweep_2d.cpp
    src/tire_model.cpp
    src/stint.cpp

)

target_link_libraries(apexbench_core
    PUBLIC
        Threads::Threads
)

target_include_directories(apexbench_core
    PUBLIC
        ${CMAKE_CURRENT_SOURCE_DIR}/include
)

target_include_directories(apexbench_core
    SYSTEM PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/third_party
)

apexbench_set_warnings(apexbench_core)

add_executable(apexbench_engine
    src/main.cpp
    src/cli_subcommands.cpp
)

target_link_libraries(apexbench_engine
    PRIVATE
        apexbench_core
)

apexbench_set_warnings(apexbench_engine)

include(CTest)

if(BUILD_TESTING)
    add_executable(apexbench_tests
        tests/test_engine.cpp
    )

    target_link_libraries(apexbench_tests
        PRIVATE
            apexbench_core
    )

   target_compile_definitions(apexbench_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_tests)

    add_test(
        NAME apexbench_unit_and_regression
        COMMAND apexbench_tests
    )

    add_test(
        NAME apexbench_cli_help
        COMMAND apexbench_engine --help
    )

    add_executable(apexbench_track_tests
        tests/test_track_editor.cpp    
    )

    target_link_libraries(apexbench_track_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_track_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_track_tests)

    add_test(
        NAME apexbench_track_editor
        COMMAND apexbench_track_tests
    )

    add_executable(apexbench_track_import_tests
        tests/test_track_import.cpp
    )

    target_link_libraries(apexbench_track_import_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_track_import_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_track_import_tests)

    add_test(
        NAME apexbench_track_import
        COMMAND apexbench_track_import_tests
    )

    add_executable(apexbench_sector_tests
        tests/test_sector_analysis.cpp
    )

    target_link_libraries(apexbench_sector_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_sector_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_sector_tests)

    add_test(
        NAME apexbench_sector_analysis
        COMMAND apexbench_sector_tests
    )

    add_executable(apexbench_sweep_tests
        tests/test_sweep.cpp
    )

    target_link_libraries(apexbench_sweep_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_sweep_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_sweep_tests)

    add_test(
        NAME apexbench_sweep
        COMMAND apexbench_sweep_tests
    )

    add_executable(apexbench_sweep_2d_tests
        tests/test_sweep_2d.cpp
    )

    target_link_libraries(apexbench_sweep_2d_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_sweep_2d_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_sweep_2d_tests)

    add_test(
        NAME apexbench_sweep_2d
        COMMAND apexbench_sweep_2d_tests
    )

    add_test(
        NAME apexbench_cli_sweep_list
        COMMAND apexbench_engine sweep --list-params
    )

    add_test(
        NAME apexbench_cli_sweep_smoke
        COMMAND apexbench_engine sweep
            --vehicle "${CMAKE_CURRENT_SOURCE_DIR}/data/vehicles/fsae_baseline.json"
            --track "${CMAKE_CURRENT_SOURCE_DIR}/data/tracks/oval_test.json"
            --param lltd_front
            --steps 3
            --out "${CMAKE_CURRENT_BINARY_DIR}/cli_smoke/sweep1d.csv"
    )

    add_test(
        NAME apexbench_cli_sweep2d_smoke
        COMMAND apexbench_engine sweep2d
            --vehicle "${CMAKE_CURRENT_SOURCE_DIR}/data/vehicles/fsae_baseline.json"
            --track "${CMAKE_CURRENT_SOURCE_DIR}/data/tracks/oval_test.json"
            --x-param lltd_front --x-steps 2
            --y-param aero_balance_front --y-steps 2
            --threads 2
            --out "${CMAKE_CURRENT_BINARY_DIR}/cli_smoke/sweep2d.csv"
    )

    add_test(
        NAME apexbench_cli_sector_smoke
        COMMAND apexbench_engine sector
            --vehicle "${CMAKE_CURRENT_SOURCE_DIR}/data/vehicles/fsae_baseline.json"
            --track "${CMAKE_CURRENT_SOURCE_DIR}/data/tracks/oval_test.json"
            --model load_transfer
            --ref-model point_mass
            --out "${CMAKE_CURRENT_BINARY_DIR}/cli_smoke/sector_cmp.csv"
    )

    add_test(
        NAME apexbench_cli_import_help
        COMMAND apexbench_engine import --help
    )

    add_executable(apexbench_banking_tests
        tests/test_banking.cpp
    )

    target_link_libraries(apexbench_banking_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_banking_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_banking_tests)

    add_test(
        NAME apexbench_banking
        COMMAND apexbench_banking_tests
    )

    add_executable(apexbench_regen_stint_tests
        tests/test_regen_and_stint.cpp
    )

    target_link_libraries(apexbench_regen_stint_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_regen_stint_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_regen_stint_tests)

    add_test(
        NAME apexbench_regen_stint
        COMMAND apexbench_regen_stint_tests
    )

    add_test(
        NAME apexbench_cli_stint_help
        COMMAND apexbench_engine stint --help
    )

    add_test(
        NAME apexbench_cli_stint_smoke
        COMMAND apexbench_engine stint
            --vehicle "${CMAKE_CURRENT_SOURCE_DIR}/data/vehicles/fsae_baseline.json"
            --track "${CMAKE_CURRENT_SOURCE_DIR}/data/tracks/oval_test.json"
            --model load_transfer
            --laps 3
            --grip-drop-lap 0.03
            --min-grip 0.80
            --out "${CMAKE_CURRENT_BINARY_DIR}/cli_smoke/stint.csv"
    )

    add_executable(apexbench_transient_drivetrain_tests
        tests/test_transient_drivetrain.cpp
    )

    target_link_libraries(apexbench_transient_drivetrain_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_transient_drivetrain_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_transient_drivetrain_tests)

    add_test(
        NAME apexbench_transient_drivetrain
        COMMAND apexbench_transient_drivetrain_tests
    )

    add_executable(apexbench_grade_tests
        tests/test_grade.cpp
    )

    target_link_libraries(apexbench_grade_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_grade_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_grade_tests)

    add_test(
        NAME apexbench_grade
        COMMAND apexbench_grade_tests
    )

    add_executable(apexbench_tire_thermal_tests
        tests/test_tire_thermal.cpp
    )

    target_link_libraries(apexbench_tire_thermal_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_tire_thermal_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_tire_thermal_tests)

    add_test(
        NAME apexbench_tire_thermal
        COMMAND apexbench_tire_thermal_tests
    )

    add_executable(apexbench_roll_stiffness_lltd_tests
        tests/test_roll_stiffness_lltd.cpp
    )

    target_link_libraries(apexbench_roll_stiffness_lltd_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_roll_stiffness_lltd_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_roll_stiffness_lltd_tests)

    add_test(
        NAME apexbench_roll_stiffness_lltd
        COMMAND apexbench_roll_stiffness_lltd_tests
    )

    add_executable(apexbench_brake_regen_axle_tests
        tests/test_brake_regen_axle.cpp
    )

    target_link_libraries(apexbench_brake_regen_axle_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_brake_regen_axle_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_brake_regen_axle_tests)

    add_test(
        NAME apexbench_brake_regen_axle
        COMMAND apexbench_brake_regen_axle_tests
    )

    add_executable(apexbench_thermal_convergence_tests
        tests/test_thermal_convergence.cpp
    )

    target_link_libraries(apexbench_thermal_convergence_tests
        PRIVATE
            apexbench_core
    )

    target_compile_definitions(apexbench_thermal_convergence_tests
        PRIVATE
            APEXBENCH_SOURCE_DIR="${CMAKE_CURRENT_SOURCE_DIR}"
    )

    apexbench_set_warnings(apexbench_thermal_convergence_tests)

    add_test(
        NAME apexbench_thermal_convergence
        COMMAND apexbench_thermal_convergence_tests
    )

endif()