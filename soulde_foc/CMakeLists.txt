cmake_minimum_required(VERSION 3.16)

project(soulde_foc VERSION 0.1.0 LANGUAGES C)

option(SOULDE_FOC_BUILD_TESTS "Build soulde_foc tests" ON)

add_library(soulde_foc STATIC
	src/foc.c
	src/host_parameters.c
	src/app.c
	src/can_protocol.c
	src/current_control.c
	src/current_reference.c
	src/current_sample.c
	src/detection.c
	src/encoder.c
	src/modulation.c
	src/motor_state.c
	src/outer_control.c
	src/output_state.c
	src/platform.c
	src/protection.c
	src/rotor_estimation.c
	src/transforms.c
	src/voltage_reconstruction.c
)

add_library(soulde::foc ALIAS soulde_foc)

target_include_directories(soulde_foc
	PUBLIC
		$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
)

target_compile_features(soulde_foc PUBLIC c_std_99)

if(CMAKE_C_COMPILER_ID MATCHES "GNU|Clang")
	target_compile_options(soulde_foc PRIVATE -Wall -Wextra -Wpedantic)
endif()

target_link_libraries(soulde_foc PUBLIC m)

if(SOULDE_FOC_BUILD_TESTS)
	enable_testing()
	add_subdirectory(tests)
endif()
