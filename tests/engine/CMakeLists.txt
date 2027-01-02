# Tests of the parts of the game which stand on its input devices, the models of the scenery and the cab of the driver
# (input/gamepadinput.cpp, utilities/uart.cpp, model/AnimModel.cpp and the like). They have a program of their own, beside
# tests/unit, as the stand-ins these files need (fake_*.cpp) are of the very classes other tests of tests/unit stand in for in
# their own way, or link whole. They run with the unit tests, as part of the build.

set(ENGINE_TESTS_NAME eu07_engine_tests)

# a new *.cpp or file in data/ (the texts kept of what the code does) is picked up on its own
file(GLOB ENGINE_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
file(GLOB ENGINE_TEST_DATA CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/data/*")

add_executable(${ENGINE_TESTS_NAME}
	${ENGINE_TEST_SOURCES}
	"${CMAKE_SOURCE_DIR}/application/uitranscripts.cpp"
	"${CMAKE_SOURCE_DIR}/input/gamepadinput.cpp"
	"${CMAKE_SOURCE_DIR}/input/commanddescriptions.cpp"
	"${CMAKE_SOURCE_DIR}/input/drivermouseinput.cpp"
	"${CMAKE_SOURCE_DIR}/input/keyboardinput.cpp"
	"${CMAKE_SOURCE_DIR}/model/AnimModel.cpp"
	"${CMAKE_SOURCE_DIR}/model/partposes.cpp"
	# which instances the tiles of the surroundings keep (test_tile_instances.cpp)
	"${CMAKE_SOURCE_DIR}/simulation/tileinstances.cpp"
	"${CMAKE_SOURCE_DIR}/utilities/Float3d.cpp"
	# the head tracking, on the joystick of fake_joystick.cpp (test_headtrack.cpp)
	"${CMAKE_SOURCE_DIR}/utilities/headtrack.cpp"
	"${CMAKE_SOURCE_DIR}/vehicle/cab/sounds.cpp")
# the commands of the power of the cab, for test_ignition_key.cpp
target_sources(${ENGINE_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/vehicle/cab/powercommands.cpp")
if(WITH_UART)
	target_sources(${ENGINE_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/utilities/uart.cpp")
endif()
# the load of a vehicle, for test_load_model_change.cpp, and the load lying on a row of wagons, which it needs
target_sources(${ENGINE_TESTS_NAME} PRIVATE
	"${CMAKE_SOURCE_DIR}/vehicle/continuousload.cpp"
	"${CMAKE_SOURCE_DIR}/vehicle/dynamic/load.cpp")
if(WITH_HARDWARE_PROTOCOL_V2)
	target_sources(${ENGINE_TESTS_NAME} PRIVATE
		"${CMAKE_SOURCE_DIR}/hardware/hardware_manager.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/diagnostics/hardware_diagnostics.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/mqtt/mqttbroker.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/mqtt/mqttinterface.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/protocol/protocol_codec.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/protocol/protocol_defs.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/protocol/protocol_session.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/registry/command_registry.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/registry/hardware_symbol_registry.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/registry/state_registry.cpp"
		"${CMAKE_SOURCE_DIR}/hardware/subscriptions/subscription_manager.cpp")
	if(WITH_UART)
		target_sources(${ENGINE_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/hardware/transport/serial_transport.cpp")
	endif()
endif()

target_link_libraries(${ENGINE_TESTS_NAME} PRIVATE eu07_core)
target_include_directories(${ENGINE_TESTS_NAME} PRIVATE "${DEPS_DIR}/doctest")
target_compile_definitions(${ENGINE_TESTS_NAME} PRIVATE EU07_ENGINE_TESTS_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data" EU07_ENGINE_TESTS_SCRATCH="${CMAKE_CURRENT_BINARY_DIR}" EU07_ENGINE_TESTS_DOCS="${CMAKE_SOURCE_DIR}/docs")
# as in tests/unit
if(MSVC)
	target_compile_options(${ENGINE_TESTS_NAME} PRIVATE /bigobj)
endif()
if(USE_LTO)
	set_property(TARGET ${ENGINE_TESTS_NAME} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()
if(USE_PCH)
	target_precompile_headers(${ENGINE_TESTS_NAME} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_SOURCE_DIR}/stdafx.h>")
endif()
set_target_properties(${ENGINE_TESTS_NAME} PROPERTIES FOLDER "tests")

add_test(NAME ${ENGINE_TESTS_NAME} COMMAND ${ENGINE_TESTS_NAME})
set(ENGINE_TEST_DATA ${ENGINE_TEST_DATA} PARENT_SCOPE)
