# Unit tests of the files of the world and of the scene which reach for the tracks, the vehicles, the roads and the region of a
# scenery (world/TrkFoll.cpp and the like). They have a program of their own, beside tests/unit, as the stand-ins these files need
# (*_stubs.cpp) are of the very classes other tests of tests/unit stand in for in their own way, or link whole.
# They run with the unit tests, as part of the build.

set(WORLD_TESTS_NAME eu07_world_tests)

# a new test_*.cpp, *_stubs.cpp or file in data/ (the texts kept of what the code makes) is picked up on its own
file(GLOB WORLD_TEST_SOURCES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/*.cpp")
file(GLOB_RECURSE WORLD_TEST_DATA CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/data/*")

add_executable(${WORLD_TESTS_NAME}
	${WORLD_TEST_SOURCES}
	"${CMAKE_SOURCE_DIR}/world/TrkFoll.cpp"
	"${CMAKE_SOURCE_DIR}/vehicle/dynamic/trackplace.cpp"
	"${CMAKE_SOURCE_DIR}/vehicle/dynamic/cutcouplings.cpp"
	"${CMAKE_SOURCE_DIR}/network/mp_tracks.cpp"
	"${CMAKE_SOURCE_DIR}/world/RoadPoint.cpp"
	# how a search along the tracks goes through the crossroads (test_track_walk.cpp)
	"${CMAKE_SOURCE_DIR}/vehicle/dynamic/trackwalk.cpp"
	"${CMAKE_SOURCE_DIR}/world/station.cpp"
	"${CMAKE_SOURCE_DIR}/scene/sceneterrain.cpp"
	"${CMAKE_SOURCE_DIR}/simulation/regiontrack.cpp"
	# how the driver starts the vehicle, with the rest of the driver stood in for (test_engine_preparation_characterisation.cpp)
	"${CMAKE_SOURCE_DIR}/vehicle/ai/engine.cpp"
	# how the driver goes over to another vehicle (test_change_vehicle.cpp)
	"${CMAKE_SOURCE_DIR}/vehicle/ai/changevehicle.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorTerrain.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorTerrainStreamer.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorTerrainStreamerCells.cpp"
	# what they go by, the nodes of the scene and the scene itself
	"${CMAKE_SOURCE_DIR}/scene/scene.cpp"
	"${CMAKE_SOURCE_DIR}/world/Segment.cpp"
	"${CMAKE_SOURCE_DIR}/scene/scenenode.cpp"
	"${CMAKE_SOURCE_DIR}/model/vertex.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/geometrybank.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/geometrystreamer.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/walksync.cpp")

target_link_libraries(${WORLD_TESTS_NAME} PRIVATE eu07_core)
target_include_directories(${WORLD_TESTS_NAME} PRIVATE "${DEPS_DIR}/doctest")
target_compile_definitions(${WORLD_TESTS_NAME} PRIVATE EU07_WORLD_TESTS_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data" EU07_WORLD_TESTS_SCRATCH="${CMAKE_CURRENT_BINARY_DIR}")
if(MSVC)
	target_compile_options(${WORLD_TESTS_NAME} PRIVATE /bigobj)
endif()
# as in tests/unit
if(USE_LTO)
	set_property(TARGET ${WORLD_TESTS_NAME} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()
if(USE_PCH)
	target_precompile_headers(${WORLD_TESTS_NAME} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_SOURCE_DIR}/stdafx.h>")
endif()
set_target_properties(${WORLD_TESTS_NAME} PROPERTIES FOLDER "tests")

add_test(NAME ${WORLD_TESTS_NAME} COMMAND ${WORLD_TESTS_NAME})
set(WORLD_TEST_DATA ${WORLD_TEST_DATA} PARENT_SCOPE)
