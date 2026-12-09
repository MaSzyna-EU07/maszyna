# Unit tests of the simulation, built and run without the game data: the test vehicles are JSON
# definitions in data/ (see vehicle.h), loaded from memory by the game's own vehicle loader. The code
# under test is the game's core library (eu07_core), the very objects the game links; the rest of the
# engine it reaches for is replaced with stubs (engine_stubs.cpp). They run as part of the build,
# from the IDE, or with ctest.

set(UNIT_TESTS_NAME eu07_unit_tests)

# a new test_*.cpp file or file in data/ (definitions, real vehicles, golden traces) is picked up on its own
file(GLOB UNIT_TEST_CASES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp")
file(GLOB_RECURSE UNIT_TEST_DATA CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/data/*")

add_executable(${UNIT_TESTS_NAME}
	main.cpp
	vehicle.cpp
	fiz.cpp
	drive.cpp
	consist.cpp
	scenario.cpp
	golden.cpp
	invariants.cpp
	figures.cpp
	engine_stubs.cpp
	editor_stubs.cpp
	# the geometry of the lines the track editor designs, standing on its own
	"${CMAKE_SOURCE_DIR}/editor/editorAlignment.cpp"
	# and the line traced on the photo, its straights and curves recognised from the points clicked
	"${CMAKE_SOURCE_DIR}/editor/editorTrace.cpp"
	# and the stations traced on the photo: the turnouts fitted to the points, the tracks alongside, the heads (test_trace_station.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorTraceStation.cpp"
	# and the grade lines of the roads, evened out and rounded off
	"${CMAKE_SOURCE_DIR}/editor/editorRoadGrade.cpp"
	# and the heights of the tracks laid, and of the points clicked laying them
	"${CMAKE_SOURCE_DIR}/editor/editorGroundFollow.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorClickHeights.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorProfile.cpp"
	# and the places the brush of the editor puts its models at
	"${CMAKE_SOURCE_DIR}/editor/editorScatter.cpp"
	# and the switches laid into the curves
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchCurve.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchDesign.cpp"
	# and the gaps the roads leave along the rails of a level crossing (test_road_crossing.cpp)
	"${CMAKE_SOURCE_DIR}/world/RoadCrossing.cpp"
	# and the crossing panels CBP made of their drawings (test_crossing_panels.cpp)
	"${CMAKE_SOURCE_DIR}/world/CrossingPanels.cpp"
	# and the surface of the roads at the level crossings, in the plane of the heads of the rails (test_level_crossing.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorCrossing.cpp"
	"${CMAKE_SOURCE_DIR}/environment/railsurface.cpp"
	# the answer of the live weather read into a report
	"${CMAKE_SOURCE_DIR}/environment/liveweatherreport.cpp"
	# and the fouling points of the switches (world/), widened in the curves as the gauge is (editor/)
	"${CMAKE_SOURCE_DIR}/editor/editorGauge.cpp"
	"${CMAKE_SOURCE_DIR}/world/Fouling.cpp"
	# and the layout of the islands of the light and the dark palettes
	"${CMAKE_SOURCE_DIR}/editor/editorIslands.cpp"
	# and the table of the commands of the editor, its keys and icons
	"${CMAKE_SOURCE_DIR}/editor/editorCommands.cpp"
	# which textures the shadow maps draw without the alpha test
	"${CMAKE_SOURCE_DIR}/rendering/common/texturealpha.cpp"
	# and the ktx2 texture files, with the zstd their levels are packed with
	"${CMAKE_SOURCE_DIR}/model/ktx2.cpp"
	"${DEPS_DIR}/zstd/zstd.c"
	# and the movement of the free camera the motion blur takes
	"${CMAKE_SOURCE_DIR}/rendering/common/freecameramotion.cpp"
	# and the map the haze of the snow the vehicles throw up is drawn from
	"${CMAKE_SOURCE_DIR}/rendering/common/snowwakefield.cpp"
	# and the guard against the graphics driver crashing on a program
	"${CMAKE_SOURCE_DIR}/rendering/common/drivercrashguard.cpp"
	# and the http client the editor fetches its aids with
	"${CMAKE_SOURCE_DIR}/editor/editorHttp.cpp"
	# the snow lying, as the weather lays it, drifts and melts it
	"${CMAKE_SOURCE_DIR}/environment/snowcover.cpp"
	# and the weather made of the climate of a place
	"${CMAKE_SOURCE_DIR}/environment/climate.cpp"
	"${CMAKE_SOURCE_DIR}/environment/climatestations.cpp"
	"${CMAKE_SOURCE_DIR}/utilities/asciiname.cpp"
	# and what the switch tool tells of the drives of the switches
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchDrives.cpp"
	# the camera, for the order of its rotations (test_camera.cpp)
	"${CMAKE_SOURCE_DIR}/vehicle/Camera.cpp"
	# and the //$ lines it keeps in the scenery files, and the descriptions of the templates (//$e)
	"${CMAKE_SOURCE_DIR}/editor/editorRecords.cpp"
	# the rules the aerial photo goes by: the origin, on or off, the download area grown, the tiles tried again, the 4K photos (test_photo_rules.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoRules.cpp"
	# and the settings of the editor as their file keeps them, read and written through a stream (the user's file isn't touched)
	"${CMAKE_SOURCE_DIR}/editor/editorSettings.cpp"
	"${CMAKE_SOURCE_DIR}/scene/scenelayercontext.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorIncludeInfo.cpp"
	# the tracks read from the text of the scenery files and written back, with no scene (test_track_text.cpp): the track and
	# what reading and writing it takes, the rest of the engine it reaches for stood in by track_stubs.cpp
	"${CMAKE_SOURCE_DIR}/world/Track.cpp"
	"${CMAKE_SOURCE_DIR}/world/Segment.cpp"
	"${CMAKE_SOURCE_DIR}/world/TrackUneven.cpp"
	"${CMAKE_SOURCE_DIR}/world/MemCell.cpp"
	"${CMAKE_SOURCE_DIR}/scene/scenenode.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/geometrybank.cpp"
	track_stubs.cpp
	# and the cant the track editor matches at the joints of the tracks
	"${CMAKE_SOURCE_DIR}/editor/editorTrackShape.cpp"
	# the norms of the track geometry, a module of its own, and the report of the norms on the tracks laid (test_norms_*.cpp)
	"${CMAKE_SOURCE_DIR}/editor/norms/normsTables.cpp"
	"${CMAKE_SOURCE_DIR}/editor/norms/normsLimits.cpp"
	"${CMAKE_SOURCE_DIR}/editor/norms/normsEngine.cpp"
	"${CMAKE_SOURCE_DIR}/editor/norms/normsLine.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorNormsReport.cpp"
	# the assumptions of the project, what the tracks are laid to (test_project_setup.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorProjectSetup.cpp"
	# the domain of the track geometry: the elements, the lines and the nodes, the commands editing them, the tracks made of them
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutElements.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutLine.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutNetwork.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutCommands.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutTurnout.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutGenerator.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutConnection.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutParallel.cpp"
	# the old tracks taken over: their recognition, the anchors of the lineside objects (test_takeover_*.cpp)
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutRecognition.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutLegacy.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutAnchors.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/legacyScenery.cpp"
	# and the kinds of the lineside objects by their names, as the binding of the editor tells them
	"${CMAKE_SOURCE_DIR}/editor/editorInfra.cpp"
	# the project file of the domain, the tracks written kept by their checksums, the //$ lines migrated into it, the scenarios using a map (test_project_*.cpp, test_scenario_index.cpp)
	"${CMAKE_SOURCE_DIR}/editor/project/projectFile.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/projectGenerated.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/projectMigration.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/sceneryText.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/scenarioIndex.cpp"
	# the project of the map open in the editor, its commands kept as steps of the editor's history, and the scenario index kept between the sessions (test_project_session.cpp)
	"${CMAKE_SOURCE_DIR}/editor/project/projectSession.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/scenarioIndexCache.cpp"
	# and what tells a shortcut from the switch of the input language
	"${CMAKE_SOURCE_DIR}/input/languageguard.cpp"
	${UNIT_TEST_CASES})

# the core library brings the game's build settings along
target_link_libraries(${UNIT_TESTS_NAME} PRIVATE eu07_core)
# eu07_core is compiled for link-time optimization with USE_LTO (CMakeLists.txt): without it here MSVC meets those objects in
# a link without /LTCG and restarts the link with it, after a warning
if(USE_LTO)
	set_property(TARGET ${UNIT_TESTS_NAME} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()

# a precompiled header, as the game has: the system and library headers of stdafx.h and doctest are parsed once, not
# again in each of the files. the vehicle physics stays out of it, its unscoped enums (end::front...) would clash with
# the names of the tests. main.cpp defines the implementation of doctest before it includes doctest.h, so it goes without
if(USE_PCH)
	target_precompile_headers(${UNIT_TESTS_NAME} PRIVATE
		"$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_SOURCE_DIR}/stdafx.h>"
		"$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_SOURCE_DIR}/ref/doctest/doctest.h>")
	set_source_files_properties(main.cpp PROPERTIES SKIP_PRECOMPILE_HEADERS TRUE)
endif()

# the script screen host, tested with the real runtimes (test_script_screen_host.cpp)
target_sources(${UNIT_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/scripting/scriptscreens.cpp")
if (WITH_LUA)
	target_sources(${UNIT_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/scripting/luaprogram.cpp" "${CMAKE_SOURCE_DIR}/scripting/luasandbox.cpp" "${CMAKE_SOURCE_DIR}/stb/stb_image.c")
endif()
if (WITH_WASM)
	target_sources(${UNIT_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/scripting/wasmprogram.cpp")
	target_link_libraries(${UNIT_TESTS_NAME} PRIVATE eu07_wamr)
endif()
target_include_directories(${UNIT_TESTS_NAME} PRIVATE "${DEPS_DIR}/doctest")
# the names the tests CAPTURE are often C strings, shown as text rather than pointers
target_compile_definitions(${UNIT_TESTS_NAME} PRIVATE EU07_UNIT_TESTS_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data" EU07_GAME_DATA="${CMAKE_CURRENT_SOURCE_DIR}/../../data" DOCTEST_CONFIG_TREAT_CHAR_STAR_AS_STRING)
# the folders of the tests that write files (the scripts of test_script_screen_host.cpp) are made in the build folder,
# and removed by the test that made them
target_compile_definitions(${UNIT_TESTS_NAME} PRIVATE EU07_UNIT_TESTS_SCRATCH="${CMAKE_CURRENT_BINARY_DIR}")
if (MSVC)
	target_compile_options(${UNIT_TESTS_NAME} PRIVATE /bigobj)
endif()
set_target_properties(${UNIT_TESTS_NAME} PROPERTIES FOLDER "tests")

add_test(NAME ${UNIT_TESTS_NAME} COMMAND ${UNIT_TESTS_NAME})
if (WIN32)
	# the libraries of the game (lua51.dll) are next to the game, see run_tests.cmake
	set_tests_properties(${UNIT_TESTS_NAME} PROPERTIES ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:eu07>")
endif()

# for running the tests at the end of building the game, see the main CMakeLists.txt
set(UNIT_TEST_DATA ${UNIT_TEST_DATA} PARENT_SCOPE)
