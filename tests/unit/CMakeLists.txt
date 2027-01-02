# Unit tests of the simulation, built and run without the game data: the test vehicles are JSON
# definitions in data/ (see vehicle.h), loaded from memory by the game's own vehicle loader. The code
# under test is the game's core library (eu07_core), the very objects the game links; the rest of the
# engine it reaches for is replaced with stubs (engine_stubs.cpp). They run as part of the build,
# from the IDE, or with ctest.

set(UNIT_TESTS_NAME eu07_unit_tests)

# a new test_*.cpp file or file in data/ (definitions, real vehicles, golden traces) is picked up on its own
file(GLOB UNIT_TEST_CASES CONFIGURE_DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/test_*.cpp")
# the tests of the track design and of the level crossings read and write tracks with the game's own world/Track.cpp, where the other
# tests have a track of their own stand-ins: they have a program of their own, eu07_track_tests below
file(GLOB TRACK_TEST_CASES CONFIGURE_DEPENDS
	"${CMAKE_CURRENT_SOURCE_DIR}/test_cant.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_click_heights.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_crossing_panels.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_crossing_watertight.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_editor_records.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_layout_*.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_level_crossing.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_norms_*.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_photo_follow.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_photo_tracks.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_photo_rules.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_photo_sewing.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_photo_snap.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_project_*.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_road_crossing.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_switch_diverging_speed.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_takeover_*.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_trace*.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_track_text.cpp"
	"${CMAKE_CURRENT_SOURCE_DIR}/test_turnout_catalogue.cpp")
list(REMOVE_ITEM UNIT_TEST_CASES ${TRACK_TEST_CASES})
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
	world_stubs.cpp
	catenary_scene_world.cpp
	freed_memory.cpp
	# the signals of the scenery, writing to an output of the test (test_signal_table.cpp)
	"${CMAKE_SOURCE_DIR}/simulation/signals.cpp"
	# the messages of the network as they come from another machine (test_network_message.cpp), and what the server takes of a
	# client (test_network_server.cpp), also through sockets of this machine (test_network_tcp.cpp)
	"${CMAKE_SOURCE_DIR}/network/message.cpp"
	"${CMAKE_SOURCE_DIR}/network/network.cpp"
	"${CMAKE_SOURCE_DIR}/network/backend/asio.cpp"
	# the geometry of the lines the track editor designs, standing on its own, with the elements they are made of
	"${CMAKE_SOURCE_DIR}/editor/editorAlignment.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorWideTurn.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutElements.cpp"
	# the structures under the tracks: one model of parts, and the crossing of a road with a track (test_structure.cpp, test_crossing.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorStructure.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorCrossing.cpp"
	# and the tracks designed from the lines of a railway map
	"${CMAKE_SOURCE_DIR}/editor/editorRailData.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorRailDesign.cpp"
	# and the grade lines of the roads, evened out and rounded off
	"${CMAKE_SOURCE_DIR}/editor/editorRoadGrade.cpp"
	# and the heights of the tracks laid
	"${CMAKE_SOURCE_DIR}/editor/editorGroundFollow.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorProfile.cpp"
	# and the places the brush of the editor puts its models at
	"${CMAKE_SOURCE_DIR}/editor/editorScatter.cpp"
	# and the track bed and the slopes cut out along the formation modifiers
	"${CMAKE_SOURCE_DIR}/editor/editorTrackBed.cpp"
	# and the zones of the verge beside it
	"${CMAKE_SOURCE_DIR}/editor/editorVerge.cpp"
	# with the strips laid and what they made of the ground
	"${CMAKE_SOURCE_DIR}/editor/editorVergeMemory.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorVergeStore.cpp"
	# and the models planted in them
	"${CMAKE_SOURCE_DIR}/editor/editorFillPlants.cpp"
	# and the switches laid into the curves
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchCurve.cpp"
	# the connections of the switches of a station (test_connection_plan_characterisation.cpp), with the switches they are made of
	"${CMAKE_SOURCE_DIR}/editor/editorConnections.cpp"
	# and where one goes which has no room where it was dragged (test_switch_place.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchPlace.cpp"
	# the sources of terrain and imagery beyond geoportal.gov.pl (test_foreign_geotiff_characterisation.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorForeign.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchDesign.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorTrackShape.cpp"
	# and the radius of a curve read from its plan
	"${CMAKE_SOURCE_DIR}/editor/editorArcReading.cpp"
	"${CMAKE_SOURCE_DIR}/environment/railsurface.cpp"
	"${CMAKE_SOURCE_DIR}/environment/fieldpuddles.cpp"
	"${CMAKE_SOURCE_DIR}/world/drawnsnow.cpp"
	# and the ice on the water, as the frost of the weeks before makes it
	"${CMAKE_SOURCE_DIR}/environment/waterice.cpp"
	# and the fog over the water, as the air and the water make it
	"${CMAKE_SOURCE_DIR}/environment/waterfog.cpp"
	# and the map of the water around a place, which tells that fog where to lie
	"${CMAKE_SOURCE_DIR}/environment/watermap.cpp"
	# the scenarios as the built-in launcher reads them, beside their index (test_scenario_index.cpp)
	"${CMAKE_SOURCE_DIR}/launcher/scenery_scanner.cpp"
	# and what the links of a scenario open (test_scenery_link.cpp)
	"${CMAKE_SOURCE_DIR}/launcher/scenery_link.cpp"
	# the answer of the live weather read into a report
	"${CMAKE_SOURCE_DIR}/environment/liveweatherreport.cpp"
	# the weather of the scenery: the report read into it (parse_metar), the section text; with the live weather client it holds
	"${CMAKE_SOURCE_DIR}/environment/weather.cpp"
	"${CMAKE_SOURCE_DIR}/environment/liveweather.cpp"
	"${CMAKE_SOURCE_DIR}/environment/georeference.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorSettings.cpp"
	# the old catenary spans (ResistanceCalc); the simulation globals it names are stood in for by world_stubs.cpp
	"${CMAKE_SOURCE_DIR}/world/Traction.cpp"
	# and the fouling points of the switches (world/), widened in the curves as the gauge is (editor/)
	"${CMAKE_SOURCE_DIR}/editor/editorGauge.cpp"
	"${CMAKE_SOURCE_DIR}/world/Fouling.cpp"
	# and where the tracks and the roads cross, for the road collisions
	"${CMAKE_SOURCE_DIR}/world/WayCrossing.cpp"
	# and the layout of the islands of the light and the dark palettes
	"${CMAKE_SOURCE_DIR}/editor/editorIslands.cpp"
	# and the table of the commands of the editor, its keys and icons
	"${CMAKE_SOURCE_DIR}/editor/editorCommands.cpp"
	# and the lists the user makes in it: the presets of the tracks and the sets of models (test_editor_lists.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorTrackPresets.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorModelSets.cpp"
	# and the description and the journal of the saves the editor keeps beside a scenery
	"${CMAKE_SOURCE_DIR}/editor/sceneryJournal.cpp"
	# and the files of a scenery its version control keeps
	"${CMAKE_SOURCE_DIR}/editor/sceneryFiles.cpp"
	# and the repository of the game folder it commits them to, through git or svn run as programs
	"${CMAKE_SOURCE_DIR}/editor/sceneryVcs.cpp"
	"${CMAKE_SOURCE_DIR}/utilities/childprocess.cpp"
	# which textures the shadow maps draw without the alpha test
	"${CMAKE_SOURCE_DIR}/rendering/common/texturealpha.cpp"
	# and the compression of the tga textures into bc1 and bc3
	"${CMAKE_SOURCE_DIR}/rendering/common/bc7encoder.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/blockcompression.cpp"
	"${CMAKE_SOURCE_DIR}/model/ddsfile.cpp"
	# and the sides the casters of a cascade of the sun shadows are left out by
	"${CMAKE_SOURCE_DIR}/rendering/common/castersides.cpp"
	# and the ktx2 texture files, with the zstd their levels are packed with
	"${CMAKE_SOURCE_DIR}/model/ktx2.cpp"
	"${DEPS_DIR}/zstd/zstd.c"
	# and the tga texture files
	"${CMAKE_SOURCE_DIR}/model/tga.cpp"
	# and the movement of the free camera the motion blur takes
	"${CMAKE_SOURCE_DIR}/rendering/common/freecameramotion.cpp"
	# and the miniatures of the vehicles
	"${CMAKE_SOURCE_DIR}/rendering/common/vehiclemini.cpp"
	# and the view the controls are picked along with a vr headset
	"${CMAKE_SOURCE_DIR}/rendering/common/vrview.cpp"
	# and the hands of the player with it: how the fingers lie around things, the shapes of a hand
	"${CMAKE_SOURCE_DIR}/vr/handpose.cpp"
	# and the map the haze of the snow the vehicles throw up is drawn from
	"${CMAKE_SOURCE_DIR}/rendering/common/snowwakefield.cpp"
	# and the guard against the graphics driver crashing on a program
	"${CMAKE_SOURCE_DIR}/rendering/common/drivercrashguard.cpp"
	# and the colour of the grass on the ground beyond the reach of its blades
	"${CMAKE_SOURCE_DIR}/rendering/common/fargrass.cpp"
	# and the http client the editor fetches its aids with
	"${CMAKE_SOURCE_DIR}/editor/editorHttp.cpp"
	# and the sheets of the terrain model by their year (test_editor_sheets.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorSheets.cpp"
	# the trees of ZIELSKO: the sheets, the answers of the WMS, the GML and the files of the counties (test_zielsko.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorZielsko.cpp"
	# and the objects of the topographic database: the GML of a layer, its file of tiles, the cutting to a rectangle (test_geo_data.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorGeoData.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorGeoLines.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorWaterPlan.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorBridgePlan.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorRailSource.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorRoadData.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorRoadNetwork.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorMapCatalogue.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorPowerData.cpp"
	# and the towns and villages of Poland found by name (test_places.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorPlaces.cpp"
	# and the photos taken in the field: their EXIF, the file they are kept in (test_field_photos.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorFieldPhotos.cpp"
	# and the server of the diagnostic channel, the lines of the tools on this machine
	"${CMAKE_SOURCE_DIR}/application/diagnosticserver.cpp"
	# the timetable served to phones, and the addresses it is found at (test_phone_server.cpp)
	"${CMAKE_SOURCE_DIR}/application/lanaddresses.cpp"
	"${CMAKE_SOURCE_DIR}/application/screenislands.cpp"
	"${CMAKE_SOURCE_DIR}/application/phoneserver.cpp"
	"${CMAKE_SOURCE_DIR}/application/phonecrypto.cpp"
	"${CMAKE_SOURCE_DIR}/application/phonepage.cpp"
	"${CMAKE_SOURCE_DIR}/application/timetablecardjson.cpp"
	"${CMAKE_SOURCE_DIR}/ref/tweetnacl/tweetnacl.c"
	# the snow lying, as the weather lays it, drifts and melts it
	"${CMAKE_SOURCE_DIR}/environment/snowcover.cpp"
	# and the weather made of the climate of a place
	"${CMAKE_SOURCE_DIR}/environment/climate.cpp"
	"${CMAKE_SOURCE_DIR}/environment/climatestations.cpp"
	# and the place of the sun and the moon on the sky (test_celestial_body.cpp)
	"${CMAKE_SOURCE_DIR}/environment/celestialbody.cpp"
	"${CMAKE_SOURCE_DIR}/utilities/asciiname.cpp"
	# the lines a thread records rather than logs, for another thread to log in their place (test_log_recording.cpp)
	"${CMAKE_SOURCE_DIR}/utilities/LogRecording.cpp"
	# and what the switch tool tells of the drives of the switches
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchDrives.cpp"
	# and which hectometre posts are those of a line
	"${CMAKE_SOURCE_DIR}/editor/editorHectometrePosts.cpp"
	# the camera, for the order of its rotations (test_camera.cpp)
	"${CMAKE_SOURCE_DIR}/vehicle/Camera.cpp"
	# the long rails lying on a row of wagons (test_continuous_load.cpp)
	"${CMAKE_SOURCE_DIR}/vehicle/continuousload.cpp"
	# the tiles of the surroundings the chunks of the scenery keep (test_scenery_chunks.cpp)
	"${CMAKE_SOURCE_DIR}/scene/scenerychunks.cpp"
	# the model instances read from the text of a scenery by several threads (test_scenemodelentries_characterisation.cpp)
	"${CMAKE_SOURCE_DIR}/scene/scenemodelentries.cpp"
	# the event launchers and the models laid along curves as the sceneries define them, on stand-ins of the other nodes
	scenery_stubs.cpp
	"${CMAKE_SOURCE_DIR}/world/EvLaunch.cpp"
	"${CMAKE_SOURCE_DIR}/world/Sweep.cpp"
	"${CMAKE_SOURCE_DIR}/world/CrossingPanels.cpp"
	"${CMAKE_SOURCE_DIR}/world/Segment.cpp"
	# and the speed of a car turning at crossroads made of them (test_road_turn.cpp)
	"${CMAKE_SOURCE_DIR}/world/roadturn.cpp"
	# and the loop it turns back along where its road ends (test_road_end_loop.cpp)
	"${CMAKE_SOURCE_DIR}/world/roadendloop.cpp"
	# the layers of a scenery opened in the editor and their save (test_scenelayers_save_characterisation.cpp), on the same stand-ins
	"${CMAKE_SOURCE_DIR}/scene/scenelayers.cpp"
	"${CMAKE_SOURCE_DIR}/scene/scenelayercontext.cpp"
	"${CMAKE_SOURCE_DIR}/scene/scenelayerssave.cpp"
	# the controls of the cabs, on stand-ins of the sounds and the submodels (test_gauge_load_characterisation.cpp)
	gauge_stubs.cpp
	"${CMAKE_SOURCE_DIR}/vehicle/Gauge.cpp"
	# the lights gathered around the camera and the maps of the sky held back by the scenery, on stand-ins of what they go through
	# (test_local_lights_characterisation.cpp, test_sky_occlusion_characterisation.cpp)
	light_stubs.cpp
	# the lamps of the vehicles, with their submodels (test_air_coupler.cpp)
	"${CMAKE_SOURCE_DIR}/vehicle/AirCoupler.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/locallights.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/skyocclusion.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/skyocclusiongatherer.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/skyocclusionworker.cpp"
	# and the cascades of the sun shadows, with the cameras they're drawn from (test_shadow_fit.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/shadowfit.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/openglcamera.cpp"
	# and the projections and the cameras of the passes, the cascades set up with them (test_pass_views.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/passprojection.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/passcamera.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/suncascades.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/cascadevehicles.cpp"
	# and the sun, the moon and the colour of the shadows (test_celestial.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/celestial.cpp"
	# and the point of the scene under the cursor of the editor (test_cursor_point.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/cursorpoint.cpp"
	# and the draw ranges following the frame rate (test_draw_distance.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/drawdistance.cpp"
	# and the parameters of the materials in the model block (test_material_params.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/materialparams.cpp"
	# and the lights in the light buffer, with the shadow maps they read (test_light_block.cpp,
	# test_local_shadows_characterisation.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/lightblock.cpp"
	# the panels of a user interface and the picture behind it, in a view of imgui without a window (test_ui_panels_characterisation.cpp)
	"${CMAKE_SOURCE_DIR}/application/uipanel.cpp"
	"${CMAKE_SOURCE_DIR}/application/uibackdrop.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/localshadows.cpp"
	# and what both renderers put in the block of the scene (test_sceneblock.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/sceneblock.cpp"
	# and the cone of the rain and the snow (test_precipitation_cone.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/precipitationcone.cpp"
	# and the tensioning devices of the catenary: their catalogue and what the solver makes of it
	"${CMAKE_SOURCE_DIR}/world/catenary_tensioner.cpp"
	# the catalogue of the cantilevers of the catenary and the cantilevers put together from it
	"${CMAKE_SOURCE_DIR}/world/catenary_cantilever.cpp"
	"${CMAKE_SOURCE_DIR}/world/catenary_disconnector_set.cpp"
	# and the catalogue of the structures of the catenary, with the choice of a card from it
	"${CMAKE_SOURCE_DIR}/world/catenary_catalog.cpp"
	# and the solver of the spans of the catenary
	"${CMAKE_SOURCE_DIR}/world/catenary_solver.cpp"
	# and the types of the catenary with the wires and fittings of a span
	"${CMAKE_SOURCE_DIR}/world/catenary_network.cpp"
	# and the cards of the overlaps and the lengths of the spans
	"${CMAKE_SOURCE_DIR}/world/catenary_overlap.cpp"
	"${CMAKE_SOURCE_DIR}/world/catenary_layout.cpp"
	# and the number plates of the supports
	"${CMAKE_SOURCE_DIR}/world/catenary_numbers.cpp"
	# and the old catenary of a scenery turned into the entries of the new one (test_catenary_conversion.cpp)
	"${CMAKE_SOURCE_DIR}/world/catenary_conversion.cpp"
	"${CMAKE_SOURCE_DIR}/world/catenary_conversion_include.cpp"
	# and the electric circuit of the catenary: the network, its islands and their feeds (test_catenary_power_*.cpp)
	"${CMAKE_SOURCE_DIR}/world/catenary_power.cpp"
	# and the scene of the catenary put together from its files, in the world of catenary_scene_world.cpp (test_catenary_scene_*.cpp)
	"${CMAKE_SOURCE_DIR}/world/catenary_scene.cpp"
	"${CMAKE_SOURCE_DIR}/world/catenary_follow.cpp"
	# and the shader files made ready to compile: their includes, the directives of the materials
	"${CMAKE_SOURCE_DIR}/rendering/common/shadersource.cpp"
	# and the cadastral parcels of ULDK read and joined
	"${CMAKE_SOURCE_DIR}/editor/editorParcel.cpp"
	# and what a change of the layout of a piece of a road means for the rest of the road
	"${CMAKE_SOURCE_DIR}/editor/editorRoadLayout.cpp"
	# and the safety barriers along the roads
	"${CMAKE_SOURCE_DIR}/world/RoadBarrier.cpp"
	# and the bays for the buses beside them
	"${CMAKE_SOURCE_DIR}/world/RoadBusBay.cpp"
	"${CMAKE_SOURCE_DIR}/world/RoadBusService.cpp"
	# and the bridges under them, and which model a road sign stands on
	"${CMAKE_SOURCE_DIR}/world/RoadBridge.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorRoadSign.cpp"
	# and the program of the traffic lights of the junctions
	"${CMAKE_SOURCE_DIR}/world/JunctionSignals.cpp"
	"${CMAKE_SOURCE_DIR}/world/JunctionLightsModel.cpp"
	"${CMAKE_SOURCE_DIR}/world/JunctionWays.cpp"
	# the profile of a rail and the gauge lines of the rails (test_rail_profile.cpp)
	"${CMAKE_SOURCE_DIR}/world/RailProfile.cpp"
	"${CMAKE_SOURCE_DIR}/world/GaugeLine.cpp"
	# and where the sleepers go under the tracks, and the clips of their fastenings (test_sleeper_layout.cpp, test_sleeper_clips.cpp)
	"${CMAKE_SOURCE_DIR}/world/SleeperPaths.cpp"
	"${CMAKE_SOURCE_DIR}/world/SleeperFeatures.cpp"
	"${CMAKE_SOURCE_DIR}/world/SleeperLines.cpp"
	"${CMAKE_SOURCE_DIR}/world/SleeperLayout.cpp"
	"${CMAKE_SOURCE_DIR}/world/SleeperClips.cpp"
	# and how finely an uneven road and the stripes of its median are put down
	"${CMAKE_SOURCE_DIR}/world/RoadRough.cpp"
	# the geometry banks whose data is streamed, and the streamer with its threads and the jobs it runs (world.streaming)
	"${CMAKE_SOURCE_DIR}/rendering/geometrybank.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/geometrystreamer.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/walksync.cpp"
	# and what tells a shortcut from the switch of the input language
	"${CMAKE_SOURCE_DIR}/input/languageguard.cpp"
	# and the comparison of the culling on the gpu with the cpu (test_instance_cull_compare.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/common/instancecull.cpp"
	# the planes of the view frustum far from the zero of the world (test_frustum.cpp), with the matrix stack they read
	"${CMAKE_SOURCE_DIR}/rendering/frustum.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/openglmatrixstack.cpp"
	# and the camera of the renderers, the cascades of the sun shadows fitted to its view and the temporal anti-aliasing (test_shadowfit.cpp,
	# test_temporalaa.cpp)
	"${CMAKE_SOURCE_DIR}/rendering/openglcamera.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/shadowfit.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/temporalaa.cpp"
	# the hints for the driver and what the AI does for them (test_driver_hints_characterisation.cpp), with the rest of the driver stood in for
	"${CMAKE_SOURCE_DIR}/application/driverhints.cpp"
	# the lesson of driving in the cab: its file, its steps and where it points (test_driving_lesson.cpp)
	"${CMAKE_SOURCE_DIR}/application/drivinglesson.cpp"
	# the keyboard bindings of the driver, with the names of the commands, for the presets of the keys
	"${CMAKE_SOURCE_DIR}/input/keyboardinput.cpp"
	"${CMAKE_SOURCE_DIR}/input/driverkeyboardinput.cpp"
	"${CMAKE_SOURCE_DIR}/input/editorkeyboardinput.cpp"
	"${CMAKE_SOURCE_DIR}/input/commanddescriptions.cpp"
	${UNIT_TEST_CASES})

# the core library brings the game's build settings along
target_link_libraries(${UNIT_TESTS_NAME} PRIVATE eu07_core)
# the document, the command line and the window of eu07-package (test_package_tool.cpp)
target_link_libraries(${UNIT_TESTS_NAME} PRIVATE eu07_package_tool)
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
else()
	# the packages of ZIELSKO are unpacked by stb (editorZielsko.cpp)
	target_sources(${UNIT_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/stb/stb_image.c")
endif()
if (WITH_WASM)
	target_sources(${UNIT_TESTS_NAME} PRIVATE "${CMAKE_SOURCE_DIR}/scripting/wasmprogram.cpp")
	target_link_libraries(${UNIT_TESTS_NAME} PRIVATE eu07_wamr)
endif()
target_include_directories(${UNIT_TESTS_NAME} PRIVATE "${DEPS_DIR}/doctest")
# naclscript.h, which phonepage.cpp takes
target_include_directories(${UNIT_TESTS_NAME} PRIVATE "${CMAKE_BINARY_DIR}/generated")

# the properties of the sources don't come down from the main CMakeLists.txt
if (EU07_WARNINGS_AS_ERRORS)
	set_source_files_properties(${EU07_THIRD_PARTY_SOURCES} PROPERTIES COMPILE_OPTIONS "$<IF:$<CXX_COMPILER_ID:MSVC>,/WX-,-Wno-error>")
endif()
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

# the tests of the track design ---------------------------------------------------------------------------------------------------

set(TRACK_TESTS_NAME eu07_track_tests)

add_executable(${TRACK_TESTS_NAME}
	main.cpp
	engine_stubs.cpp
	# the line traced on the photo, its straights and curves recognised from the points clicked
	"${CMAKE_SOURCE_DIR}/editor/editorAlignment.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorTrace.cpp"
	# and the stations traced on the photo: the turnouts fitted to the points, the tracks alongside, the heads (test_trace_station.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorTraceStation.cpp"
	# and the axis of a track seen on the photo, the cursor of the laying snapped onto it (test_photo_snap.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoSnap.cpp"
	# and a track followed along the photo from one point of it (test_photo_follow.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoFollow.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoAuto.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoPlan.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoLine.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoLay.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoSearch.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorPhotoSewing.cpp"
	# and the heights of the tracks laid, and of the points clicked laying them
	"${CMAKE_SOURCE_DIR}/editor/editorGroundFollow.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorClickHeights.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorProfile.cpp"
	# and the switches laid into the curves
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchCurve.cpp"
	"${CMAKE_SOURCE_DIR}/editor/editorSwitchDesign.cpp"
	# and the gaps the roads leave along the rails of a level crossing (test_road_crossing.cpp)
	"${CMAKE_SOURCE_DIR}/world/RoadCrossing.cpp"
	# and the crossing panels CBP made of their drawings (test_crossing_panels.cpp)
	"${CMAKE_SOURCE_DIR}/world/CrossingPanels.cpp"
	# and the surface of the roads at the level crossings, in the plane of the heads of the rails (test_level_crossing.cpp)
	"${CMAKE_SOURCE_DIR}/editor/editorLevelCrossing.cpp"
	# and the fouling points of the switches (world/), widened in the curves as the gauge is (editor/)
	"${CMAKE_SOURCE_DIR}/editor/editorGauge.cpp"
	"${CMAKE_SOURCE_DIR}/world/Fouling.cpp"
	# and the //$ lines the editor keeps in the scenery files, and the descriptions of the templates (//$e)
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
	"${CMAKE_SOURCE_DIR}/world/drawnsnow.cpp"
	"${CMAKE_SOURCE_DIR}/world/Segment.cpp"
	"${CMAKE_SOURCE_DIR}/world/TrackUneven.cpp"
	"${CMAKE_SOURCE_DIR}/world/TrackJoints.cpp"
	"${CMAKE_SOURCE_DIR}/world/RailJoints.cpp"
	"${CMAKE_SOURCE_DIR}/world/roadturn.cpp"
	"${CMAKE_SOURCE_DIR}/world/roadendloop.cpp"
	"${CMAKE_SOURCE_DIR}/world/MemCell.cpp"
	"${CMAKE_SOURCE_DIR}/scene/scenenode.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/geometrybank.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/geometrystreamer.cpp"
	"${CMAKE_SOURCE_DIR}/rendering/common/walksync.cpp"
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
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutHeights.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutParallel.cpp"
	# the old tracks taken over: their recognition, the anchors of the lineside objects (test_takeover_*.cpp)
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutRecognition.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutLegacy.cpp"
	"${CMAKE_SOURCE_DIR}/editor/layout/layoutAnchors.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/legacyScenery.cpp"
	# and the kinds of the lineside objects by their names, as the binding of the editor tells them
	"${CMAKE_SOURCE_DIR}/editor/editorInfra.cpp"
	# the project of the domain and where it's kept, the tracks written kept by their checksums, the //$ lines migrated into it, the
	# scenarios using a map (test_project_*.cpp)
	"${CMAKE_SOURCE_DIR}/editor/project/projectFile.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/projectPackages.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/projectGenerated.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/projectMigration.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/sceneryText.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/scenarioIndex.cpp"
	# the project of the map open in the editor, its commands kept as steps of the editor's history, and the scenario index kept between the sessions (test_project_session.cpp)
	"${CMAKE_SOURCE_DIR}/editor/project/projectSession.cpp"
	"${CMAKE_SOURCE_DIR}/editor/project/scenarioIndexCache.cpp"
	${TRACK_TEST_CASES})

target_link_libraries(${TRACK_TESTS_NAME} PRIVATE eu07_core)
target_include_directories(${TRACK_TESTS_NAME} PRIVATE "${DEPS_DIR}/doctest")
# as eu07_unit_tests above
target_compile_definitions(${TRACK_TESTS_NAME} PRIVATE EU07_TRACK_TESTS EU07_UNIT_TESTS_DATA="${CMAKE_CURRENT_SOURCE_DIR}/data" EU07_UNIT_TESTS_SCRATCH="${CMAKE_CURRENT_BINARY_DIR}" DOCTEST_CONFIG_TREAT_CHAR_STAR_AS_STRING)
if(USE_LTO)
	set_property(TARGET ${TRACK_TESTS_NAME} PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()
if(USE_PCH)
	target_precompile_headers(${TRACK_TESTS_NAME} PRIVATE
		"$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_SOURCE_DIR}/stdafx.h>"
		"$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_SOURCE_DIR}/ref/doctest/doctest.h>")
endif()
if (MSVC)
	target_compile_options(${TRACK_TESTS_NAME} PRIVATE /bigobj)
endif()
set_target_properties(${TRACK_TESTS_NAME} PROPERTIES FOLDER "tests")

add_test(NAME ${TRACK_TESTS_NAME} COMMAND ${TRACK_TESTS_NAME})
if (WIN32)
	set_tests_properties(${TRACK_TESTS_NAME} PROPERTIES ENVIRONMENT_MODIFICATION "PATH=path_list_prepend:$<TARGET_FILE_DIR:eu07>")
endif()

# for running the tests at the end of building the game, see the main CMakeLists.txt
set(UNIT_TEST_DATA ${UNIT_TEST_DATA} PARENT_SCOPE)
