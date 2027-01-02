cmake_minimum_required(VERSION 3.26)
if(POLICY CMP0058)
	cmake_policy(SET CMP0058 NEW)
endif()
if(POLICY CMP0074)
	cmake_policy(SET CMP0074 NEW)
endif()
if(POLICY CMP0069)
	cmake_policy(SET CMP0069 NEW)
endif()

include(CheckCXXSymbolExists)

set(CMAKE_FIND_PACKAGE_PREFER_CONFIG TRUE)
set(CMAKE_MODULE_PATH ${CMAKE_MODULE_PATH} "${CMAKE_SOURCE_DIR}/CMake_modules/")

set(DEPS_DIR ${DEPS_DIR} "${CMAKE_CURRENT_SOURCE_DIR}/ref")
project("eu07")

# the submodules a clone hasn't filled (an older clone, whose .gitmodules didn't list them yet): told at once, before the error of the
# first one used, which names only its missing file
if (EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/.gitmodules")
	file(STRINGS "${CMAKE_CURRENT_SOURCE_DIR}/.gitmodules" EU07_SUBMODULE_PATHS REGEX "^[ \t]*path[ \t]*=")
	set(EU07_EMPTY_SUBMODULES "")
	foreach (line IN LISTS EU07_SUBMODULE_PATHS)
		string(REGEX REPLACE "^[ \t]*path[ \t]*=[ \t]*" "" submodule "${line}")
		string(STRIP "${submodule}" submodule)
		file(GLOB submodule_files "${CMAKE_CURRENT_SOURCE_DIR}/${submodule}/*")
		if (NOT submodule_files)
			list(APPEND EU07_EMPTY_SUBMODULES "${submodule}")
		endif()
	endforeach()
	if (EU07_EMPTY_SUBMODULES)
		string(REPLACE ";" ", " EU07_EMPTY_SUBMODULES "${EU07_EMPTY_SUBMODULES}")
		message(WARNING "empty submodules: ${EU07_EMPTY_SUBMODULES}. fill them with: git submodule sync && git submodule update --init --recursive")
	endif()
endif()

#set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS} -fsanitize=address -fsanitize=undefined")
#set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fsanitize=address -fsanitize=undefined -Wformat")
#set(CMAKE_LD_FLAGS "${CMAKE_LD_FLAGS} -fsanitize=address -fsanitize=undefined")

string(TIMESTAMP VERSION_YEAR "%y")
string(TIMESTAMP VERSION_MONTH "%m")
string(TIMESTAMP VERSION_DAY "%d")

# Use these as version numbers
set(VERSION_MAJOR ${VERSION_YEAR})
set(VERSION_MINOR ${VERSION_MONTH})
set(VERSION_PATCH ${VERSION_DAY})

set(VERSION_STRING "${VERSION_YEAR}.${VERSION_MONTH}.${VERSION_DAY}")


set(CMAKE_CXX_STANDARD 20)

file(GLOB HEADERS "*.h"
"Console/*.h"
"physics/*.h"
"physics/components/*.h"
"physics/components/*/*.h"
"physics/etcs/*.h"
"physics/steam/*.h"
"signalling/*.h"
"signalling/systems/*.h"
"gl/*.h"
"network/*.h"
"vr/*.h"
"network/backend/*.h"
"widgets/*.h"
"launcher/*.h"
"extras/*.h"
"global_include/*.h"
"simulation/*.h"
"scene/*.h"
"rendering/*.h"
"rendering/common/*.h"
"rendering/opengl46/*.h"
"rendering/vulkan14/*.h"
"audio/*.h"
"environment/*.h"
"application/*.h"
"input/*.h"
"scripting/*.h"
"model/*.h"
"utilities/*.h"
"world/*.h"
"vehicle/*.h"
"vehicle/ai/*.h"
"vehicle/dynamic/*.h"
"vehicle/cab/*.h")

set(GLOBAL_ROOT_DIR "${CMAKE_CURRENT_SOURCE_DIR}")
set(GLOBAL_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/global_include")
set(IMGUI_DIR "${CMAKE_CURRENT_SOURCE_DIR}/imgui")

if (APPLE)
	set (CMAKE_FIND_FRAMEWORK LAST)
endif()

# macOS has no OpenGL 4.6: the game draws there with the Vulkan renderer, through MoltenVK
if (APPLE)
	option(WITH_OPENGL_MODERN "Compile with OpenGL modern renderer" OFF)
else()
	option(WITH_OPENGL_MODERN "Compile with OpenGL modern renderer" ON)
endif()
option(WITH_VULKAN "Compile with the Vulkan 1.4 renderer (gfxrenderer vulkan); needs the submodules ref/volk and ref/Vulkan-Headers" ON)
option(WITH_DLSS "Compile the Vulkan renderer with NVIDIA DLSS (gfx.antialiasing dlss); needs the DLSS SDK in DLSS_SDK_ROOT, cmake -P tools/fetch_dlss_sdk.cmake" OFF)
# the development libraries of dlss (the indicator and the debug keys, gfx.dlss.developer) next to the program, in ngx_dev/. the license
# of the sdk lets only the production libraries go out with the program, so a build to be given out leaves them off
option(DLSS_DEVELOPMENT_LIBRARIES "With WITH_DLSS, copy the development libraries of DLSS to ngx_dev/ next to the program (not to be distributed)" OFF)
if (WITH_DLSS AND NOT WITH_VULKAN)
	message(WARNING "WITH_DLSS=ON is for the Vulkan renderer, which WITH_VULKAN=OFF leaves out: the build has no DLSS")
endif()
option(WITH_FSR "Compile the Vulkan renderer with AMD FSR 3.1 (gfx.antialiasing fsr); needs the FidelityFX SDK in FSR_SDK_ROOT, cmake -P tools/fetch_fsr_sdk.cmake" OFF)
if (WITH_FSR AND NOT WITH_VULKAN)
	message(WARNING "WITH_FSR=ON is for the Vulkan renderer, which WITH_VULKAN=OFF leaves out: the build has no FSR")
endif()
option(WITH_PYTHON "Python 3.14 embedded scripting" ON)
option(WITH_UART "Compile with libserialport" ON)
option(WITH_HARDWARE_PROTOCOL_V2 "Compile with MaSzyna Hardware Protocol v2 (UART v2)" ON)
option(WITH_LUA "Compile with lua scripting support" ON)
option(WITH_WASM "WebAssembly script screens (wasmscreen:, wasmdestinationsign:), run by the WAMR interpreter in ref/wamr" ON)
# no openxr runtime of a headset runs on macOS
if (APPLE)
	set(EU07_OPENXR_DEFAULT OFF)
else()
	set(EU07_OPENXR_DEFAULT ON)
endif()
option(WITH_OPENXR "Compile with VR through OpenXR (the argument -vr, or vr.enabled yes in eu07.ini); needs the submodule ref/OpenXR-SDK" ${EU07_OPENXR_DEFAULT})
if (WITH_OPENXR AND NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/ref/OpenXR-SDK/CMakeLists.txt")
	message(WARNING "The build has no VR: WITH_OPENXR=ON needs the submodule ref/OpenXR-SDK (git submodule update --init ref/OpenXR-SDK)")
	set(WITH_OPENXR OFF)
endif()
option(WITH_ZMQ "Compile with cppzmq" OFF)
option(WITH_CRASHPAD "Compile with crashpad" OFF)
option(WITH_DISCORD_RPC "Compile with DISCORD RICH PRESENCE" ON)
# link-time optimization of the Release build, on by default with MSVC (/GL, /LTCG): MSVC doesn't inline the small getters
# and the brake valves' virtuals across files without it; the link of the game takes some 3.5 minutes longer
if(MSVC)
	set(USE_LTO_DEFAULT ON)
else()
	set(USE_LTO_DEFAULT OFF)
endif()
option(USE_LTO "Use link-time optimization (Release)" ${USE_LTO_DEFAULT})
option(WITH_TESTS "Build and run the unit tests with the game, a failing test fails the build" ON)
option(EU07_TESTS_IN_BUILD "Build and run the tests (WITH_TESTS) with every build of the game; off, only the target eu07_check does" ON)
option(EU07_WARNINGS_AS_ERRORS "Fail the build on a warning of the project's own code (not of the libraries in ref/); meant for CI, where a new warning should stop the change" OFF)
option(WITH_EDITOR_SELFTESTS "Run the scripts of the editor and launcher self-tests named by the EU07_EDITOR_SELFTEST and EU07_LAUNCHER_SELFTEST variables" OFF)
option(GENERATE_PDB "Generate executable with program debugging symbols" ON)
# MSVC: the debug information in each object file (/Z7) instead of a PDB file the compilations share (/Zi). A compiler
# cache (ccache) keeps only the former: the CI builds so, with Ninja. The linker writes the same PDB of the executable.
option(MSVC_EMBEDDED_DEBUG_INFO "MSVC: debug information in the object files (/Z7) instead of a shared PDB (/Zi), for a compiler cache" OFF)
if (MSVC AND MSVC_EMBEDDED_DEBUG_INFO)
	# for the targets of the libraries in ref/ as well, whose flags CMake makes (policy CMP0141)
	set(CMAKE_MSVC_DEBUG_INFORMATION_FORMAT Embedded)
	set(EU07_MSVC_DEBUG_INFO /Z7)
else()
	set(EU07_MSVC_DEBUG_INFO /Zi)
endif()
option(ENABLE_MCC "Enable multicore compilation" ON)
option(WITHDUMPGEN "Enable generating DMP files on crash" ON)
option(ENABLE_AVX2 "Enable AVX2 instruction set (requires AVX2-capable CPU, Haswell/2013 or newer)" ON)
option(BUNDLE_VC_RUNTIME "Copy the Visual C++ runtime libraries next to the executable (MSVC), so it does not depend on the installed redistributable" ON)
option(ADD_VERSION_SUFFIX "Add date and commit hash to the executable name" ON)
option(USE_SYSTEM_JSON "Use an installed nlohmann_json (3.9 or newer) instead of the ref/json submodule" OFF)
set(BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)

# vcpkg init
set(VCPKG_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/ref/vcpkg")
set(VCPKG_INSTALLED_PATH "${VCPKG_ROOT}/installed/x64-windows")
list(APPEND CMAKE_PREFIX_PATH "${VCPKG_INSTALLED_PATH}")
list(APPEND CMAKE_MODULE_PATH "${VCPKG_INSTALLED_PATH}/share")

set(SOURCES
"model/Texture.cpp"
"model/ktx2.cpp"
"model/tga.cpp"
"utilities/Timer.cpp"
"utilities/asciiname.cpp"
"utilities/memorystats.cpp"
"world/Track.cpp"
"world/TrackSleepers.cpp"
"world/SunkenTrackRoads.cpp"
"world/TrackBlend.cpp"
"world/SleeperPaths.cpp"
"world/SleeperFeatures.cpp"
"world/SleeperLines.cpp"
"world/SleeperFastenings.cpp"
"world/SleeperClips.cpp"
"world/SleeperLayout.cpp"
"world/SleeperModels.cpp"
"world/SleeperWorker.cpp"
"world/GaugeLine.cpp"
"world/RailCrossings.cpp"
"world/RailMaterials.cpp"
"world/RailProfile.cpp"
"world/RailPlan.cpp"
"world/RailCarve.cpp"
"world/RailLayer.cpp"
"world/TrackUneven.cpp"
"world/TrackBuckle.cpp"
"world/TrackJoints.cpp"
"world/Road.cpp"
"world/RoadCrossing.cpp"
"world/CrossingPanels.cpp"
"world/RoadBarrier.cpp"
"world/RoadBusBay.cpp"
"world/RoadBusService.cpp"
"world/RoadBusStop.cpp"
"world/RoadBridge.cpp"
"world/JunctionSignals.cpp"
"world/JunctionFurniture.cpp"
"world/JunctionLightsModel.cpp"
"world/JunctionWays.cpp"
"world/RoadRough.cpp"
"world/Sweep.cpp"
"world/Fouling.cpp"
"world/WayCrossing.cpp"
"world/RoadPoint.cpp"
"world/TrackPoint.cpp"
"vehicle/etcstrackside.cpp"
"world/powerline_node.cpp"
"world/powerline_pole.cpp"
"world/Traction.cpp"
"world/catenary_solver.cpp"
"world/catenary_network.cpp"
"world/catenary_span.cpp"
"world/catenary_tensioner.cpp"
"world/catenary_scene.cpp"
"world/catenary_follow.cpp"
"world/catenary_arcing.cpp"
"world/catenary_dust.cpp"
"world/catenary_cantilever.cpp"
"world/catenary_disconnector_set.cpp"
"world/catenary_layout.cpp"
"world/catenary_numbers.cpp"
"world/catenary_overlap.cpp"
"world/catenary_conversion.cpp"
"world/catenary_conversion_include.cpp"
"world/catenary_catalog.cpp"
"world/catenary_scene_objects.cpp"
"world/catenary_fittings.cpp"
"world/catenary_power.cpp"
"world/catenary_power_scene.cpp"
"world/TractionPower.cpp"
"vehicle/cab/auxiliarycommands.cpp"
"vehicle/cab/etcsstate.cpp"
"vehicle/cab/brakecommands.cpp"
"vehicle/cab/blinds.cpp"
"vehicle/cab/cab.cpp"
"vehicle/cab/cabcommands.cpp"
"vehicle/cab/commandtable.cpp"
"vehicle/cab/controllercommands.cpp"
"vehicle/cab/couplingcommands.cpp"
"vehicle/cab/doorcommands.cpp"
"vehicle/cab/equipmentcommands.cpp"
"vehicle/cab/levers.cpp"
"vehicle/cab/lightcommands.cpp"
"vehicle/cab/pantographcommands.cpp"
"vehicle/cab/powercommands.cpp"
"vehicle/cab/screens.cpp"
"vehicle/cab/setup.cpp"
"vehicle/cab/signalcommands.cpp"
"vehicle/cab/sounds.cpp"
"vehicle/cab/train.cpp"
"vehicle/cab/update.cpp"
"world/TrkFoll.cpp"
"world/deer.cpp"
"world/animals.cpp"
"world/sparrows.cpp"
"world/ravens.cpp"
"world/fireworks.cpp"
"vehicle/AirCoupler.cpp"
"model/AnimModel.cpp"
# the parts of a model the editor shows moving
"model/partposes.cpp"
"vehicle/Button.cpp"
"vehicle/Camera.cpp"
"vehicle/ai/banking.cpp"
"vehicle/ai/changevehicle.cpp"
"vehicle/ai/consist.cpp"
"vehicle/ai/controls.cpp"
"vehicle/ai/doors.cpp"
"vehicle/ai/driver.cpp"
"vehicle/ai/engine.cpp"
"vehicle/ai/force.cpp"
"vehicle/ai/genset.cpp"
"vehicle/ai/obstacles.cpp"
"vehicle/ai/orders.cpp"
"vehicle/ai/physicslog.cpp"
"vehicle/ai/routescan.cpp"
"vehicle/ai/situation.cpp"
"vehicle/ai/speed.cpp"
"vehicle/ai/speedpos.cpp"
"vehicle/ai/speedtable.cpp"
"vehicle/crewchange.cpp"
"application/driverhints.cpp"
"vehicle/dynamic/animations.cpp"
"vehicle/dynamic/consist.cpp"
"vehicle/dynamic/flankzones.cpp"
"vehicle/dynamic/roadzones.cpp"
"vehicle/dynamic/trackwalk.cpp"
"vehicle/dynamic/roadcontacts.cpp"
"vehicle/dynamic/bufferstop.cpp"
"world/bufferstops.cpp"
"vehicle/dynamic/couplers.cpp"
"vehicle/dynamic/destinations.cpp"
"vehicle/dynamic/lifecycle.cpp"
"vehicle/dynamic/lights.cpp"
"vehicle/dynamic/load.cpp"
"vehicle/dynamic/mmd.cpp"
"vehicle/dynamic/movement.cpp"
"vehicle/dynamic/neighbours.cpp"
"vehicle/dynamic/offtrack.cpp"
"vehicle/dynamic/sounds.cpp"
"vehicle/dynamic/update.cpp"
"vehicle/dynamic/vehiclecontacts.cpp"
"vehicle/dynamic/vehicletable.cpp"
"vehicle/dynamic/visual.cpp"
"vehicle/continuousload.cpp"
"vehicle/dynamic/weather.cpp"
"EU07.cpp"
"application/export_e3d_standalone.cpp"
"model/eu07m/eu07m_convert.cpp"
"model/eu07m/eu07m_load.cpp"
"application/export_btf_standalone.cpp"
"application/nodebank_previews_standalone.cpp"
"application/offscreen_standalone.cpp"
"application/vehicle_minis_standalone.cpp"
"world/Event.cpp"
"world/EvLaunch.cpp"
"utilities/Float3d.cpp"
"vehicle/Gauge.cpp"
"utilities/Globals.cpp"
"utilities/Logs.cpp"
"utilities/LogRecording.cpp"
"utilities/crashdump.cpp"
"utilities/crashdump_writer.cpp"
"model/MdlMngr.cpp"
"model/TreeGenXModels.cpp"
"world/MemCell.cpp"
# the game's own reading of the statements of the records of the world source, for their check (world/worldsourcerecord.h)
"world/worldsourcechecks.cpp"
"model/Model3d.cpp"
"model/TextModelsAhead.cpp"
"world/mtable.cpp"
"rendering/nullrenderer.cpp"
"rendering/renderer.cpp"
"model/ResourceManager.cpp"
"world/roadturn.cpp"
"world/Segment.cpp"
"environment/sky.cpp"
"environment/celestialbody.cpp"
"environment/sun.cpp"
"environment/stars.cpp"
"environment/starcatalog.cpp"
"environment/weather.cpp"
"environment/snowcover.cpp"
"environment/railsurface.cpp"
"environment/fieldpuddles.cpp"
"world/drawnsnow.cpp"
"environment/waterice.cpp"
"environment/waterfog.cpp"
"environment/watermap.cpp"
"environment/georeference.cpp"
"environment/liveweather.cpp"
"environment/liveweatherreport.cpp"
"environment/climate.cpp"
"environment/climatestations.cpp"
"rendering/lightarray.cpp"
"environment/skydome.cpp"
"audio/sound.cpp"
"world/Spring.cpp"
"rendering/frustum.cpp"
"application/uilayer.cpp"
"application/uipanel.cpp"
"application/uibackdrop.cpp"
"application/soundmenu.cpp"
"application/uistyle.cpp"
"rendering/openglmatrixstack.cpp"
"environment/moon.cpp"
"input/command.cpp"
"input/commanddescriptions.cpp"
"input/keyboardinput.cpp"
"input/languageguard.cpp"
"input/gamepadinput.cpp"
"input/drivermouseinput.cpp"
"utilities/translation.cpp"
"model/material.cpp"
"model/materialdata.cpp"
"stdafx.cpp"
"input/messaging.cpp"
"scene/scene.cpp"
"scene/scenenode.cpp"
"scene/farterrain.cpp"
"simulation/simulation.cpp"
"simulation/scenerystations.cpp"
"simulation/blackboxrecorder.cpp"
"model/vertex.cpp"
"audio/audio.cpp"
"audio/audiorenderer.cpp"
"audio/railsinging.cpp"
"audio/radiostream.cpp"
"audio/fmradio.cpp"
"utilities/motiontelemetry.cpp"
"application/uitranscripts.cpp"
"world/station.cpp"
"application/application.cpp"
"simulation/simulationtime.cpp"
"simulation/memoryreport.cpp"
"simulation/scenerychunks.cpp"
"simulation/tileinstances.cpp"
"simulation/logicregions.cpp"
"simulation/simulationtest.cpp"
"simulation/simulationsnapshotworld.cpp"
"simulation/signals.cpp"
"simulation/regionrelease.cpp"
"simulation/regiontrack.cpp"
"simulation/simulationsnapshotvehicle.cpp"
"simulation/simulationsnapshotdriver.cpp"
"scene/sceneeditor.cpp"
"rendering/screenshot.cpp"
"input/driverkeyboardinput.cpp"
"application/drivermode.cpp"
"simulation/renderposes.cpp"
"application/consistviews.cpp"
"application/drivinglesson.cpp"
"application/drivinglessonoverlay.cpp"
"application/jumploading.cpp"
"application/driveruilayer.cpp"
"application/driveruipanels.cpp"
"application/timetablecardview.cpp"
"input/editorkeyboardinput.cpp"
"editor/editorSettings.cpp"
"editor/editorModelSets.cpp"
"editor/editorTrackPresets.cpp"
"editor/editorIncludeInfo.cpp"
"editor/editorIslands.cpp"
"editor/editorCommands.cpp"
"editor/sceneryJournal.cpp"
"editor/sceneryFiles.cpp"
"editor/sceneryVcs.cpp"
"utilities/childprocess.cpp"
"editor/editorSwitchDrives.cpp"
"editor/editorHectometrePosts.cpp"
"editor/editorTerrain.cpp"
"editor/editorTrack.cpp"
"editor/editorTrackTrace.cpp"
"editor/editorRoad.cpp"
"editor/editorParcel.cpp"
"editor/editorZielsko.cpp"
"editor/editorTreeGenX.cpp"
"editor/editorPlaces.cpp"
"editor/editorFieldPhotos.cpp"
"editor/editorRoadGrade.cpp"
"editor/editorRoadLayout.cpp"
"editor/editorAlignment.cpp"
"editor/editorWideTurn.cpp"
"editor/editorTrace.cpp"
"editor/editorTraceStation.cpp"
"editor/editorPhotoSnap.cpp"
"editor/editorPhotoFollow.cpp"
"editor/editorPhotoAuto.cpp"
"editor/editorPhotoPlan.cpp"
"editor/editorPhotoLine.cpp"
"editor/editorPhotoLay.cpp"
"editor/editorPhotoSearch.cpp"
"editor/editorPhotoSewing.cpp"
"editor/editorClickHeights.cpp"
"editor/editorLevelCrossing.cpp"
"editor/editorCrossing.cpp"
"editor/editorStructure.cpp"
"editor/editorRoadSign.cpp"
"editor/editorRailData.cpp"
"editor/editorRailDesign.cpp"
"editor/editorGeoData.cpp"
"editor/editorGeoLines.cpp"
"editor/editorWaterPlan.cpp"
"editor/editorBridgePlan.cpp"
"editor/editorRailSource.cpp"
"editor/editorRoadData.cpp"
"editor/editorRoadNetwork.cpp"
"editor/editorMapCatalogue.cpp"
"editor/editorPowerData.cpp"
"editor/editorTrackShape.cpp"
"editor/editorGroundFollow.cpp"
"editor/editorAlignmentStore.cpp"
"editor/editorSwitchStore.cpp"
"editor/editorFillPlants.cpp"
"editor/editorFillStore.cpp"
"editor/editorSwitchCurve.cpp"
"editor/editorArcReading.cpp"
"editor/editorKilometrage.cpp"
"editor/editorRecords.cpp"
"editor/editorStation.cpp"
"editor/editorSwitchDesign.cpp"
"editor/editorConnections.cpp"
"editor/editorSwitchPlace.cpp"
"application/editormodeconnection.cpp"
"application/editormoderails.cpp"
"application/editormodeconnectioncurve.cpp"
"application/editormodedigitize.cpp"
"editor/editorSpeed.cpp"
"editor/norms/normsEngine.cpp"
"editor/norms/normsLimits.cpp"
"editor/norms/normsLine.cpp"
"editor/norms/normsTables.cpp"
"editor/layout/layoutAnchors.cpp"
"editor/layout/layoutCommands.cpp"
"editor/layout/layoutConnection.cpp"
"editor/layout/layoutElements.cpp"
"editor/layout/layoutGenerator.cpp"
"editor/layout/layoutLegacy.cpp"
"editor/layout/layoutLine.cpp"
"editor/layout/layoutNetwork.cpp"
"editor/layout/layoutHeights.cpp"
"editor/layout/layoutParallel.cpp"
"editor/layout/layoutRecognition.cpp"
"editor/layout/layoutTurnout.cpp"
"editor/project/legacyScenery.cpp"
"editor/project/projectFile.cpp"
"editor/project/projectGenerated.cpp"
"editor/project/projectMigration.cpp"
"editor/project/projectPackages.cpp"
"editor/project/projectSession.cpp"
"editor/project/scenarioIndex.cpp"
"editor/project/scenarioIndexCache.cpp"
"editor/project/sceneryText.cpp"
"editor/editorNormsReport.cpp"
"editor/editorProjectSetup.cpp"
"editor/editorPhotoRules.cpp"
"editor/editorProfile.cpp"
"editor/editorGauge.cpp"
"editor/editorInfra.cpp"
"editor/editorTerrainStreamer.cpp"
"editor/editorTerrainStreamerCells.cpp"
"editor/editorScatter.cpp"
"editor/editorTrackBed.cpp"
"editor/editorVerge.cpp"
"editor/editorVergeMemory.cpp"
"editor/editorVergeStore.cpp"
"editor/editorOrthophoto.cpp"
"editor/editorHttp.cpp"
"editor/editorNmt.cpp"
"editor/editorSheets.cpp"
"editor/editorGeoMap.cpp"
"editor/editorForeign.cpp"
"editor/editorMinimap.cpp"
"editor/editorPreviews.cpp"
"editor/editorIcons.cpp"
"editor/editorClips.cpp"
"application/editormode.cpp"
"application/editorshortcuts.cpp"
"application/editordirectcache.cpp"
"application/editorsourcecompile.cpp"
"application/selfprocess.cpp"
"application/editormodecommands.cpp"
"application/editorcommandmenu.cpp"
"application/editormodetrack.cpp"
"application/editormoderoute.cpp"
"application/editormodestraights.cpp"
"application/editormodelay.cpp"
"application/editormodephototracks.cpp"
"application/editormodetracestation.cpp"
"application/editorsetupui.cpp"
"application/editormodesetup.cpp"
"application/editormodeswitchplace.cpp"
"application/editormodeswitchspot.cpp"
"application/editormodetrackgizmo.cpp"
"application/editormoderecords.cpp"
"application/editormodeopenscenery.cpp"
"application/editormodemerge.cpp"
"application/editormodeswitchdrive.cpp"
"application/editormodeswitchtool.cpp"
"application/editormodeswitchtemplate.cpp"
"application/editormodenmt.cpp"
"application/editormodeterrainyears.cpp"
"application/editormodetrackfit.cpp"
"application/editormodedownloadarea.cpp"
"application/editormodeexternaldata.cpp"
"application/editormodegradeline.cpp"
"application/editormodeswitchslide.cpp"
"application/editormodeswitchdesign.cpp"
"application/editormodetrackbed.cpp"
"application/editormodetrackux.cpp"
"application/editormodetrackprops.cpp"
"application/editormoderoad.cpp"
"application/editormoderoadprofile.cpp"
"application/editormoderoadbusbays.cpp"
"application/editormoderoadbridges.cpp"
"application/editormoderoadsigns.cpp"
"application/editormoderoadselftest.cpp"
"application/editormoderoadstructures.cpp"
"application/editormodegoto.cpp"
"application/editormodephotos.cpp"
"application/editormodeverge.cpp"
"application/editormodevergeground.cpp"
"application/editormodevergeplants.cpp"
"application/editormodegeotools.cpp"
"application/editormodebridges.cpp"
"application/editormodefrommap.cpp"
"application/editormoderoadsfrommap.cpp"
"application/editormodeprofile.cpp"
"application/editormodetextures.cpp"
"application/editormodegauge.cpp"
"application/editormoderide.cpp"
"application/editormodeminimap.cpp"
"application/editormodeinfra.cpp"
"application/editormodespeed.cpp"
"application/editormodenorms.cpp"
"application/editormodemodel.cpp"
"application/editormodemodelturnout.cpp"
"application/editormodemodeledit.cpp"
"application/editormodesrk.cpp"
"application/editormodekm.cpp"
"application/editormodeatp.cpp"
"application/editormodeatpetcs.cpp"
"application/editormodeatpcheck.cpp"
"application/editormodejoints.cpp"
"application/editormodeparallel.cpp"
"application/editormodelineside.cpp"
"application/editormodevehicle.cpp"
"application/editormodeselection.cpp"
"application/editormodecontext.cpp"
"application/editormodebrush.cpp"
"application/editormodetracknames.cpp"
"application/editormodeviewport.cpp"
"application/editormodefields.cpp"
"application/editormodetrackbed_cut.cpp"
"application/editormodeterrainchunks.cpp"
"application/editormodeterraintools.cpp"
"application/editormodegrasspath.cpp"
"application/editormodetreegenx.cpp"
"application/editormodesignal.cpp"
"application/editormodecatenary.cpp"
"application/editormodecatenaryconversion.cpp"
"application/editormodecatenaryfollow.cpp"
"application/editormodepower.cpp"
"application/editormodehooks.cpp"
"application/editorpowerwizard.cpp"
"application/editormodesweep.cpp"
"application/editormodeturntable.cpp"
"application/editormodecrossing.cpp"
"application/editormodeselftest.cpp"
"application/editormodeselftestscene.cpp"
"application/editormodeselftestsleepers.cpp"
"application/editormodeselftestsweep.cpp"
"application/editormodeselftesttrack.cpp"
"application/editormodeselftestmeasure.cpp"
"application/editormodeselftestswitch.cpp"
"application/editormodeselftestjoin.cpp"
"application/editormodeselftestsignal.cpp"
"application/editormodeselftestterrain.cpp"
"application/editormodeselftestrails.cpp"
"application/editormodeselftestmonkey.cpp"
"application/editormodeselftestexpect.cpp"
"application/scriptedinput.cpp"
"application/diagnosticchannel.cpp"
"application/diagnosticserver.cpp"
"application/lanaddresses.cpp"
"application/phonepanel.cpp"
"application/screensnapshot.cpp"
"application/screenislands.cpp"
"application/phonepage.cpp"
"application/phoneserver.cpp"
"application/phonecrypto.cpp"
"ref/tweetnacl/tweetnacl.c"
"application/timetablesnapshot.cpp"
"application/timetablecardjson.cpp"
"ref/qrcodegen/qrcodegen.cpp"
"input/editormouseinput.cpp"
"application/editoruilayer.cpp"
"application/editoruimodel.cpp"
"application/editormodemodelview.cpp"
"application/editoruipanels.cpp"
"application/scenarioloadermode.cpp"
"application/scenarioloaderuilayer.cpp"
"application/loadingscene.cpp"
"application/loadingthread.cpp"
"scene/scenenodegroups.cpp"
"scene/scenelayers.cpp"
"scene/scenelayercontext.cpp"
"scene/scenelayerssave.cpp"
"scene/sceneterrain.cpp"
"scene/scenemodelentries.cpp"
"scene/scenerychunks.cpp"
"simulation/simulationenvironment.cpp"
"simulation/simulationstateserializer.cpp"
"world/worldloadreaders.cpp"
"world/worldloadscenario.cpp"
"rendering/precipitation.cpp"
"scripting/pythonscreenviewer.cpp"
"utilities/dictionary.cpp"
"rendering/particles.cpp"
"utilities/headtrack.cpp"
"utilities/hardwareprobe.cpp"
"rendering/geometrybank.cpp"
"rendering/geometrystreamer.cpp"
"simulation/simulationsounds.cpp"
"rendering/openglcamera.cpp"

"network/network.cpp"
"network/message.cpp"
"network/manager.cpp"
"network/backend/asio.cpp"

"widgets/vehiclelist.cpp"
"widgets/map.cpp"
"widgets/map_objects.cpp"
"widgets/popup.cpp"
"widgets/time.cpp"
"widgets/weatherphysics.cpp"
"widgets/weatherpanel.cpp"
"widgets/vehicleparams.cpp"
"widgets/trainingcard.cpp"
"widgets/perfgraphs.cpp"

"${DEPS_DIR}/glad/src/glad.c"

"gl/shader.cpp"
"gl/vao.cpp"
"gl/ubo.cpp"
"gl/framebuffer.cpp"
"gl/renderbuffer.cpp"
"gl/postfx.cpp"
"gl/cubemap.cpp"
"gl/glsl_common.cpp"
"rendering/common/shadersource.cpp"
"rendering/common/scenewalk.cpp"
"rendering/common/wireice.cpp"
"rendering/common/scenewalkindirect.cpp"
"rendering/common/walksync.cpp"
"rendering/common/modelprefetch.cpp"
"rendering/common/memoryreport.cpp"
"rendering/common/instancecull.cpp"
"rendering/common/shadowfit.cpp"
"rendering/common/castersides.cpp"
"rendering/common/localshadows.cpp"
"rendering/common/cabprobe.cpp"
"rendering/common/skyocclusion.cpp"
"rendering/common/skyocclusiongatherer.cpp"
"rendering/common/skyocclusionworker.cpp"
"rendering/common/skincache.cpp"
"rendering/common/snowwakefield.cpp"
"rendering/common/snowdrifts.cpp"
"rendering/common/snowwakeview.cpp"
"rendering/common/watersurroundings.cpp"
"rendering/common/texturealpha.cpp"
"rendering/common/bc7encoder.cpp"
"rendering/common/blockcompression.cpp"
"model/ddsfile.cpp"
"rendering/common/terrainmaterials.cpp"
"rendering/common/fargrass.cpp"
"rendering/common/grassfield.cpp"
"rendering/common/gpuparticles.cpp"
"rendering/common/windscreenwater.cpp"
"rendering/common/wiperrubber.cpp"
"rendering/common/locallights.cpp"
"rendering/common/moths.cpp"
"rendering/common/vrview.cpp"
"rendering/common/vehiclemini.cpp"
"rendering/common/fieldinsects.cpp"
"rendering/common/skylight.cpp"
"rendering/common/weatherstate.cpp"
"rendering/common/exposure.cpp"
"rendering/common/temporalaa.cpp"
"rendering/common/freecameramotion.cpp"
"rendering/common/drivercrashguard.cpp"
"rendering/common/screenreflections.cpp"
"rendering/common/celestial.cpp"
"rendering/common/cursorpoint.cpp"
"rendering/common/debugpanels.cpp"
"rendering/common/drawdistance.cpp"
"rendering/common/glassweather.cpp"
"rendering/common/lightblock.cpp"
"rendering/common/materialparams.cpp"
"rendering/common/modeltextures.cpp"
"rendering/common/overlaylines.cpp"
"rendering/common/passcamera.cpp"
"rendering/common/passprojection.cpp"
"rendering/common/precipitationcone.cpp"
"rendering/common/sceneblock.cpp"
"rendering/common/smokebillboards.cpp"
"rendering/common/suncascades.cpp"
"rendering/common/cascadevehicles.cpp"
"gl/buffer.cpp"
"gl/fence.cpp"
"gl/pbo.cpp"
"gl/query.cpp"
"gl/ssbo.cpp"
"gl/streambuffer.cpp"
"gl/cluster_grid.cpp"
"gl/readback.cpp"

"imgui/imgui.cpp"
"imgui/imgui_demo.cpp"
"imgui/imgui_draw.cpp"
"imgui/imgui_widgets.cpp"
"imgui/imgui_tables.cpp"
"imgui/imgui_impl_glfw.cpp"
"imgui/ImGuizmo.cpp"

"stb/stb_image.c"

"launcher/launchermode.cpp"
"launcher/saved_games.cpp"
"launcher/scenery_link.cpp"
"launcher/scenery_list.cpp"
"launcher/launcheruilayer.cpp"
"launcher/vehicle_picker.cpp"
"launcher/keymapper.cpp"
"launcher/editor_shortcuts_panel.cpp"
"launcher/textures_scanner.cpp"
"launcher/scenery_scanner.cpp"
"launcher/scenery_wizard.cpp"

"vr/vr_interface.cpp"
)

set(DEFINITIONS)
set(SOURCES ${SOURCES} "imgui/imgui_impl_opengl3.cpp")
set_source_files_properties("imgui/imgui_impl_opengl3.cpp" PROPERTIES SKIP_PRECOMPILE_HEADERS TRUE)

if (WITH_CRASHPAD)
	set(DEFINITIONS ${DEFINITIONS} "WITH_CRASHPAD")
	set(SOURCES ${SOURCES} "utilities/crashreporter.cpp")
	if (WIN32)
		include_directories("${DEPS_DIR}/crashpad/include" "${DEPS_DIR}/crashpad/include/mini_chromium")
	else()
		include_directories("${DEPS_DIR}/crashpad/crashpad" "${DEPS_DIR}/crashpad/crashpad/third_party/mini_chromium/mini_chromium")
	endif()
endif()

if(WITH_PYTHON)
	set(DEFINITIONS ${DEFINITIONS} "WITH_PYTHON")
	set(SOURCES ${SOURCES} "scripting/PyInt.cpp")
else()
	set(SOURCES ${SOURCES} "scripting/PyIntStub.cpp")
endif()

if (WITH_UART)
	set(DEFINITIONS ${DEFINITIONS} "WITH_UART")
	set(SOURCES ${SOURCES} "utilities/uart.cpp")
endif()

if (WITH_HARDWARE_PROTOCOL_V2 OR WITH_ZMQ)
	# shared TrainState registry, used both by the hardware protocol and by the zmq interface
	set(SOURCES ${SOURCES} "hardware/registry/state_registry.cpp")
endif()

if (WITH_HARDWARE_PROTOCOL_V2)
	set(DEFINITIONS ${DEFINITIONS} "WITH_HARDWARE_PROTOCOL_V2")
	set(SOURCES ${SOURCES}
		"hardware/hardware_manager.cpp"
		"hardware/diagnostics/hardware_diagnostics.cpp"
		"hardware/protocol/protocol_codec.cpp"
		"hardware/protocol/protocol_defs.cpp"
		"hardware/protocol/protocol_session.cpp"
		"hardware/registry/command_registry.cpp"
		"hardware/registry/hardware_symbol_registry.cpp"
		"hardware/subscriptions/subscription_manager.cpp")
	if (WITH_UART)
		# the serial transport is the only one which needs libserialport
		set(SOURCES ${SOURCES} "hardware/transport/serial_transport.cpp")
	endif()
endif()

if (WITH_ZMQ)
	set(DEFINITIONS ${DEFINITIONS} "WITH_ZMQ")
	set(SOURCES ${SOURCES} "input/zmq_input.cpp")
endif()

if (WITH_OPENXR)
	set(DEFINITIONS ${DEFINITIONS} "WITH_OPENXR")
	set(SOURCES ${SOURCES} "vr/openxr_imp.cpp" "vr/cabbindings.cpp" "vr/cabhands.cpp" "vr/handmodel.cpp" "vr/handpose.cpp")
endif()

if (WITH_LUA)
	set(DEFINITIONS ${DEFINITIONS} "WITH_LUA")
	# the scenery scripts (lua.cpp) and the Lua screens (luaprogram.cpp) share the sandbox of luasandbox.cpp
	set(SOURCES ${SOURCES} "scripting/lua.cpp" "scripting/luasandbox.cpp")
endif()

# the script screens (scripting/scriptscreens.cpp), with the Lua and the WebAssembly runtime when they're built
set(SOURCES ${SOURCES} "scripting/scriptscreens.cpp")
if (WITH_LUA)
	set(SOURCES ${SOURCES} "scripting/luaprogram.cpp")
endif()
if (WITH_WASM)
	set(DEFINITIONS ${DEFINITIONS} "WITH_WASM")
	set(SOURCES ${SOURCES} "scripting/wasmprogram.cpp")
endif()

if (WITHDUMPGEN)
	set(DEFINITIONS ${DEFINITIONS} "WITHDUMPGEN")
endif()

if (WITH_OPENGL_MODERN)
        set(SOURCES ${SOURCES}
            "rendering/opengl46/opengl46geometrybank.cpp"
            "rendering/opengl46/opengl46light.cpp"
            "rendering/opengl46/opengl46skydome.cpp"
            "rendering/opengl46/opengl46loading.cpp"
            "rendering/opengl46/opengl46sky.cpp"
            "rendering/opengl46/opengl46weather.cpp"
            "rendering/opengl46/opengl46exposure.cpp"
            "rendering/opengl46/opengl46ao.cpp"
            "rendering/opengl46/opengl46localshadows.cpp"
            "rendering/opengl46/opengl46cabprobe.cpp"
            "rendering/opengl46/opengl46skyocclusion.cpp"
            "rendering/opengl46/opengl46snowwake.cpp"
            "rendering/opengl46/opengl46instancecull.cpp"
            "rendering/opengl46/opengl46hiz.cpp"
            "rendering/opengl46/opengl46timbers.cpp"
            "rendering/opengl46/opengl46shadowfit.cpp"
            "rendering/opengl46/opengl46precipitation.cpp"
            "rendering/opengl46/opengl46particles.cpp"
            "rendering/opengl46/opengl46gpuparticles.cpp"
            "rendering/opengl46/opengl46water.cpp"
            "rendering/opengl46/opengl46terrain.cpp"
            "rendering/opengl46/opengl46grass.cpp"
            "rendering/opengl46/opengl46fireworks.cpp"
            "rendering/opengl46/opengl46highlight.cpp"
            "rendering/opengl46/opengl46snow.cpp"
            "rendering/opengl46/opengl46backend.cpp"
            "rendering/opengl46/opengl46renderer.cpp"
            "rendering/opengl46/opengl46targets.cpp"
            "rendering/opengl46/opengl46frame.cpp"
            "rendering/opengl46/opengl46colourpass.cpp"
            "rendering/opengl46/opengl46shadows.cpp"
            "rendering/opengl46/opengl46lamps.cpp"
            "rendering/opengl46/opengl46effects.cpp"
            "rendering/opengl46/opengl46walkers.cpp"
            "rendering/opengl46/opengl46indirect.cpp"
            "rendering/opengl46/opengl46scenerecord.cpp"
            "rendering/opengl46/opengl46postfx.cpp"
            "rendering/opengl46/opengl46geometry.cpp"
            "rendering/opengl46/opengl46materials.cpp"
            "rendering/opengl46/opengl46textureprefetch.cpp"
            "rendering/opengl46/opengl46picking.cpp"
            "rendering/opengl46/opengl46preview.cpp"
            "rendering/opengl46/opengl46debug.cpp"
            "rendering/opengl46/opengl46imgui.cpp")
		set(DEFINITIONS ${DEFINITIONS} "WITH_OPENGL_MODERN")
endif()

# the main window on macOS (application/macoswindow.h): the system's full screen and the scale of its layers, whichever renderer draws
if (APPLE)
	set(SOURCES ${SOURCES} "application/macoswindow.mm")
	set_source_files_properties("application/macoswindow.mm" PROPERTIES LANGUAGE CXX COMPILE_OPTIONS "-xobjective-c++;-fobjc-arc" SKIP_PRECOMPILE_HEADERS ON)
endif()

if (WITH_VULKAN)
	# the vulkan loader is loaded by volk when the program runs, so the program starts without it (and runs with opengl)
	set(VULKAN_HEADERS_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ref/Vulkan-Headers/include")
	set(VOLK_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ref/volk")
	# the memory allocator (header only) and the shader compiler of the renderer
	set(VMA_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ref/VulkanMemoryAllocator/include")
	set(GLSLANG_DIR "${CMAKE_CURRENT_SOURCE_DIR}/ref/glslang")
	if (NOT EXISTS "${VOLK_DIR}/volk.h" OR NOT EXISTS "${VULKAN_HEADERS_DIR}/vulkan/vulkan_core.h" OR NOT EXISTS "${VMA_DIR}/vk_mem_alloc.h" OR NOT EXISTS "${GLSLANG_DIR}/CMakeLists.txt")
		message(FATAL_ERROR "WITH_VULKAN=ON needs the submodules ref/volk, ref/Vulkan-Headers, ref/VulkanMemoryAllocator and ref/glslang: git submodule update --init ref/volk ref/Vulkan-Headers ref/VulkanMemoryAllocator ref/glslang")
	endif()
	set(SOURCES ${SOURCES}
		"rendering/vulkan14/vulkan14common.cpp"
		"rendering/vulkan14/vulkan14capabilities.cpp"
		"rendering/vulkan14/vulkan14instance.cpp"
		"rendering/vulkan14/vulkan14device.cpp"
		"rendering/vulkan14/vulkan14swapchain.cpp"
		"rendering/vulkan14/vulkan14memory.cpp"
		"rendering/vulkan14/vulkan14vma.cpp"
		"rendering/vulkan14/vulkan14shaders.cpp"
		"rendering/vulkan14/vulkan14descriptors.cpp"
		"rendering/vulkan14/vulkan14compute.cpp"
		"rendering/vulkan14/vulkan14passes.cpp"
		"rendering/vulkan14/vulkan14texture.cpp"
		"rendering/vulkan14/vulkan14imgui.cpp"
		"rendering/vulkan14/vulkan14loading.cpp"
		"rendering/vulkan14/vulkan14renderer.cpp"
		"rendering/vulkan14/vulkan14geometry.cpp"
		"rendering/vulkan14/vulkan14scene.cpp"
		"rendering/vulkan14/vulkan14frame.cpp"
		"rendering/vulkan14/vulkan14sky.cpp"
		"rendering/vulkan14/vulkan14weather.cpp"
		"rendering/vulkan14/vulkan14ao.cpp"
		"rendering/vulkan14/vulkan14cull.cpp"
		"rendering/vulkan14/vulkan14indirect.cpp"
		"rendering/vulkan14/vulkan14shadows.cpp"
		"rendering/vulkan14/vulkan14lamps.cpp"
		"rendering/vulkan14/vulkan14cabprobe.cpp"
		"rendering/vulkan14/vulkan14skinning.cpp"
		"rendering/vulkan14/vulkan14skyocclusion.cpp"
		"rendering/vulkan14/vulkan14snowwake.cpp"
		"rendering/vulkan14/vulkan14snow.cpp"
		"rendering/vulkan14/vulkan14terrain.cpp"
		"rendering/vulkan14/vulkan14grass.cpp"
		"rendering/vulkan14/vulkan14fireworks.cpp"
		"rendering/vulkan14/vulkan14highlight.cpp"
		"rendering/vulkan14/vulkan14particles.cpp"
		"rendering/vulkan14/vulkan14water.cpp"
		"rendering/vulkan14/vulkan14debug.cpp"
		"rendering/vulkan14/vulkan14commands.cpp"
		"rendering/vulkan14/vulkan14raytracing.cpp"
		"rendering/vulkan14/vulkan14dlss.cpp"
		"rendering/vulkan14/vulkan14fsr.cpp"
		"rendering/vulkan14/vulkan14tasks.cpp"
		"rendering/vulkan14/vulkan14scenerecord.cpp"
		"rendering/vulkan14/vulkan14walkers.cpp"
		"rendering/vulkan14/vulkan14vr.cpp"
		"ref/volk/volk.c")
	set(DEFINITIONS ${DEFINITIONS} "WITH_VULKAN")
	# apple metalfx of the vulkan renderer (gfx.antialiasing metalfx): objective-c++ with automatic reference counting, on macOS only.
	# compiled as c++ told the language, as enable_language(OBJCXX) would take the .m files of glfw for objective-c++ too
	if (APPLE)
		set(SOURCES ${SOURCES} "rendering/vulkan14/vulkan14metalfx.mm")
		set_source_files_properties("rendering/vulkan14/vulkan14metalfx.mm" PROPERTIES LANGUAGE CXX COMPILE_OPTIONS "-xobjective-c++;-fobjc-arc" SKIP_PRECOMPILE_HEADERS ON)
	endif()

	# nvidia dlss of the vulkan renderer, from the dlss sdk (github.com/NVIDIA/DLSS) outside the repository: the headers and the
	# static library of ngx to build with, the dlss library next to the program to run with (rendering/vulkan14/vulkan14dlss.h), and the
	# one of its frame generation (gfx.framegeneration) where the sdk has it
	if (WITH_DLSS)
		set(DLSS_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/ref/DLSS" CACHE PATH "The NVIDIA DLSS SDK, with include/ and lib/ (cmake -P tools/fetch_dlss_sdk.cmake)")
		if (NOT EXISTS "${DLSS_SDK_ROOT}/include/nvsdk_ngx_helpers_vk.h")
			message(FATAL_ERROR "WITH_DLSS=ON needs the DLSS SDK in DLSS_SDK_ROOT (${DLSS_SDK_ROOT}): cmake -P tools/fetch_dlss_sdk.cmake")
		endif()
		if (CMAKE_SYSTEM_PROCESSOR MATCHES "^(aarch64|arm64|ARM64)$")
			set(DLSS_ARCH "aarch64")
		else()
			set(DLSS_ARCH "x86_64")
		endif()
		if (WIN32)
			# the variants of the dynamic c runtime (/MD, /MDd in debug)
			# the static libraries of x86_64 are in x64/ (the others of older visual studios beside it), those of arm64 at the top
			if (DLSS_ARCH STREQUAL "x86_64")
				set(DLSS_NGX_DIR "${DLSS_SDK_ROOT}/lib/Windows_x86_64/x64")
			else()
				set(DLSS_NGX_DIR "${DLSS_SDK_ROOT}/lib/Windows_${DLSS_ARCH}")
			endif()
			set(DLSS_NGX_LIBRARY "$<IF:$<CONFIG:Debug>,${DLSS_NGX_DIR}/nvsdk_ngx_d_dbg.lib,${DLSS_NGX_DIR}/nvsdk_ngx_d.lib>")
			set(DLSS_NGX_CHECK "${DLSS_NGX_DIR}/nvsdk_ngx_d.lib")
			set(DLSS_RUNTIME_PATTERN "nvngx_dlss.dll")
			set(DLSSG_RUNTIME_PATTERN "nvngx_dlssg.dll")
			set(DLSS_RUNTIME_DIR "${DLSS_SDK_ROOT}/lib/Windows_${DLSS_ARCH}")
		elseif (UNIX AND NOT APPLE)
			set(DLSS_NGX_LIBRARY "${DLSS_SDK_ROOT}/lib/Linux_${DLSS_ARCH}/libnvsdk_ngx.a")
			set(DLSS_NGX_CHECK "${DLSS_NGX_LIBRARY}")
			set(DLSS_RUNTIME_PATTERN "libnvidia-ngx-dlss.so.*")
			set(DLSSG_RUNTIME_PATTERN "libnvidia-ngx-dlssg.so.*")
			set(DLSS_RUNTIME_DIR "${DLSS_SDK_ROOT}/lib/Linux_${DLSS_ARCH}")
		else()
			message(FATAL_ERROR "WITH_DLSS=ON: the DLSS SDK has no libraries for this platform")
		endif()
		if (NOT EXISTS "${DLSS_NGX_CHECK}")
			message(FATAL_ERROR "WITH_DLSS=ON: ${DLSS_NGX_CHECK} isn't in the DLSS SDK, fetch the libraries of this platform: cmake -P tools/fetch_dlss_sdk.cmake")
		endif()
		file(GLOB DLSS_RUNTIME_RELEASE "${DLSS_RUNTIME_DIR}/rel/${DLSS_RUNTIME_PATTERN}")
		file(GLOB DLSS_RUNTIME_DEVELOPMENT "${DLSS_RUNTIME_DIR}/dev/${DLSS_RUNTIME_PATTERN}")
		if (NOT DLSS_RUNTIME_RELEASE)
			message(WARNING "WITH_DLSS=ON: no ${DLSS_RUNTIME_PATTERN} in ${DLSS_RUNTIME_DIR}/rel, it has to be put next to the program by hand")
		endif()
		file(GLOB DLSSG_RUNTIME_RELEASE "${DLSS_RUNTIME_DIR}/rel/${DLSSG_RUNTIME_PATTERN}")
		file(GLOB DLSSG_RUNTIME_DEVELOPMENT "${DLSS_RUNTIME_DIR}/dev/${DLSSG_RUNTIME_PATTERN}")
		if (DLSSG_RUNTIME_RELEASE)
			list(APPEND DLSS_RUNTIME_RELEASE ${DLSSG_RUNTIME_RELEASE})
		else()
			message(STATUS "WITH_DLSS=ON: no ${DLSSG_RUNTIME_PATTERN} in ${DLSS_RUNTIME_DIR}/rel, the frame generation (gfx.framegeneration) needs it next to the program")
		endif()
		list(APPEND DLSS_RUNTIME_DEVELOPMENT ${DLSSG_RUNTIME_DEVELOPMENT})
		# the sdk is seen by vulkan14dlss.cpp only; the rest of the renderer asks vk14::dlss::compiled()
		set_source_files_properties("rendering/vulkan14/vulkan14dlss.cpp" PROPERTIES COMPILE_DEFINITIONS "WITH_DLSS" SKIP_PRECOMPILE_HEADERS ON)
	endif()

	# amd fsr 3.1 of the vulkan renderer, from the fidelityfx sdk (github.com/GPUOpen-LibrariesAndSDKs/FidelityFX-SDK) outside the
	# repository: the headers of its api to build with, its signed library next to the program, loaded when the renderer starts
	# (rendering/vulkan14/vulkan14fsr.h). the sdk has the library for windows only
	if (WITH_FSR AND NOT WIN32)
		message(WARNING "WITH_FSR=ON: the FidelityFX SDK has its library for Windows only, the build has no FSR")
	elseif (WITH_FSR)
		set(FSR_SDK_ROOT "${CMAKE_CURRENT_SOURCE_DIR}/ref/FidelityFX" CACHE PATH "The AMD FidelityFX SDK, with ffx-api/include/ and PrebuiltSignedDLL/ (cmake -P tools/fetch_fsr_sdk.cmake)")
		if (NOT EXISTS "${FSR_SDK_ROOT}/ffx-api/include/ffx_api/ffx_upscale.h")
			message(FATAL_ERROR "WITH_FSR=ON needs the FidelityFX SDK in FSR_SDK_ROOT (${FSR_SDK_ROOT}): cmake -P tools/fetch_fsr_sdk.cmake")
		endif()
		set(FSR_RUNTIME "${FSR_SDK_ROOT}/PrebuiltSignedDLL/amd_fidelityfx_vk.dll")
		if (NOT EXISTS "${FSR_RUNTIME}")
			message(WARNING "WITH_FSR=ON: no ${FSR_RUNTIME}, it has to be put next to the program by hand")
		endif()
		# the sdk is seen by vulkan14fsr.cpp only; the rest of the renderer asks vk14::Fsr::Compiled()
		set_source_files_properties("rendering/vulkan14/vulkan14fsr.cpp" PROPERTIES COMPILE_DEFINITIONS "WITH_FSR" SKIP_PRECOMPILE_HEADERS ON)
	endif()

	# glslang compiles the shaders of shaders/vk14 when the program runs (no spirv-tools, no hlsl, no programs of its own)
	set(GLSLANG_TESTS OFF CACHE BOOL "" FORCE)
	set(GLSLANG_ENABLE_INSTALL OFF CACHE BOOL "" FORCE)
	set(ENABLE_GLSLANG_BINARIES OFF CACHE BOOL "" FORCE)
	set(ENABLE_OPT OFF CACHE BOOL "" FORCE)
	set(ENABLE_HLSL OFF CACHE BOOL "" FORCE)
	set(ENABLE_SPVREMAPPER OFF CACHE BOOL "" FORCE)
	set(BUILD_EXTERNAL OFF CACHE BOOL "" FORCE)
	add_subdirectory("${GLSLANG_DIR}" "${CMAKE_CURRENT_BINARY_DIR}/glslang" EXCLUDE_FROM_ALL)
	# glslang is not ours to fix: its warnings (GCC's -Wmaybe-uninitialized in Types.h) only bury ours in the build log
	foreach (glslang_target glslang MachineIndependent GenericCodeGen OSDependent SPIRV glslang-default-resource-limits)
		if (TARGET ${glslang_target})
			target_compile_options(${glslang_target} PRIVATE $<$<CXX_COMPILER_ID:GNU,Clang,AppleClang>:-w>)
		endif()
	endforeach()
endif()

add_subdirectory("${DEPS_DIR}/glfw/" EXCLUDE_FROM_ALL)

set(SOURCES ${SOURCES} "extras/piped_proc.cpp" "widgets/cameraview_extcam.cpp")

find_package(Git)

if (GIT_FOUND AND EXISTS "${CMAKE_SOURCE_DIR}/.git")
	execute_process(
	  COMMAND ${GIT_EXECUTABLE} describe --match=DUMMY --always --dirty
	  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
	  OUTPUT_VARIABLE GIT_HASH
	  OUTPUT_STRIP_TRAILING_WHITESPACE
	)

    execute_process(
	  COMMAND ${GIT_EXECUTABLE} show -s --format=%ci
	  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
	  OUTPUT_VARIABLE SRC_DATE
	  OUTPUT_STRIP_TRAILING_WHITESPACE
	)

	# the whole commit and the branch, for the crash reports (crash.json) to say exactly which build crashed
	execute_process(
	  COMMAND ${GIT_EXECUTABLE} rev-parse HEAD
	  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
	  OUTPUT_VARIABLE GIT_SHA
	  OUTPUT_STRIP_TRAILING_WHITESPACE
	)

	execute_process(
	  COMMAND ${GIT_EXECUTABLE} rev-parse --abbrev-ref HEAD
	  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
	  OUTPUT_VARIABLE GIT_BRANCH
	  OUTPUT_STRIP_TRAILING_WHITESPACE
	)

    execute_process(
	  COMMAND ${GIT_EXECUTABLE} show -s --format=%cs
	  WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
	  OUTPUT_VARIABLE SRC_SHORT_DATE
	  OUTPUT_STRIP_TRAILING_WHITESPACE
	)
else()
	string(TIMESTAMP SRC_SHORT_DATE %Y-%m-%d UTC)
	string(TIMESTAMP SRC_DATE UTC)
	set(GIT_HASH "(unknown)")
	set(GIT_SHA "(unknown)")
	set(GIT_BRANCH "(unknown)")
endif()

# the run of the CI that built it and the channel it goes out on (release, rc, staging, branch), from the CI; a build made
# anywhere else is "local", and its crash reports are told apart from those of the builds people got
if (DEFINED ENV{GITHUB_HEAD_REF} AND NOT "$ENV{GITHUB_HEAD_REF}" STREQUAL "")
	set(GIT_BRANCH "$ENV{GITHUB_HEAD_REF}")
elseif (DEFINED ENV{GITHUB_REF_NAME} AND NOT "$ENV{GITHUB_REF_NAME}" STREQUAL "")
	set(GIT_BRANCH "$ENV{GITHUB_REF_NAME}")
endif()
if (DEFINED ENV{GITHUB_RUN_ID})
	set(BUILD_RUN "$ENV{GITHUB_RUN_ID}")
else()
	set(BUILD_RUN "")
endif()
if (DEFINED ENV{EU07_BUILD_CHANNEL} AND NOT "$ENV{EU07_BUILD_CHANNEL}" STREQUAL "")
	set(BUILD_CHANNEL "$ENV{EU07_BUILD_CHANNEL}")
else()
	set(BUILD_CHANNEL "local")
endif()

configure_file("${CMAKE_SOURCE_DIR}/version_info.h.in" "${CMAKE_BINARY_DIR}/geninc/version_info.h")

# the icons of the editor are built into the executable: the png is written out as the bytes of an array, see editor/editorIcons.cpp
set(EDITOR_ICONS "${CMAKE_SOURCE_DIR}/editor/icons/editor_icons.png")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${EDITOR_ICONS}")
file(READ "${EDITOR_ICONS}" EDITOR_ICONS_HEX HEX)
string(REGEX REPLACE "(................................)" "\\1\n" EDITOR_ICONS_HEX "${EDITOR_ICONS_HEX}")
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," EDITOR_ICONS_HEX "${EDITOR_ICONS_HEX}")
file(CONFIGURE OUTPUT "${CMAKE_BINARY_DIR}/geninc/editor_icons_png.inc" CONTENT "${EDITOR_ICONS_HEX}\n")
# and so is the catalogue of the turnouts, a text file read when it's first needed, see editor/editorSwitchDesign.cpp
set(EDITOR_TURNOUTS "${CMAKE_SOURCE_DIR}/editor/data/turnouts.txt")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${EDITOR_TURNOUTS}")
file(READ "${EDITOR_TURNOUTS}" EDITOR_TURNOUTS_HEX HEX)
string(REGEX REPLACE "(................................)" "\\1\n" EDITOR_TURNOUTS_HEX "${EDITOR_TURNOUTS_HEX}")
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," EDITOR_TURNOUTS_HEX "${EDITOR_TURNOUTS_HEX}")
file(CONFIGURE OUTPUT "${CMAKE_BINARY_DIR}/geninc/editor_turnouts_txt.inc" CONTENT "${EDITOR_TURNOUTS_HEX}\n")

# the texts of eu07-package are built into it (tools/package/packagetexts.cpp), as it runs without a game folder beside it too: the part
# of the translation of the editor between the two lines naming the tool, as the bytes of an array
set(PACKAGE_TEXTS "${CMAKE_SOURCE_DIR}/lang/editor_pl.po")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${PACKAGE_TEXTS}")
file(READ "${PACKAGE_TEXTS}" PACKAGE_TEXTS_HEX HEX)
string(HEX "# eu07-package: begin" PACKAGE_TEXTS_BEGIN)
string(HEX "# eu07-package: end" PACKAGE_TEXTS_END)
string(FIND "${PACKAGE_TEXTS_HEX}" "${PACKAGE_TEXTS_BEGIN}" PACKAGE_TEXTS_FROM)
string(FIND "${PACKAGE_TEXTS_HEX}" "${PACKAGE_TEXTS_END}" PACKAGE_TEXTS_TO)
if (PACKAGE_TEXTS_FROM LESS 0 OR PACKAGE_TEXTS_TO LESS PACKAGE_TEXTS_FROM)
	message(FATAL_ERROR "lang/editor_pl.po has no texts of eu07-package between its two marks")
endif()
math(EXPR PACKAGE_TEXTS_SIZE "${PACKAGE_TEXTS_TO} - ${PACKAGE_TEXTS_FROM}")
string(SUBSTRING "${PACKAGE_TEXTS_HEX}" ${PACKAGE_TEXTS_FROM} ${PACKAGE_TEXTS_SIZE} PACKAGE_TEXTS_HEX)
string(REGEX REPLACE "(................................)" "\\1\n" PACKAGE_TEXTS_HEX "${PACKAGE_TEXTS_HEX}")
string(REGEX REPLACE "([0-9a-f][0-9a-f])" "0x\\1," PACKAGE_TEXTS_HEX "${PACKAGE_TEXTS_HEX}")
file(CONFIGURE OUTPUT "${CMAKE_BINARY_DIR}/geninc/package_texts_pl.inc" CONTENT "${PACKAGE_TEXTS_HEX}\n")

set (PREFIX "")
set (SUFFIX "")

if (ADD_VERSION_SUFFIX)
	set (SUFFIX "_${SRC_SHORT_DATE}_${GIT_HASH}")
endif()

# a build without AVX2 says so in its name, so a starter can pick it on a CPU without AVX2
if (NOT ENABLE_AVX2)
	set (SUFFIX "${SUFFIX}_noavx2")
endif()

if (WIN32)
	set(DEFINITIONS ${DEFINITIONS} "HAVE_ROUND") # to make pymath to not redefine round
	# set(DEFINITIONS ${DEFINITIONS} "GLFW_DLL")

	set(SOURCES ${SOURCES} "application/windows.cpp" "Console/Console.cpp" "Console/LPT.cpp" "Console/PoKeys55.cpp")
	#set(GLFW3_INCLUDE_DIR ${GLFW3_INCLUDE_DIR} "${DEPS_DIR}/glfw/include/")
	set(PNG_INCLUDE_DIRS ${PNG_INCLUDE_DIRS} "${DEPS_DIR}/libpng/include/")
	#set(ZLIB_INCLUDE_DIR ${ZLIB_INCLUDE_DIR} "${DEPS_DIR}/zlib/")
	set(OPENAL_INCLUDE_DIR ${OPENAL_INCLUDE_DIR} "${DEPS_DIR}/openal/include")
	set(LIBSNDFILE_INCLUDE_DIR ${LIBSNDFILE_INCLUDE_DIR} "${DEPS_DIR}/libsndfile/include")
	set(LUAJIT_INCLUDE_DIR ${LUAJIT_INCLUDE_DIR} "${DEPS_DIR}/luajit/include")
	set(libserialport_INCLUDE_DIR ${LIBSERIALPORT_INCLUDE_DIR} "${DEPS_DIR}/libserialport/include")

	#if(${CMAKE_EXE_LINKER_FLAGS} STREQUAL "/machine:x64")
	#	set (ARCH "x64")
	#else()
	#	set (ARCH "x86")
	#endif()

	set(ARCH "x64")
	set (PREFIX "-${ARCH}")

	#set(GLFW3_LIBRARIES ${GLFW3_LIBRARIES} "${DEPS_DIR}/glfw/lib/${ARCH}/glfw3dll.lib")
	set(PNG_LIBRARIES ${PNG_LIBRARIES} "${DEPS_DIR}/libpng/lib/${ARCH}/libpng16.lib")
	set(OPENAL_LIBRARY ${OPENAL_LIBRARY} "${DEPS_DIR}/openal/lib/${ARCH}/OpenAL32.lib")
	set(LIBSNDFILE_LIBRARY ${LIBSNDFILE_LIBRARY} "${DEPS_DIR}/libsndfile/lib/${ARCH}/libsndfile-1.lib")
	set(LUAJIT_LIBRARIES ${LUAJIT_LIBRARIES} "${DEPS_DIR}/luajit/lib/${ARCH}/lua51.lib")
	set(libserialport_LIBRARY ${LIBSERIALPORT_LIBRARY} "${DEPS_DIR}/libserialport/lib/${ARCH}/libserialport-0.lib")
	set(cppzmq_LIBRARY ${cppzmq_LIBRARY} "${DEPS_DIR}/cppzmq/lib/${ARCH}/libzmq.lib")
endif()

set(cppzmq_INCLUDE_DIR ${cppzmq_INCLUDE_DIR} "${DEPS_DIR}/cppzmq/include")
set(GLM_INCLUDE_DIR ${GLM_INCLUDE_DIR} "${DEPS_DIR}/glm/")

# Process version.rc.in into version.rc
configure_file(${CMAKE_SOURCE_DIR}/eu07.rc.in
               ${CMAKE_BINARY_DIR}/eu07.rc @ONLY)

# the resource of a program or library shipped beside the game: the product and the version of the game, which the code
# signing requires in every file it signs (docs/code-signing.md), and the icon, if any
function(eu07_tool_resource OUTPUT TOOL_FILETYPE TOOL_DESCRIPTION TOOL_ICON)
	configure_file("${CMAKE_SOURCE_DIR}/eu07_tool.rc.in" "${OUTPUT}" @ONLY)
endfunction()

if (${CMAKE_CXX_COMPILER_ID} STREQUAL MSVC)
    set(SOURCES ${SOURCES} ${CMAKE_BINARY_DIR}/eu07.rc)
    set(SOURCES ${SOURCES} eu07.ico)
    set(SOURCES ${SOURCES} eu07.ico
			editor/editorSettings.hpp)
    add_compile_options("/utf-8")
endif()

# the build settings of the game: include dirs, definitions, compile options and libraries. the game,
# its core library and the unit tests all build with the same ones
add_library(eu07_settings INTERFACE)

# the parts of the simulation the game shares with the unit tests: the vehicle physics, the vehicle
# definition parser, the helpers they use and the rules of the test mode. built once, and tested as the game uses them
set(CORE_SOURCES
"application/modelview.cpp"
"utilities/fileassociation.cpp"
"audio/soundvariants.cpp"
"audio/outputchoice.cpp"
"utilities/inifile.cpp"
"world/TrackBlendWeigh.cpp"
"world/TrackBedJoint.cpp"
"world/SunkenTrackBed.cpp"
"world/RailJoints.cpp"
"audio/startsample.cpp"
"audio/railsingingmodel.cpp"
"physics/friction.cpp"
"physics/weatherphysics.cpp"
"physics/brakes.cpp"
"physics/vehiclecommand.cpp"
"simulation/fixedstep.cpp"
"physics/components/body.cpp"
"physics/components/roadsimple.cpp"
"physics/roadmotion.cpp"
"physics/components/drive.cpp"
"physics/components/cab.cpp"
"physics/components/collisions.cpp"
"physics/components/commands.cpp"
"physics/components/controllers.cpp"
"physics/components/couplers.cpp"
"physics/components/diesel.cpp"
"physics/components/dieselgenerator.cpp"
"physics/components/dieselgovernor.cpp"
"physics/components/dieselelectriccircuits.cpp"
"physics/components/dieselcooling.cpp"
"physics/components/selective.cpp"
"physics/components/doors.cpp"
"physics/components/electrics.cpp"
"physics/components/fizparser.cpp"
"physics/components/fizsections.cpp"
"physics/components/pneumatics.cpp"
"physics/components/securitysystem.cpp"
"physics/components/atp.cpp"
"physics/etcs/etcstypes.cpp"
"physics/etcs/etcscurves.cpp"
"physics/etcs/etcsonboard.cpp"
"physics/etcs/etcsconditions.cpp"
# the signals by what they tell a train: the indication, and the signalling systems of the countries (docs/signalling.md)
"signalling/signallingsystem.cpp"
"signalling/shunting.cpp"
"signalling/signalcell.cpp"
"signalling/signalnetwork.cpp"
"signalling/systems/plie1.cpp"
"signalling/systems/plir9.cpp"
"physics/components/snapshot.cpp"
"physics/components/setup.cpp"
"physics/components/traction.cpp"
"physics/components/trainpower.cpp"
"physics/components/wheelsetadhesion.cpp"
"physics/components/independentwatch.cpp"
"physics/components/springreturn.cpp"
"physics/components/wipers.cpp"
"physics/couplerphysics.cpp"
"physics/consistbraking.cpp"
"physics/derailment.cpp"
"physics/collision.cpp"
"physics/bufferstop.cpp"
"physics/components/bufferstops.cpp"
"physics/jointjolt.cpp"
"vehicle/derailmotion.cpp"
"vehicle/flankcontact.cpp"
"vehicle/roadcontact.cpp"
"world/TrackCheck.cpp"
"world/SleeperPack.cpp"
"world/switchfork.cpp"
"world/switchside.cpp"
"physics/oerlikonest.cpp"
"physics/steam/properties.cpp"
"physics/steam/valve_gear.cpp"
"physics/steam/engine.cpp"
"physics/steam/boiler.cpp"
"physics/steam/locomotive.cpp"
"utilities/logfiles.cpp"
# the lines logged by every thread, queued for the log service
"utilities/logqueue.cpp"
"utilities/parser.cpp"
# the words of a text the parser reads
"utilities/wordreader.cpp"
"utilities/includelimits.cpp"
# the tape a scenery parser records and replays, for the cache of the world format
"utilities/parsertape.cpp"
# a file mapped into memory, for a tape too large to be held whole while it is split
"utilities/mappedfile.cpp"
"utilities/utilities.cpp"
"utilities/workerpool.cpp"
"utilities/hardwareinfo.cpp"
"scene/sn_utils.cpp"
"scene/regionfile.cpp"
"scene/scenerytext.cpp"
# the caches of the shapes and of the heights given the source hash of a logic cache patched after an editor save
"scene/cachestamp.cpp"
# the caches of the shapes and of the heights shared by the scenarios which make the same ones
"scene/sharedcache.cpp"
# the messages of the controlling program, read within what came (input/messaging.cpp has what they do)
"input/commandframe.cpp"
"utilities/inionlysettings.cpp"
"utilities/crashsignals.cpp"
"utilities/crashdump_format.cpp"
"utilities/sessionstate.cpp"
"utilities/gpupolicy.cpp"
# the texts of the .po files, looked up by the game (utilities/translation.cpp) and by eu07-package
"utilities/translationcatalogue.cpp"
# which glyphs the fonts of the interface get with the language
"application/uifonts.cpp"
"scripting/ladderlogic.cpp"
# the image of a Python screen, read from the memory of Pillow
"scripting/pythonimage.cpp"
"scripting/scriptscreenrules.cpp"
"scripting/scriptscreenkernels.cpp"
"scripting/scriptscreendrawing.cpp"
"simulation/simulationtestrules.cpp"
# which binary terrain file named by a scenery the load takes, and whether world.terrain gives way to it
"simulation/includedsbt.cpp"
"simulation/simulationautosave.cpp"
"simulation/simulationsnapshot.cpp"
"simulation/simulationsnapshotcab.cpp"
"simulation/simulationsnapshotlist.cpp"
"simulation/simulationsnapshotmodel.cpp"
"simulation/simulationsnapshotmover.cpp"
"simulation/simulationsnapshotplace.cpp"
"simulation/simulationsnapshotscenario.cpp"
"simulation/simulationsnapshotweather.cpp"
"simulation/simulationsnapshotwriter.cpp"
"vehicle/aipower.cpp"
"vehicle/gensettakeover.cpp"
"vehicle/multipletraction.cpp"
"vehicle/carfollowing.cpp"
"vehicle/crossingyield.cpp"
"vehicle/aiwire.cpp"
"vehicle/blackbox.cpp"
"vehicle/blackboxfile.cpp"
"utilities/physicslog.cpp"
"vehicle/enginestart.cpp"
"vehicle/brakesetting.cpp"
"vehicle/fieldshunting.cpp"
"vehicle/gaugewrap.cpp"
"vehicle/drivingaid.cpp"
"vehicle/banking.cpp"
"vehicle/brakingcurve.cpp"
"vehicle/signalpassing.cpp"
"vehicle/signalscope.cpp"
"vehicle/powerlesssection.cpp"
"vehicle/brakereleaser.cpp"
"vehicle/handover.cpp"
"vehicle/universalpositions.cpp"
"vehicle/uphillstart.cpp"
"vehicle/crew.cpp"
"vehicle/brakecharge.cpp"
"vehicle/horn.cpp"
"vehicle/cameraviews.cpp"
"vehicle/linebreaker.cpp"
"vehicle/pantographarms.cpp"
"vehicle/pantographclip.cpp"
"vehicle/smoke.cpp"
"vehicle/snowwake.cpp"
"vehicle/genset.cpp"
"vehicle/odometer.cpp"
"vehicle/cabdefinitions.cpp"
"world/timetablestart.cpp"
"vehicle/timetableservice.cpp"
"world/timetableflags.cpp"
"world/timetablereader.cpp"
"world/timetablejson.cpp"
"world/timetablecard.cpp"
"world/stationnames.cpp"
# the catalogue, the poles and the spans of the power lines of the editor, which the unit tests check against the catalogues
"world/powerline_catalog.cpp"
"world/powerline_profile.cpp"
"world/powerline_span.cpp"
"world/powerline_reader.cpp"
"world/powerline_line.cpp"
"world/powerline_model.cpp"
"world/powerline_lattice.cpp"
"world/powerline_run.cpp"
"world/powerline_fit.cpp"
"world/powerline_poleentry.cpp"
"world/eventconditions.cpp"
"world/TrackPointDefinition.cpp"
"world/RoadPointReading.cpp"
"world/NodeEntries.cpp"
"world/EtcsBalise.cpp"
# the movement authority the track side of the ETCS makes of the route ahead, which the unit tests check
"vehicle/etcsroute.cpp"
# the geometry of the new world format: positions in micrometres, the bodies, the tiles of the cube grid and their frames
"world/worldgeometry.cpp"
"world/worldtiles.cpp"
# and the import of a flat scenery onto a curved body
"world/worldimport.cpp"
"simulation/scenariovalues.cpp"
"simulation/sceneryexport.cpp"
# and its cache files: the header, the name table, the directory of tiles and the tile blocks
"world/worldcache.cpp"
# and the cache of the logic of a scenery: the tape of its parser, replayed while it is current
"world/worldlogiccache.cpp"
# and its tape patched after an edit which changed only numbers, in place of a recording anew
"world/worldtapepatch.cpp"
# and the whole logic cache patched after a save of the editor
"world/worldlogicpatch.cpp"
# and the source of the world format: a scenery split by the regions of its logic, in the syntax of .scn
"world/worldsource.cpp"
# and the names of files its files give, made into paths inside the folder of the sceneries alone
"world/worldsourcepaths.cpp"
# and its binary form, deterministic and packed
"world/worldsourcebinary.cpp"
# and the prefabs of its packages: the records of the instances of templates, and the definitions of the templates
"world/worldsourceprefab.cpp"
"world/worldsourceprefabrecords.cpp"
# and the budget categories of its models and prefabs (grass, bushes, trees, ...), told from their names where it holds none
"world/budgetcategory.cpp"
# and the records of its statements, fields typed by a schema of each type, and their first types: the events and the memory cells
"world/worldsourcerecord.cpp"
"world/worldsourceevents.cpp"
"world/worldsourcescenario.cpp"
# and the records of the tracks, the spans of the catenary and its power sources, with the reading of a track the loader shares
"world/worldsourcetracks.cpp"
"world/TrackReading.cpp"
# and the reading of a sweep, which the loader and the check of its records share
"world/SweepReading.cpp"
"world/RailProfileFile.cpp"
# and the records of the entries of the catenary, compared by its reader of the suspensions, which the game shares
"world/worldsourcecatenary.cpp"
"world/catenary_suspension.cpp"
# and the types of what a scenery is built of: models, triangles, lines, sounds, event launchers, isolated circuits, terrain, placement
"world/worldsourcescenery.cpp"
# and the signals, whose loader reads them with the same fields
"world/worldsourcesignal.cpp"
# and their values read by the loader, apart so that eu07-package, which uses the types alone, doesn't link the loader
"world/worldsourcescenerysources.cpp"
# the load of a scenario of version 8 straight from its records into the objects, the text way shared by type
"world/worldload.cpp"
# the fields of the records of the tracks, the catenary and the isolated circuits read into what the game's readers read of their text
"world/worldloadtracks.cpp"
# and the events, memory cells, event launchers and sounds read from their records, made as their text is
"world/worldloadlogic.cpp"
# the names of the model instances nothing refers to, which the packages put into the surroundings
"world/unreferrednames.cpp"
# the state of the models of the logic the streaming makes later or lets go of, kept for them by their names
"simulation/keptmodels.cpp"
# the words of a memory cell as the loader reads them, for TMemCell::Load() and the check of its records
"world/MemCellReading.cpp"
# and its packages patched after an edit which changed only numbers and comments, in place of a split anew
"world/worldsourcepatch.cpp"
# and the editor on the packages of a migrated scenery: its maps read and saved through them, and exported as text
"world/worldsourceeditor.cpp"
# and two sceneries of the binary format joined into a new one, for the editor
"world/scenerymergescene.cpp"
"world/scenerymergeground.cpp"
"world/scenerymerge.cpp"
# and the index of a scenario for the starters, written beside the packages of its maps
"world/scenarioindex.cpp"
# and the reach of the cells of its catenary, written beside the index, for a load which streams the surroundings
"world/tractionreach.cpp"
"utilities/wholefile.cpp"
# the files the last load of a scenario opened, opened ahead of its next load (file.openahead)
"utilities/filesopenedahead.cpp"
"utilities/simpleshading.cpp"
# the EU07M model format: the files, their checks and the data they carry, which the unit tests read and write too
"model/eu07m/eu07m_io.cpp"
"model/eu07m/eu07m_build.cpp"
"model/eu07m/eu07m_dump.cpp"
"model/eu07m/eu07m_store.cpp"
"model/eu07m/eu07m_pack.cpp"
"model/eu07m/eu07m_geometry.cpp"
# the static geometry of the scenery in the compact layout of EU07M, welded
"rendering/compactmesh.cpp"
# the simplified levels of the meshes of the models (gfx.models.simplify)
"rendering/meshlevels.cpp"
# and its blocks in the cache of the shapes of a scenario (world.binary)
"scene/shapeblocks.cpp"
# and those blocks put onto a curved body whole, with the sections of the plane of the scenery (world.planet)
"scene/placedblocks.cpp"
# and the census of the prefabs the template instances among those shapes would make
"scene/prefabcensus.cpp"
# and the prefabs those template instances make in that cache (world.terrain.prefabs)
"scene/prefabblocks.cpp"
# and the spill the shapes wait in while the first load writes that cache (world.streaming)
"scene/shapespill.cpp"
# the heightmap terrain: its chunks and packs, which the height layer below is made of too
"scene/heightmapterrain.cpp"
# the height layer of the terrain made of the terrain files and the heightmap with them (world.terrain)
"scene/heightlayer.cpp"
"model/skinning.cpp"
"model/clip.cpp"
# a mesh cut by a plane, for the blinds of the cab
"model/meshclip.cpp"
# the text of the T3D models as the editor of the models changes it
"model/t3dedit.cpp"
# which T3D files include which, for the editor to say how many models a change of a file included changes
"model/t3dusers.cpp"
"model/t3dwriter.cpp"
# the skin the editor gives a model it puts in by itself, which takes one from the scenery
"model/defaultskin.cpp"
"model/e3dtext.cpp"
"${DEPS_DIR}/zstd/zstd.c"
# the codecs of the vertex and index streams of EU07M
"${DEPS_DIR}/meshoptimizer/src/vertexcodec.cpp"
"${DEPS_DIR}/meshoptimizer/src/indexcodec.cpp"
# the welding and the ordering of the compact meshes of the scenery (rendering/compactmesh.cpp)
"${DEPS_DIR}/meshoptimizer/src/indexgenerator.cpp"
"${DEPS_DIR}/meshoptimizer/src/vcacheoptimizer.cpp"
"${DEPS_DIR}/meshoptimizer/src/vfetchoptimizer.cpp"
# the simplifier of the levels of the models (rendering/meshlevels.cpp)
"${DEPS_DIR}/meshoptimizer/src/simplifier.cpp"
)
# the parts of each model of a vehicle which has its own (the main circuit of a diesel-electric, physics/components/st43/
# and so on): a directory of its own, picked up on its own, so that a new model touches no list another one is in
file(GLOB MODEL_SOURCES CONFIGURE_DEPENDS "physics/components/*/*.cpp")
set(CORE_SOURCES ${CORE_SOURCES} ${MODEL_SOURCES})
add_library(eu07_core STATIC ${CORE_SOURCES})
target_link_libraries(eu07_core PUBLIC eu07_settings eu07_trees)
if (WIN32)
	# the association of the files of the models and the packages with the programs (utilities/fileassociation.cpp)
	target_link_libraries(eu07_core PUBLIC advapi32 shell32)
endif()
if (CMAKE_CXX_COMPILER_ID MATCHES "GNU|Clang")
	# the floating-point results as MSVC gives them: no multiply and add fused into one where the target has FMA, which GNU C++
	# allows by default (docs/world-format-eu07.md, section 6). eu07_core passes eu07_settings on to what links it, so
	# this reaches the whole game and the tests, not only eu07_core
	target_compile_options(eu07_settings INTERFACE -ffp-contract=off)
endif()
set_target_properties(eu07_core PROPERTIES
	ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
	FOLDER "libraries")

add_executable(${PROJECT_NAME} ${SOURCES} ${HEADERS})

# the script of TweetNaCl goes into the page of the phone view (application/phonepage.cpp), in pieces short enough for
# string literals
set(EU07_NACL_SCRIPT "${CMAKE_SOURCE_DIR}/ref/tweetnacl/nacl-fast.min.js")
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS "${EU07_NACL_SCRIPT}")
file(READ "${EU07_NACL_SCRIPT}" nacl_text)
string(LENGTH "${nacl_text}" nacl_length)
set(nacl_pieces "")
set(nacl_at 0)
while(nacl_at LESS nacl_length)
	string(SUBSTRING "${nacl_text}" ${nacl_at} 8000 nacl_piece)
	string(APPEND nacl_pieces "    std::string_view{R\"naclj(${nacl_piece})naclj\"},\n")
	math(EXPR nacl_at "${nacl_at} + 8000")
endwhile()
file(CONFIGURE OUTPUT "${CMAKE_BINARY_DIR}/generated/naclscript.h" CONTENT "// made from ref/tweetnacl/nacl-fast.min.js
#pragma once

#include <array>
#include <string_view>

inline constexpr std::array naclScript{
@nacl_pieces@};
" @ONLY)
target_include_directories(${PROJECT_NAME} PRIVATE "${CMAKE_BINARY_DIR}/generated")
target_link_libraries(${PROJECT_NAME} eu07_core)
if (WIN32)
	# the context of opengl the thread of the loading screen draws with (rendering/opengl46/opengl46loading.cpp)
	target_link_libraries(${PROJECT_NAME} opengl32)
endif()
if (WITH_VULKAN)
	# the vulkan headers are seen by the files of rendering/vulkan14 only, they include them
	target_include_directories(${PROJECT_NAME} PRIVATE "${VULKAN_HEADERS_DIR}" "${VOLK_DIR}")
	# a system include: clang reports every pointer of vk_mem_alloc.h without a nullability specifier (-Wnullability-completeness,
	# some 800 lines for vulkan14vma.cpp alone), which is the library's to settle
	target_include_directories(${PROJECT_NAME} SYSTEM PRIVATE "${VMA_DIR}")
	target_link_libraries(${PROJECT_NAME} ${CMAKE_DL_LIBS} glslang glslang-default-resource-limits)
	if (APPLE)
		target_link_libraries(${PROJECT_NAME} "-framework Metal" "-framework MetalFX")
	endif()
	if (WITH_DLSS)
		target_include_directories(${PROJECT_NAME} PRIVATE "${DLSS_SDK_ROOT}/include")
		target_link_libraries(${PROJECT_NAME} "${DLSS_NGX_LIBRARY}" ${CMAKE_DL_LIBS})
		# the dlss library next to the program, the development one (gfx.dlss.developer) in ngx_dev/
		if (DLSS_RUNTIME_RELEASE)
			add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
				COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DLSS_RUNTIME_RELEASE} "$<TARGET_FILE_DIR:${PROJECT_NAME}>")
		endif()
		if (DLSS_DEVELOPMENT_LIBRARIES AND DLSS_RUNTIME_DEVELOPMENT)
			add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
				COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:${PROJECT_NAME}>/ngx_dev"
				COMMAND ${CMAKE_COMMAND} -E copy_if_different ${DLSS_RUNTIME_DEVELOPMENT} "$<TARGET_FILE_DIR:${PROJECT_NAME}>/ngx_dev")
		endif()
	endif()
	if (WITH_FSR AND WIN32)
		target_include_directories(${PROJECT_NAME} PRIVATE "${FSR_SDK_ROOT}/ffx-api/include")
		# the library of fsr next to the program, with the licence of the sdk (mit) it has to go with
		if (EXISTS "${FSR_RUNTIME}")
			add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
				COMMAND ${CMAKE_COMMAND} -E copy_if_different "${FSR_RUNTIME}" "$<TARGET_FILE_DIR:${PROJECT_NAME}>")
		endif()
		if (EXISTS "${FSR_SDK_ROOT}/LICENSE.txt")
			add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
				COMMAND ${CMAKE_COMMAND} -E copy_if_different "${FSR_SDK_ROOT}/LICENSE.txt" "$<TARGET_FILE_DIR:${PROJECT_NAME}>/amd_fidelityfx_LICENSE.txt")
		endif()
	endif()
endif()

target_compile_definitions(eu07_settings INTERFACE ${DEFINITIONS})

target_include_directories(eu07_settings INTERFACE
	"."
	"Console"
	"gl"
	"${DEPS_DIR}/glad/include"
	"${DEPS_DIR}/zstd"
	"${DEPS_DIR}/meshoptimizer/src"
	"${CMAKE_BINARY_DIR}/geninc"
	"${GLOBAL_INCLUDE_DIR}")

if (${CMAKE_CXX_COMPILER_ID} STREQUAL MSVC)
	# override cmake defaults
	set(CMAKE_CXX_FLAGS_RELWITHDEBINFO " /MD ${EU07_MSVC_DEBUG_INFO} /O2 /DNDEBUG")
	set(CMAKE_EXE_LINKER_FLAGS_RELWITHDEBINFO " /DEBUG /INCREMENTAL:NO /OPT:REF /OPT:ICF")

	# the debug record of the executable names its PDB by the file name alone, not the folder it was built in (a user's
	# folder, on a player's own build), which a crash dump would carry along: symbols are found by name and debug id
	# (the name is given by CMake: the linker's %_PDB% didn't come through the generator whole)
	target_link_options(${PROJECT_NAME} PRIVATE "/MAP" "/PDBALTPATH:$<TARGET_PDB_FILE_NAME:${PROJECT_NAME}>")

	# /wd4996: disable "deprecation" warnings
	# /wd4244: disable warnings for conversion with possible loss of data
	# /wd5033: disable because it is all over Python headers
	# the sources are UTF-8, and so are the texts the game shows: without it the literals of the files with a BOM came out in the code page of the build machine
	target_compile_options(eu07_settings INTERFACE /utf-8 /wd4996 /wd4244 /wd5033)
	# Increase number of sections in the .obj file to avoid:
	# error C1128: number of sections exceeded object file format limit
	set_source_files_properties("application/editormode.cpp"
	  PROPERTIES COMPILE_OPTIONS /bigobj
	)
	set_target_properties(${PROJECT_NAME} PROPERTIES LINK_FLAGS "/LARGEADDRESSAWARE")
endif()

set_target_properties( ${PROJECT_NAME}
    PROPERTIES
    ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
    LIBRARY_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib"
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
    PDB_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/pdb"
	OUTPUT_NAME "${PROJECT_NAME}${PREFIX}${SUFFIX}"
	DEBUG_POSTFIX "_d"
)

check_cxx_symbol_exists(__GNUC__ "" COMPILER_HAVE_GNUC)
if (COMPILER_HAVE_GNUC)
	target_compile_options(eu07_settings INTERFACE -fvisibility=hidden)
endif()

# only the targets of the project link eu07_settings: the libraries of ref/ keep building with their own settings. the sources of
# others compiled into our targets take it too, so their warnings are made no errors again, one by one. not WARNINGS_AS_ERRORS:
# discord-rpc has an option of that name, which would go on with ours
set(EU07_THIRD_PARTY_SOURCES
	"${DEPS_DIR}/glad/src/glad.c" "${DEPS_DIR}/zstd/zstd.c" "${DEPS_DIR}/volk/volk.c"
	"${DEPS_DIR}/meshoptimizer/src/vertexcodec.cpp" "${DEPS_DIR}/meshoptimizer/src/indexcodec.cpp"
	"${DEPS_DIR}/meshoptimizer/src/indexgenerator.cpp" "${DEPS_DIR}/meshoptimizer/src/vcacheoptimizer.cpp"
	"${DEPS_DIR}/meshoptimizer/src/vfetchoptimizer.cpp" "${DEPS_DIR}/meshoptimizer/src/simplifier.cpp"
	"${CMAKE_SOURCE_DIR}/stb/stb_image.c"
	"${CMAKE_SOURCE_DIR}/ref/qrcodegen/qrcodegen.cpp"
	"${CMAKE_SOURCE_DIR}/ref/tweetnacl/tweetnacl.c"
	"${CMAKE_SOURCE_DIR}/imgui/imgui.cpp" "${CMAKE_SOURCE_DIR}/imgui/imgui_demo.cpp" "${CMAKE_SOURCE_DIR}/imgui/imgui_draw.cpp"
	"${CMAKE_SOURCE_DIR}/imgui/imgui_widgets.cpp" "${CMAKE_SOURCE_DIR}/imgui/imgui_tables.cpp"
	"${CMAKE_SOURCE_DIR}/imgui/imgui_impl_glfw.cpp" "${CMAKE_SOURCE_DIR}/imgui/imgui_impl_opengl3.cpp" "${CMAKE_SOURCE_DIR}/imgui/ImGuizmo.cpp")
if (EU07_WARNINGS_AS_ERRORS)
	target_compile_options(eu07_settings INTERFACE $<IF:$<CXX_COMPILER_ID:MSVC>,/WX,-Werror>)
	set_source_files_properties(${EU07_THIRD_PARTY_SOURCES} PROPERTIES COMPILE_OPTIONS "$<IF:$<CXX_COMPILER_ID:MSVC>,/WX-,-Wno-error>")
endif()

if(NOT ${CMAKE_VERSION} VERSION_LESS "3.16.0")
	option(USE_PCH "Use precompiled header" ON)

	if (USE_PCH)
		target_precompile_headers(${PROJECT_NAME} PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_CURRENT_SOURCE_DIR}/stdafx.h>")
		target_precompile_headers(eu07_core PRIVATE "$<$<COMPILE_LANGUAGE:CXX>:${CMAKE_CURRENT_SOURCE_DIR}/stdafx.h>")
		set_source_files_properties("/glad/src/glad.c" "ref/zstd/zstd.c" "stb/stb_image.c"
			"imgui/imgui.cpp" "imgui/imgui_demo.cpp" "imgui/imgui_draw.cpp" "imgui/imgui_widgets.cpp" "imgui/imgui_tables.cpp" "imgui/imgui_impl_glfw.cpp" "imgui/ImGuizmo.cpp"
			"ref/qrcodegen/qrcodegen.cpp" "ref/tweetnacl/tweetnacl.c"
			"ref/meshoptimizer/src/vertexcodec.cpp" "ref/meshoptimizer/src/indexcodec.cpp"
			"ref/meshoptimizer/src/indexgenerator.cpp" "ref/meshoptimizer/src/vcacheoptimizer.cpp" "ref/meshoptimizer/src/vfetchoptimizer.cpp" "ref/meshoptimizer/src/simplifier.cpp"
			PROPERTIES SKIP_PRECOMPILE_HEADERS TRUE)
	endif()
endif()

if (USE_LTO)
	set_property(TARGET ${PROJECT_NAME} eu07_core PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
endif()

if (WITH_OPENXR)
	# the loader is linked in, so the program starts without any openxr runtime
	set(DYNAMIC_LOADER OFF CACHE BOOL "" FORCE)
	set(BUILD_WITH_SYSTEM_JSONCPP OFF CACHE BOOL "" FORCE)
	add_subdirectory("ref/OpenXR-SDK" "${CMAKE_CURRENT_BINARY_DIR}/openxr" EXCLUDE_FROM_ALL)
	target_link_libraries(eu07_settings INTERFACE OpenXR::openxr_loader)
	if (WIN32)
		# the context of opengl the headset takes images from (wglGetCurrentContext)
		target_link_libraries(eu07_settings INTERFACE opengl32)
	endif()
	add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
		COMMAND ${CMAKE_COMMAND} -E make_directory "$<TARGET_FILE_DIR:${PROJECT_NAME}>/licenses"
		COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/ref/OpenXR-SDK/LICENSE" "$<TARGET_FILE_DIR:${PROJECT_NAME}>/licenses/OpenXR-SDK-LICENSE.txt"
		COMMAND ${CMAKE_COMMAND} -E copy_if_different "${CMAKE_CURRENT_SOURCE_DIR}/ref/OpenXR-SDK/src/external/jsoncpp/LICENSE" "$<TARGET_FILE_DIR:${PROJECT_NAME}>/licenses/jsoncpp-LICENSE.txt"
		VERBATIM)
endif()

if (WITH_CRASHPAD)
	if (WIN32)
		target_link_libraries(${PROJECT_NAME} "${DEPS_DIR}/crashpad/lib_md/base.lib")
		target_link_libraries(${PROJECT_NAME} "${DEPS_DIR}/crashpad/lib_md/client.lib")
		target_link_libraries(${PROJECT_NAME} "${DEPS_DIR}/crashpad/lib_md/util.lib")
	else()
		target_link_libraries(${PROJECT_NAME} "${DEPS_DIR}/crashpad/crashpad/out/Default/obj/client/libclient.a")
		target_link_libraries(${PROJECT_NAME} "${DEPS_DIR}/crashpad/crashpad/out/Default/obj/util/libutil.a")
		target_link_libraries(${PROJECT_NAME} "${DEPS_DIR}/crashpad/crashpad/out/Default/obj/third_party/mini_chromium/mini_chromium/base/libbase.a")
	endif()
endif()

target_link_libraries(eu07_settings INTERFACE glfw)

if(WITH_PYTHON)
	find_package(Python3 3.14 REQUIRED COMPONENTS Development)
	target_include_directories(eu07_settings INTERFACE ${Python3_INCLUDE_DIRS})
	target_link_libraries(eu07_settings INTERFACE ${Python3_LIBRARIES})

	if(WIN32)
		# Python3_ROOT_DIR is only an input hint and is not populated by
		# find_package(... COMPONENTS Development). Derive the install root from
		# the include dir (parent of <root>/include) when it was not provided.
		if(NOT Python3_ROOT_DIR)
			get_filename_component(Python3_ROOT_DIR "${Python3_INCLUDE_DIRS}" DIRECTORY)
		endif()
		set(EU07_PY_DLL "${Python3_ROOT_DIR}/python314.dll")
		set(EU07_PY_ZLIB "${Python3_ROOT_DIR}/DLLs/zlib1.dll")
		set(EU07_PY_LIBDIR "${Python3_ROOT_DIR}/Lib")
		set(EU07_PY_DLLSDIR "${Python3_ROOT_DIR}/DLLs")
	endif()
endif()

if (NOT WIN32)
	find_package(PNG 1.6 REQUIRED)
	target_link_libraries(eu07_settings INTERFACE PNG::PNG)
else()
	include_directories(${PNG_INCLUDE_DIRS})
	target_link_libraries(eu07_settings INTERFACE ${PNG_LIBRARIES})
endif()

find_package(Threads REQUIRED)
target_link_libraries(eu07_settings INTERFACE Threads::Threads)

find_package(GLM REQUIRED)
target_include_directories(eu07_settings INTERFACE ${GLM_INCLUDE_DIR})

# JSON lib: the ref/json submodule by default, or an installed package (e.g. nlohmann-json3-dev, vcpkg nlohmann-json).
# Both give the nlohmann_json::nlohmann_json target; 3.9 is the first release with ordered_json, used by the unit tests.
if (USE_SYSTEM_JSON)
	find_package(nlohmann_json 3.9 REQUIRED)
else()
	add_subdirectory(ref/json)
endif()
target_link_libraries(eu07_settings INTERFACE nlohmann_json::nlohmann_json)



if (WITH_DISCORD_RPC)
	add_subdirectory(ref/discord-rpc)
	set_target_properties(discord-rpc PROPERTIES FOLDER "libraries")
	# discord-rpc builds itself with /Wall (MSVC) or -Wall -Wextra -Wpedantic, which the rapidjson it includes doesn't stand:
	# some 80 lines of the build log on Windows and the rest. It is built with the compiler's default level instead, as the project sets none
	get_target_property(EU07_DISCORD_OPTIONS discord-rpc COMPILE_OPTIONS)
	if (EU07_DISCORD_OPTIONS)
		list(REMOVE_ITEM EU07_DISCORD_OPTIONS /Wall -Wall -Wextra -Wpedantic)
		set_target_properties(discord-rpc PROPERTIES COMPILE_OPTIONS "${EU07_DISCORD_OPTIONS}")
	endif()
	# discord-rpc adds /include to the folder of rapidjson it finds, right for its submodule thirdparty/rapidjson, but one of the
	# system is found first, and is <prefix>/include/rapidjson. Homebrew's prefix isn't where the compiler looks by itself
	if (APPLE)
		find_path(EU07_RAPIDJSON_INCLUDE_DIR rapidjson/document.h HINTS "${CMAKE_CURRENT_SOURCE_DIR}/ref/discord-rpc/thirdparty/rapidjson/include")
		if (EU07_RAPIDJSON_INCLUDE_DIR)
			target_include_directories(discord-rpc PRIVATE "${EU07_RAPIDJSON_INCLUDE_DIR}")
		endif()
	endif()
	target_link_libraries(eu07_settings INTERFACE discord-rpc)

	# Add the include directory so the compiler can find discord_rpc.h
	target_include_directories(eu07_settings INTERFACE
		"${CMAKE_CURRENT_SOURCE_DIR}/ref/discord-rpc/include"
	)

	target_compile_definitions(eu07_settings INTERFACE WITH_DISCORD_RPC=1)
else()
	target_compile_definitions(eu07_settings INTERFACE WITH_DISCORD_RPC=0)
endif()

if(WITH_EDITOR_SELFTESTS)
	target_compile_definitions(eu07_settings INTERFACE WITH_EDITOR_SELFTESTS=1)
else()
	target_compile_definitions(eu07_settings INTERFACE WITH_EDITOR_SELFTESTS=0)
endif()

find_package(OpenAL REQUIRED)
if (TARGET OpenAL::OpenAL)
	target_link_libraries(eu07_settings INTERFACE OpenAL::OpenAL)
else()
	target_include_directories(eu07_settings INTERFACE ${OPENAL_INCLUDE_DIR})
	target_link_libraries(eu07_settings INTERFACE ${OPENAL_LIBRARY})
endif()

find_package(SndFile REQUIRED)
target_link_libraries(eu07_settings INTERFACE SndFile::sndfile)

if (WITH_LUA)
	find_package(LuaJIT REQUIRED)
	target_include_directories(eu07_settings INTERFACE ${LUAJIT_INCLUDE_DIR})
	target_link_libraries(eu07_settings INTERFACE ${LUAJIT_LIBRARIES})
endif()

if (WITH_UART)
	find_package(libserialport REQUIRED)
	target_include_directories(eu07_settings INTERFACE ${libserialport_INCLUDE_DIR})
	target_link_libraries(eu07_settings INTERFACE ${libserialport_LIBRARY})
endif()

find_package(ASIO REQUIRED)
target_link_libraries(eu07_settings INTERFACE asio::asio)

if (WIN32)
	target_link_libraries(eu07_settings INTERFACE ws2_32 iphlpapi)
endif()

# http client of the editor, for the orthophoto, the terrain model and the topo map of geoportal.gov.pl: WinHTTP on Windows,
# libcurl elsewhere when available. libcurl isn't linked: only its headers are used, and editor/editorHttp.cpp loads the
# system's libcurl at run time (dlopen), so the game starts on a system without it and only the editor's downloads are off
# there. the package doesn't bundle it either (CMake_modules/bundle_runtime_libs.cmake)
if (WIN32)
	target_link_libraries(eu07_settings INTERFACE winhttp)
else()
	find_package(CURL QUIET)
	if (CURL_FOUND)
		target_include_directories(eu07_settings INTERFACE $<TARGET_PROPERTY:CURL::libcurl,INTERFACE_INCLUDE_DIRECTORIES>)
		target_link_libraries(eu07_settings INTERFACE ${CMAKE_DL_LIBS})
		target_compile_definitions(eu07_settings INTERFACE EU07_WITH_CURL)
	else()
		message(STATUS "libcurl not found: the editor's orthophoto and terrain model will only show what's cached, its topo map nothing")
	endif()
endif()

if (WITH_ZMQ)
	find_package(cppzmq REQUIRED)
	target_include_directories(eu07_settings INTERFACE ${cppzmq_INCLUDE_DIR})
	target_link_libraries(eu07_settings INTERFACE ${cppzmq_LIBRARY})
endif()

# the data the code ships itself (the catalogue of the power lines) next to the program, where the game reads it
add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
	COMMAND ${CMAKE_COMMAND} -E copy_directory "${CMAKE_CURRENT_SOURCE_DIR}/data" "$<TARGET_FILE_DIR:${PROJECT_NAME}>/data"
	VERBATIM)

if (WIN32)
	add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E copy -t $<TARGET_FILE_DIR:${PROJECT_NAME}> $<TARGET_RUNTIME_DLLS:${PROJECT_NAME}>
			COMMAND_EXPAND_LISTS
	)
endif ()

# Linux: the game loads its shared libraries from its own folder first ($ORIGIN), and the build copies them there,
# so the folder runs on a system that doesn't have them, or has other versions. the RPATH is a DT_RPATH rather
# than a DT_RUNPATH, because only that one is also used for the libraries the copied ones load (libsndfile's codecs)
if (UNIX AND NOT APPLE)
	option(BUNDLE_RUNTIME_LIBS "Linux: copy the shared libraries the game needs next to it and load them from there" ON)
endif()
if (UNIX AND NOT APPLE AND BUNDLE_RUNTIME_LIBS)
	set_target_properties(${PROJECT_NAME} PROPERTIES
		BUILD_WITH_INSTALL_RPATH TRUE
		INSTALL_RPATH "$ORIGIN")
	target_link_options(${PROJECT_NAME} PRIVATE "LINKER:--disable-new-dtags")

	# the RPATH no longer leads to libraries outside the system folders (Python from setup-python, an OpenAL Soft
	# in /usr/local), so their folders are given to the script as well
	set(EU07_BUNDLE_SEARCH_DIRS "")
	foreach(library IN LISTS Python3_LIBRARIES OPENAL_LIBRARY LUAJIT_LIBRARIES libserialport_LIBRARY)
		if (IS_ABSOLUTE "${library}")
			get_filename_component(library_dir "${library}" DIRECTORY)
			list(APPEND EU07_BUNDLE_SEARCH_DIRS "${library_dir}")
		endif()
	endforeach()
	list(APPEND EU07_BUNDLE_SEARCH_DIRS ${Python3_LIBRARY_DIRS})
	list(REMOVE_DUPLICATES EU07_BUNDLE_SEARCH_DIRS)
	string(REPLACE ";" "|" EU07_BUNDLE_SEARCH_DIRS "${EU07_BUNDLE_SEARCH_DIRS}")

	add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
		COMMAND ${CMAKE_COMMAND}
			-DGAME=$<TARGET_FILE:${PROJECT_NAME}>
			-DSEARCH_DIRS=${EU07_BUNDLE_SEARCH_DIRS}
			-DCMAKE_OBJDUMP=${CMAKE_OBJDUMP}
			-P "${CMAKE_CURRENT_SOURCE_DIR}/CMake_modules/bundle_runtime_libs.cmake"
		COMMENT "Copying the shared libraries next to the game"
		VERBATIM)
endif()

# macOS: cmake --build <build> --target macos_package makes <build>/package-macos, MaSzyna.app with the libraries it needs
# and what goes with it into the game folder (CMake_modules/package_macos.cmake)
if (APPLE)
	find_library(EU07_MOLTENVK_LIBRARY MoltenVK)
	find_library(EU07_VULKAN_LOADER_LIBRARY NAMES vulkan.1 vulkan)
	if (NOT EU07_MOLTENVK_LIBRARY OR NOT EU07_VULKAN_LOADER_LIBRARY)
		message(WARNING "macos_package: MoltenVK or the Vulkan loader not found (brew install molten-vk vulkan-loader)")
	endif()
	set(EU07_PACKAGE_PYTHON "")
	if (WITH_PYTHON)
		if (NOT Python3_EXECUTABLE)
			message(WARNING "macos_package: no Python3_EXECUTABLE, so the package would have no macpython64")
		endif()
		set(EU07_PACKAGE_PYTHON "${Python3_EXECUTABLE}")
	endif()
	add_custom_target(macos_package
		COMMAND ${CMAKE_COMMAND}
			-DGAME=$<TARGET_FILE:${PROJECT_NAME}>
			-DPACKAGE=${CMAKE_BINARY_DIR}/package-macos
			-DSOURCE_DIR=${CMAKE_CURRENT_SOURCE_DIR}
			-DMOLTENVK=${EU07_MOLTENVK_LIBRARY}
			-DVULKAN_LOADER=${EU07_VULKAN_LOADER_LIBRARY}
			-DPYTHON_EXECUTABLE=${EU07_PACKAGE_PYTHON}
			-P "${CMAKE_CURRENT_SOURCE_DIR}/CMake_modules/package_macos.cmake"
		DEPENDS ${PROJECT_NAME}
		COMMENT "Making the macOS package"
		VERBATIM)
endif()

if(WIN32 AND WITH_PYTHON)
	# the Python runtime next to the game, copied when it isn't there yet or the Python install changed, rather
	# than after every link of the game: the library alone is thousands of files. the folder is the game's
	# RUNTIME_OUTPUT_DIRECTORY, spelled out: $<TARGET_FILE_DIR:eu07> here would make this target depend on the game
	get_property(EU07_MULTI_CONFIG GLOBAL PROPERTY GENERATOR_IS_MULTI_CONFIG)
	if (EU07_MULTI_CONFIG)
		set(EU07_PY_TARGET_DIR "${CMAKE_BINARY_DIR}/bin/$<CONFIG>")
	else()
		set(EU07_PY_TARGET_DIR "${CMAKE_BINARY_DIR}/bin")
	endif()
	set(EU07_PY_STAMP "${EU07_PY_TARGET_DIR}/python64/python_runtime.stamp")
	add_custom_command(
		OUTPUT "${EU07_PY_STAMP}"
		COMMAND ${CMAKE_COMMAND} -E copy_if_different "${EU07_PY_DLL}" "${EU07_PY_TARGET_DIR}"
		COMMAND ${CMAKE_COMMAND} -E copy_if_different "${EU07_PY_ZLIB}" "${EU07_PY_TARGET_DIR}"
		COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different "${EU07_PY_LIBDIR}" "${EU07_PY_TARGET_DIR}/python64/Lib"
		COMMAND ${CMAKE_COMMAND} -E copy_directory_if_different "${EU07_PY_DLLSDIR}" "${EU07_PY_TARGET_DIR}/python64/DLLs"
		COMMAND ${CMAKE_COMMAND} -E touch "${EU07_PY_STAMP}"
		DEPENDS "${EU07_PY_DLL}" "${EU07_PY_ZLIB}"
		COMMENT "Copying the Python runtime next to the game"
		VERBATIM)
	add_custom_target(eu07_python_runtime DEPENDS "${EU07_PY_STAMP}")
	set_target_properties(eu07_python_runtime PROPERTIES FOLDER "libraries")
	add_dependencies(${PROJECT_NAME} eu07_python_runtime)
endif()

# the Visual C++ runtime the simulator is built with, next to it: older runtimes installed in the system crash the programs of newer
# compilers (std::mutex of Visual Studio 2022 17.10 and newer with a runtime older than 14.40), missing ones keep them from starting
if (MSVC AND BUNDLE_VC_RUNTIME)
	set(CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS_SKIP TRUE)
	set(CMAKE_INSTALL_UCRT_LIBRARIES FALSE)
	include(InstallRequiredSystemLibraries)
	if (CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS)
		add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
			COMMAND ${CMAKE_COMMAND} -E copy_if_different ${CMAKE_INSTALL_SYSTEM_RUNTIME_LIBS} "$<TARGET_FILE_DIR:${PROJECT_NAME}>")
	else()
		message(WARNING "BUNDLE_VC_RUNTIME: the Visual C++ runtime libraries were not found, they are not copied")
	endif()
endif()

if (WITH_WASM)
	add_subdirectory("CMake_modules/wamr" "${CMAKE_CURRENT_BINARY_DIR}/wamr")
	target_link_libraries(${PROJECT_NAME} eu07_wamr)
endif ()

# yaml-cpp, for the descriptions of scenery templates edited in the scenery editor and for the heightmap terrain. a clone made before
# the submodule was added has it empty, or under an older url
if (NOT EXISTS "${CMAKE_CURRENT_SOURCE_DIR}/ref/yaml-cpp/CMakeLists.txt")
	message(FATAL_ERROR "the submodule ref/yaml-cpp is empty: git submodule sync && git submodule update --init --recursive")
endif()
add_subdirectory("ref/yaml-cpp" "${CMAKE_CURRENT_BINARY_DIR}/yaml-cpp" EXCLUDE_FROM_ALL)
# the dragonbox of yaml-cpp narrows size_t to int on purpose (MSVC C4267, 12 lines of the build log)
if (MSVC AND TARGET yaml-cpp)
	target_compile_options(yaml-cpp PRIVATE /wd4267)
endif()
target_link_libraries(eu07_settings INTERFACE yaml-cpp)


# Enable compiling with debug symbols
if(GENERATE_PDB)
    if (MSVC)
        # Ensure Debug and Release configurations use appropriate runtime libraries
        set(CMAKE_CXX_FLAGS_DEBUG "${CMAKE_CXX_FLAGS_DEBUG} ${EU07_MSVC_DEBUG_INFO} /MDd")
        set(CMAKE_CXX_FLAGS_RELEASE "${CMAKE_CXX_FLAGS_RELEASE} ${EU07_MSVC_DEBUG_INFO} /MD")

        # Add compile options for debugging
        add_compile_options(${EU07_MSVC_DEBUG_INFO})   # Always enable debug symbols
        add_link_options(/DEBUG /MAP)

        # Ensure that the PCH is built with the correct runtime library for each configuration
        # added to the options the targets have, not put in their place: setting COMPILE_OPTIONS dropped /utf-8 and the rest
        foreach(target ${PROJECT_NAME} eu07_core)
            target_compile_options(${target} PRIVATE "$<$<CONFIG:Debug>:/MDd>$<$<CONFIG:Release>:/MD>")
        endforeach()
    else()
        # GCC/Clang (ensure -g is set for all configurations)
        add_compile_options(-g)
    endif()
endif()

if(ENABLE_MCC AND MSVC)
    message(STATUS "Enabling multi-processor compilation for MSVC.")
	add_compile_options(/MP)
	# the game and its core library are made above, where add_compile_options() doesn't reach any more.
	# C and C++ alone: rc.exe refuses /MP
	foreach(target ${PROJECT_NAME} eu07_core)
		target_compile_options(${target} PRIVATE "$<$<COMPILE_LANGUAGE:C,CXX>:/MP>")
	endforeach()
endif()

set(EU07_AVX2_TARGET OFF)
if(ENABLE_AVX2)
	# AVX2 belongs to the x86-64 processors: the builds for ARM (Apple silicon, Linux aarch64, Windows on ARM) and the universal macOS ones go without it
	if (MSVC)
		if ("${CMAKE_CXX_COMPILER_ARCHITECTURE_ID}" STREQUAL "x64")
			set(EU07_AVX2_TARGET ON)
		endif()
	elseif (APPLE AND CMAKE_OSX_ARCHITECTURES)
		if ("${CMAKE_OSX_ARCHITECTURES}" STREQUAL "x86_64")
			set(EU07_AVX2_TARGET ON)
		endif()
	elseif ("${CMAKE_SYSTEM_PROCESSOR}" MATCHES "^(x86_64|AMD64|amd64|x64)$")
		set(EU07_AVX2_TARGET ON)
	endif()
	if (NOT EU07_AVX2_TARGET)
		message(STATUS "AVX2 instruction set not available for the target processor, disabled.")
	endif()
endif()

if(EU07_AVX2_TARGET)
    message(STATUS "Enabling AVX2 instruction set.")
    if (MSVC)
        target_compile_options(eu07_settings INTERFACE /arch:AVX2)
    else()
        target_compile_options(eu07_settings INTERFACE -mavx2)
    endif()

	# the check of the processor before any code built with AVX2 runs, built without it (it does not use eu07_settings)
	add_library(eu07_preflight OBJECT "utilities/cpu_preflight.cpp")
	target_include_directories(eu07_preflight PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
	set_target_properties(eu07_preflight PROPERTIES FOLDER "libraries" INTERPROCEDURAL_OPTIMIZATION OFF)
	if (MSVC)
		# it runs before the C runtime starts, the buffer security checks need the runtime
		target_compile_options(eu07_preflight PRIVATE /GS-)
	endif()
	target_link_libraries(${PROJECT_NAME} eu07_preflight)
	target_compile_definitions(${PROJECT_NAME} PRIVATE EU07_CPU_PREFLIGHT)
endif()

# eu07_starter, the starter of the simulator: checks the processor and the libraries before the start, explains the failures
# of the start the system reports with a bare error code, and writes the crash dumps of the simulator from outside of it
if (MSVC)
	eu07_tool_resource("${CMAKE_BINARY_DIR}/eu07_starter.rc" 0x1L "MaSzyna - starter of the simulator" "IDI_ICON1 ICON \"${CMAKE_CURRENT_SOURCE_DIR}/eu07.ico\"")
	add_executable(eu07_starter WIN32 "starter/eu07_starter.cpp" "utilities/crashdump_writer.cpp" "${CMAKE_BINARY_DIR}/eu07_starter.rc")
	target_include_directories(eu07_starter PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
	target_compile_definitions(eu07_starter PRIVATE UNICODE _UNICODE "EU07_SIMULATOR_EXE=\"$<TARGET_FILE_NAME:${PROJECT_NAME}>\"")
	if (EU07_AVX2_TARGET)
		target_compile_definitions(eu07_starter PRIVATE EU07_REQUIRES_AVX2)
	endif()
	# the static C runtime: the starter runs where the Visual C++ runtime is missing, to say so
	set_target_properties(eu07_starter PROPERTIES
		MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>"
		RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
		PDB_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/pdb"
		FOLDER "tools")
	target_compile_options(eu07_starter PRIVATE $<IF:$<CONFIG:Debug>,/MTd,/MT>)
	target_link_libraries(eu07_starter PRIVATE dbghelp version shell32 user32)
	add_dependencies(${PROJECT_NAME} eu07_starter)
endif()

# eu07_wer.dll, the runtime exception helper module of Windows Error Reporting: writes the crash report of a fail fast, which
# ends the simulator past its own handler (utilities/crashdump_wer.h). beside the executable, where the simulator looks for it
if (MSVC AND WITHDUMPGEN)
	eu07_tool_resource("${CMAKE_BINARY_DIR}/eu07_wer.rc" 0x2L "MaSzyna - crash report helper" "")
	add_library(eu07_wer SHARED "utilities/crashdump_wer.cpp" "utilities/crashdump_writer.cpp" "utilities/crashdump_format.cpp" "${CMAKE_BINARY_DIR}/eu07_wer.rc")
	target_include_directories(eu07_wer PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}")
	target_compile_definitions(eu07_wer PRIVATE UNICODE _UNICODE NOMINMAX WIN32_LEAN_AND_MEAN)
	# WER loads it into its own process, where no Visual C++ runtime of the game's folder is looked for
	set_target_properties(eu07_wer PROPERTIES
		MSVC_RUNTIME_LIBRARY "MultiThreaded$<$<CONFIG:Debug>:Debug>"
		RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
		PDB_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/pdb"
		FOLDER "tools")
	target_compile_options(eu07_wer PRIVATE $<IF:$<CONFIG:Debug>,/MTd,/MT>)
	target_link_libraries(eu07_wer PRIVATE dbghelp psapi)
	# its PDB by the file name alone, as the simulator's
	target_link_options(eu07_wer PRIVATE "/PDBALTPATH:$<TARGET_PDB_FILE_NAME:eu07_wer>")
	add_dependencies(${PROJECT_NAME} eu07_wer)
endif()

# the tree generator (world/trees): engine-free, so the unit tests and eu07_treegen use it as it is. a seed gives the same tree on
# every compiler only if a*b+c is never contracted into one instruction, which GCC and Clang do by default where there's FMA.
# its headers are read by the game as well, so it's built with the switches of GLM the game has (utilities/glmconfig.h) and for the
# same instruction set, which GLM takes its own switches from: built otherwise it would bring a second body of each inline function
# of GLM into the game
add_library(eu07_trees STATIC
	"world/trees/treespecies.cpp"
	"world/trees/treespeciesbuiltin.cpp"
	"world/trees/treeskeleton.cpp"
	"world/trees/treemesh.cpp"
	"world/trees/treeexport.cpp"
	"world/trees/treepool.cpp"
	"world/trees/treeclassic.cpp"
	"world/trees/treemodels.cpp"
	"world/trees/treehabitat.cpp"
	"world/trees/treetexture.cpp")
target_include_directories(eu07_trees PUBLIC "${CMAKE_CURRENT_SOURCE_DIR}" ${GLM_INCLUDE_DIR})
if (MSVC)
	target_compile_options(eu07_trees PRIVATE /utf-8 /fp:precise)
else()
	target_compile_options(eu07_trees PRIVATE -ffp-contract=off)
endif()
if(EU07_AVX2_TARGET)
	if (MSVC)
		target_compile_options(eu07_trees PUBLIC /arch:AVX2)
	else()
		target_compile_options(eu07_trees PUBLIC -mavx2)
	endif()
endif()
set_target_properties(eu07_trees PROPERTIES FOLDER "trees")

# a tool of those who tune the species, not a part of the game: built where asked for (the builds of the CI ask)
option(WITH_TREEGEN "Build eu07_treegen, which writes trees of the generator as .t3d models" OFF)
if(WITH_TREEGEN)
	add_executable(eu07_treegen "tools/treegen/treegen.cpp")
	target_link_libraries(eu07_treegen PRIVATE eu07_trees)
	set_target_properties(eu07_treegen PROPERTIES FOLDER "tools")
endif()

# eu07-package: shows and edits the files of the source of the world format, binary since version 5 of the package (tools/package;
# docs/world-format-eu07.md, section 13). built with the game and shipped beside it. its library holds the document, the command
# line and the window drawn with Dear ImGui, with the game's own reader and writer of the packages (eu07_core), and the unit tests
# use it too; the program adds the window of the system (GLFW), drawn with OpenGL 1.1
add_library(eu07_package_tool STATIC
	"tools/package/packagedocument.cpp"
	"tools/package/packagecommands.cpp"
	"tools/package/packageassociation.cpp"
	"tools/package/packagegui.cpp"
	# the look of the scenery editor (its palettes, the sizes of its elements), and the islands and the widgets of the window in it
	"application/uistyle.cpp"
	"tools/package/packagelook.cpp"
	"tools/package/packagetexts.cpp"
	"tools/package/packagenames.cpp"
	"tools/package/packagescript.cpp"
	"tools/package/packagescripthelp.cpp"
	"tools/package/packagescriptshown.cpp"
	"tools/package/packagescriptview.cpp"
	"tools/package/packagestructureview.cpp"
	"tools/package/packageui.cpp"
	# the events of a package, read by the game's own parser of the events, with stand-ins of what they reach when they run
	"tools/package/packageevents.cpp"
	"tools/package/packagedocumentevents.cpp"
	"tools/package/packageeventview.cpp"
	# the records of a package (world/worldsourcerecord.h) in a form made of the schemas of their types, and its prefabs
	"tools/package/packagerecords.cpp"
	"tools/package/packagerecordview.cpp"
	"tools/package/packageprefabs.cpp"
	"tools/package/packageprefabview.cpp"
	"tools/package/eventstubs.cpp"
	# the profiles of the rails, shown with a preview of their outline
	"tools/package/packageprofileview.cpp"
	"world/Event.cpp"
	# the game's own reading of the statements of the records of the source (world/worldsourcerecord.h)
	"world/worldsourcechecks.cpp"
	"${CMAKE_SOURCE_DIR}/imgui/imgui.cpp" "${CMAKE_SOURCE_DIR}/imgui/imgui_draw.cpp" "${CMAKE_SOURCE_DIR}/imgui/imgui_widgets.cpp"
	"${CMAKE_SOURCE_DIR}/imgui/imgui_tables.cpp")
target_link_libraries(eu07_package_tool PUBLIC eu07_core)
if (WIN32)
	target_link_libraries(eu07_package_tool PUBLIC advapi32 shell32)
endif()
set_target_properties(eu07_package_tool PROPERTIES ARCHIVE_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/lib" FOLDER "tools")

# the program builds with the game by default; off, the game builds without it (the library above stays, for the unit tests)
option(EU07_BUILD_PACKAGE_TOOL "Build eu07-package, the viewer and editor of the world source files, with the game" ON)
if (EU07_BUILD_PACKAGE_TOOL)
	find_package(OpenGL REQUIRED)
	# with the settings of the scenery editor, whose palette the window follows
	set(EU07_PACKAGE_SOURCES "tools/package/main.cpp" "tools/package/enginestubs.cpp" "tools/package/packagesettings.cpp" "editor/editorSettings.cpp" "${CMAKE_SOURCE_DIR}/imgui/imgui_impl_glfw.cpp")
	if (MSVC)
		# the icon of the program and of the files .eu07 it opens; GLFW gives its windows the icon of this name
		eu07_tool_resource("${CMAKE_BINARY_DIR}/eu07_package.rc" 0x1L "MaSzyna - viewer and editor of the world files" "GLFW_ICON ICON \"${CMAKE_CURRENT_SOURCE_DIR}/eu07.ico\"")
		list(APPEND EU07_PACKAGE_SOURCES "${CMAKE_BINARY_DIR}/eu07_package.rc")
	endif()
	# a program of the window (no console opens with it from the explorer), whose commands write to the console it was started from
	add_executable(eu07_package WIN32 ${EU07_PACKAGE_SOURCES})
	target_link_libraries(eu07_package PRIVATE eu07_package_tool OpenGL::GL)
	set_target_properties(eu07_package PROPERTIES
		OUTPUT_NAME "eu07-package"
		RUNTIME_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/bin"
		PDB_OUTPUT_DIRECTORY "${CMAKE_BINARY_DIR}/pdb"
		FOLDER "tools")
	if (MSVC)
		target_link_options(eu07_package PRIVATE "/ENTRY:mainCRTStartup" "/PDBALTPATH:$<TARGET_PDB_FILE_NAME:eu07_package>")
	endif()
	if (USE_LTO)
		set_property(TARGET eu07_package_tool eu07_package PROPERTY INTERPROCEDURAL_OPTIMIZATION_RELEASE TRUE)
	endif()
	if (UNIX AND NOT APPLE AND BUNDLE_RUNTIME_LIBS)
		# the libraries the build copies beside the game, as the game finds them
		set_target_properties(eu07_package PROPERTIES BUILD_WITH_INSTALL_RPATH TRUE INSTALL_RPATH "$ORIGIN")
		target_link_options(eu07_package PRIVATE "LINKER:--disable-new-dtags")
	endif()
	add_dependencies(${PROJECT_NAME} eu07_package)
endif()

if(WITH_TESTS)
	enable_testing()
	add_subdirectory(tests/unit)
	add_subdirectory(tests/world)
	# the tests of the input devices, the models of the scenery and the cab, a program of their own
	add_subdirectory(tests/engine)
endif()

if(WITH_TESTS AND EU07_TESTS_IN_BUILD)
	# the unit tests run at the end of building the game, once it's linked: a failing one fails the build
	# (and removes the game binary, so the next build links it again and reruns them)
	add_dependencies(${PROJECT_NAME} eu07_unit_tests eu07_track_tests eu07_world_tests)
	add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_unit_tests>
			-DGAME=$<TARGET_FILE:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_track_tests>
			-DGAME=$<TARGET_FILE:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_world_tests>
			-DGAME=$<TARGET_FILE:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMENT "Running the unit tests"
		VERBATIM)
	# a change of the tests alone links the game again, so they run (Ninja and Makefile generators;
	# Visual Studio builds rerun them with the next change of the game)
	set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS
		$<TARGET_FILE:eu07_unit_tests> $<TARGET_FILE:eu07_track_tests> ${UNIT_TEST_DATA} $<TARGET_FILE:eu07_world_tests> ${WORLD_TEST_DATA} "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake")

	# the engine tests run at the end of building the game too
	add_dependencies(${PROJECT_NAME} eu07_engine_tests)
	add_custom_command(TARGET ${PROJECT_NAME} POST_BUILD
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_engine_tests>
			-DGAME=$<TARGET_FILE:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMENT "Running the engine tests"
		VERBATIM)
	set_property(TARGET ${PROJECT_NAME} APPEND PROPERTY LINK_DEPENDS $<TARGET_FILE:eu07_engine_tests> ${ENGINE_TEST_DATA})
elseif(WITH_TESTS)
	# the tests are built and run only when asked for, by this target. it takes the folder of the game rather than the game:
	# naming its file would make the game a dependency, and a failing test leaves it where it is
	set_target_properties(eu07_unit_tests eu07_track_tests eu07_world_tests eu07_engine_tests PROPERTIES EXCLUDE_FROM_ALL ON)
	add_custom_target(eu07_check
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_unit_tests>
			-DGAME_FOLDER=$<TARGET_FILE_DIR:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_track_tests>
			-DGAME_FOLDER=$<TARGET_FILE_DIR:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_world_tests>
			-DGAME_FOLDER=$<TARGET_FILE_DIR:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMAND ${CMAKE_COMMAND}
			-DTESTS=$<TARGET_FILE:eu07_engine_tests>
			-DGAME_FOLDER=$<TARGET_FILE_DIR:${PROJECT_NAME}>
			-P "${CMAKE_CURRENT_SOURCE_DIR}/tests/unit/run_tests.cmake"
		COMMENT "Running the tests"
		VERBATIM)
	add_dependencies(eu07_check eu07_unit_tests eu07_track_tests eu07_world_tests eu07_engine_tests)
	set_target_properties(eu07_check PROPERTIES FOLDER "tests")
endif()
