# makes the macOS package, what the build folder is on Linux: MaSzyna.app, with the libraries it needs in Contents/Frameworks,
# and next to it what goes into the game folder with it (macpython64, shaders, lang, data, python/local). MaSzyna.app is put
# into the game folder and works there (EU07.cpp, enterFolderOfBundle()):
# cmake -DGAME=<game binary> -DPACKAGE=<folder> -DSOURCE_DIR=<repository> -DMOLTENVK=<libMoltenVK.dylib>
#       -DVULKAN_LOADER=<libvulkan.1.dylib> [-DPYTHON_EXECUTABLE=<python 3.14>] -P package_macos.cmake
#
# the libraries are those of the build machine (Homebrew), built for its macOS: the package runs on that macOS and newer.
# it is signed ad hoc only, so a downloaded package is stopped by Gatekeeper until its quarantine is taken off
# (xattr -dr com.apple.quarantine MaSzyna.app)

set(app "${PACKAGE}/MaSzyna.app")
set(frameworks "${app}/Contents/Frameworks")
set(game "${app}/Contents/MacOS/eu07")
set(system_libraries "^/usr/lib/" "^/System/")

file(REMOVE_RECURSE "${PACKAGE}")
file(MAKE_DIRECTORY "${app}/Contents/MacOS" "${frameworks}" "${app}/Contents/Resources/vulkan/icd.d")

file(COPY_FILE "${GAME}" "${game}")
file(WRITE "${app}/Contents/Info.plist" [=[<?xml version="1.0" encoding="UTF-8"?>
<!DOCTYPE plist PUBLIC "-//Apple//DTD PLIST 1.0//EN" "http://www.apple.com/DTDs/PropertyList-1.0.dtd">
<plist version="1.0">
<dict>
	<key>CFBundleExecutable</key>
	<string>eu07</string>
	<key>CFBundleIdentifier</key>
	<string>pl.eu07.maszyna</string>
	<key>CFBundleName</key>
	<string>MaSzyna</string>
	<key>CFBundlePackageType</key>
	<string>APPL</string>
	<key>CFBundleIconFile</key>
	<string>eu07</string>
	<key>NSHighResolutionCapable</key>
	<true/>
	<key>LSApplicationCategoryType</key>
	<string>public.app-category.simulation-games</string>
	<key>LSSupportsGameMode</key>
	<true/>
</dict>
</plist>
]=])
execute_process(COMMAND sips -s format icns "${SOURCE_DIR}/eu07.ico" --out "${app}/Contents/Resources/eu07.icns"
	OUTPUT_QUIET COMMAND_ERROR_IS_FATAL ANY)

# the game loads these two itself (rendering/vulkan14/vulkan14instance.cpp, vk14::FindLoader()), so no scan of it finds them; the
# loader finds MoltenVK through the json in Contents/Resources/vulkan/icd.d, where it looks first in an .app
file(REAL_PATH "${VULKAN_LOADER}" source)
file(COPY_FILE "${source}" "${frameworks}/libvulkan.1.dylib")
file(REAL_PATH "${MOLTENVK}" source)
file(COPY_FILE "${source}" "${frameworks}/libMoltenVK.dylib")
file(WRITE "${app}/Contents/Resources/vulkan/icd.d/MoltenVK_icd.json" [=[{
    "file_format_version" : "1.0.0",
    "ICD": {
        "library_path": "../../../Frameworks/libMoltenVK.dylib",
        "api_version" : "1.4.0",
        "is_portability_driver" : true
    }
}
]=])

# the python the game embeds: its standard library (without its tests) and Pillow, which the screens of the cabs need. the
# modules of the library written in C load their libraries from Contents/Frameworks as well
set(modules "")
if(PYTHON_EXECUTABLE)
	execute_process(COMMAND "${PYTHON_EXECUTABLE}" -c "import sysconfig; print(sysconfig.get_path('stdlib'), end='')"
		OUTPUT_VARIABLE stdlib COMMAND_ERROR_IS_FATAL ANY)
	get_filename_component(version_folder "${stdlib}" NAME)
	set(home "${PACKAGE}/macpython64/lib/${version_folder}")
	file(COPY "${stdlib}/" DESTINATION "${home}"
		PATTERN "site-packages" EXCLUDE
		PATTERN "__pycache__" EXCLUDE
		PATTERN "test" EXCLUDE)
	execute_process(COMMAND "${PYTHON_EXECUTABLE}" -m pip install --quiet --no-cache-dir --break-system-packages
		--target "${home}/site-packages" Pillow
		COMMAND_ERROR_IS_FATAL ANY)
	file(GLOB modules "${home}/lib-dynload/*.so")
endif()

file(GET_RUNTIME_DEPENDENCIES
	EXECUTABLES "${game}"
	LIBRARIES "${frameworks}/libvulkan.1.dylib" "${frameworks}/libMoltenVK.dylib"
	MODULES ${modules}
	RESOLVED_DEPENDENCIES_VAR resolved
	UNRESOLVED_DEPENDENCIES_VAR unresolved
	PRE_EXCLUDE_REGEXES ${system_libraries}
	POST_EXCLUDE_REGEXES ${system_libraries})
if(unresolved)
	list(JOIN unresolved ", " unresolved_text)
	message(FATAL_ERROR "macOS package: libraries not found: ${unresolved_text}")
endif()

set(names libvulkan.1.dylib libMoltenVK.dylib)
foreach(library IN LISTS resolved)
	get_filename_component(name "${library}" NAME)
	file(REAL_PATH "${library}" source)
	file(COPY_FILE "${source}" "${frameworks}/${name}")
	list(APPEND names "${name}")
endforeach()
list(REMOVE_DUPLICATES names)

# each library is loaded from Contents/Frameworks by its name, and nothing is looked for in the folders of the build machine
set(binaries "${game}" ${modules})
set(minimum_macos "0")
foreach(name IN LISTS names)
	file(CHMOD "${frameworks}/${name}" PERMISSIONS OWNER_READ OWNER_WRITE GROUP_READ WORLD_READ)
	execute_process(COMMAND install_name_tool -id "@executable_path/../Frameworks/${name}" "${frameworks}/${name}"
		ERROR_QUIET COMMAND_ERROR_IS_FATAL ANY)
	list(APPEND binaries "${frameworks}/${name}")
endforeach()

foreach(binary IN LISTS binaries)
	execute_process(COMMAND otool -L "${binary}" OUTPUT_VARIABLE linked COMMAND_ERROR_IS_FATAL ANY)
	string(REGEX MATCHALL "\t[^\t\n]+ \\(compatibility" dependencies "${linked}")
	set(changes "")
	foreach(dependency IN LISTS dependencies)
		string(REGEX REPLACE "^\t(.+) \\(compatibility$" "\\1" dependency "${dependency}")
		get_filename_component(name "${dependency}" NAME)
		if((name IN_LIST names) AND NOT (dependency MATCHES "^@executable_path/"))
			list(APPEND changes -change "${dependency}" "@executable_path/../Frameworks/${name}")
		endif()
	endforeach()
	execute_process(COMMAND otool -l "${binary}" OUTPUT_VARIABLE commands COMMAND_ERROR_IS_FATAL ANY)
	string(REGEX MATCH "cmd LC_BUILD_VERSION\n[^\n]*\n[^\n]*\n +minos ([0-9.]+)" found "${commands}")
	if(found AND (CMAKE_MATCH_1 VERSION_GREATER minimum_macos))
		set(minimum_macos "${CMAKE_MATCH_1}")
	endif()
	string(REGEX MATCHALL "cmd LC_RPATH\n[^\n]*\n +path /[^ ]+" rpaths "${commands}")
	foreach(rpath IN LISTS rpaths)
		string(REGEX REPLACE ".* path " "" rpath "${rpath}")
		list(APPEND changes -delete_rpath "${rpath}")
	endforeach()
	if(changes)
		execute_process(COMMAND install_name_tool ${changes} "${binary}" ERROR_QUIET COMMAND_ERROR_IS_FATAL ANY)
	endif()
	execute_process(COMMAND otool -L "${binary}" OUTPUT_VARIABLE linked COMMAND_ERROR_IS_FATAL ANY)
	if(linked MATCHES "\t/opt/|\t/usr/local/")
		message(FATAL_ERROR "macOS package: ${binary} still loads a library from outside the package:\n${linked}")
	endif()
endforeach()

# the package runs on the newest macOS any of its binaries is built for; said in the bundle, the system tells an older one so
# rather than the loader failing on a missing symbol
execute_process(COMMAND plutil -insert LSMinimumSystemVersion -string "${minimum_macos}" "${app}/Contents/Info.plist"
	COMMAND_ERROR_IS_FATAL ANY)

# arm64 runs no code whose signature the changes above broke: each binary is signed again, the .app last, as a whole
foreach(binary IN LISTS binaries)
	if(NOT binary STREQUAL game)
		execute_process(COMMAND codesign --force --sign - "${binary}" OUTPUT_QUIET ERROR_QUIET COMMAND_ERROR_IS_FATAL ANY)
	endif()
endforeach()
execute_process(COMMAND codesign --force --sign - "${app}" OUTPUT_QUIET ERROR_QUIET COMMAND_ERROR_IS_FATAL ANY)

file(COPY "${SOURCE_DIR}/shaders/" DESTINATION "${PACKAGE}/shaders")
file(COPY "${SOURCE_DIR}/lang/" DESTINATION "${PACKAGE}/lang")
file(COPY "${SOURCE_DIR}/data/" DESTINATION "${PACKAGE}/data")
# the Python 3 version of the module every cab screen builds on; the game data still has the Python 2 one
file(COPY "${SOURCE_DIR}/staticFiles/python/local/" DESTINATION "${PACKAGE}/python/local")

list(LENGTH names count)
list(JOIN names " " names_text)
message("macOS package: ${PACKAGE}, ${count} libraries in MaSzyna.app: ${names_text}")
