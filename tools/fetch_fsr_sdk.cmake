# fetches the parts of the AMD FidelityFX SDK (github.com/GPUOpen-LibrariesAndSDKs/FidelityFX-SDK) the Vulkan renderer builds with
# (WITH_FSR): the headers of its api and its signed library for Vulkan, which has FSR 3.1 in it. the SDK keeps the binaries of its
# samples and tools in git, so it isn't a submodule: this takes only the files needed, with a sparse checkout of one tag.
#
#   cmake -P tools/fetch_fsr_sdk.cmake [-DFSR_SDK_ROOT=<dir>] [-DFSR_SDK_TAG=<tag>]
#
# FSR_SDK_ROOT: where it goes, ref/FidelityFX by default (ignored by git), which CMakeLists.txt looks at too. run again to change the
# tag. the SDK is under the MIT license (LICENSE.txt in it): its library may go out with the program.

cmake_minimum_required(VERSION 3.16)

if(NOT FSR_SDK_ROOT)
	set(FSR_SDK_ROOT "${CMAKE_CURRENT_LIST_DIR}/../ref/FidelityFX")
endif()
get_filename_component(FSR_SDK_ROOT "${FSR_SDK_ROOT}" ABSOLUTE)
if(NOT FSR_SDK_TAG)
	# the last release of the sdk with fsr 3.1 for vulkan in one library
	set(FSR_SDK_TAG "v1.1.4")
	# the commit the tag is expected at: a tag can be moved, a commit can't. another tag given by hand is taken as it is
	set(FSR_SDK_COMMIT "c6efa6bf7f2027b3ec94f28578bb5965eabb9e55")
endif()

find_package(Git REQUIRED)

set(patterns "/ffx-api/include/" "/LICENSE.txt" "/PrebuiltSignedDLL/amd_fidelityfx_vk.dll")

function(run_git)
	execute_process(COMMAND "${GIT_EXECUTABLE}" ${ARGN} RESULT_VARIABLE result)
	if(NOT result EQUAL 0)
		message(FATAL_ERROR "git ${ARGN} failed (${result})")
	endif()
endfunction()

if(EXISTS "${FSR_SDK_ROOT}/.git")
	message(STATUS "updating the FidelityFX SDK in ${FSR_SDK_ROOT} to ${FSR_SDK_TAG}")
	run_git(-C "${FSR_SDK_ROOT}" fetch --depth 1 --filter=blob:none origin "refs/tags/${FSR_SDK_TAG}:refs/tags/${FSR_SDK_TAG}")
	run_git(-C "${FSR_SDK_ROOT}" sparse-checkout set --no-cone ${patterns})
	run_git(-C "${FSR_SDK_ROOT}" checkout --detach "${FSR_SDK_TAG}")
else()
	message(STATUS "fetching the FidelityFX SDK ${FSR_SDK_TAG} to ${FSR_SDK_ROOT}")
	run_git(clone --filter=blob:none --no-checkout --depth 1 --branch "${FSR_SDK_TAG}" https://github.com/GPUOpen-LibrariesAndSDKs/FidelityFX-SDK.git "${FSR_SDK_ROOT}")
	run_git(-C "${FSR_SDK_ROOT}" sparse-checkout set --no-cone ${patterns})
	run_git(-C "${FSR_SDK_ROOT}" checkout)
endif()
if(FSR_SDK_COMMIT)
	execute_process(COMMAND "${GIT_EXECUTABLE}" -C "${FSR_SDK_ROOT}" rev-parse HEAD OUTPUT_VARIABLE checkedout OUTPUT_STRIP_TRAILING_WHITESPACE RESULT_VARIABLE result)
	if(NOT result EQUAL 0 OR NOT checkedout STREQUAL FSR_SDK_COMMIT)
		message(FATAL_ERROR "the FidelityFX SDK tag ${FSR_SDK_TAG} is at the commit ${checkedout}, not at ${FSR_SDK_COMMIT} as expected: check the release before building with it")
	endif()
endif()
message(STATUS "the FidelityFX SDK is in ${FSR_SDK_ROOT}; configure with -DWITH_FSR=ON")
