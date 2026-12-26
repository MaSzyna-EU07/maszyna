# runs the unit tests at the end of building the game: cmake -DTESTS=<test binary> -DGAME=<game binary> -P run_tests.cmake
# prints a one line summary when they pass, the full report when they don't. a failure fails the build and
# removes the game binary, so the next build links it again and reruns the tests.
# the target eu07_check (EU07_TESTS_IN_BUILD off) gives the folder of the game instead, -DGAME_FOLDER=<folder>: nothing
# is removed then

# the path goes into a ctest file below, where a backslash would be an escape
file(TO_CMAKE_PATH "${TESTS}" TESTS)

# the tests load the libraries the game loads (lua51.dll for the Lua screens): on Windows they're looked for next to
# the game binary as well, where they are for running the game, since nothing puts them next to the tests
if(CMAKE_HOST_WIN32)
	if(GAME)
		get_filename_component(GAME_FOLDER "${GAME}" DIRECTORY)
	endif()
	file(TO_NATIVE_PATH "${GAME_FOLDER}" game_folder)
	set(ENV{PATH} "${game_folder};$ENV{PATH}")
endif()

# the tests run in several processes at once, each taking a range of them in the order of the files (doctest's --first and
# --last): in one process they take some three minutes, almost all of it on one core. ctest starts the processes, keeps
# the output of each apart and, from the second build on, starts the ranges that took longest first.
# EU07_UNIT_TESTS_JOBS in the environment sets how many run at once (1: one process, as before); without it, one a core
if(DEFINED ENV{EU07_UNIT_TESTS_JOBS} AND NOT "$ENV{EU07_UNIT_TESTS_JOBS}" STREQUAL "")
	set(jobs "$ENV{EU07_UNIT_TESTS_JOBS}")
else()
	cmake_host_system_information(RESULT jobs QUERY NUMBER_OF_LOGICAL_CORES)
endif()
if(NOT jobs MATCHES "^[0-9]+$" OR jobs LESS 1)
	set(jobs 1)
endif()

# the number of the tests to share out, as the ranges count them
execute_process(
	COMMAND "${TESTS}" --count --no-version
	RESULT_VARIABLE result
	OUTPUT_VARIABLE report
	ERROR_VARIABLE report)
string(REGEX MATCH "passing the current filters: *([0-9]+)" _ "${report}")
set(cases "${CMAKE_MATCH_1}")
if(NOT result EQUAL 0 OR cases STREQUAL "")
	message("${report}")
	if(GAME)
		file(REMOVE "${GAME}")
	endif()
	message(FATAL_ERROR "Unit tests: didn't run (${result}), see above. -DWITH_TESTS=OFF builds the game without them")
endif()

# three ranges a process: a range of slow tests then holds up the end less, and a process takes ~0.3 s to start
math(EXPR shards "${jobs} * 3")
if(jobs EQUAL 1)
	set(shards 1)
endif()
if(shards GREATER cases)
	set(shards ${cases})
endif()
if(shards LESS 1)
	set(shards 1)
endif()

# the ranges as the tests of a ctest folder of their own, beside the one of tests/unit CMake writes. the tests run in
# the folder they always ran in, the one of the build, where some of them make folders of their own
get_filename_component(tests_folder "${TESTS}" DIRECTORY)
set(shard_folder "${tests_folder}/run_tests")
file(MAKE_DIRECTORY "${shard_folder}")
file(GLOB old_reports "${shard_folder}/range_*.txt")
if(old_reports)
	file(REMOVE ${old_reports})
endif()
set(testfile "# written by run_tests.cmake on each build of the game\n")
math(EXPR last_shard "${shards} - 1")
foreach(shard RANGE ${last_shard})
	math(EXPR first "${shard} * ${cases} / ${shards} + 1")
	math(EXPR last "(${shard} + 1) * ${cases} / ${shards}")
	string(APPEND testfile
		"add_test(range_${shard} \"${TESTS}\" --no-intro --no-version --first=${first} --last=${last} \"--out=${shard_folder}/range_${shard}.txt\")\n"
		"set_tests_properties(range_${shard} PROPERTIES WORKING_DIRECTORY \"${CMAKE_CURRENT_BINARY_DIR}\")\n")
endforeach()
file(WRITE "${shard_folder}/CTestTestfile.cmake" "${testfile}")

# the ctest that came with this cmake
get_filename_component(cmake_folder "${CMAKE_COMMAND}" DIRECTORY)
find_program(ctest NAMES ctest HINTS "${cmake_folder}" NO_DEFAULT_PATH)
if(NOT ctest)
	find_program(ctest NAMES ctest REQUIRED)
endif()
execute_process(
	COMMAND "${ctest}" --parallel ${jobs} --no-tests=error --output-on-failure
	WORKING_DIRECTORY "${shard_folder}"
	RESULT_VARIABLE result
	OUTPUT_VARIABLE runs
	ERROR_VARIABLE runs)

# the summary of each range counts all the tests as its cases, but only its own failures and checks
set(failed 0)
set(checks 0)
set(reports "")
set(unfinished "")
foreach(shard RANGE ${last_shard})
	set(path "${shard_folder}/range_${shard}.txt")
	set(range_report "")
	if(EXISTS "${path}")
		file(READ "${path}" range_report)
	endif()
	string(REGEX MATCH "test cases: *[0-9]+ *\\| *[0-9]+ passed *\\| *([0-9]+) failed" summary "${range_report}")
	if(summary STREQUAL "")
		list(APPEND unfinished ${shard})
		string(APPEND reports "${range_report}")
		continue()
	endif()
	math(EXPR failed "${failed} + ${CMAKE_MATCH_1}")
	string(REGEX MATCH "assertions: *([0-9]+)" _ "${range_report}")
	math(EXPR checks "${checks} + ${CMAKE_MATCH_1}")
	if(NOT range_report MATCHES "Status: SUCCESS")
		string(APPEND reports "${range_report}")
	endif()
endforeach()
math(EXPR passed "${cases} - ${failed}")

if(result EQUAL 0 AND failed EQUAL 0 AND unfinished STREQUAL "")
	message("Unit tests: ${passed}/${cases} passed (${checks} checks, ${jobs} processes at once)")
else()
	message("${reports}")
	# what the failed ranges wrote themselves, and what ctest saw of one that crashed or didn't start: those left no summary
	message("${runs}")
	if(GAME)
		file(REMOVE "${GAME}")
	endif()
	if(NOT unfinished STREQUAL "" OR failed EQUAL 0)
		message(FATAL_ERROR "Unit tests: didn't finish (${result}, ranges: ${unfinished}), see above. -DWITH_TESTS=OFF builds the game without them")
	endif()
	message(FATAL_ERROR "Unit tests: ${failed} of ${cases} FAILED, see above. -DWITH_TESTS=OFF builds the game without them")
endif()
