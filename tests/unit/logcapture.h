#pragma once

#include <string>
#include <vector>

// engine_stubs.cpp: keeps every line logged from now on (true), or stops keeping them and forgets them (false), and
// the lines kept so far
void unit_tests_log_capture(bool Enabled);
std::vector<std::string> unit_tests_logged_lines();

namespace test {

// keeps the lines written to the log while it's alive, so a test can tell what was logged. one at a time
class log_capture {
  public:
	log_capture() { unit_tests_log_capture(true); }
	~log_capture() { unit_tests_log_capture(false); }
	log_capture(log_capture const &) = delete;
	log_capture &operator=(log_capture const &) = delete;

	// the lines written so far
	std::vector<std::string> lines() const { return unit_tests_logged_lines(); }
};

} // namespace test
