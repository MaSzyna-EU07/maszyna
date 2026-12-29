/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <cstdint>
#include <functional>
#include <memory>
#include <string>
#include <vector>

// a minimal blocking https GET for the services the editor fetches its aids from (orthophoto, terrain model)
namespace editor_http
{

// true to give the transfer up
using stop_check = std::function<bool()>;

// one instance per worker thread
class client
{
  public:
	// Answer: s the service is waited for before the request counts as failed
	explicit client(int const Answer = 20);
	~client();
	client(client const &) = delete;
	client &operator=(client const &) = delete;

	bool get(std::string const &Url, std::vector<std::uint8_t> &Out, std::string &Error, stop_check const &Stop);

  private:
	struct platform;
	std::unique_ptr<platform> m_platform;
};

// s for the services of geoportal.gov.pl: asked by a few workers at once they often take over 20 s to begin the answer, which then
// came to nothing and was asked for again
int constexpr geoportal_answer{90};

// whether this build can fetch anything
bool available();

} // namespace editor_http
