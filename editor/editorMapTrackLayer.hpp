/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// The tracks of the railway over the map of the editor (editor_map): asked of the service in a thread of their own, apart from the map,
// since the service is slow at times and the map doesn't wait for it

#include <atomic>
#include <cstdint>
#include <future>
#include <memory>
#include <string>
#include <thread>
#include <vector>

#include <glm/glm.hpp>

#include "editor/editorHttp.hpp"

namespace map_tracks
{

struct Place;

class Layer
{
  public:
	Layer() = default;
	~Layer();
	Layer(Layer const &) = delete;
	Layer &operator=(Layer const &) = delete;

	bool shown() const { return m_shown; }
	void show(bool const Shown);
	// the map is asked for there, in that size on the screen: the tracks of another place, or not reaching its edges, aren't wanted any more
	void moveTo(glm::dvec2 const &Centre, double const Scale, glm::vec2 const &Size);
	// takes what was downloaded, and once the map stands still asks for the tracks
	void update(bool const Moving);
	// the map is zoomed out too far for them
	bool tooFar() const { return m_shown && m_too_far; }
	// what goes on with them, for the user; empty when there's nothing to tell
	std::string status() const;
	// the picture of them and the corners it lies between; 0: none
	std::uint64_t texture() const { return m_shown ? m_texture : 0; }
	glm::dvec2 const &low() const { return m_low; }
	glm::dvec2 const &high() const { return m_high; }

  private:
	struct Image
	{
		glm::dvec2 low{0.0};
		glm::dvec2 high{0.0};
		int width{0};
		int height{0};
		std::vector<std::uint8_t> pixels;
		std::string error;
	};
	// in the worker
	Image fetch(Place const &Where);
	void request();
	void take();
	void release();

	bool m_shown{true};
	bool m_wanted{true}; // to be asked for, at the place of the map
	bool m_too_far{false};
	glm::dvec2 m_centre{0.0};
	double m_scale{0.0};
	glm::vec2 m_size{0.f};
	std::uint64_t m_texture{0};
	glm::dvec2 m_low{0.0}; // of the texture
	glm::dvec2 m_high{0.0};
	std::string m_error;
	std::atomic<bool> m_given_up{false}; // what is asked for isn't wanted any more
	std::future<Image> m_request;
	std::unique_ptr<editor_http::client> m_client; // of the worker, its connection kept for the next request
	std::jthread m_worker; // declared after what the request uses, so it is joined first
};

} // namespace map_tracks
