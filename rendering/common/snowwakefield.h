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
#include <string>
#include <vector>
#include <glm/glm.hpp>

#include "vehicle/snowwake.h"

namespace gfx
{

// the haze of the snow the vehicles throw up (gfx.snow.wake, snow_wake::haze) for the fog volume of the main view: a map of the
// ground around the camera, worked out on the cpu from the slices of the haze every frame there are any and given to the gpu, which
// fog_inject.comp takes into the density of the fog (gl::weather_ubs::snow_wake_*, SNOW_WAKE_TEX). a texel holds the extinction
// of the haze at the ground (1/m), the height of its top over its base and the height of its base (the heads of the rails) from
// the height the map is kept at, and how much of the texel the haze covers, 0..1. the two heights are multiplied by the
// coverage, and the shader divides them by it after the filtering: the texels around the haze hold nothing, and the heights
// blended with them would sink to the height of the map at the edge of the cloud. the cost doesn't grow with the vehicles: a
// slice is a few dozen texels on the cpu, and the fog reads one texel a cell whatever is in the map.
//
// the map is a plain square, not a toroidal one: all of it is worked out again when the camera gets a few texels from its
// middle, and only the rectangle the haze was or is in is given to the gpu otherwise. the texture and the copy are the renderer's
// (the gpu_ functions)
class snow_wake_field
{
  public:
	snow_wake_field() = default;
	virtual ~snow_wake_field() = default;
	snow_wake_field(snow_wake_field const &) = delete;
	snow_wake_field &operator=(snow_wake_field const &) = delete;

	// the map of a level of gfx.snow.wake: texels across it and the size of one, m
	struct layout
	{
		int side{0};
		float texel{0.f};
	};
	static layout layout_of(int const Level);

	// where a map lies: the world x and z of its corner of the texel (0, 0), the height its bases are from, its layout
	struct placement
	{
		glm::dvec3 corner{0.0};
		layout map;
	};
	// a rectangle of texels: the first of each axis, and one past the last
	struct rectangle
	{
		int x0{0};
		int y0{0};
		int x1{0};
		int y1{0};
		bool empty() const
		{
			return (x1 <= x0) || (y1 <= y0);
		}
		void include(rectangle const &Other);
	};
	// the working room of rasterize(), kept between the calls so that a map is made without allocating
	struct work_room
	{
		std::vector<float> sums; // four a texel, left zero by each call
		std::vector<int> rows; // the first texel of each row any slice reaches and one past its last, two to a row
	};
	// the map of the clouds of the slices of a haze, four values a texel (see above), all of Texels written. returns: the
	// rectangle with any haze in it
	static rectangle rasterize(std::vector<snow_wake::cloud> const &Clouds, placement const &Place, work_room &Room, std::vector<float> &Texels);

	// once a frame, before the fog of the main view: the map of the haze around the camera, worked out and given to the gpu.
	// Level: of gfx.snow.wake, 0 for none
	void update(snow_wake::haze const &Haze, glm::dvec3 const &Camera, int const Level);
	// nothing is drawn of the haze (a scenery is being loaded); the map stays
	void clear();
	// of gl::weather_ubs for the camera of the fog volume; zero when the map holds nothing
	glm::vec4 origin(glm::dvec3 const &Camera) const;
	glm::vec4 params() const;
	// a line for the debug panel
	std::string info() const;

  protected:
	// a map of Side texels across, RGBA16F, all zero. false: there is none
	virtual bool gpu_allocate(int const Side) = 0;
	virtual void gpu_release() = 0;
	// Width x Height texels from (X, Y), four halves each, row after row
	virtual void gpu_upload(int const X, int const Y, int const Width, int const Height, std::uint16_t const *Texels) = 0;

  private:
	// the map of the level, made anew when the level changed
	void lay_out(int const Level);
	// the camera got too far from the middle of the map (or the map was never laid)
	bool strayed(glm::dvec3 const &Camera) const;
	void place(glm::dvec3 const &Camera);
	// the clouds of the slices of the haze which reach the map
	void gather(snow_wake::haze const &Haze);
	// the rectangle of the map just worked out to the gpu, with what it held before and holds no more
	void give(rectangle const &Filled);

	layout m_layout;
	bool m_allocated{false};
	bool m_placed{false};
	placement m_place;
	// the rectangle the gpu holds haze in
	rectangle m_held;
	bool m_active{false}; // the map holds haze
	std::uint64_t m_version{0}; // of the haze the map was made from
	bool m_versioned{false};
	std::vector<snow_wake::cloud> m_clouds;
	work_room m_room;
	std::vector<float> m_texels;
	std::vector<std::uint16_t> m_halves;
	std::size_t m_drawn{0}; // slices in the map
};

} // namespace gfx
