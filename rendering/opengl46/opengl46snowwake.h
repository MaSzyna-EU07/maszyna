/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/common/snowwakefield.h"

// the map of the haze of the snow the vehicles throw up (gfx::snow_wake_field) for the opengl 4.6 renderer: a texture bound to its
// unit (gl::SNOW_WAKE_TEX) for every pass, a stand-in of one texel while there is none
class opengl46_snow_wake : public gfx::snow_wake_field
{
  public:
	opengl46_snow_wake() = default;
	~opengl46_snow_wake() override;
	// the stand-in
	void init();
	// the texture (or the stand-in) bound to its unit
	void bind() const;

  protected:
	bool gpu_allocate(int const Side) override;
	void gpu_release() override;
	void gpu_upload(int const X, int const Y, int const Width, int const Height, std::uint16_t const *Texels) override;

  private:
	GLuint m_map{0};
	GLuint m_empty{0};
};
