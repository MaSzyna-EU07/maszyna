/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "model/Model3d.h"

#include <utility>

namespace gfx
{

// the flag of the draws of a model, set while it's drawn or walked: 1 for a tree of TreeGenX, whose vertices then sway in the
// wind (gl::model_ubs::swaying, tree_sway.glsl). every other draw keeps what was there before, 0. every way a model is gone
// through sets it: the draws of the walk itself and the walks recorded for the draws culled on the gpu (scenewalkindirect.cpp)
class sway_scope
{
  public:
	sway_scope(float &Flag, TModel3d const *Model) : m_flag{Flag}, m_before{std::exchange(Flag, ((Model != nullptr) && Model->sways()) ? 1.f : 0.f)}
	{
	}
	~sway_scope()
	{
		m_flag = m_before;
	}
	sway_scope(sway_scope const &) = delete;
	sway_scope &operator=(sway_scope const &) = delete;

  private:
	float &m_flag;
	float m_before;
};

} // namespace gfx
