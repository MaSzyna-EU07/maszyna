/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "rendering/common/locallights.h"
#include "rendering/light.h"
#include "rendering/lightarray.h"

#include "gl/ubo.h"
#include "world/Track.h"

#include <glm/glm.hpp>

#include <cstddef>
#include <cstdint>
#include <optional>

class opengl_camera;

namespace gfx
{

class local_shadows;

// the beams of the headlights, set by the debug window
struct HeadlightConfig
{
	float inCutoff{1.005f};
	float outCutoff{0.993f};
	float falloffLinear{0.15f};
	float falloffQuadratic{0.15f};
	float intensity{1.0f};
	float ambient{0.0f};
};

// the projector of the beam of a set of headlights: a narrow frustum along the vehicle, from behind it, its near plane at the end of the
// vehicle. the texture of the beam is projected with it and the shadow map of the headlights drawn with it
struct HeadlightProjector
{
	explicit HeadlightProjector(light_array::light_record const &Light);

	glm::dvec3 position; // in the world
	glm::mat3 rotation;  // from the axes of the world to those of the projector
	glm::mat4 projection;
	float nearplane;
	float fieldofview; // in radians
};

// the lights in the order they matter in at Camera: those which are off at the end, otherwise the closer and the brighter ones first
void SortHeadlights(light_array &Lights, glm::dvec3 const &Camera);

// writes a light of a model or a vehicle, or the lamp of the cab, to its slot of the light buffer, in the view space of the pass (View)
void WriteLocalLight(gl::light_element &Light, local_lights::light const &Source, glm::dvec3 const &Camera, glm::mat4 const &View);

// the share of the light of the sun the things in the surroundings of the tracks get; none: the light stays as it is
std::optional<float> EnvironmentSunlight(TEnvironmentType Environment);
// the light of the sun, dimmed to Factor (in a tunnel), and the ambient light with it in the light buffer
void SetSunlight(gl::light_data &Data, basic_light const &Sun, float Factor);

// the lights of a pass put in the light buffer
class LightBlock
{
  public:
	// Data and Scene: the blocks written to; Camera: of the pass, whose view the lights are put in, View: its rotation; Place: of the
	// camera of the colour pass, which they are picked around
	LightBlock(gl::light_data &Data, gl::scene_ubs &Scene, opengl_camera const &Camera, glm::mat4 const &View, glm::dvec3 const &Place)
	    : data{Data}, scene{Scene}, camera{Camera}, view{View}, place{Place}
	{
	}

	// the lamps of the occupied cab, with their shadow maps. before the headlights: they are next to the camera, and they are not to
	// be the ones left out of a full cluster
	void AddCabLamps(local_lights const &Lights, local_shadows const &Shadows);
	// the headlights of the vehicles, in the order of SortHeadlights()
	void AddHeadlights(light_array const &Lights, HeadlightConfig const &Config, local_shadows const &Shadows);
	// the lamps of models and vehicles, the most important first, those which may be seen lighting something in the view
	void AddLocalLights(local_lights &Lights, local_shadows const &Shadows);
	// the sun, the ambient light and the header. Clustered: the shading takes the lights from the lists of the clusters;
	// Prefilteredmap: the environment map bound has its prefiltered one
	void Finish(basic_light const &Sun, float Sunfactor, glm::vec3 const &Fog, bool Clustered, bool Prefilteredmap);

	// lights in the buffer, the sun included
	std::uint32_t Count() const
	{
		return static_cast<std::uint32_t>(count);
	}
	int CabLamps() const
	{
		return cablamps;
	}
	// headlights in the buffer, and those which are on but had no room there
	std::uint32_t Headlights() const
	{
		return headlights;
	}
	std::uint32_t Dropped() const
	{
		return dropped;
	}

  private:
	void writeHeadlight(gl::light_element &Light, light_array::light_record const &Source, HeadlightConfig const &Config, local_shadows const &Shadows);

	gl::light_data &data;
	gl::scene_ubs &scene;
	opengl_camera const &camera;
	glm::mat4 view;
	glm::dvec3 place;
	std::size_t count{1};
	int cablamps{0};
	std::uint32_t headlights{0};
	std::uint32_t dropped{0};
};

} // namespace gfx
