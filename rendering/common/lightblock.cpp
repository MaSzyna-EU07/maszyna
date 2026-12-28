/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "rendering/common/lightblock.h"

#include "rendering/common/localshadows.h"
#include "rendering/common/passprojection.h"
#include "rendering/common/skyocclusion.h"
#include "rendering/openglcamera.h"
#include "simulation/simulation.h"
#include "simulation/simulationenvironment.h"
#include "utilities/color.h"
#include "utilities/Globals.h"
#include "utilities/utilities.h"
#include "vehicle/DynObj.h"
#include "world/worldgeometry.h"

#include <algorithm>

gfx::HeadlightProjector::HeadlightProjector(light_array::light_record const &Light)
{
	auto const &ownerdimensions{Light.owner->Dimensions()};
	auto const up{Light.owner->VectorUp()};
	auto const size{static_cast<float>(std::max(ownerdimensions.W, ownerdimensions.H) * 1.0)}; // ensure square ratio
	auto const cone{5.f};
	auto const offset{75.f * (5.f / cone)};
	position = Light.owner->GetPosition() - glm::dvec3(Light.direction * offset) + up * (size * 0.5);
	nearplane = static_cast<float>(ownerdimensions.L * 0.5 + offset - 0.25);
	fieldofview = glm::radians(cone);
	projection = PerspectiveProjection(fieldofview, 1.0f, nearplane);
	glm::dmat4 viewmatrix{1.0};
	// the roll of the map by the vertical of the body there: the y of the world is nearly along the beam on a curved body
	viewmatrix *= glm::lookAt(position, position - up * 1.0 + glm::dvec3{Light.direction * 1000.f}, world_geometry::from_local(position, glm::dvec3{0.0, 1.0, 0.0}));
	rotation = glm::mat3{glm::mat4{viewmatrix}};
}

void gfx::SortHeadlights(light_array &Lights, glm::dvec3 const &Camera)
{
	std::ranges::sort(Lights.data, [&Camera](light_array::light_record const &Left, light_array::light_record const &Right) {
		// move lights which are off at the end...
		if (Left.intensity == 0.f)
		{
			return false;
		}
		if (Right.intensity == 0.f)
		{
			return true;
		}
		// ...otherwise prefer closer and/or brigher light sources
		return (glm::length2(Camera - Left.position) / Left.intensity) < (glm::length2(Camera - Right.position) / Right.intensity);
	});
}

void gfx::WriteLocalLight(gl::light_element &Light, local_lights::light const &Source, glm::dvec3 const &Camera, glm::mat4 const &View)
{
	// a cone wider than a half of the space is no limit for the culling, but the shading still fades the light out of it
	Light.type = gl::light_element::type_e::SPOT;
	Light.pos = View * glm::vec4(glm::vec3{Source.position - Camera}, 1.0f);
	Light.dir = glm::normalize(glm::vec3{View * glm::vec4(Source.direction, 0.0f)});
	Light.in_cutoff = Source.cos_inner;
	Light.out_cutoff = Source.cos_outer;
	if (Source.cos_outer <= -1.f)
	{
		// all around
		Light.type = gl::light_element::type_e::POINT;
	}
	Light.color = Source.color;
	Light.intensity = 1.0f;
	// the sphere the light shines from, see gl::light_element
	Light.ambient = (Source.soft_falloff ? -Source.radius : Source.radius);
	// the shading takes the light to end at 1 / sqrt(quadratic)
	Light.linear = 0.0f;
	Light.quadratic = 1.0f / sq(std::max(Source.range, 0.01f));
	Light.headlight_projection = glm::mat4{1.0f};
	// no shadow map; a light which casts no shadows has no contact shadows either
	Light.headlight_weights = glm::vec4{-1.0f, (Source.cast_shadows ? 0.0f : 1.0f), 0.0f, 0.0f};
}

std::optional<float> gfx::EnvironmentSunlight(TEnvironmentType const Environment)
{
	switch (Environment)
	{
	case e_flat:
		return 1.0f;
	case e_canyon:
		return 0.4f;
	case e_tunnel:
		return 0.2f;
	default:
		return std::nullopt;
	}
}

void gfx::SetSunlight(gl::light_data &Data, basic_light const &Sun, float const Factor)
{
	Data.lights[0].intensity = Factor * (1.0f - Global.Overcast * 0.33f);
	Data.ambient = Sun.ambient * Factor;
	Data.sky_ambient_factor = (Global.gfx_ambient_sh ? Factor : 0.f);
}

void gfx::LightBlock::AddCabLamps(local_lights const &Lights, local_shadows const &Shadows)
{
	auto const *vehicle{Lights.cab_lamp_vehicle()};
	for (auto const &cablight : Lights.cab_lights())
	{
		if (count >= gl::MAX_LIGHTS)
		{
			break;
		}
		auto &light{data.lights[count++]};
		WriteLocalLight(light, cablight.source, place, view);
		++cablamps;
		if (auto const slot{Shadows.cab_slot_of(vehicle, cablight)}; slot >= 0)
		{
			// view space to the space of the map: the space of the cab model, with the light at the origin. the vehicle is where it
			// is now, the map stays right as it moves
			auto const toworld{glm::dmat4{glm::transpose(glm::mat3{view})}};
			auto const tomap{glm::translate(glm::dmat4{1.0}, -glm::dvec3{Shadows.cab(static_cast<std::size_t>(slot)).lamp}) * glm::inverse(vehicle->mMatrix) *
			                 glm::translate(glm::dmat4{1.0}, place - vehicle->GetPosition()) * toworld};
			light.headlight_projection = glm::mat4{tomap};
			light.headlight_weights = Shadows.weights(static_cast<std::size_t>(slot));
		}
	}
}

void gfx::LightBlock::AddHeadlights(light_array const &Lights, HeadlightConfig const &Config, local_shadows const &Shadows)
{
	for (auto const &source : Lights.data)
	{
		if (source.intensity == 0.f)
		{
			// all lights past this one are bound to be off
			break;
		}
		if (glm::length2(glm::vec3{source.position - place}) > sq(1000.f))
		{
			// we don't care about lights past arbitrary limit of 1 km.
			// but there could still be weaker lights which are closer, so keep looking
			continue;
		}
		if (count >= gl::MAX_LIGHTS)
		{
			// the buffer is full, and the lights come in the order of importance
			++dropped;
			continue;
		}
		writeHeadlight(data.lights[count++], source, Config, Shadows);
		++headlights;
	}
}

void gfx::LightBlock::writeHeadlight(gl::light_element &Light, light_array::light_record const &Source, HeadlightConfig const &Config, local_shadows const &Shadows)
{
	// adjust luminance level based on vehicle's location, e.g. tunnels
	auto const luminance = static_cast<float>(Global.fLuminance) * vehicle_light_level(Source.owner);
	auto const diffuse{glm::vec4{glm::max(glm::vec3{colors::none}, Source.color - glm::vec3{luminance}), 1.f}};
	auto const factor{static_cast<float>((Source.count * 0.5) * (Source.owner->DimHeadlights ? 0.5 : 1.0))};

	Light.pos = view * glm::vec4(glm::vec3{Source.position - place}, 1.0f);
	Light.dir = view * glm::vec4(Source.direction, 0.0f);
	Light.type = gl::light_element::type_e::HEADLIGHTS;
	Light.in_cutoff = Config.inCutoff;
	Light.out_cutoff = Config.outCutoff;
	Light.color = diffuse * factor;
	Light.linear = Config.falloffLinear / 10.0f;
	Light.quadratic = Config.falloffQuadratic / 100.0f;
	Light.ambient = Config.ambient;
	Light.intensity = Config.intensity;
	// headlight projection is 1 km long box aligned with vehicle rotation and aimed slightly downwards
	HeadlightProjector const projector{Source};
	Light.headlight_projection = ShadowMapMatrix(projector.projection, projector.rotation, projector.position, camera);
	Light.headlight_weights = {Source.state, 0.f};
	// the shadow map of the headlights, if they have one: the same projection, from where the projector was when it was drawn
	if (auto const shadowmap{Shadows.headlight_map(Source.owner, Source.index)}; shadowmap >= 0)
	{
		auto const &slot{Shadows.headlight(static_cast<std::size_t>(shadowmap))};
		scene.headlight_shadow[shadowmap] = ShadowMapMatrix(slot.projection, slot.rotation, slot.projector, camera);
		scene.headlight_shadow_params[shadowmap] = Shadows.headlight_params(static_cast<std::size_t>(shadowmap));
		Light.headlight_weights.w = static_cast<float>(shadowmap + 1);
	}
}

void gfx::LightBlock::AddLocalLights(local_lights &Lights, local_shadows const &Shadows)
{
	auto const toworld{glm::dmat4{glm::transpose(glm::mat3{view})}};
	std::uint32_t placed{0};
	std::uint32_t left{0};
	for (auto const &local : Lights.lights())
	{
		if (false == camera.visible(scene::bounding_area{local.position, local.range}))
		{
			continue;
		}
		if (count >= gl::MAX_LIGHTS)
		{
			++left;
			continue;
		}
		auto &light{data.lights[count++]};
		WriteLocalLight(light, local, place, view);
		std::size_t slot;
		if (auto const *lamp{Shadows.lamp(local, slot)})
		{
			// view space to the space of the map: world axes with the lamp at the origin
			light.headlight_projection = glm::mat4{glm::translate(glm::dmat4{1.0}, place - lamp->position) * toworld};
			light.headlight_weights = Shadows.lamp_weights(slot);
			// the map is in the array of the scenery lamps
			light.linear = 1.0f;
		}
		++placed;
	}
	Lights.placed(placed, left);
}

void gfx::LightBlock::Finish(basic_light const &Sun, float const Sunfactor, glm::vec3 const &Fog, bool const Clustered, bool const Prefilteredmap)
{
	// every light is there for the clusters to be culled from, while the shading loop over the lights keeps to the number of headlights
	// it always went through (without the clusters only the headlights are written, from the first slot on)
	data.lights_total = Count();
	data.lights_count = 1 + std::min<std::uint32_t>(headlights, static_cast<std::uint32_t>(std::max(Global.DynamicLightCount, 0)));
	data.lights_clustered = Clustered ? 1 : 0;
	data.env_ggx = (Global.gfx_envmap_ggx && Prefilteredmap) ? 1 : 0;
	// fill sunlight data
	data.ambient = Sun.ambient * Sunfactor;
	data.sky_ambient_factor = (Global.gfx_ambient_sh ? Sunfactor : 0.f);
	auto &sun{data.lights[0]};
	sun.type = gl::light_element::type_e::DIR;
	sun.dir = view * glm::vec4(Sun.direction, 0.0f);
	sun.color = Sun.diffuse * Sunfactor * simulation::Environment.light_intensity();
	sun.ambient = 0.0f;
	sun.intensity = 1.0f;
	data.fog_color = Fog;
}
