/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "gl/ubo.h"

#include <glm/glm.hpp>
#include <optional>

class TDynamicObject;
class opengl_camera;

// what the renderers put in the blocks of the scene and of the model alike, and the vehicles they ask about for them
namespace gfx
{

// the vehicle whose cab the camera is in and which is drawn, nullptr when there's none
TDynamicObject *OccupiedVehicle();
// the one of them whose cab has a model of its own drawn, which the probe of the cab is made for (the conditions of Render_cab())
TDynamicObject *CabProbeVehicle();

// the camera of a pass in the scene block: the rotation from its view to the world and its place
void SetSceneCamera(gl::scene_ubs &Scene, opengl_camera const &Camera);
// the camera of the view in the scene block, kept while other passes (the shadows) put theirs in it
class SceneCamera
{
  public:
	explicit SceneCamera(gl::scene_ubs const &Scene) : view{Scene.inv_view}, high{Scene.camera_hi}, low{Scene.camera_lo}, frame{Scene.world_frame} {}
	void PutBack(gl::scene_ubs &Scene) const
	{
		Scene.inv_view = view;
		Scene.camera_hi = high;
		Scene.camera_lo = low;
		Scene.world_frame = frame;
	}

  private:
	glm::mat4 view;
	glm::vec4 high;
	glm::vec4 low;
	glm::mat4 frame;
};

// the wind swaying the trees of TreeGenX and the plants, the same in every pass of the frame (tree_sway.glsl, wind_gust.glsl), and
// the shades of the plants (plant_shade.glsl)
void SetSceneWind(gl::scene_ubs &Scene);
// the wind of the last frame of the main view, for the velocities of what sways
class WindHistory
{
  public:
	// the velocities point to the last frame with the temporal anti-aliasing (History: it has one), where the trees swayed as its wind
	// took them; without it, or without a last frame, the sway gives no velocity
	void SetPast(gl::scene_ubs &Scene, bool const History) const
	{
		Scene.tree_wind_past = (History ? wind : Scene.tree_wind);
		Scene.wind_gust = gl::WindGustPast(Scene.wind_gust, History ? gust : glm::vec4{-1.f});
	}
	void Keep(gl::scene_ubs const &Scene)
	{
		wind = Scene.tree_wind;
		gust = Scene.wind_gust;
	}

  private:
	glm::vec4 wind{0.f};
	glm::vec4 gust{-1.f};
};

// the contact shadows of the colour pass of the main view (gfx.contactshadows)
void SetContactShadows(gl::scene_ubs &Scene);
// the ambient occlusion in the light of its surfaces (gfx.postfx.ao.lighting, light_common.glsl)
void SetAmbientOcclusion(gl::scene_ubs &Scene);
// what the shading reads of the depth of the view drawn, and of the probe of its cab, is of that view only
void ForgetViewDepth(gl::scene_ubs &Scene);

// the model block for what brings its colour with it, the lights doing the rest (the grass, the insects, the snow). Material: diffuse,
// specular, reflection, glossiness; Future: the motion of the world for the velocities
void SetPlainMaterial(gl::model_ubs &Model, glm::mat4 const &Future, glm::vec4 const &Material);
// the colour of the shadows of the sun in the cab of Vehicle, which its lamp lights; none when it doesn't shine, or is a light of its
// own (Lamplit)
std::optional<glm::vec4> CabShadowColour(TDynamicObject const &Vehicle, glm::vec4 const &Shadowcolour, bool Lamplit);

// whether something in the view moves, which the motion blur is for: the vehicle of the camera, the camera with no vehicle of its own
// (Cameramovement), or a vehicle drawn in the last frame (Vehiclesmoved; a vehicle setting off is blurred from its second frame, when
// its velocity is still far below a pixel)
bool ViewMoves(bool Vehiclesmoved, glm::vec3 const &Cameramovement);
// where the world of View will be by the movement of the camera, for the velocities of what is drawn without the temporal anti-aliasing
// (with it the velocities to the last frame hold the movement of the camera already)
glm::mat4 WorldFuture(glm::mat4 const &View, glm::vec3 const &Cameramovement);

} // namespace gfx
