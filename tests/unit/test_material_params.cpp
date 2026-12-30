#include "stdafx.h"
#include "doctest.h"

#include "model/material.h"
#include "rendering/common/materialparams.h"
#include "scene/scenenode.h"

// the parameters of a material in the model block and the class of its depth prepass (rendering/common/materialparams.cpp)

// the material without its file (model/material.cpp), which brings the textures and the renderer along
opengl_material::opengl_material() { params.fill(glm::vec4{0.f}); }
void opengl_material::finalize(bool const Loadnow) { /* nothing is read here */ }
bool opengl_material::update() { return false; }
float opengl_material::get_or_guess_opacity() const { return 0.f; } // NOSONAR(cpp:S5817) signature from model/material.h
bool opengl_material::is_translucent() const { return false; } // NOSONAR(cpp:S5817) signature from model/material.h

TEST_CASE("material params: the defaults come from the lighting, a single value is the luminosity of its colour") {
	opengl_material material;
	material.params.fill(glm::vec4{0.25f});
	material.glossiness = 32.f;
	gfx::shader_param_entry diffuse;
	diffuse.location = 0;
	diffuse.offset = 0;
	diffuse.size = 3;
	diffuse.defaultparam = gfx::shader_param_default::diffuse;
	gfx::shader_param_entry specular{diffuse};
	specular.location = 1;
	specular.offset = 1;
	specular.size = 1;
	specular.defaultparam = gfx::shader_param_default::specular;
	gfx::shader_param_entry glossiness{specular};
	glossiness.offset = 3;
	glossiness.defaultparam = gfx::shader_param_default::glossiness;
	material.params_state = {diffuse, specular, glossiness};
	lighting_data lighting;
	lighting.diffuse = {0.1f, 0.2f, 0.3f, 1.f};
	lighting.specular = {0.2f, 0.7f, 0.4f, 1.f};
	gl::model_ubs model{};
	gfx::SetMaterialParams(model, material, nullptr, &lighting, false);
	CHECK(model.param[0] == glm::vec4{0.1f, 0.2f, 0.3f, 0.25f});
	CHECK(model.param[1].x == 0.25f);
	CHECK(model.param[1].y == doctest::Approx(0.7f));
	CHECK(model.param[1].w == doctest::Approx(32.f));
	CHECK(model.param[2] == glm::vec4{0.25f});
	CHECK(model.alpha_mult == 1.f);
	// without the lighting white
	gfx::SetMaterialParams(model, material, nullptr, nullptr, false);
	CHECK(glm::vec3{model.param[0]} == glm::vec3{1.f});
}

TEST_CASE("material params: the alpha test of a material, turned over for the blended draws") {
	opengl_material material;
	gl::model_ubs model{};
	material.opacity.reset();
	gfx::SetMaterialParams(model, material, nullptr, nullptr, false);
	CHECK(model.opacity == 0.5f);
	gfx::SetMaterialParams(model, material, nullptr, nullptr, true);
	CHECK(model.opacity == 0.f);
	material.opacity = 0.3f;
	gfx::SetMaterialParams(model, material, nullptr, nullptr, false);
	CHECK(model.opacity == 0.3f);
	gfx::SetMaterialParams(model, material, nullptr, nullptr, true);
	CHECK(model.opacity == -0.3f);
}

TEST_CASE("material params: the depth prepass leaves out the materials it doesn't know") {
	CHECK(gfx::PrepassClass("default") == 2);
	CHECK(gfx::PrepassClass("leaves") == 2);
	CHECK(gfx::PrepassClass("terrain") == 1);
	CHECK(gfx::PrepassClass("parallax") == 0);
	CHECK(gfx::PrepassClass("") == 0);
}
