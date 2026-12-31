/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <array>
#include <cstddef>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/glm.hpp>

class TAnimModel;

// the model instances of the logic which the streaming of a scenery of version 8 makes only around the camera, and lets go of again
// (world/worldload.h): what the events set of one while it isn't made (its lights, its parts moved, its skins, whether it's visible) is
// kept by its name, as a region let go of keeps it (simulation/regionrelease.h), and put on it when it's made, so that it ends as it
// would have from the text. a model let go of keeps its state here the same way. with nothing expected (the text way, version 8 with
// the models made at the start), none of it is used
namespace simulation::kept_models {

// what is kept of a model: only what was set, the rest the model has as its statement makes it
struct State {
	// a part moved: the rotation (+1) and the shift (+2) it was left at
	struct Pose {
		std::string part;
		int kinds{0};
		glm::vec3 angles{0.0f};
		glm::dvec3 shift{0.0};

		bool operator==(Pose const &) const = default;
	};
	std::vector<std::optional<float>> lights;
	std::vector<Pose> poses;
	// the material of the replaceable skins 1 to 4 (material_handle)
	std::array<std::optional<int>, 4> skins{};
	std::optional<bool> visible;

	// what the events set: the state of a light, the angles a part turns to, the shift it moves to, a skin (1 to 4)
	void Light(std::size_t Index, float Value);
	void Rotate(std::string_view Part, glm::vec3 const &Angles);
	void Translate(std::string_view Part, glm::dvec3 const &Shift);
	void Skin(int Index, int Material);

	bool operator==(State const &) const = default;
};

// the model of the name is one the streaming makes later or lets go of, rather than one of the logic made at the start (called by the
// load as it leaves the statement of the model to the streaming); whether one is
void Expect(std::string_view Name);
// the model is made at the start after all
void Unexpect(std::string_view Name);
bool Expected(std::string_view Name);
// the state kept of the model of the name, made empty if there's none; the state kept, nullptr if none is
State &For(std::string_view Name);
State const *Of(std::string_view Name);
// a new scenery is loaded: nothing is expected or kept
void Clear();
// the state kept of the model of the name, taken out of the store (for ApplyKeptModel()); none if none is kept
std::optional<State> Take(std::string_view Name);

// the streaming lets go of the model: its state is kept (all of it, as a region let go of keeps it). call ahead of taking it out of
// simulation::Instances
void KeepModel(TAnimModel &Model);
// the streaming has made the model and put it into simulation::Instances: the state kept of it is put on it, over what its statement
// set up, and no longer kept
void ApplyKeptModel(TAnimModel &Model);

} // namespace simulation::kept_models
