#include "stdafx.h"
#include "doctest.h"

#include "simulation/keptmodels.h"

#include <array>
#include <optional>
#include <vector>

// what the events set of a model the streaming makes later is kept by its name (simulation/keptmodels.h): only what was set, the last
// of each, taken out once it's put on the model

TEST_CASE("kept models: what the events set of a model not made is kept by its name, the last of each") {
	using simulation::kept_models::State;
	simulation::kept_models::Clear();
	CHECK_FALSE(simulation::kept_models::Expected("sem1"));
	simulation::kept_models::Expect("sem1");
	CHECK(simulation::kept_models::Expected("sem1"));
	CHECK_FALSE(simulation::kept_models::Expected("sem2"));
	CHECK(simulation::kept_models::Of("sem1") == nullptr);

	auto &kept{simulation::kept_models::For("sem1")};
	kept.Light(2, 1.0f);
	kept.Light(0, 0.5f);
	kept.Light(2, 0.0f);
	kept.Rotate("arm", glm::vec3{0.0f, 45.0f, 0.0f});
	kept.Translate("arm", glm::dvec3{0.0, 0.1, 0.0});
	kept.Rotate("arm", glm::vec3{0.0f, 0.0f, 0.0f});
	kept.Skin(2, 17);
	kept.Skin(5, 3);
	kept.visible = false;

	auto const *of{simulation::kept_models::Of("sem1")};
	REQUIRE(of != nullptr);
	CHECK(of->lights == std::vector<std::optional<float>>{0.5f, std::nullopt, 0.0f});
	REQUIRE(of->poses.size() == 1);
	CHECK(of->poses[0] == State::Pose{"arm", 3, glm::vec3{0.0f}, glm::dvec3{0.0, 0.1, 0.0}});
	CHECK(of->skins == std::array<std::optional<int>, 4>{std::nullopt, 17, std::nullopt, std::nullopt});
	CHECK(of->visible == false);

	auto const copy{*of};
	auto const taken{simulation::kept_models::Take("sem1")};
	REQUIRE(taken.has_value());
	CHECK(*taken == copy);
	CHECK(simulation::kept_models::Of("sem1") == nullptr);
	CHECK_FALSE(simulation::kept_models::Take("sem1").has_value());

	// one made at the start after all
	simulation::kept_models::Expect("sem2");
	simulation::kept_models::Unexpect("sem1");
	simulation::kept_models::Unexpect("sem3");
	CHECK_FALSE(simulation::kept_models::Expected("sem1"));
	CHECK(simulation::kept_models::Expected("sem2"));

	simulation::kept_models::Clear();
	CHECK_FALSE(simulation::kept_models::Expected("sem2"));
}
