#include "stdafx.h"
#include "doctest.h"

#include "model/Model3d.h"
#include "vehicle/AirCoupler.h"

// a lamp of a vehicle shows one of its submodels: _on lit, _xon lit and dimmed, _off dark. a model may lack any of them

namespace {

class lamp_model {
  public:
	lamp_model(std::string const &Name, bool const Dimmed) {
		m_on.pName = Name + "_on";
		m_off.pName = Name + "_off";
		m_xon.pName = Name + "_xon";
		m_on.Next = &m_off;
		if (Dimmed) {
			m_off.Next = &m_xon;
		}
		m_model.Root = &m_on;
		m_lamp.Init(Name, &m_model);
	}
	// the submodels shown, by the ends of their names
	std::string shown() const {
		std::string names;
		for (auto const *submodel = m_model.Root; submodel != nullptr; submodel = submodel->Next) {
			if (submodel->iVisible != 0) {
				names += submodel->pName.substr(submodel->pName.find('_'));
			}
		}
		return names;
	}
	AirCoupler &lamp() { return m_lamp; }

  private:
	TSubModel m_on;
	TSubModel m_off;
	TSubModel m_xon;
	TModel3d m_model;
	AirCoupler m_lamp;
};

} // namespace

TEST_CASE("lamp: a dimmed one shows its _xon submodel, one at full light its _on") {
	for (auto const *name : {"highbeam11", "highbeam12", "highbeam13", "highbeam21", "highbeam22", "highbeam23"}) {
		CAPTURE(name);
		lamp_model model{name, true};
		REQUIRE(model.lamp().Active());

		model.lamp().TurnOff();
		CHECK(model.shown() == "_off");
		model.lamp().TurnOnDimmed(false);
		CHECK(model.shown() == "_on");
		model.lamp().TurnOnDimmed(true);
		CHECK(model.shown() == "_xon");
		model.lamp().TurnOff();
		CHECK(model.shown() == "_off");
	}
}

TEST_CASE("lamp: one without an _xon submodel stays with its _on when dimmed") {
	lamp_model model{"highbeam12", false};

	model.lamp().TurnOnDimmed(false);
	CHECK(model.shown() == "_on");
	model.lamp().TurnOnDimmed(true);
	CHECK(model.shown() == "_on");
	model.lamp().TurnOff();
	CHECK(model.shown() == "_off");
}

TEST_CASE("lamp: a model without the submodels of the lamp has none, and nothing of it is shown or hidden") {
	lamp_model model{"headlamp11", true};
	AirCoupler highbeam;
	TModel3d other;
	highbeam.Init("highbeam11", &other);
	CHECK_FALSE(highbeam.Active());

	model.lamp().TurnOnDimmed(false);
	highbeam.TurnOnDimmed(true);
	CHECK(model.shown() == "_on");
	highbeam.TurnOff();
	CHECK(model.shown() == "_on");
}
