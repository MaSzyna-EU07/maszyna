/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// Power lines in the scenery: a pole (world/powerline_poleentry.h for its entry) as a node of the scene. The node shows
// the model of the pole (PoleModel()) as an instance of a model of its own, named as the pole is, so a lights event
// naming the pole switches its luminaires. The instance belongs to the pole: it isn't saved nor edited by itself.

#include "utilities/Names.h"
#include "world/powerline_entry.h"
#include "world/powerline_poleentry.h"

#include <optional>
#include <string>
#include <string_view>
#include <vector>

class TAnimModel;

// the catalogue of the game data (data/powerline_catalog.txt), read once, the first time it's asked for: the poles of the
// scenery are made of it, and the editor offers what it holds
powerline::Catalog const &PowerlineCatalogue();
// reads the catalogue anew, with the catalogues beside the models: PowerlineCatalogue() is the new one afterwards. What was
// taken of the one before stays valid
void ReloadPowerlineCatalogue();
// the text of a model of the game (models/<Model>.t3d, or the one made of models/<Model>.e3d as a model of its own, not a
// module); nullopt, with Error saying why, where the game has neither or the binary one can't be written as text
std::optional<std::string> PowerlineModelText(std::string_view Model, std::string &Error);
// the catalogue beside the model, in its folder: models/<folder>/powerline_catalog.txt
std::string BesideCatalogueOf(std::string_view Model);
// adds the luminaire to the catalogue beside its model, with its source where the catalogue hasn't it, and reads the
// catalogue anew; false, with Error saying why, where its code is taken, its line isn't right or the file can't be written
bool AddBesideLuminaire(powerline::Source const &Source, powerline::Luminaire const &Lamp, std::string &Error);

// the model of a pole: its file, in models/, and where the conductors are fixed on it, in the axes of the pole
struct PoleModelFile
{
	std::string file;
	std::vector<glm::dvec3> fixings;
};

// the model of the pole, made from the catalogue of the game data (data/powerline_catalog.txt) into
// models/generated/powerline/ when it isn't there yet; the same pole asked for again in a session is the same model at once.
// The file empty, and Error set, when the pole can't be made
PoleModelFile PoleModel(powerline::PoleSpec const &Spec, std::string &Error);

class powerpole_node : public powerline_entry
{
  public:
	explicit powerpole_node(scene::node_data const &Nodedata);

	// the pole as it is read (powerline::ReadPole(), the loader of the records), or the error of its reading, told as of Place:
	// false when the entry is broken, its reason in the log
	bool ImportFrom(powerline::PoleEntry const &Pole, std::string_view Error, std::string_view Place);
	powerline::PoleEntry const &Definition() const
	{
		return entry;
	}
	// replaces the pole; Show() puts the new definition on its model
	void Define(powerline::PoleEntry const &Pole);
	// shows the model of the pole as the pole is defined: makes the instance the first time, refits it after Define().
	// The instance is named as the pole, so that a lights event naming the pole switches its lamps. It's made as the pole
	// is read, before the events of the scenery look for their targets, and it lives as long as the pole does
	void Show();
	// hides the instance; it isn't deleted, so the events bound to it keep their target
	void Hide();
	TAnimModel *Model() const
	{
		return model;
	}
	// the fixing of a conductor on the pole nearest to Point, in the scenery; nullopt when the pole has no model or no fittings
	std::optional<glm::dvec3> NearestFixing(glm::dvec3 const &Point) const;
	// all the fixings of the conductors on the pole, in the scenery, in the order of its model; empty when it has no model
	// or no fittings
	std::vector<glm::dvec3> Fixings() const;

  private:
	float radius_() const override;
	void serialize_(std::ostream &Output) const override;
	void deserialize_(std::istream &Input) override;
	void export_as_text_(std::ostream &Output) const override;
	bool fileOfModel();
	void makeInstance();
	void refitInstance();
	void setLights() const;

	powerline::PoleEntry entry;
	PoleModelFile made; // the one PoleModel() gives for the entry
	TAnimModel *model{nullptr};
};

// the poles show their models as they're read (state_serializer::deserialize_node), so the table needs nothing more
class powerpole_table : public basic_table<powerpole_node>
{
};
