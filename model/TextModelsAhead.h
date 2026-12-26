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
#include "utilities/Logs.h"

#include <memory>
#include <string>
#include <vector>

// a text model a worker thread parsed ahead of the load (TModel3d::ParseAhead()): what it logged, and the materials its submodels name,
// for the thread which loads it to log and fetch at the same points of the parse
struct ParsedTextModel {
	struct material {
		std::size_t logged; // the lines logged before the material was named
		TSubModel *submodel;
		std::string name;
	};
	std::unique_ptr<TModel3d> model;
	std::vector<RecordedLog> logs;
	std::vector<material> materials;
};

// the text models (.t3d without an .e3d) a scenery and the .mmd files of its vehicles name, parsed by worker threads while it loads, on
// all the processors but the one which loads it: the scenery is read ahead by a thread of its own for the names
namespace text_models_ahead {

// starts reading the scenery ahead and parsing what it names; what a previous load left goes first
void Start(std::string const &Scenery);
// the load is over: what wasn't taken goes
void Stop();
// the model of the text file parsed ahead, waited for while a worker parses it; none if it wasn't, for the caller to parse it
std::unique_ptr<ParsedTextModel> Take(std::string const &File, bool Dynamic);

} // namespace text_models_ahead
