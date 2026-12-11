/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

// the conversion of a model loaded from E3D or T3D into EU07M, and the -eu07m commands of the program

#include "model/eu07m/eu07m_model.h"

#include <string>
#include <vector>

class TModel3d;

namespace eu07m {

// the EU07M form of the loaded model, its geometry taken from the renderer's banks (as SaveToBinFile does). the name index
// and the bounds are filled in; the source hash is left to the caller. the faults of the source found on the way, which
// leave the result invalid, are added to Faults, each naming its submodel
model convert(TModel3d &Source, std::vector<std::string> &Faults);

// the EU07M file of the loaded model written beside the file it was loaded from (its .e3d, or else its .t3d), as the convert
// command writes it. returns the path of the file written, or empty with Error saying why
std::string import_model(TModel3d &Source, std::string &Error);

// the -eu07m commands: convert, dump, validate. returns the exit code of the program
int run_command_line(int Argc, char *Argv[]);

} // namespace eu07m
