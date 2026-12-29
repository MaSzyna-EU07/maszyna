/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/scenerychunks.h"

#include "model/AnimModel.h"
#include "model/Model3d.h"
#include "utilities/utilities.h"

#include <string>

// which model instances the tiles of the surroundings keep (simulation/scenerychunks.h), apart from the chunks themselves so that the tests
// of the instances (tests/engine) check them

namespace simulation {

bool plain_model( TAnimModel const &Instance ) {

    return Instance.Model() != nullptr
        && Instance.Model()->smoke_sources().empty()
        && ToLower( Instance.Model()->NameGet() ).find( "peron" ) == std::string::npos;
}

bool surroundings_instance( TAnimModel const &Instance ) {

    return Instance.name().empty() && plain_model( Instance ) && Instance.surroundings().has_value();
}

bool tile_instance( TAnimModel const &Instance ) {

    return plain_model( Instance ) && Instance.surroundings().has_value();
}

bool named_surroundings_instance( TAnimModel const &Instance ) {

    return false == Instance.name().empty() && plain_model( Instance ) && Instance.surroundings().has_value();
}

bool SettleParts( TAnimModel const &Instance ) {

    auto waits { false };
    for( auto const &part : Instance.Animations() ) {
        if( false == part->InMovement() ) { continue; }
        if( part->Event() != nullptr ) {
            waits = true;
            continue;
        }
        part->Finish();
    }
    return waits;
}

} // namespace simulation
