/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "utilities/Classes.h"

class AirCoupler
{
private:
    TSubModel *ModelOn;
    TSubModel *ModelOff;
    TSubModel *ModelxOn;
    bool On;
    bool xOn;
    void Update();

public:
    AirCoupler();
    ~AirCoupler();
    ///Reset members.
    void Clear();
    ///Looks for submodels.
    void Init(std::string const &asName, TModel3d const *Model);
    ///Loads info about coupler.
    void Load(cParser *Parser, TModel3d const *Model);
    int GetStatus() const;
    // the submodel shown when it's on (a lamp lit); none when it has none
    TSubModel const *PartOn() const { return ModelOn; }
    // whether the submodel is one of those the coupler shows
    bool is_part(TSubModel const *Submodel) const
    {
        return (Submodel != nullptr) && ((Submodel == ModelOn) || (Submodel == ModelOff) || (Submodel == ModelxOn));
    }
    inline void TurnOn() ///Turns on straight coupler.
    {
        On = true;
        xOn = false;
        Update();
    };
    inline void TurnOff() ///Turns on disconnected coupler.
    {
        On = false;
        xOn = false;
        Update();
    };
    inline void TurnxOn() ///Turns on slanted coupler.
    {
        On = false;
        xOn = true;
        Update();
    };

    // if the xOn model is missing, activate plain On instead
    inline void TurnxOnWithOnAsFallback()
    {
        if (ModelxOn != nullptr) {
            On = false;
            xOn = true;
            Update();
        }
        else {
            TurnOn();
        }
    };
    // a lamp lit: dimmed with its xOn model, or with the plain On one when that is missing
    inline void TurnOnDimmed( bool const Dimmed )
    {
        if( Dimmed ) {
            TurnxOnWithOnAsFallback();
        }
        else {
            TurnOn();
        }
    };
    // if the xOn model is missing, activate plain Off instead
    inline void TurnxOnWithOffAsFallback()
    {
        if (ModelxOn != nullptr) {
            On = false;
            xOn = true;
            Update();
        }
        else {
            TurnOff();
        }
    };
    inline bool Active() const
    {
        return ModelOn != nullptr || ModelxOn != nullptr;
    };
};

