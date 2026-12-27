/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

/*
    MaSzyna EU07 locomotive simulator component
    Copyright (C) 2004  Maciej Czapkiewicz and others

*/

#include "stdafx.h"
#include "world/TractionPower.h"
#include "scene/exactplaces.h"

#include "utilities/parser.h"
#include "world/TractionReading.h"
#include "utilities/Logs.h"
#include <format>

//---------------------------------------------------------------------------

TTractionPowerSource::TTractionPowerSource( scene::node_data const &Nodedata ) : basic_node( Nodedata ) {}
// legacy constructor

void TTractionPowerSource::Init(double const u, double const i)
{ // ustawianie zasilacza przy braku w scenerii
    NominalVoltage = u;
    VoltageFrequency = 0;
    MaxOutputCurrent = i;
};

bool TTractionPowerSource::Load(cParser *parser) {

    // the words of the statement, read as the check of the records of the world source reads them (world/TractionReading.h)
    traction_reading::PowerSource source;
    static_cast<void>( traction_reading::ReadPowerSource( *parser, source ) );
    Load( source );
    return true;
}

void TTractionPowerSource::Load(traction_reading::PowerSource const &source) {

    m_area.center = source.location;
    NominalVoltage = source.voltage;
    VoltageFrequency = source.frequency;
    InternalRes = source.resistance;
    MaxOutputCurrent = source.current;
    FastFuseTimeOut = source.fastFuseTime;
    FastFuseRepetition = source.fastFuseRepetition;
    SlowFuseTimeOut = source.slowFuseTime;

    if( source.mode == "recuperation" ) {
        Recuperation = true;
    }
    else if( source.mode == "section" ) {
        // odłącznik sekcyjny
        // nie jest źródłem zasilania, a jedynie informuje o prądzie odłączenia sekcji z obwodu
        bSection = true;
    }

    if( InternalRes < 0.1 ) {
        // coś mała ta rezystancja była...
        // tak około 0.2, wg
        // http://www.ikolej.pl/fileadmin/user_upload/Seminaria_IK/13_05_07_Prezentacja_Kruczek.pdf
		InternalRes = 0.2;
	}
}

bool TTractionPowerSource::Update(double dt)
{ // powinno być wykonane raz na krok fizyki
  // iloczyn napięcia i admitancji daje prąd
    if( FastFuse || SlowFuse ) {
        TotalCurrent = 0.0;
    }
	if (TotalCurrent > MaxOutputCurrent) {

        FastFuse = true;
        FuseCounter += 1;
        if (FuseCounter > FastFuseRepetition) {

            SlowFuse = true;
            ErrorLog( std::format( "Power overload: \"{}\" disabled for {:f}s", m_name, SlowFuseTimeOut ) );
        }
        else {
            ErrorLog( std::format( "Power overload: \"{}\" disabled for {:f}s", m_name, FastFuseTimeOut ) );
        }

        FuseTimer = 0;
    }
    if (FastFuse || SlowFuse)
    { // jeśli któryś z bezpieczników zadziałał
        TotalAdmitance = 0;
        FuseTimer += dt;
        if (!SlowFuse)
        { // gdy szybki, odczekać krótko i załączyć
            if (FuseTimer > FastFuseTimeOut)
                FastFuse = false;
        }
        else if (FuseTimer > SlowFuseTimeOut)
        {
            SlowFuse = false;
            FuseCounter = 0; // dajemy znów szansę
        }
    }
    TotalPreviousAdmitance = TotalAdmitance; // używamy admitancji z poprzedniego kroku
    if (TotalPreviousAdmitance == 0.0)
        TotalPreviousAdmitance = 1e-10; // przynajmniej minimalna upływność
    TotalAdmitance = 1e-10; // a w aktualnym kroku sumujemy admitancję
    return true;
};

std::vector<double> TTractionPowerSource::state() const {

    return { NominalVoltage, TotalCurrent, TotalAdmitance, TotalPreviousAdmitance, OutputVoltage,
             FastFuse ? 1.0 : 0.0, SlowFuse ? 1.0 : 0.0, FuseTimer, static_cast<double>( FuseCounter ) };
}

void TTractionPowerSource::state( std::vector<double> const &State ) {

    // a list of another length comes from a build which keeps other things
    if( State.size() != 9 ) { return; }
    NominalVoltage = State[ 0 ];
    TotalCurrent = State[ 1 ];
    TotalAdmitance = State[ 2 ];
    TotalPreviousAdmitance = State[ 3 ];
    OutputVoltage = State[ 4 ];
    FastFuse = State[ 5 ] != 0.0;
    SlowFuse = State[ 6 ] != 0.0;
    FuseTimer = State[ 7 ];
    FuseCounter = static_cast<int>( State[ 8 ] );
}

double TTractionPowerSource::CurrentGet(double res)
{ // pobranie wartości prądu przypadającego na rezystancję (res)
    // niech pamięta poprzednią admitancję i wg niej przydziela prąd
    if (SlowFuse || FastFuse)
    { // czekanie na zanik obciążenia sekcji
        if (res < 100.0) // liczenie czasu dopiero, gdy obciążenie zniknie
            FuseTimer = 0;
        return 0;
    }
	if (res > 0 || (res < 0 && (Recuperation || true)))
		TotalAdmitance += 1.0 / res; // połączenie równoległe rezystancji jest równoważne sumie admitancji
	float NomVolt = TotalPreviousAdmitance < 0 ? static_cast<float>(NominalVoltage * 1.083) : static_cast<float>(NominalVoltage);
	TotalCurrent = TotalPreviousAdmitance != 0.0 ?
		NomVolt / (InternalRes + 1.0 / TotalPreviousAdmitance) :
		0.0; // napięcie dzielone przez sumę rezystancji wewnętrznej i obciążenia
	OutputVoltage = NomVolt - InternalRes * TotalCurrent; // napięcie na obciążeniu
	return TotalCurrent / (res * TotalPreviousAdmitance); // prąd proporcjonalny do udziału (1/res)
    // w całkowitej admitancji
};

void TTractionPowerSource::PowerSet(TTractionPowerSource *ps)
{ // wskazanie zasilacza w obiekcie sekcji
    if (!psNode[0])
        psNode[0] = ps;
    else if (!psNode[1])
        psNode[1] = ps;
    // else ErrorLog("nie może być więcej punktów zasilania niż dwa");
};

// serialize() subclass details, sends content of the subclass to provided stream
void
TTractionPowerSource::serialize_( std::ostream &Output ) const {

    // TODO: implement
}

// deserialize() subclass details, restores content of the subclass from provided stream
void
TTractionPowerSource::deserialize_( std::istream &Input ) {

    // TODO: implement
}

// export() subclass details, sends basic content of the class in legacy (text) format to provided stream
void
TTractionPowerSource::export_as_text_( std::ostream &Output ) const {
    // header
    Output << "tractionpowersource ";
    // placement
    {
        scene::exact_places const exact { Output };
        Output << location().x << ' ' << location().y << ' ' << location().z << ' ';
    }
    // basic attributes
    Output
        << NominalVoltage << ' '
        << VoltageFrequency << ' '
        << InternalRes << ' '
        << MaxOutputCurrent << ' '
        << FastFuseTimeOut << ' '
        << FastFuseRepetition << ' '
        << SlowFuseTimeOut << ' ';
    // optional attributes
    if( true == Recuperation ) {
        Output << "recuperation ";
    }
    if( true == bSection ) {
        Output << "section ";
    }
    // footer
    Output
        << "end"
        << "\n";
}



// legacy method, calculates changes in simulation state over specified time
void
powergridsource_table::update( double const Deltatime ) const {

    for( auto *powersource : m_items ) {
        powersource->Update( Deltatime );
    }
}

//---------------------------------------------------------------------------
