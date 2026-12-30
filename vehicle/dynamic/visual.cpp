/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/
/*
    MaSzyna EU07 locomotive simulator
    Copyright (C) 2001-2004  Marcin Wozniak, Maciej Czapkiewicz and others

*/

// how a vehicle shows: its model, its sway and its shake

#include "stdafx.h"
#include "vehicle/DynObj.h"
#include "physics/vehicle.h"
#include "vehicle/lightsprogrammer.h"
#include "simulation/simulation.h"
#include "simulation/blackboxrecorder.h"
#include "rendering/lightarray.h"
#include "vehicle/Camera.h"
#include "vehicle/Train.h"
#include "vehicle/odometer.h"
#include <string_view>
#include "vehicle/pulleemode.h"
#include "vehicle/Driver.h"
#include <algorithm>
#include <chrono>
#include <cmath>
#include <format>
#include <random>
#include <iterator>
#include <numbers>
#include <optional>
#include <unordered_set>
#include <utility>
#include <vector>
#include "utilities/Globals.h"
#include "utilities/Timer.h"
#include "utilities/workerpool.h"
#include "utilities/Logs.h"
#include "utilities/glmHelpers.h"
#include "Console/Console.h"
#include "world/Traction.h"
#include "world/RailJoints.h"
#include "audio/sound.h"
#include "model/MdlMngr.h"
#include "model/Model3d.h"
#include "vehicle/doorwings.h"
#include "vehicle/driverfigure.h"
#include "rendering/renderer.h"
#include "editor/editorTerrainStreamer.hpp"
#include "application/uitranscripts.h"
#include "input/messaging.h"
#include "application/application.h"
#include "vehicle/dynamic/internal.h"
#include "world/RailClatter.h"


void TDynamicObject::ABuSetModelShake(glm::dvec3 mShake)
{
    modelShake = mShake;
};

namespace {

// the coupler, or the adapter of an end which isn't coupled. returns: whether any was shown
// display _on if connected with another vehicle and the coupling owner (render flag)
// display _xon if connected with another vehicle and not the coupling owner
// display _xon if not connected, but equipped with coupling adapter
// display _off if not connected, not equipped with coupling adapter or if _xon model is missing
bool turn_coupler( AirCoupler &Model, TCoupling const &Coupler ) {

    if( Coupler.CouplingFlag.HasAll( Coupling::coupler ) && Coupler.Render ) {
        Model.TurnOn();
        return true;
    }
    if( Coupler.CouplingFlag.HasAll( Coupling::coupler ) || Coupler.has_adapter() ) {
        Model.TurnxOnWithOffAsFallback();
        return true;
    }
    return false;
}

// the hose the way SetPneumatic() found it to lie
void turn_hose( AirCoupler &Model, AirCoupler &Reversed, char const Layout ) {

    switch( Layout ) {
        case 1:
            Model.TurnOn();
            break;
        case 2:
            Model.TurnxOn();
            break;
        case 3:
            Reversed.TurnxOn();
            break;
        case 4:
            Reversed.TurnOn();
            break;
        default:
            break;
    }
}

// the hose of the vehicle the coupling is drawn with, or that of the other one
void turn_hose_by_owner( AirCoupler &Model, AirCoupler &Reversed, bool const Owner ) {

    if( Owner ) { Model.TurnOn(); }
    else        { Reversed.TurnOn(); }
}

void turn_lamp( AirCoupler &Lamp, bool const Dimmed ) {

    if( Dimmed ) { Lamp.TurnxOnWithOnAsFallback(); }
    else         { Lamp.TurnOn(); }
}

} // namespace

// przewody powietrzne, yB: decyzja na podstawie polaczen w t3d
void
TDynamicObject::show_hoses() {

    SetPneumatic(false, false); // wczytywanie z t3d ulozenia wezykow
    SetPneumatic(true, false); // i zapisywanie do zmiennej
    SetPneumatic(true, true); // ktore z nich nalezy
    SetPneumatic(false, true); // wyswietlic w tej klatce

    if( physics->Couplers[ VehicleEnd::front ].CouplingFlag.HasAll( Coupling::brakeHose ) ) {
        turn_hose( btCPneumatic1, btCPneumatic1r, cp1 );
        btnOn = true;
    }
    if( physics->Couplers[ VehicleEnd::rear ].CouplingFlag.HasAll( Coupling::brakeHose ) ) {
        turn_hose( btCPneumatic2, btCPneumatic2r, cp2 );
        btnOn = true;
    }
    // przewody zasilajace, j.w. (yB)
    if( physics->Couplers[ VehicleEnd::front ].CouplingFlag.HasAll( Coupling::mainHose ) ) {
        turn_hose( btPneumatic1, btPneumatic1r, sp1 );
        btnOn = true;
    }
    if( physics->Couplers[ VehicleEnd::rear ].CouplingFlag.HasAll( Coupling::mainHose ) ) {
        turn_hose( btPneumatic2, btPneumatic2r, sp2 );
        btnOn = true;
    }
}

// po staremu ABu'oewmu: przewody powietrzne, ABu: decyzja czy rysowac tylko na podstawie 'render'
void
TDynamicObject::show_hoses_by_owner() {
    using enum VehicleEnd;
    using enum Coupling;

    if( physics->Couplers[ front ].CouplingFlag.HasAll( brakeHose ) ) {
        turn_hose_by_owner( btCPneumatic1, btCPneumatic1r, physics->Couplers[ front ].Render );
        btnOn = true;
    }
    if( physics->Couplers[ rear ].CouplingFlag.HasAll( brakeHose ) ) {
        turn_hose_by_owner( btCPneumatic2, btCPneumatic2r, physics->Couplers[ rear ].Render );
        btnOn = true;
    }
    // zasilajace
    if( physics->Couplers[ front ].CouplingFlag.HasAll( mainHose ) ) {
        turn_hose_by_owner( btPneumatic1, btPneumatic1r, physics->Couplers[ front ].Render );
        btnOn = true;
    }
    if( physics->Couplers[ rear ].CouplingFlag.HasAll( mainHose ) ) {
        turn_hose_by_owner( btPneumatic2, btPneumatic2r, physics->Couplers[ rear ].Render );
        btnOn = true;
    }
}

// uginanie zderzakow
void
TDynamicObject::move_buffers() const {

    for (int i = 0; i < 2; ++i) {

        if( physics->Couplers[ i ].has_adapter() ) {
            // HACK: if there's coupler adapter on this side, we presume there's additional distance put between vehicles
            // which prevents buffers from clashing against each other (or the other vehicle doesn't have buffers to begin with)
            continue;
        }

        auto const dist { safe_clamp( physics->Couplers[ i ].Dist / 2.0, -physics->Couplers[ i ].DmaxB, 0.0 ) };

        if( dist >= 0.0 ) { continue; }

        if( smBuforLewy[ i ] ) {
            smBuforLewy[ i ]->SetTranslate( glm::vec3( dist, 0, 0 ) );
        }
        if( smBuforPrawy[ i ] ) {
            smBuforPrawy[ i ]->SetTranslate( glm::vec3( dist, 0, 0 ) );
        }
    }
}

// what is seen from up to 50 m: the shake of the body, the bogies, the couplers, the hoses and the buffers
void
TDynamicObject::show_near_parts() {

    // ABu290105: rzucanie pudlem
    // te animacje wymagają bananów w modelach!
    mdModel->GetSMRoot()->SetTranslate(modelShake);
    if (mdKabina)
        mdKabina->GetSMRoot()->SetTranslate(modelShake);
    if (mdLoad)
        mdLoad->GetSMRoot()->SetTranslate(modelShake + vFloor);
    if (mdLowPolyInt)
        mdLowPolyInt->GetSMRoot()->SetTranslate(modelShake);
    // ABu: koniec rzucania
    // ABu011104: liczenie obrotow wozkow
    ABuBogies();
    // Mczapkie-100402: rysowanie lub nie - sprzegow
    // ABu-240105: Dodatkowy warunek: if (...).Render, zeby rysowal tylko jeden z polaczonych sprzegow
    if( turn_coupler( btCoupler1, physics->Couplers[ VehicleEnd::front ] ) ) {
        btnOn = true;
    }
    if( turn_coupler( btCoupler2, physics->Couplers[ VehicleEnd::rear ] ) ) {
        btnOn = true;
    }
    if( Global.bnewAirCouplers ) { show_hoses(); }
    else                         { show_hoses_by_owner(); }
    move_buffers();
}

// sygnaly konca pociagu: one model of Both, or one for each lamp
void
TDynamicObject::show_end_signals( VehicleEnd const End, TButton &Both, TButton &Left, TButton &Right, bool const Off ) {

    if( Both.Active() ) {
        if( TestFlag( physics->LitLights()[ End ], light::redmarker_left | light::redmarker_right ) ) {
            Both.Turn( true );
            btnOn = true;
        }
        return;
    }
    if( TestFlag( physics->LitLights()[ End ], light::redmarker_left ) && !Off ) {
        Left.Turn( true );
        btnOn = true;
    }
    if( TestFlag( physics->LitLights()[ End ], light::redmarker_right ) && !Off ) {
        Right.Turn( true );
        btnOn = true;
    }
}

// rysowanie figurki mechanika
void
TDynamicObject::show_driver_figure() {

    // a player driving a vehicle with a single desk is seen facing the selected direction of travel, as the AI
    // is, which changes the cab instead (eu07/maszyna#535)
    auto const followsdirection {
        Global.DriverFigureFollowsDirection
     && SingleDesk
     && false == Mechanik->AIControllFlag() };
    auto const figure { driver_figure::shown( physics->CabOccupied(), physics->DirAbsolute, followsdirection ) };
    btMechanik1.Turn( figure > 0 );
    btMechanik2.Turn( figure < 0 );
    if( figure != 0 ) {
        btnOn = true;
    }
}

// what is seen from up to 400 m: the animations and the parts turned on and off
void
TDynamicObject::show_parts( double const ObjSqrDist ) {

    for( auto &animation : pAnimations ) {
        // wykonanie kolejnych animacji
        if( ObjSqrDist < animation.fMaxDist
         && animation.yUpdate ) {
            // jeśli zdefiniowana funkcja aktualizacja animacji (położenia submodeli
            animation.yUpdate( &animation );
        }
    }
    update_slottedlevers();

    if( mdModel != nullptr
     && ObjSqrDist < 50 * 50 ) {
        show_near_parts();
    }

    // Winger 160204 - podnoszenie pantografow

    // przewody sterowania ukrotnionego
    if (physics->Couplers[0].CouplingFlag.HasAll(Coupling::control))
    {
        btCCtrl1.Turn( true );
        btnOn = true;
    }
    if (physics->Couplers[1].CouplingFlag.HasAll(Coupling::control))
    {
        btCCtrl2.Turn( true );
        btnOn = true;
    }
    // McZapkie-181103: mostki przejsciowe
    if (physics->Couplers[0].CouplingFlag.HasAll(Coupling::gangway))
    {
        btCPass1.Turn( true );
        btnOn = true;
    }
    if (physics->Couplers[1].CouplingFlag.HasAll(Coupling::gangway))
    {
        btCPass2.Turn( true );
        btnOn = true;
    }
    if( physics->lowVoltage.Is24vAvailable() || physics->lowVoltage.Is110vAvailable() ) {
        show_end_signals( VehicleEnd::front, m_endsignals1, m_endsignal13, m_endsignal12, HeadlightsAoff );
        show_end_signals( VehicleEnd::rear, m_endsignals2, m_endsignal23, m_endsignal22, HeadlightsBoff );
    }
    // tablice blaszane:
    if (TestFlag(physics->LitLights()[VehicleEnd::front], light::rearendsignals)) {
        m_endtab1.Turn( true );
        btnOn = true;
    }
    if (TestFlag(physics->LitLights()[VehicleEnd::rear], light::rearendsignals)) {
        m_endtab2.Turn( true );
        btnOn = true;
    }
    // destination signs
    update_destinations();
    // else btEndSignalsTab2.TurnOff();
    // McZapkie-181002: krecenie wahaczem (korzysta z kata obrotu silnika)
    for( auto *lever : smWahacze ) {
        if( lever != nullptr && iAnimType[ANIM_LEVERS] != 0 ) {
            lever->SetRotate( float3( 1, 0, 0 ), static_cast<float>( fWahaczeAmp * cos( physics->eAngle() ) ) );
        }
    }

    // cooling shutters
    // NOTE: shutters display _on state when they're closed, _off otherwise
    if( true == physics->diesel.heat.water.config.shutters
     && false == physics->diesel.heat.zaluzje1 ) {
        btShutters1.Turn( true );
        btnOn = true;
    }
    if( true == physics->diesel.heat.water_aux.config.shutters
     && false == physics->diesel.heat.zaluzje2 ) {
        btShutters2.Turn( true );
        btnOn = true;
    }

    // only external models ( external_only_on / external_only_off )
    btExteriorOnly.Turn( !bDisplayCab ); // display only when cab is not rendered

    if( false == bDisplayCab // edge case, lowpoly may act as a stand-in for the hi-fi cab, so make sure not to show the driver when inside
     && Mechanik != nullptr
     && Mechanik->action() != TAction::actSleep ) {
        show_driver_figure();
    }
}

// sygnały czoła pociagu
//Ra: wyświetlamy bez ograniczeń odległości, by były widoczne z daleka
void
TDynamicObject::show_headlights() {

    auto const setlamp { [this]( AirCoupler &Lamp, VehicleEnd const End, int const Headlight, bool const Off ) {
        if( TestFlag( physics->LitLights()[ End ], Headlight ) && !Off ) {
            turn_lamp( Lamp, DimHeadlights );
            btnOn = true;
        } } };
    // the upper headlamp stays lit with the high beams on, unless the vehicle has an upper high beam to take its place
    setlamp( m_headlamp13, VehicleEnd::front, light::headlight_left, HeadlightsAoff || HighBeamLights );
    setlamp( m_headlamp11, VehicleEnd::front, light::headlight_upper, HeadlightsAoff || ( HighBeamLights && m_highbeam11.Active() ) );
    setlamp( m_headlamp12, VehicleEnd::front, light::headlight_right, HeadlightsAoff || HighBeamLights );
    setlamp( m_headlamp23, VehicleEnd::rear, light::headlight_left, HeadlightsBoff || HighBeamLights );
    setlamp( m_headlamp21, VehicleEnd::rear, light::headlight_upper, HeadlightsBoff || ( HighBeamLights && m_highbeam21.Active() ) );
    setlamp( m_headlamp22, VehicleEnd::rear, light::headlight_right, HeadlightsBoff || HighBeamLights );
    // auxiliary lights
    setlamp( m_headsignal13, VehicleEnd::front, light::auxiliary_left, HeadlightsAoff );
    setlamp( m_headsignal12, VehicleEnd::front, light::auxiliary_right, HeadlightsAoff );
    setlamp( m_headsignal23, VehicleEnd::rear, light::auxiliary_left, HeadlightsBoff );
    setlamp( m_headsignal22, VehicleEnd::rear, light::auxiliary_right, HeadlightsBoff );

    // logika dlugich: a high beam takes the place of the headlamp of its side, lit by the same light
    auto const sethighbeam { [this]( AirCoupler &Lamp, VehicleEnd const End, int const Headlight ) {
        auto const isoff { End == VehicleEnd::front ? HeadlightsAoff : HeadlightsBoff };
        if( HighBeamLights && !isoff && TestFlag( physics->LitLights()[ End ], Headlight ) ) {
            Lamp.TurnOnDimmed( DimHeadlights );
            btnOn = true;
        }
        else {
            Lamp.TurnOff();
        } } };
    sethighbeam( m_highbeam11, VehicleEnd::front, light::headlight_upper );
    sethighbeam( m_highbeam12, VehicleEnd::front, light::headlight_right );
    sethighbeam( m_highbeam13, VehicleEnd::front, light::headlight_left );
    sethighbeam( m_highbeam21, VehicleEnd::rear, light::headlight_upper );
    sethighbeam( m_highbeam22, VehicleEnd::rear, light::headlight_right );
    sethighbeam( m_highbeam23, VehicleEnd::rear, light::headlight_left );
}

// interior light levels
void
TDynamicObject::update_section_lights() const {

    auto sectionlightcolor { glm::vec4( 1.f ) };
    bool cabsection{ true };
    for( auto const &section : Sections ) {
        if( cabsection ) {
            // check whether we're still processing cab sections
            auto const &sectionname { section.compartment->pName };
			cabsection &= sectionname.size() >= 4 && sectionname.starts_with("cab");
        }
        // GE#630: add cablight devices
        auto const sectionlightlevel { section.light_level * ( cabsection ? 1.0f : physics->CompartmentLights.intensity ) };
        sectionlightcolor = glm::vec4(
            sectionlightlevel == 0.f || Global.fLuminance > section.compartment->fLight ?
		                                  glm::vec3(240.f / 255.f) : // TBD: save and restore initial submodel diffuse instead of enforcing one?
		                                  InteriorLight, // GE#630: per-compartment (type) light color
            sectionlightlevel );
        section.compartment->SetLightLevel( sectionlightcolor, true );
        if( section.load != nullptr ) {
            section.load->SetLightLevel( sectionlightcolor, true );
        }
    }
}

// load chunks visibility
void
TDynamicObject::update_load_chunks() const {

    for( auto const &section : Sections ) {
        // section isn't guaranteed to have load model, so check that first
        if( section.load == nullptr ) { continue; }
        section.load->iVisible = section.load_chunks_visible > 0;
        // if the section root isn't visible we can skip meddling with its children
        if( false == section.load->iVisible ) { continue; }
        // if the section root is visible set the state of section chunks
        auto *sectionchunk { section.load->ChildGet() };
        auto visiblechunkcount { section.load_chunks_visible };
        while( sectionchunk != nullptr ) {
            sectionchunk->iVisible = visiblechunkcount > 0;
            --visiblechunkcount;
            sectionchunk = sectionchunk->NextGet();
        }
    }
}

// driver cabs visibility
void
TDynamicObject::update_cab_visibility() const {

    for( int cabidx = 0; cabidx < LowPolyIntCabs.size(); ++cabidx ) {
        if( LowPolyIntCabs[ cabidx ] == nullptr ) { continue; }
        LowPolyIntCabs[ cabidx ]->iVisible = mdKabina == nullptr // there's no hi-fi cab
         || bDisplayCab == false // we're in external view
         || simulation::Train == nullptr // not a player-driven vehicle, implies external view
         || simulation::Train->Dynamic() != this // not a player-driven vehicle, implies external view
         // internal view: all cabs sharing the model are hidden, otherwise hide occupied cab and show others
         || ( false == JointCabs && simulation::Train->iCabn != cabidx );
    }
}

// ABu 29.01.05 przeklejone z render i renderalpha: *********************
void TDynamicObject::ABuLittleUpdate(double ObjSqrDist)
{ // ABu290105: pozbierane i uporzadkowane powtarzajace
    // sie rzeczy z Render i RenderAlpha
    // dodatkowy warunek, if (ObjSqrDist<...) zeby niepotrzebnie nie zmianiec w
    // obiektach,
    // ktorych i tak nie widac
    // NBMX wrzesien, MC listopad: zuniwersalnione
    btnOn = false; // czy przywrócić stan domyślny po renderowaniu

    // the submodels set below are shared with whatever else is drawn with the same models
    for( auto *model : { mdModel, mdLoad, mdLowPolyInt, mdKabina } ) {
        if( model != nullptr ) {
            model->StateSet();
        }
    }
    for( auto *model : mdAttachments ) {
        if( model != nullptr ) {
            model->StateSet();
        }
    }

    if (mdLoad && vFloor.z > 0.0) // tymczasowo ładunek na poziom podłogi
        mdLoad->GetSMRoot()->SetTranslate(modelShake + vFloor);

    // model jest współdzielony przez pojazdy, a pora roku może się zmienić w trakcie symulacji
    if (Global.UpdateMaterials)
        on_season_update();

    if (ObjSqrDist < 400 * 400 ) // gdy bliżej niż 400m
    {
        show_parts( ObjSqrDist );
    }

    if( physics->lowVoltage.Is24vAvailable() || physics->lowVoltage.Is110vAvailable() ) {
        show_headlights();
    }
    // the parts the editor holds, over what the vehicle has set
    if( apply_held_parts() ) {
        btnOn = true;
    }
    update_section_lights();
    update_load_chunks();
    update_cab_visibility();
    // a load lying on more than one wagon, bent along the row
    updateContinuousLoad();
    // the parts the editor shows moving, over what the vehicle has set
    editorPoses.Apply();
}

void
TDynamicObject::update_shake( double const Timedelta ) {

    ShakeStateBefore = ShakeState;
    // Ra: mechanik powinien być telepany niezależnie od pozycji pojazdu
    // Ra: trzeba zrobić model bujania głową i wczepić go do pojazdu

    // Ra: tu by się przydało uwzględnić rozkład sił:
    // - na postoju horyzont prosto, kabina skosem
    // - przy szybkiej jeździe kabina prosto, horyzont pochylony

    // McZapkie: najpierw policzę pozycję w/m kabiny

    // ABu: rzucamy kabina tylko przy duzym FPS!
    // Mala histereza, zeby bez przerwy nie przelaczalo przy FPS~17
    // Granice mozna ustalic doswiadczalnie. Ja proponuje 14:20
    if( Global.iSlowMotion == 0 ) { // musi być pełna prędkość

        glm::dvec3 shakevector;
        if( ( physics->EngineType == TEngineType::DieselElectric
           || physics->EngineType == TEngineType::DieselEngine )
         && std::abs( physics->enrot ) > 0.0 ) {
            // engine vibration
            shakevector.x +=
                std::sin(physics->eAngle() * 4.0) * Timedelta *
			                 EngineShake.scale
                // fade in with rpm above threshold
                * std::clamp(
                    ( physics->enrot - EngineShake.fadein_offset ) * EngineShake.fadein_factor,
                    0.0, 1.0 )
                // fade out with rpm above threshold
                * std::lerp(
                    1.0, 0.0,
                    std::clamp(
                        ( physics->enrot - EngineShake.fadeout_offset ) * EngineShake.fadeout_factor,
                        0.0, 1.0 ) );
        }

        if( HuntingShake.fadein_begin > 0.f
         && true == physics->TruckHunting() ) {
            // hunting oscillation
            HuntingAngle = static_cast<float>( clamp_circular( HuntingAngle + 4.0 * HuntingShake.frequency * Timedelta * physics->Vel, 360.0 ) );
            auto const huntingamount =
                std::lerp(
                    0.0, 1.0,
                    std::clamp(
                        ( physics->Vel - HuntingShake.fadein_begin ) / ( HuntingShake.fadein_end - HuntingShake.fadein_begin ),
                        0.0, 1.0 ) );
            shakevector.x +=
                std::sin(glm::radians(HuntingAngle)) * Timedelta * HuntingShake.scale
                * huntingamount;
            IsHunting = huntingamount > 0.025;
        }

		if (FreeFlyModeFlag)
            shakevector *= 0;

        auto const iVel { std::min( GetVelocity(), 150.0 ) };
        // an uneven track shakes the cab by itself, in place of the sway drawn from the curve and the jolts drawn at random, as far as it does
        auto const replaced { track_uneven::replaced_shake( MyTrack != nullptr ? MyTrack->uneven_underway() : track_uneven::amounts {} ) };
        if( iVel > 0.5 ) {
            // acceleration-driven base shake
			shakevector += glm::dvec3(
                replaced.sway ? 0.0 : -physics->AccN() * Timedelta * 5.0 * Global.ShakingMultiplierRL, // highlight side sway
                -physics->AccVert() * Timedelta * Global.ShakingMultiplierUD,
                -physics->AccSVBased() * Timedelta * 1.5 * Global.ShakingMultiplierBF); // accent acceleration/deceleration
            // unevenness of the track under the outer axles
            auto const ride { 0.5 * ( Axle0.UnevenBend() + Axle1.UnevenBend() ) * ( physics->V() * physics->V() ) };
            shakevector += glm::dvec3(
                -glm::dot( ride, vLeft ) * Timedelta * 5.0 * Global.ShakingMultiplierRL,
                -ride.y * Timedelta * Global.ShakingMultiplierUD,
                0.0 );
        }

        auto shake { 1.25 * ShakeSpring.ComputateForces( shakevector, ShakeState.offset ) };

        if( false == replaced.jolts && LocalRandom( iVel ) > 25.0 ) {
            // extra shake at increased velocity
            shake += ShakeSpring.ComputateForces(
                glm::dvec3(
                ( LocalRandom( iVel * 2 ) - iVel ) / ( iVel * 2 * 4 ) * BaseShake.jolt_scale.x,
                ( LocalRandom( iVel * 2 ) - iVel ) / ( iVel * 2 * 4 ) * BaseShake.jolt_scale.y,
                ( LocalRandom( iVel * 2 ) - iVel ) / ( iVel * 2 * 4 ) * BaseShake.jolt_scale.z )
//                * (( 200 - DynamicObject->MyTrack->iQualityFlag ) * 0.0075 ) // scale to 75-150% based on track quality
                * 1.25,
                ShakeState.offset );
        }
        shake *= 0.85;

        ShakeState.velocity -= ( shake + ShakeState.velocity * 100.0 ) * (double)( BaseShake.jolt_scale.x + BaseShake.jolt_scale.y + BaseShake.jolt_scale.z ) / 200.0;

        // McZapkie:
        ShakeState.offset += ShakeState.velocity * Timedelta;
        if( std::abs( ShakeState.offset.y ) >  std::abs( BaseShake.jolt_limit ) ) {
            ShakeState.velocity.y = -ShakeState.velocity.y;
        }
    }
    else { // hamowanie rzucania przy spadku FPS
        ShakeState.offset -= ShakeState.offset * std::min( Timedelta, 1.0 ); // po tym chyba potrafią zostać jakieś ułamki, które powodują zjazd
    }
}

namespace {

bool railsPath( TTrack const *track ) {

    return track != nullptr && ( track->eType == tt_Normal || track->eType == tt_Switch || track->eType == tt_Table );
}

// the tracks as the axles run over them (rail_clatter::Place): the paths of a switch, and the tracks with rails joined to their ends
struct TrackLayout {
    static int paths( TTrack const *track ) {
        return track->path_count(); }
    static int setPath( TTrack const *track ) {
        return ( track->eType == tt_Switch && track->SwitchExtension != nullptr ) ? ( track->SwitchExtension->CurrentIndex & 1 ) : 0; }
    static double length( TTrack const *track, int const path ) {
        auto const *segment { track->path_segment( path ) };
        return segment != nullptr ? segment->GetLength() : 0.0; }
    static TTrack *neighbour( TTrack const *track, int const path, int const end ) {
        auto *other { track->path_neighbour( path, end ) };
        return railsPath( other ) ? other : nullptr; }
    static bool leadsToSlip( TTrack *track ) {
        return track->eType == tt_Normal && track->ClatterGroup() != nullptr; }
    static bool silent( TTrack const *track ) {
        return track->fSoundDistance == -1.f; }
    static SwitchJoint joint( rail_clatter::Place<TTrack *> const &place ) {
        return place.track->joint_of_switch( place.along, place.path ); }
};

using AxlePlace = rail_clatter::Place<TTrack *>;

// the path of the track the follower is on: on a switch the one it ran onto, whichever way the switch is thrown under it
int followerPath( TTrackFollower const &follower ) {

    if( follower.GetTrack()->eType != tt_Switch ) {
        return 0;
    }
    auto const path { follower.GetPath() };
    return path >= 0 ? path : TrackLayout::setPath( follower.GetTrack() );
}

// whether a boundary between the tracks has rail joints: where a switch or a double slip meets another track, none within a double slip nor
// between plain tracks
bool jointBetween( TTrack &last, TTrack &next ) {

    auto const *ours { last.ClatterGroup() };
    auto const *theirs { next.ClatterGroup() };
    return ( ours != nullptr || theirs != nullptr ) && ours != theirs;
}

// whether an axle ran over a rail joint or a gap on the Stretches of the tracks it ran over on a step
bool ranOverJointOrGap( rail_clatter::Stretches<TTrack *> const &stretches ) {

    auto const joint { std::ranges::adjacent_find( stretches, []( auto const &last, auto const &next ) {
        return jointBetween( *last.track, *next.track ); } ) };
    return joint != stretches.end()
        || std::ranges::any_of( stretches, []( auto const &stretch ) {
            return rail_clatter::PassesAny( stretch.track->ClatterGaps( stretch.path ), stretch.from, stretch.to ); } );
}

// the length of the rails counted on the Track: 0 on a switch or a double slip, which have their joints where they are, and on a track
// without clatter; Previous where there is no track
double railLengthUnder( TTrack *track, double const previous ) {

    if( track == nullptr ) {
        return previous;
    }
    if( track->fSoundDistance == -1.f ) {
        // no joints counted on a track without clatter, as with the centre of the vehicle on it
        return 0.0;
    }
    if( track->ClatterGroup() != nullptr ) {
        return 0.0;
    }
    return std::max( 0.0, static_cast<double>( track->fSoundDistance ) );
}

} // namespace

bool
TDynamicObject::passedSwitchFeature( axle_sounds &axle, TTrackFollower const &follower, double const offset, double const step ) {

    auto *track { follower.GetTrack() };
    AxlePlace const last { axle.under, axle.path, axle.along };
    auto const place { railsPath( track ) ?
        rail_clatter::PlaceAt( TrackLayout {}, track, followerPath( follower ), follower.GetTranslation() + follower.GetDirection() * offset, last ) :
        AxlePlace {} };
    axle.under = place.track;
    axle.path = place.path;
    axle.along = place.along;
    if( place.track == nullptr || last.track == nullptr ) {
        return false;
    }
    // the tracks run over on the step, along the paths the axle runs whichever way their switches are set
    return ranOverJointOrGap( rail_clatter::Route( TrackLayout {}, last, place, step ) );
}

bool
TDynamicObject::axlePassedRails( axle_sounds &axle, TTrackFollower const &follower, double const offset, double const move, int const direction ) {

    auto *lastUnder { axle.under };
    auto const atSwitch { passedSwitchFeature( axle, follower, offset, std::abs( move ) ) };
    if( axle.under == nullptr ) {
        return false;
    }
    if( auto const railLength { railLengthUnder( axle.under, axle.railLength ) }; railLength != axle.railLength ) {
        axle.railLength = railLength;
        if( railLength > 0.0 ) {
            // off a switch or a double slip the joints of the rails start at its end. Between plain tracks they run on as they were: where one
            // track ends and the next one begins says nothing of where the joints are
            axle.distance = clamp_circular( axle.distance, railLength );
            if( lastUnder != nullptr && lastUnder->ClatterGroup() != nullptr ) {
                axle.distance = ( move * direction >= 0.0 ? 0.0 : railLength );
            }
            else if( axle.sinceSwitch >= 0.0 ) {
                // it ran off the switch while its follower was still on it
                axle.distance = rail_clatter::CountedPast( axle.sinceSwitch + std::abs( move ), railLength, move * direction >= 0.0 );
            }
        }
        axle.sinceSwitch = -1.0;
        return atSwitch;
    }
    if( axle.railLength <= 0.0 ) {
        return atSwitch;
    }
    axle.distance += move * direction;
    if( axle.distance >= 0.0 && axle.distance <= axle.railLength ) {
        return atSwitch;
    }
    axle.distance = clamp_circular( axle.distance, axle.railLength );
    return true;
}

bool
TDynamicObject::axle_passed_joint( axle_sounds &Axle, double const Move, int const Direction ) const {

    // from the follower on its side of the vehicle, as the two can be on different tracks. They stand fAxleDist apart, at the bogie pivots, and
    // the offset of the axle is the place of its wheel set, so the two of a bogie come out half of ADist to either side of the pivot
    auto const &follower { Axle.offset >= 0.0 ? Axle0 : Axle1 };
    auto const offset { Axle.offset - std::copysign( 0.5 * fAxleDist, Axle.offset ) };
    if( auto const railphase { follower.RailPhase( offset ) }; railphase >= 0.0 ) {
        // the rails under the axle, which aren't always those under the track the vehicle is on
        auto const *rails { follower.GetTrack() };
        auto const inswitch { rails->eType == tt_Switch };
        // the joints of a switch go by its blades, so there's nothing to compare from it to the track beside it. by the ones always there no other
        // is drawn
        auto const samejoints { rails == Axle.rails || ( false == inswitch && false == Axle.inswitch ) };
        auto const byend { Axle.switchjoint.track != nullptr && std::abs( Axle.switchjoint.at ) < 2.0 * rail_joints::half_plate };
        auto const passed { Axle.atjoints && samejoints && false == byend && std::abs( railphase - Axle.distance ) > 0.5 * rails->fSoundDistance };
        Axle.rails = rails;
        Axle.inswitch = inswitch;
        Axle.distance = railphase;
        Axle.atjoints = true;
        // the rails are counted anew once the axle goes by them again
        Axle.railLength = 0.0;
        return passed;
    }
    Axle.atjoints = false;
    if( Global.switchClatter ) {
        return axlePassedRails( Axle, follower, offset, Move, Direction );
    }
    Axle.distance += Move * Direction;
    if( Axle.distance >= 0 && Axle.distance <= dRailLength ) {
        return false;
    }
    Axle.distance = clamp_circular( Axle.distance, dRailLength );
    return true;
}

bool
TDynamicObject::axlePassedGap( axle_sounds &axle, double const move ) const {

    auto const &follower { axle.offset >= 0.0 ? Axle0 : Axle1 };
    auto *lastUnder { axle.under };
    auto const passed { passedSwitchFeature( axle, follower, axle.offset - std::copysign( 0.5 * fAxleDist, axle.offset ), std::abs( move ) ) };
    if( axle.under == nullptr || axle.under->ClatterGroup() != nullptr ) {
        axle.sinceSwitch = -1.0;
    }
    else if( lastUnder != nullptr && lastUnder->ClatterGroup() != nullptr ) {
        axle.sinceSwitch = 0.0;
    }
    else if( axle.sinceSwitch >= 0.0 ) {
        axle.sinceSwitch += std::abs( move );
    }
    return passed;
}

bool
TDynamicObject::axle_passed_switch_end( axle_sounds &Axle, bool const slipAsOne ) const {

    auto const &follower { Axle.offset >= 0.0 ? Axle0 : Axle1 };
    auto *rails { follower.GetTrack() };
    if( rails == nullptr ) {
        return false;
    }
    auto const ahead { Axle.offset - std::copysign( 0.5 * fAxleDist, Axle.offset ) };
    auto const joint { railsPath( rails ) ?
        rail_clatter::JointUnder( TrackLayout {}, rails, followerPath( follower ), follower.GetTranslation() + follower.GetDirection() * ahead,
            AxlePlace { Axle.under, Axle.path, Axle.along } ) :
        SwitchJoint {} };
    auto const passed { joint.PassedSince( Axle.switchjoint ) };
    Axle.switchjoint = joint;
    if( false == passed || false == slipAsOne || false == joint.track->DoubleSlip() ) {
        return passed;
    }
    return false == rail_clatter::SlipGoesOn( TrackLayout {}, joint.track, joint.end );
}

std::pair<double, double>
TDynamicObject::shake_angles() const {

    return shake_angles( ShakeState );
}

std::pair<double, double>
TDynamicObject::shake_angles( shake_state const &State ) const {

    return {
        std::atan( State.velocity.x * BaseShake.angle_scale.x ),
        std::atan( State.velocity.z * BaseShake.angle_scale.z ) };
}

TDynamicObject::shake_state
TDynamicObject::shake_between( double const Fraction ) const {

    if( Fraction >= 1.0 ) {
        return ShakeState;
    }
    auto const between { []( glm::dvec3 const &Before, glm::dvec3 const &After, double const Part ) {
        return glm::dvec3 {
            std::lerp( Before.x, After.x, Part ),
            std::lerp( Before.y, After.y, Part ),
            std::lerp( Before.z, After.z, Part ) }; } };
    auto const part { std::max( Fraction, 0.0 ) };
    return {
        between( ShakeStateBefore.velocity, ShakeState.velocity, part ),
        between( ShakeStateBefore.offset, ShakeState.offset, part ) };
}

std::array<TDynamicObject::held_part_entry, TDynamicObject::held_part_total> const &TDynamicObject::held_part_table() {
    static std::array<held_part_entry, held_part_total> const table { {
        { "coupler1", &TDynamicObject::btCoupler1 },
        { "coupler2", &TDynamicObject::btCoupler2 },
        { "cpneumatic1", &TDynamicObject::btCPneumatic1 },
        { "cpneumatic1r", &TDynamicObject::btCPneumatic1r },
        { "cpneumatic2", &TDynamicObject::btCPneumatic2 },
        { "cpneumatic2r", &TDynamicObject::btCPneumatic2r },
        { "pneumatic1", &TDynamicObject::btPneumatic1 },
        { "pneumatic1r", &TDynamicObject::btPneumatic1r },
        { "pneumatic2", &TDynamicObject::btPneumatic2 },
        { "pneumatic2r", &TDynamicObject::btPneumatic2r },
        { "headlamp11", &TDynamicObject::m_headlamp11 },
        { "headlamp12", &TDynamicObject::m_headlamp12 },
        { "headlamp13", &TDynamicObject::m_headlamp13 },
        { "highbeam11", &TDynamicObject::m_highbeam11 },
        { "highbeam12", &TDynamicObject::m_highbeam12 },
        { "highbeam13", &TDynamicObject::m_highbeam13 },
        { "headsignal12", &TDynamicObject::m_headsignal12 },
        { "headsignal13", &TDynamicObject::m_headsignal13 },
        { "headlamp21", &TDynamicObject::m_headlamp21 },
        { "headlamp22", &TDynamicObject::m_headlamp22 },
        { "headlamp23", &TDynamicObject::m_headlamp23 },
        { "highbeam21", &TDynamicObject::m_highbeam21 },
        { "highbeam22", &TDynamicObject::m_highbeam22 },
        { "highbeam23", &TDynamicObject::m_highbeam23 },
        { "headsignal22", &TDynamicObject::m_headsignal22 },
        { "headsignal23", &TDynamicObject::m_headsignal23 } } };
    return table;
}

char const *TDynamicObject::held_part_name( std::size_t const Part ) {
    return held_part_table()[ Part ].name;
}

bool TDynamicObject::held_part_present( std::size_t const Part ) const {
    return ( this->*( held_part_table()[ Part ].part ) ).Active();
}

void TDynamicObject::LampParts( std::vector<TSubModel const *> &Parts ) const {
    for( auto const &entry : held_part_table() ) {
        if( std::string_view const name { entry.name }; name.starts_with( "head" ) || name.starts_with( "high" ) ) {
            if( auto const *part { ( this->*( entry.part ) ).PartOn() }; part != nullptr ) {
                Parts.emplace_back( part );
            }
        }
    }
    for( auto const *signal : { &m_endsignal12, &m_endsignal13, &m_endsignal22, &m_endsignal23, &m_endsignals1, &m_endsignals2 } ) {
        if( signal->ModelOn() != nullptr ) {
            Parts.emplace_back( signal->ModelOn() );
        }
    }
}

std::size_t TDynamicObject::part_of( TSubModel const *Submodel ) const {
    auto const &table { held_part_table() };
    for( auto const *submodel { Submodel }; submodel != nullptr; submodel = submodel->Parent ) {
        auto const found { std::ranges::find_if( table, [ this, submodel ]( held_part_entry const &Entry ) { return ( this->*( Entry.part ) ).is_part( submodel ); } ) };
        if( found != table.end() ) {
            return static_cast<std::size_t>( std::distance( table.begin(), found ) );
        }
    }
    return held_part_total;
}

bool TDynamicObject::apply_held_parts() {
    using enum part_hold;
    auto held { false };
    auto const &table { held_part_table() };
    for( std::size_t idx = 0; idx < table.size(); ++idx ) {
        auto &part { this->*( table[ idx ].part ) };
        switch( m_heldparts[ idx ] ) {
            case off: { part.TurnOff(); break; }
            case on: { part.TurnOn(); break; }
            case xon: { part.TurnxOn(); break; }
            default: { continue; }
        }
        held = true;
    }
    return held;
}

int TDynamicObject::pantograph_count() const {
    return std::min( iAnimType[ ANIM_PANTS ], static_cast<int>( m_heldpantographs.size() ) );
}

void TDynamicObject::hold_pantograph( int const Pantograph, pantograph_hold const Hold ) {
    if( ( Pantograph < 0 ) || ( Pantograph >= pantograph_count() ) ) {
        return;
    }
    m_heldpantographs[ Pantograph ] = Hold;
}

void TDynamicObject::step_held_pantographs( double const Timedelta ) {
    if( pants == nullptr ) {
        return;
    }
    for( int idx = 0; idx < pantograph_count(); ++idx ) {
        if( ( m_heldpantographs[ idx ] != pantograph_hold::none ) && ( pants[ idx ].fParamPants != nullptr ) ) {
            move_pantograph( *pants[ idx ].fParamPants, m_heldpantographs[ idx ] == pantograph_hold::up, Timedelta );
        }
    }
}

int TDynamicObject::pantograph_of( TSubModel const *Submodel ) const {
    if( pants == nullptr ) {
        return -1;
    }
    for( auto const *submodel { Submodel }; submodel != nullptr; submodel = submodel->Parent ) {
        for( int idx = 0; idx < pantograph_count(); ++idx ) {
            auto const *arms { pants[ idx ].smElement };
            if( ( arms != nullptr ) && std::ranges::find( arms, arms + 5, submodel ) != arms + 5 ) {
                return idx;
            }
        }
    }
    return -1;
}

void TDynamicObject::move_pantograph( TAnimPant &Pantograph, bool const Up, double const Timedelta ) {
    // the upper arm follows the lower one, and the height follows both, as the pantograph moves in Update()
    auto const upper = [ &Pantograph ]( double const Lower ) {
        return std::acos( std::clamp( ( Pantograph.fLenL1 * std::cos( Lower ) + Pantograph.fHoriz ) / Pantograph.fLenU1, -1.0, 1.0 ) ); };
    auto const height = [ &Pantograph, &upper ]( double const Lower ) {
        return Pantograph.fLenL1 * std::sin( Lower ) + Pantograph.fLenU1 * std::sin( upper( Lower ) ) + Pantograph.fHeight; };
    // the angle of the lower arm it goes to: down at rest, up at the wire it has, or without one 1.6 m over its rest, and no
    // further than the arms reach
    auto target { Pantograph.fAngleL0 };
    if( Up ) {
        auto const top { Pantograph.hvPowerWire != nullptr ? Pantograph.PantTraction : height( target ) + 1.6 };
        constexpr double step { 0.002 };
        while( ( height( target ) < top ) && ( target + step + upper( target + step ) < std::numbers::pi ) ) {
            target += step;
        }
    }
    // a few seconds from the rest to the wire, a little slower down, as the air moves it
    auto const pace { ( Up ? 0.3 : 0.2 ) * std::max( 0.0, Timedelta ) };
    auto lower { Pantograph.fAngleL };
    lower = lower < target ? std::min( lower + pace, target ) : std::max( lower - pace, target );
    Pantograph.fAngleL = lower;
    Pantograph.fAngleU = upper( lower );
    Pantograph.PantWys = height( lower );
}

void TDynamicObject::release_holds() {
    m_heldparts.fill( part_hold::none );
    m_heldpantographs.fill( pantograph_hold::none );
}
