/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "interfaces/ITexture.h" // null_handle, for the handles below
//---------------------------------------------------------------------------
// a set of classes to make pointers of, to keep the headers in order
//---------------------------------------------------------------------------
class opengl46_renderer;
class TTrack; // section of a trajectory
class basic_event;
class TTrain; // controlled vehicle
class TDynamicObject; // vehicle in the scenery
struct material_data;
class TAnimModel; // wrapper of an instance of a model
class TAnimContainer; // part of the wrapper of an instance of a model
class TModel3d; // mesh of a model, shared by its instances
class TSubModel; // part of a model (here for drawing the terrain)
class TMemCell; // memory cell
class cParser;
class sound_source;
class TEventLauncher;
class TTraction; // wire
class TTractionPowerSource; // power supply of the wires
class TCamera;
class scenario_time;
namespace physics { class Vehicle; }
class ui_layer;
class editor_ui;
class itemproperties_panel;
class event_manager;
class memory_table;
class powergridsource_table;
class instance_table;
class vehicle_table;
class train_table;
struct light_array;
class particle_manager;
class road_node; // piece of a road, from which the lanes are made
class road_table;
class sweep_node; // model laid along a curve: bent or repeated
class sweep_table;
class junction_node;
class junction_table;
class roadpoint_node; // railway crossing or a place where road vehicles appear or vanish
class roadpoint_table;
class TrackPoint; // a point of the train protection on a track: an SHP resonator, a balise
class TrackPointTable;
class powerline_node; // a conductor of a power line hung from point to point (world/powerline_node.h)
class powerline_table;
class powerpole_node; // a pole of a power line, showing the model the editor made of it (world/powerline_pole.h)
class powerpole_table;
struct dictionary_source;
class trainset_desc;
class scenery_desc;

namespace plc {
using element_handle = short;
class basic_controller;
}

namespace scene {
struct node_data;
class basic_node;
using group_handle = std::size_t;
using layer_handle = std::uint16_t;
using instance_handle = std::uint32_t;
}

namespace Mtable
{
class TTrainParameters; // timetable
};

class TController; // object which controls a train (AI)

enum class TCommandType
{ // binary equivalents of the commands in a memory cell
    cm_Unknown, // unrecognised string (not a command)
    cm_Ready, // W4 permits the departure, but the signal may still stop the train
    cm_SetVelocity, // train speed given at a signal
    cm_RoadVelocity, // road speed
    cm_SectionVelocity, // speed limit on a section
    cm_ShuntVelocity, // shunting speed at a signal
    cm_SetProximityVelocity, // early information on a limit
    cm_PointVelocity, // limit for the head at a point the given distance behind the cell, read when it is passed
    cm_ChangeDirection,
    cm_PassengerStopPoint,
    cm_OutsideStation,
//    cm_Shunt, // unused?
    cm_EmergencyBrake,
    cm_SecuritySystemMagnet,
    cm_SignalAreaEnd, // end of the interlocking area of the signal passed last
    cm_Command // command taken from the cell
};

using material_handle = int;
using texture_handle = int;

struct invalid_scenery_exception : std::runtime_error {
	invalid_scenery_exception() : std::runtime_error("cannot load scenery") {}
};
