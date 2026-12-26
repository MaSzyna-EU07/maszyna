/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include "vehicle/trackend.h"

#include <algorithm>
#include <cmath>
#include <utility>

// what the driver makes for, out of the positions of the speed table: the speed to hold now, and the place ahead which
// asks for the lowest acceleration with the speed to have there (TController::TableUpdate, which goes through the table
// from the rear of the train on)
namespace speed_target {

// the train and the ways of its driver, the same for the whole table
struct train {
    double velocity { 0.0 }; // [km/h]
    double length { 0.0 }; // [m]
    double preferred_acceleration { 0.0 }; // the driver takes with nothing in the way [m/s2]
    double proximity { 0.0 }; // closer than this to a place the speed there holds already [m]
    double point_limit_proximity { 0.0 }; // the same for a limit which holds at one point only [m]
};

// a position of the speed table
struct position {
    double distance { 0.0 }; // of the place its speed holds from, ahead of the head of the train [m]
    double velocity { -1.0 }; // allowed from there on, negative: no limit [km/h]
    double braking_distance { 0.0 }; // the room the driver leaves to brake to that speed [m]
    double track_length { 0.0 }; // of a track [m]
    bool is_track { false }; // a track, not an event beside it
    bool is_passed { false }; // the head of the train is past it
    bool is_point_limit { false }; // the speed holds at the place only (PointVelocity)
    bool is_passenger_stop { false };
    bool carries_limit { false }; // a speed limit reaches through it: switches, passenger stops and point limits
    bool is_railway_end { false }; // no track follows this one, and the train can't go on without
    bool is_drawn_up_to { false }; // a standing train is to draw up to this passenger stop
    bool is_drawing_up_free { false }; // it does so with the acceleration it has the way for
};

// what is made of the positions gone through so far
struct state {
    double &desired_velocity; // to hold now [km/h]
    double &target_distance; // [m]
    double &target_velocity; // at that distance, negative: none [km/h]
    double &target_acceleration; // now, the lowest of the positions [m/s2]
    std::pair<double, double> &speed_limit; // the lowest limit in force and how far it reaches, negative: not known
    bool &is_target_passenger_stop;
    double acceleration { 0.0 }; // of the last position which asked for one [m/s2]
    double velocity { 0.0 }; // of the position gone through now [km/h]
    double distance { 0.0 }; // of the position gone through now [m]
    bool is_limit_continuous { true }; // the limit in force is unbroken to the last position
};

// the acceleration towards a position ahead, and the speed held down close to it
inline void approach( state &State, position const &Position, train const &Train ) {
    // negative when braking is needed
    State.acceleration = ( State.velocity * State.velocity - Train.velocity * Train.velocity ) / ( 25.92 * State.distance );
    if( ( Train.velocity < State.velocity
       || State.velocity == 0.0 )
     && Position.braking_distance > 0.0 ) {
        // going slower than the speed there, with enough room for a safe stop: speed up. the preferred acceleration as
        // long as there is enough room to brake, and a smooth transition from it instead of a sharp change
        State.acceleration = std::lerp(
            State.acceleration, Train.preferred_acceleration,
            std::clamp( ( State.distance - Position.braking_distance ) / Position.braking_distance, 0.0, 1.0 ) );
    }
    if( State.distance < ( Position.is_point_limit && State.velocity > 0.0 ? Train.point_limit_proximity : Train.proximity )
     && State.velocity < State.desired_velocity ) {
        // close already, the speed holds now
        State.desired_velocity = State.velocity;
    }
}

// a track the head of the train is on or past. returns true when there's nothing more to take from the position
inline bool track_behind( state &State, position const &Position, train const &Train ) {
    if( State.velocity >= 1.0
     && State.distance + Position.track_length < -Train.length
     && false == Position.is_railway_end ) { // an EU06 used to hang after running to the end of a stabling track
        // the whole train is past it
        return true;
    }
    // the limit holds until the whole train is past it
    State.desired_velocity = std::min( State.desired_velocity, State.velocity );
    if( State.velocity < State.speed_limit.first ) {
        State.speed_limit.second = State.distance + Position.track_length + Train.length;
    }
    else if( State.speed_limit.second > 0 && false == Position.carries_limit ) {
        // the limit can still start farther on, so it isn't marked as broken too soon
        State.is_limit_continuous = false;
    }
    return false == Position.is_railway_end;
}

// the acceleration a position with a speed asks for. returns true when there's nothing more to take from the position
inline bool take_acceleration( state &State, position const &Position, train const &Train ) {
    if( State.distance > 0.0
     && ( false == Position.is_passed || Position.is_point_limit ) ) {
        if( Position.is_drawn_up_to ) {
            State.acceleration = Position.is_drawing_up_free ? State.target_acceleration : 0.0;
        }
        else {
            approach( State, Position, Train );
        }
    }
    else if( Position.is_track ) {
        return track_behind( State, Position, Train );
    }
    // an event holds the train only at stop, also when passed
    else if( State.velocity > 0.0 ) {
        State.acceleration = State.target_acceleration;
    }
    else {
        State.acceleration = Train.velocity < 0.01 ?
            0.0 : // standing already, no brakes needed
           -2.0;
    }
    return false;
}

// the end of the railway, Length [m] past the place State is at, as a place to stop at
inline void take_track_end( state &State, double const Length, train const &Train ) {
    auto const stopacceleration { track_end::stop_acceleration( Train.velocity, State.distance + Length ) };
    // a standing train takes the end as well, see track_end::is_target()
    if( false == track_end::is_target( stopacceleration, State.acceleration ) ) { return; }
    State.acceleration = stopacceleration;
    State.velocity = 0.0;
    State.distance += Length;
    if( State.distance < Train.proximity ) {
        State.desired_velocity = 0.0;
    }
}

// makes the position the target, if it asks for more than the positions before it
inline void take_target( state &State, bool const Passengerstop ) {
    if( ( State.acceleration <= State.target_acceleration
       // filter out farther positions with the same limit; they'd make the train accelerate slower with their lower acceleration
       && ( State.velocity < State.target_velocity || State.target_velocity < 0 ) )
     // the first speed found is the target. a farther one takes over by the clause above, with a lower acceleration or speed
     || ( State.acceleration > 0 && State.acceleration <= State.target_acceleration
       && State.velocity >= 0 && State.target_velocity < 0 ) ) {
        State.target_acceleration = State.acceleration;
        State.target_velocity = State.velocity;
        State.target_distance = State.distance;
        State.is_target_passenger_stop = State.velocity == 0.0 && Passengerstop;
    }
}

// how far the speed limit in force reaches, and whether it reaches through the whole table
inline void take_limit_end( state &State, position const &Position, train const &Train ) {
    // a point limit binds only the head at its point, it neither extends nor breaks a limit over a stretch of the line
    if( false == Position.is_point_limit
     && State.velocity < State.speed_limit.first
     && ( State.distance < 0 // the position is a part of the last limit either if it's behind the head
       || State.speed_limit.second > 0 ) ) { // or if that limit is in force already
        State.speed_limit.second = State.distance + Train.length + ( Position.is_track ? Position.track_length : 0.0 );
    }
    else if( false == Position.carries_limit ) {
        State.is_limit_continuous = false;
    }
}

// goes through a position with a speed, or with the end of the railway. returns true when there's nothing more to take
// from the position
inline bool take( state &State, position const &Position, train const &Train ) {
    State.velocity = Position.velocity;
    State.distance = Position.distance;
    if( State.velocity >= 0.0 && take_acceleration( State, Position, Train ) ) { return true; }
    if( Position.is_railway_end ) {
        take_track_end( State, Position.track_length, Train );
    }
    take_target( State, Position.is_passenger_stop );
    take_limit_end( State, Position, Train );
    return false;
}

} // namespace speed_target
