#pragma once

#include <bit>

#include "utilities/Classes.h"
#include "physics/vehicletypes.h"

// collection of virtual light sources present in the scene
// used by the renderer to determine most suitable placement for actual light sources during render
struct light_array {

public:
// types
    struct light_record {

        light_record( TDynamicObject const *Owner, int const Lightindex) :
                                      owner(Owner),    index(Lightindex)
        {};

        TDynamicObject const *owner; // the object in world which 'carries' the light
        int index{ -1 }; // 0: front lights, 1: rear lights
        glm::dvec3 position; // position of the light in 3d scene
        glm::vec3 direction; // direction of the light in 3d scene
        glm::vec3 color{ 1.0f, 241.0f / 255.0f, 224.0f / 255.0f }; // color of the light, default is halogen light
        float intensity{ 0.0f }; // (combined) intensity of the light(s)
        int count{ 0 }; // number (or pattern) of active light(s)
        glm::vec3 state{ 0.f }; // state of individual lights
    };

// methods
    // the state of the left, the upper and the right lamp of a light set of the lights lit in it (light:: flags): each
    // lamp shines with its headlight or its high beam
    static glm::vec3
        LampsLit( int const Lights ) {
            return {
                ( Lights & ( light::headlight_left | light::highbeamlight_left ) ) != 0 ? 1.f : 0.f,
                ( Lights & ( light::headlight_upper | light::highbeamlight_upper ) ) != 0 ? 1.f : 0.f,
                ( Lights & ( light::headlight_right | light::highbeamlight_right ) ) != 0 ? 1.f : 0.f }; }
    // the number of the headlights and the high beams among the lights lit (light:: flags)
    static int
        LampCount( int const Lights ) {
            return std::popcount( static_cast<unsigned int>( Lights & (
                light::headlight_left | light::headlight_upper | light::headlight_right
                | light::highbeamlight_left | light::highbeamlight_upper | light::highbeamlight_right ) ) ); }
    // the way the light set at the End of a vehicle shines, Front being the way the vehicle faces: the rear one straight back, down
    // the gradient the vehicle climbs
    static glm::vec3
        Facing( VehicleEnd const End, glm::dvec3 const &Front ) {
            return glm::vec3{ End == VehicleEnd::front ? Front : -Front }; }
    // adds records for lights of specified owner to the collection
    void
        insert( TDynamicObject const *Owner );
    // removes records for lights of specified owner from the collection
    void
        remove( TDynamicObject const *Owner );
    // updates records in the collection
    void
        update();
    // puts the lights where their owners are now, the rest as it was: with physics.fixedstep, in the poses the vehicles are drawn in
    void
        update_positions();

// types
    using lightrecord_array = std::vector<light_record>;

// members
    lightrecord_array data;
};
