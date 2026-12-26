#include "stdafx.h"
#include "utilities/headtrack.h"
#include "utilities/Globals.h"
#include "utilities/Logs.h"
#include "utilities/utilities.h"

headtrack::headtrack() = default;

void headtrack::find_joy() {
    // a name written without quotes comes from eu07.ini in small letters
    auto const wanted { ToLower( Global.headtrack_conf.joy ) };
    std::string present;
    for (size_t i = GLFW_JOYSTICK_1; i <= GLFW_JOYSTICK_LAST; i++) {
        if (!glfwJoystickPresent(static_cast<int>(i)))
            continue;

        std::string name(glfwGetJoystickName(static_cast<int>(i)));
        if (ToLower(name) == wanted) {
            joy_id = static_cast<int>(i);
            return;
        }
        present += (present.empty() ? "\"" : ", \"") + name + "\"";
    }

    joy_id = -1;
    if (present.empty())
        present = "none";
    if (present != reported) {
        reported = present;
        WriteLog("Head tracking: no joystick \"" + Global.headtrack_conf.joy + "\" of the headtrack entry of eu07.ini, the ones plugged in: " + present);
    }
}

float headtrack::get_axis(std::span<float const> data, int axis, float mul) const {
    if (axis < 0)
        return 0.0f;
    if (axis >= static_cast<int>(data.size()))
        return 0.0f;

    return data[axis] * mul;
}

void headtrack::update()
{
    if (joy_id == -1 || !glfwJoystickPresent(joy_id)) {
        Global.viewport_move = glm::vec3();
        Global.viewport_rotate = glm::mat3();
        find_joy();
        return;
    }

    int count;
    const float* axes = glfwGetJoystickAxes(joy_id, &count);
    std::span<float const> const axisValues{axes, static_cast<std::size_t>(count)};

    auto const &move_axes = Global.headtrack_conf.move_axes;
    auto const &rot_axes = Global.headtrack_conf.rot_axes;
    auto const &move_mul = Global.headtrack_conf.move_mul;
    auto const &rot_mul = Global.headtrack_conf.rot_mul;

    glm::vec3 move;
    move.x = get_axis(axisValues, move_axes.x, move_mul.x);
    move.y = get_axis(axisValues, move_axes.y, move_mul.y);
    move.z = get_axis(axisValues, move_axes.z, move_mul.z);

    glm::vec3 rotate;
    rotate.x = get_axis(axisValues, rot_axes.x, rot_mul.x);
    rotate.y = get_axis(axisValues, rot_axes.y, rot_mul.y);
    rotate.z = get_axis(axisValues, rot_axes.z, rot_mul.z);

    Global.viewport_move = move;
    Global.viewport_rotate = glm::orientate3(rotate);
}
