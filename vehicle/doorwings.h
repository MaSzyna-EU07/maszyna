/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#pragma once

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstdlib>
#include <numbers>
#include <optional>
#include <string>
#include <string_view>
#include <vector>

#include <glm/vec3.hpp>

// the poses of the animated door wings of a vehicle, for the door position of the physics. a wing is posed alike
// in the main model and, when the low poly interior has a submodel of the same name, in the interior as well
namespace door_wings {

// the kinds of wing animation, numbered as DoorOpenMethod of the .fiz (physics::door_data::type)
inline constexpr int shift_type{1};
inline constexpr int rotate_type{2};
inline constexpr int fold_type{3};
inline constexpr int plug_type{4};

// whether the animation with the given flags (TAnim::iFlags, the kind of animation in bits 4-7) moves a door wing
inline bool is_wing(int const Flags) {
	return (Flags & 0xF0) == 0x10;
}

// odd numbered wings (door1, door3...) are on the left side of the vehicle, even numbered on the right
inline bool on_right_side(int const Number) {
	return (Number & 1) == 0;
}

// sliding door (type 1): shifted along the vehicle
inline glm::vec3 slide(float const Position) {
	return {0.f, 0.f, Position};
}

// plug door (type 4): pushed out first, up to Rangeout, then slid along the vehicle
inline glm::vec3 plug(float const Position, float const Rangeout) {
	return {std::min(Position * 2.f, Rangeout), 0.f, std::max(0.f, Position - Rangeout * 0.5f)};
}

// folding door (type 3): the angles of the smaller wing, of the larger wing (its child) and of the step (the
// child of the larger wing)
struct fold_angles {
	float smaller;
	float larger;
	float step;
};

inline fold_angles fold(float const Position) {
	return {Position, -Position - Position, Position};
}

// a folding door moves as the ones of the coaches do. its moves take as long as at the constant speeds of the .fiz:
// opening Range / OpenSpeed, closing Range / CloseSpeed, but their speed changes along the way.
// opening, the speed depends on how far open the door is: it is fastest at the closed door and slows down towards the
// open one, harder and harder just before it is fully open, and slows down around fold_hold_at on the way. as a part
// of the full speed, with Open the part of the range the door is open:
//   (fold_slowest + (1 - fold_slowest) * (1 - Open)^fold_slowdown) * the slowdown
// closing, it swings to fold_hold_at in fold_swing_part of the closing time and shuts in the rest. with DoorFoldHold
// in the .fiz it holds at fold_hold_at for that many seconds before it shuts, the wings rocking a little towards the
// closed door, a bit differently each time; the hold comes on top of the closing time. the swing and the shutting each
// speed up from a start and slow down to their end, as fold_close_slowest + (1 - fold_close_slowest) * sin(pi * u)
// of their full speed, u being how far along they are
inline constexpr float fold_slowest{0.08f}; // opening: the speed at the fully open door, as a part of the full speed
inline constexpr float fold_slowdown{0.6f}; // below 1: fast most of the way, then slowing down steeply near the open door
inline constexpr float fold_hold_at{0.5f}; // where the wings hold on closing and slow down on opening, as a part of the range
inline constexpr float fold_slowdown_depth{0.75f}; // how much of the speed the slowdown on opening takes away at its middle
inline constexpr float fold_slowdown_width{0.08f}; // the slowdown on opening, as a part of the range either way
inline constexpr float fold_close_slowest{0.25f}; // closing: the speed at the start and the end of the swing and the shutting
inline constexpr float fold_swing_part{0.8f / 1.5f}; // closing: the part of the closing time the swing to the hold takes

// how long the moves of a folding door take [s]: opening, closing (without the hold), and the hold on closing
struct fold_times {
	float open{0.f};
	float close{0.f};
	float hold{0.f};
};

// the times of a folding door over Range at the speeds of the .fiz, with Holdtime seconds of hold on closing; a speed of
// zero leaves the door where it is, as it did at the constant speed
inline fold_times fold_times_of(float const Range, float const Openspeed, float const Closespeed, float const Holdtime) {
	fold_times times;
	times.open = Openspeed > 0.f ? Range / Openspeed : 0.f;
	times.close = Closespeed > 0.f ? Range / Closespeed : 0.f;
	times.hold = std::max(0.f, Holdtime);
	return times;
}

// opening: the speed at the position, as a part of the full speed
inline float fold_open_speed_part(float const Open) {
	auto const open{std::clamp(Open, 0.f, 1.f)};
	auto const slowdown{(open - fold_hold_at) / fold_slowdown_width};
	return (fold_slowest + (1.f - fold_slowest) * std::pow(1.f - open, fold_slowdown)) * (1.f - fold_slowdown_depth * std::exp(-slowdown * slowdown));
}

// closing: the speed of the swing or the shutting, Along the way of it, as a part of its full speed
inline float fold_close_speed_part(float const Along) {
	return fold_close_slowest + (1.f - fold_close_slowest) * std::sin(std::numbers::pi_v<float> * std::clamp(Along, 0.f, 1.f));
}

// the integral of 1 / Part over 0..1: the full speed, in times the average one, at which a move with the speeds of
// Part takes as long as at the constant average speed
template <typename Part_>
float fold_peak_of(Part_ const &Part) {
	constexpr int steps{4096};
	auto sum{0.0};
	for (auto step = 0; step < steps; ++step) {
		sum += 1.0 / Part((static_cast<float>(step) + 0.5f) / steps);
	}
	return static_cast<float>(sum / steps);
}

inline float fold_open_peak() {
	static float const peak{fold_peak_of(fold_open_speed_part)};
	return peak;
}

inline float fold_close_peak() {
	static float const peak{fold_peak_of(fold_close_speed_part)};
	return peak;
}

// the speed of a folding door at Position over Range, opening or closing in the Times, in units of the range a second
inline float fold_speed(float const Position, float const Range, bool const Opening, fold_times const &Times) {
	if (Opening) {
		return fold_open_peak() * Range / Times.open * fold_open_speed_part(Position / Range);
	}
	auto const hold{Range * fold_hold_at};
	if (Position > hold) {
		// the swing, from fully open to the hold
		auto const length{Range - hold};
		return fold_close_peak() * length / (Times.close * fold_swing_part) * fold_close_speed_part((Range - Position) / length);
	}
	// the shutting, from the hold to closed
	return fold_close_peak() * hold / (Times.close * (1.f - fold_swing_part)) * fold_close_speed_part((hold - Position) / hold);
}

// how the wings rock while they hold on closing: up to Amplitude degrees towards the closed door, Frequency times a second
struct fold_rocking {
	float amplitude{0.f};
	float frequency{0.f};
	float phase{0.f};
};

// the motion of a folding door between the frames
struct fold_state {
	bool begun{false}; // a move was begun
	bool opening{false}; // the way of the last move
	bool hold_done{true}; // the move had its hold, or has none: opening, no hold time, or closing from below the place of it
	float hold_left{0.f}; // the time left of the hold under way
	float rock{0.f}; // the angle the wings rock by while they hold, for the animation only
	fold_times times; // of this move
	fold_rocking rocking; // of the hold of this move
};

// starts a move of the door from Position over Range, opening or closing in the Times; Rocking is the rocking of the
// hold on closing
inline void fold_begin(fold_state &State, float const Position, float const Range, bool const Opening, fold_times const &Times, fold_rocking const &Rocking) {
	State.begun = true;
	State.opening = Opening;
	State.times = Times;
	State.hold_done = Opening || Times.hold <= 0.f || Position <= Range * fold_hold_at;
	State.hold_left = 0.f;
	State.rock = 0.f;
	State.rocking = Opening ? fold_rocking{} : Rocking;
}

// moves the door from Position towards Target over Range, opening or closing in the Times, for at most Time; returns
// whether it got there, with the time it didn't need left in Time. short steps, so the result hardly depends on the
// frame time
inline bool fold_move_towards(float &Position, float const Target, float const Range, bool const Opening, fold_times const &Times, float &Time) {
	auto const direction{Opening ? 1.f : -1.f};
	while (Time > 0.f) {
		if ((Position - Target) * direction >= 0.f) {
			Position = Target;
			return true;
		}
		auto const step{std::min(Time, 0.002f)};
		// midpoint of the step, for the speed changing along it
		auto const middle{Position + 0.5f * step * direction * fold_speed(Position, Range, Opening, Times)};
		auto const next{Position + step * direction * fold_speed(middle, Range, Opening, Times)};
		if ((next - Target) * direction >= 0.f) {
			// there: only the time the rest of the way took, at the speed of this step
			Time -= step * (Target - Position) / (next - Position);
			Position = Target;
			return true;
		}
		Position = next;
		Time -= step;
	}
	return false;
}

// the rocking of the wings at the time Held since they began to hold for Holdtime seconds: towards the closed door (a
// negative angle) and back, swelling and fading over the hold
inline float fold_rock(fold_rocking const &Rocking, float const Held, float const Holdtime) {
	constexpr auto pi{std::numbers::pi_v<float>};
	auto const swell{std::sin(pi * std::clamp(Held / Holdtime, 0.f, 1.f))};
	return -Rocking.amplitude * swell * (0.5f - 0.5f * std::cos(2.f * pi * Rocking.frequency * Held + Rocking.phase));
}

// the position of a folding door after Deltatime of the move begun by fold_begin over Range. closing, it holds on the
// way when it has a hold; it stops at the end. without a range or a time of the move it stays where it is
inline float fold_advance(fold_state &State, float const Position, float const Range, float const Deltatime) {
	if (Range <= 0.f || (State.opening ? State.times.open : State.times.close) <= 0.f) {
		return Position;
	}
	auto position{std::clamp(Position, 0.f, Range)};
	auto time{Deltatime};
	while (time > 0.f) {
		if (State.hold_left > 0.f) {
			auto const held{std::min(time, State.hold_left)};
			State.hold_left -= held;
			time -= held;
			State.hold_done = State.hold_left <= 0.f;
			State.rock = State.hold_done ? 0.f : fold_rock(State.rocking, State.times.hold - State.hold_left, State.times.hold);
			continue;
		}
		auto const end{State.opening ? Range : 0.f};
		if (auto const holding{false == State.hold_done};
		    false == fold_move_towards(position, holding ? Range * fold_hold_at : end, Range, State.opening, State.times, time) || false == holding) {
			break; // the time ran out on the way, or the door is at the end
		}
		State.hold_left = State.times.hold;
	}
	return position;
}

// the animation of one wing given in the .mmd, in place of the one the .fiz sets for all door wings of the vehicle
// (eu07/maszyna#70). the wing still follows the door of its side, over its own range:
//   animdoor: <wing number> { type: <Shift|Rotate|Fold|Plug> range: <shift [m] or angle [deg]> rangeout: <plug [m]> }
// every key is optional; a key left out keeps the value of the .fiz
struct wing_spec {
	int number{0}; // of the wing, as in animdoorprefix: door1 is 1
	int type{rotate_type};
	float range{0.f}; // shift or angle of the wing when the door is fully open
	float range_out{0.f}; // how far a plug wing is pushed out
};

// the kind of wing animation with the given name of DoorOpenMethod, in any letter case
inline std::optional<int> type_from_name(std::string_view const Name) {
	std::string name{Name};
	std::transform(name.begin(), name.end(), name.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	if (name == "shift") {
		return shift_type;
	}
	if (name == "rotate") {
		return rotate_type;
	}
	if (name == "fold") {
		return fold_type;
	}
	if (name == "plug") {
		return plug_type;
	}
	return std::nullopt;
}

// the number written in the whole of the text, or nothing
inline std::optional<float> number_from_text(std::string const &Text) {
	if (Text.empty()) {
		return std::nullopt;
	}
	char *end{nullptr};
	auto const value{std::strtof(Text.c_str(), &end)};
	if (end != Text.c_str() + Text.size() || false == std::isfinite(value)) {
		return std::nullopt;
	}
	return value;
}

// applies the keys and values of the block of an animdoor entry (the tokens between the braces) to the spec, which
// comes filled with the values of the .fiz. returns what is wrong with the block, or an empty text when nothing is;
// the keys before the fault are applied
inline std::string parse_spec(std::vector<std::string> const &Tokens, wing_spec &Spec) {
	for (std::size_t index = 0; index < Tokens.size(); index += 2) {
		std::string key{Tokens[index]};
		std::transform(key.begin(), key.end(), key.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
		if (index + 1 >= Tokens.size()) {
			return "no value for \"" + key + "\"";
		}
		auto const &value{Tokens[index + 1]};
		if (key == "type:") {
			auto const type{type_from_name(value)};
			if (false == type.has_value()) {
				return "unknown door type \"" + value + "\"";
			}
			Spec.type = *type;
		}
		else if (key == "range:" || key == "rangeout:") {
			auto const number{number_from_text(value)};
			if (false == number.has_value()) {
				return "bad number \"" + value + "\" for \"" + key + "\"";
			}
			(key == "range:" ? Spec.range : Spec.range_out) = *number;
		}
		else {
			return "unknown key \"" + key + "\"";
		}
	}
	return {};
}

// whether the token is one of the keys of an animdoor block, in any letter case
inline bool is_spec_key(std::string const &Token) {
	std::string key{Token};
	std::transform(key.begin(), key.end(), key.begin(), [](unsigned char const Character) { return static_cast<char>(std::tolower(Character)); });
	return key == "type:" || key == "range:" || key == "rangeout:";
}

// reads an animdoor entry after its key: the wing number and the block in braces, into the spec filled with the values
// of the .fiz. returns what is wrong with the entry, or an empty text when nothing is. the parser is a cParser. a block
// without its } ends at the first token that is neither a key nor the value right after one (or at endmodels): that
// token is left for the caller, so the entries after a faulty one are read as ever
template <typename Parser_>
std::string read_spec(Parser_ &Parser, wing_spec &Spec) {
	Parser.getTokens(1, false);
	Parser >> Spec.number;
	std::string token;
	Parser.getTokens(1, false);
	Parser >> token;
	if (token != "{") {
		return "no { after the wing number";
	}
	std::vector<std::string> block;
	auto value{false}; // the token is the value of the key before it
	while (true) {
		token.clear();
		Parser.getTokens(1, false);
		Parser >> token;
		if (token.empty()) {
			return "no } after the keys";
		}
		if (token == "}") {
			break;
		}
		if (token == "endmodels" || (false == value && false == is_spec_key(token))) {
			Parser.injectString(token);
			return "no } after the keys, \"" + token + "\" is none of them";
		}
		value = false == value;
		block.emplace_back(token);
	}
	return parse_spec(block, Spec);
}

// the spec given for the wing with the given number, or null when the wing animates as the .fiz says
inline wing_spec const *find(std::vector<wing_spec> const &Specs, int const Number) {
	auto const lookup{std::find_if(Specs.begin(), Specs.end(), [Number](wing_spec const &Spec) { return Spec.number == Number; })};
	return lookup != Specs.end() ? &(*lookup) : nullptr;
}

// keeps the spec of a wing; a later entry for the same wing replaces the earlier one
inline void store(std::vector<wing_spec> &Specs, wing_spec const &Spec) {
	auto lookup{std::find_if(Specs.begin(), Specs.end(), [&Spec](wing_spec const &Stored) { return Stored.number == Spec.number; })};
	if (lookup != Specs.end()) {
		*lookup = Spec;
	}
	else {
		Specs.emplace_back(Spec);
	}
}

// the shift or angle of a wing which opens over Wingrange, while the door of its side opens over Doorrange: the wing
// is as far along its range as the door is along the door range
inline float wing_position(float const Doorposition, float const Doorrange, float const Wingrange) {
	return Doorrange != 0.f ? Doorposition / Doorrange * Wingrange : 0.f;
}

} // namespace door_wings
