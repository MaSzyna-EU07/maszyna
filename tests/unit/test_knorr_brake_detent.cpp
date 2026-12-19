#include "doctest.h"
#include "input/knorrbrakedetent.h"

using knorr_brake::KeyDetent;
using knorr_brake::lapPosition;
using knorr_brake::MouseDetent;

TEST_CASE("Knorr brake keys stop at lap in both directions until pressed again")
{
	KeyDetent detent;
	CHECK(detent.Move(0.4, 0.6, false) == lapPosition);
	CHECK(detent.Move(lapPosition, 0.6, false) == lapPosition);
	CHECK(detent.Move(lapPosition, 0.6, true) == 0.6);
	CHECK(detent.Move(0.6, 0.4, false) == lapPosition);
	CHECK(detent.Move(lapPosition, 0.4, false) == lapPosition);
	CHECK(detent.Move(lapPosition, 0.4, true) == 0.4);
}

TEST_CASE("a new Knorr brake key press can leave lap on its first nonzero step")
{
	KeyDetent detent;
	CHECK(detent.Move(0.4, lapPosition, false) == lapPosition);
	CHECK(detent.Move(lapPosition, lapPosition, true) == lapPosition);
	CHECK(detent.Move(lapPosition, 0.6, false) == 0.6);
}

TEST_CASE("dragging a Knorr brake handle snaps to lap and requires travel beyond the notch")
{
	MouseDetent detent{0.4};
	CHECK(detent.Move(0.45) == 0.45);
	CHECK(detent.Move(0.49) == lapPosition);
	CHECK(detent.Move(0.51) == lapPosition);
	CHECK(detent.Move(0.55) == 0.55);
	CHECK(detent.Move(0.51) == lapPosition);
	CHECK(detent.Move(0.49) == lapPosition);
	CHECK(detent.Move(0.45) == 0.45);
}

TEST_CASE("a large Knorr brake drag cannot skip lap")
{
	MouseDetent detent{0.0};
	CHECK(detent.Move(0.7) == lapPosition);
	CHECK(detent.Move(0.7) == lapPosition);
	CHECK(detent.Move(1.0) == 1.0);
	CHECK(detent.Move(0.3) == lapPosition);
	CHECK(detent.Move(0.3) == lapPosition);
	CHECK(detent.Move(0.0) == 0.0);
}
