#include "stdafx.h"
#include "doctest.h"
#include "application/editorhistorywatch.h"

using editor_unsaved::HistoryWatch;
using editor_unsaved::IsChange;

TEST_CASE("editor history: what is a change of the scenery not saved")
{
	HistoryWatch const loaded{};
	// nothing happened
	CHECK_FALSE(IsChange(loaded, loaded));
	// a step made
	HistoryWatch const step{1, 1, 0};
	CHECK(IsChange(loaded, step));
	// the step taken back: the history keeps it for redo and counts a change
	HistoryWatch const undone{1, 1, 1};
	CHECK(IsChange(step, undone));
	// and done again
	HistoryWatch const redone{1, 1, 2};
	CHECK(IsChange(undone, redone));
	// another step: its serial
	HistoryWatch const second{2, 2, 2};
	CHECK(IsChange(redone, second));
	// the full history trimmed by a step: the size stays, the serial moves
	HistoryWatch const trimmed{3, 2, 2};
	CHECK(IsChange(second, trimmed));
}

TEST_CASE("editor history: the history cleared is no change, a step taken back and then cleared is")
{
	// Clear History, the editor left for the driving: the steps are gone, the scenery is as it was
	HistoryWatch const steps{5, 3, 0};
	HistoryWatch const cleared{0, 0, 0};
	CHECK_FALSE(IsChange(steps, cleared));
	// the serial alone moved with no steps (nothing left to take back): no change either
	CHECK_FALSE(IsChange(HistoryWatch{0, 0, 4}, HistoryWatch{7, 0, 4}));
	// the last step taken back empties nothing: the count of the steps taken back moves
	CHECK(IsChange(HistoryWatch{1, 1, 0}, HistoryWatch{1, 0, 1}));
}
