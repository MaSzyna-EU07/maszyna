#include "stdafx.h"
#include "application/uitranscripts.h"

#include "utilities/Globals.h"
#include "utilities/parser.h"
#include "utilities/utilities.h"

namespace ui {

TTranscripts Transcripts;

// dodanie linii do tabeli, (show) i (hide) w [s] od aktualnego czasu
void
TTranscripts::AddLine( std::string_view txt, float show, float hide, bool it ) {

    if( show == hide ) { return; } // komentarz jest ignorowany

    // GE#718: replace the timeangledeg mess with regular time points math
    show = static_cast<float>(Global.fTimeAngleDeg + show / 240.0); // jeśli doba to 360, to 1s będzie równe 1/240
    hide = static_cast<float>(Global.fTimeAngleDeg + hide / 240.0);

    TTranscript transcript;
	transcript.asText = txt;
	std::ranges::replace(transcript.asText, '|', ' '); // NOTE: legacy transcript lines use | as new line mark
    transcript.fShow = show;
    transcript.fHide = hide;
    transcript.bItalic = it;
    aLines.emplace_back( transcript );
    // set the next refresh time while at it
    UpdateRefreshTime();
}

// dodanie tekstów, długość dźwięku, czy istotne
void
TTranscripts::Add( std::string const &txt, bool /*backgorund*/ ) {

    if( true == txt.empty() ) { return; }

    // the captions are read as their files have them (windows-1250, the newer ones utf-8) and shown with their letters
    cParser parser( txt );
    while( true == parser.getTokens( 3, false, "[]\n" ) ) {

        float begin{ 0.f };
        float end{ 0.f };
        std::string transcript;
        parser
            >> begin
            >> end
            >> transcript;
        AddLine( data_text_to_utf8( transcript ), static_cast<float>(0.10 * begin), static_cast<float>(0.12 * end), false );
    }
    // try to handle malformed(?) cases with no show/hide times
    std::string transcript; parser >> transcript;
    while( false == transcript.empty() ) {
        AddLine( data_text_to_utf8( transcript ), 0.0, static_cast<float>(0.12 * static_cast<double>(transcript.size())), false );
        transcript = ""; parser >> transcript;
    }
}

// usuwanie niepotrzebnych (nie częściej niż 10 razy na sekundę)
void
TTranscripts::Update() {

    // HACK: detect day change
    if( fRefreshTime - Global.fTimeAngleDeg > 180 ) {
        fRefreshTime -= 360;
    }

    if( Global.fTimeAngleDeg < fRefreshTime ) { return; } // nie czas jeszcze na zmiany

    TakeToCurrentDay();
    // remove expired lines, wherever they are: with sounds overlapping a later line can end before an earlier one
    std::erase_if( aLines, []( TTranscript const &line ) { return line.fHide < Global.fTimeAngleDeg; } );
    UpdateRefreshTime();
}

// the times of the lines added before midnight count from the start of the day which came since
void
TTranscripts::TakeToCurrentDay() {

    for( auto &line : aLines ) {
        // HACK: detect day change
        if( line.fHide - Global.fTimeAngleDeg > 180 ) {
            line.fShow -= 360;
            line.fHide -= 360;
        }
    }
}

// the next refresh comes with the end of the line which ends first
void
TTranscripts::UpdateRefreshTime() {

    // a line added after midnight, ahead of the refresh, is compared with those of the day before
    TakeToCurrentDay();
    fRefreshTime = 360.0f;
    for( auto const &line : aLines ) {
        fRefreshTime = std::min( fRefreshTime, line.fHide );
    }
}

} // namespace ui
