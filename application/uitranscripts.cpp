#include "stdafx.h"
#include "application/uitranscripts.h"

#include "utilities/parser.h"
#include "utilities/Timer.h"
#include "utilities/utilities.h"

namespace ui {

TTranscripts &Transcripts() {

    static TTranscripts transcripts;
    return transcripts;
}

// dodanie linii do tabeli, (show) i (hide) w [s] od aktualnego czasu
void
TTranscripts::AddLine( std::string_view txt, float show, float hide, bool it ) {

    if( show == hide ) { return; } // komentarz jest ignorowany

    TTranscript transcript;
	transcript.asText = txt;
	std::ranges::replace(transcript.asText, '|', ' '); // NOTE: legacy transcript lines use | as new line mark
    transcript.fShow = Timer::GetTime() + show;
    transcript.fHide = Timer::GetTime() + hide;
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

    auto const now { Timer::GetTime() };
    if( now < fRefreshTime ) { return; } // nie czas jeszcze na zmiany

    // remove expired lines, wherever they are: with sounds overlapping a later line can end before an earlier one
    std::erase_if( aLines, [ now ]( TTranscript const &line ) { return line.fHide < now; } );
    UpdateRefreshTime();
}

// the next refresh comes with the end of the line which ends first
void
TTranscripts::UpdateRefreshTime() {

    fRefreshTime = std::numeric_limits<double>::max();
    for( auto const &line : aLines ) {
        fRefreshTime = std::min( fRefreshTime, line.fHide );
    }
}

} // namespace ui
