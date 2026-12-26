
#pragma once

#include <deque>
#include <limits>
#include <string>

namespace ui {

// klasa obsługująca linijkę napisu do dźwięku
struct TTranscript {

    double fShow; // czas pokazania [s], as Timer::GetTime() counts it
    double fHide; // czas ukrycia/usunięcia [s]
    std::string asText; // tekst gotowy do wyświetlenia (usunięte znaczniki czasu)
    bool bItalic; // czy kursywa (dźwięk nieistotny dla prowadzącego)
};

// klasa obsługująca napisy do dźwięków
class TTranscripts { 

public:
// constructors
    TTranscripts() = default;
// methods
    void AddLine( std::string_view txt, float show, float hide, bool it );
    // dodanie tekstów, długość dźwięku, czy istotne
    void Add( std::string const &txt, bool background = false );
    // usuwanie niepotrzebnych (ok. 10 razy na sekundę)
    void Update();
    std::deque<TTranscript> const &Lines() const { return aLines; }

private:
// methods
    void UpdateRefreshTime();
// members
    std::deque<TTranscript> aLines;
    double fRefreshTime { std::numeric_limits<double>::max() }; // wartość zaporowa

};

// the captions on the screen
TTranscripts &Transcripts();

} // namespace ui
