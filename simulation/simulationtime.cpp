/*
This Source Code Form is subject to the
terms of the Mozilla Public License, v.
2.0. If a copy of the MPL was not
distributed with this file, You can
obtain one at
http://mozilla.org/MPL/2.0/.
*/

#include "stdafx.h"
#include "simulation/simulationtime.h"
#include "simulation/scenarioshift.h"
#include "simulation/yearday.h"

#include "utilities/globalsession.h"
#include "utilities/utilities.h"
#include "environment/liveweather.h"
#include "simulation/simulationenvironment.h"
#include "utilities/Logs.h"
#include <array>
#include <format>

namespace simulation {

scenario_time Time;

} // simulation

void
scenario_time::init(std::time_t timestamp) {
    std::array<std::array<char, 13>, 2> const monthdaycounts { {
        { 0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 },
        { 0, 31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 } } };
    m_monthdaycounts = monthdaycounts;

    // potentially adjust scenario clock
    auto const requestedtime { clamp_circular<int>( m_time.wHour * 60 + m_time.wMinute + scenario_shift::Minutes( Global.ScenarioTimeOffset ), 24 * 60 ) };
    auto const requestedhour { requestedtime / 60 % 24 };
    auto const requestedminute { requestedtime % 60 };
    // cache requested elements, if any

	std::tm const tm = utc_tm(timestamp);
	std::tm const *tms = &tm;
	m_time.wYear = static_cast<uint16_t>(tms->tm_year + 1900);
	m_time.wMonth = static_cast<uint16_t>(tms->tm_mon + 1);
	m_time.wDayOfWeek = static_cast<uint16_t>(tms->tm_wday);
	m_time.wDay = static_cast<uint16_t>(tms->tm_mday);
	m_time.wHour = static_cast<uint16_t>(tms->tm_hour);
	m_time.wMinute = static_cast<uint16_t>(tms->tm_min);
	m_time.wSecond = static_cast<uint16_t>(tms->tm_sec);
	m_time.wMilliseconds = 0;

    // the live weather is the weather of now: the date of the system stands, whatever the scenario sets
    auto const live { live_weather::active() };
    if( ( Global.fMoveLight > 0.0 ) && ( false == live ) ) {
        // day and month of the year can be overridden by scenario setup
        daymonth( m_time.wDay, m_time.wMonth, m_time.wYear, static_cast<WORD>( Global.fMoveLight ) );
    }

    if( requestedhour != -1 ) { m_time.wHour = static_cast<WORD>( std::clamp( requestedhour, 0, 23 ) ); }
    if( requestedminute != -1 ) { m_time.wMinute = static_cast<WORD>( std::clamp( requestedminute, 0, 59 ) ); }
    // if the time is taken from the local clock (state_serializer::init_time()) leave the seconds intact, otherwise set them to zero
    if( ( false == Global.ScenarioTimeCurrent ) && ( false == live ) ) {
        m_time.wSecond = 0;
    }

    m_yearday = year_day( m_time.wDay, m_time.wMonth, m_time.wYear );
    // the clock kept with the one of the system: the time can't go faster (weather.live.locktime)
    Global.ClockLocked = live && Global.WeatherLiveLockTime;
    if( Global.ClockLocked ) {
        Global.fTimeSpeed = 1.0;
    }
    if( live ) {
        // the season of today as well
        Global.fMoveLight = static_cast<float>( m_yearday );
        simulation::Environment.compute_season( m_yearday );
        WriteLog( std::format( "Time: the date and the clock of the system, for the live weather (weather.mode live): {}.{}.{} {}:{}{}{}",
            m_time.wDay, m_time.wMonth, m_time.wYear, m_time.wHour, ( m_time.wMinute < 10 ? "0" : "" ), m_time.wMinute,
            ( Global.ClockLocked ? ", the time can't go faster (weather.live.locktime)" : "" ) ) );
    }

    compute_zone_bias();
}

void
scenario_time::compute_zone_bias() {

    // calculate time zone bias
    // retrieve relevant time zone info from system registry (or fall back on supplied default)
    // GE#660: select timezone matching defined geographic location and/or country
    struct registry_time_zone_info {
        long Bias;
        long StandardBias;
        long DaylightBias;
        SYSTEMTIME StandardDate;
        SYSTEMTIME DaylightDate;
    };
    registry_time_zone_info timezoneinfo = { -60, 0, -60, { 0, 10, 0, 5, 3, 0, 0, 0 }, { 0, 3, 0, 5, 2, 0, 0, 0 } };

    convert_transition_time( timezoneinfo.StandardDate );
    convert_transition_time( timezoneinfo.DaylightDate );

    auto zonebias { timezoneinfo.Bias };
    if( m_yearday < year_day( timezoneinfo.DaylightDate.wDay, timezoneinfo.DaylightDate.wMonth, m_time.wYear ) ) {
        zonebias += timezoneinfo.StandardBias;
    }
    else if( m_yearday < year_day( timezoneinfo.StandardDate.wDay, timezoneinfo.StandardDate.wMonth, m_time.wYear ) ) {
        zonebias += timezoneinfo.DaylightBias;
    }
    else {
        zonebias += timezoneinfo.StandardBias;
    }

	m_timezonebias = static_cast<double>(zonebias) / 60.0;
}

void
scenario_time::update( double const Deltatime ) {

    m_milliseconds += 1000.0 * Deltatime;
    while( m_milliseconds >= 1000.0 ) {

        ++m_time.wSecond;
        m_milliseconds -= 1000.0;
    }
    m_time.wMilliseconds = static_cast<uint16_t>(std::floor( m_milliseconds ));
    while( m_time.wSecond >= 60 ) {

        ++m_time.wMinute;
        m_time.wSecond -= 60;
    }
    while( m_time.wMinute >= 60 ) {

        ++m_time.wHour;
        m_time.wMinute -= 60;
    }
    auto const newday { m_time.wHour >= 24 };
    while( m_time.wHour >= 24 ) {

        ++m_time.wDay;
        ++m_time.wDayOfWeek;
        if( m_time.wDayOfWeek >= 7 ) {
            m_time.wDayOfWeek -= 7;
        }
        m_time.wHour -= 24;
    }
    int leap { is_leap( m_time.wYear ) };
    while( m_time.wDay > m_monthdaycounts[ leap ][ m_time.wMonth ] ) {

        m_time.wDay -= m_monthdaycounts[ leap ][ m_time.wMonth ];
        ++m_time.wMonth;
        // unlikely but we might've entered a new year
        if( m_time.wMonth > 12 ) {

            ++m_time.wYear;
            leap = is_leap( m_time.wYear );
            m_time.wMonth -= 12;
        }
    }
    if( newday ) {
        m_yearday = year_day( m_time.wDay, m_time.wMonth, m_time.wYear );
    }
}

int
scenario_time::year_day( int Day, const int Month, const int Year ) const {

    std::array<std::array<char, 13>, 2> const daytab = {{
        { 0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 },
        { 0, 31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 }
    }};

    int const leap { is_leap( Year ) };
    for( int i = 1; i < Month; ++i )
        Day += daytab[ leap ][ i ];

    return Day;
}

void
scenario_time::daymonth( WORD &Day, WORD &Month, WORD const Year, WORD const Yearday ) const {

    auto const date { calendar::date_of_day( Yearday, is_leap( Year ) ) };
    Month = static_cast<WORD>( date.month );
    Day = static_cast<WORD>( date.day );
}

void scenario_time::set_time(int yearday, int minute) {
	daymonth(m_time.wDay, m_time.wMonth, m_time.wYear, static_cast<uint16_t>(std::max(yearday, 0)));
	// of the date taken: the year may not have the day given
	m_yearday = year_day(m_time.wDay, m_time.wMonth, m_time.wYear);
	m_time.wHour = static_cast<uint16_t>(minute / 60);
	m_time.wMinute = minute % 60;
}

void scenario_time::restore( SYSTEMTIME const &Time, double const Milliseconds ) {
	m_time = Time;
	m_milliseconds = Milliseconds;
	m_time.wMilliseconds = static_cast<uint16_t>( std::floor( m_milliseconds ) );
	m_yearday = year_day( m_time.wDay, m_time.wMonth, m_time.wYear );
	// the date may be on the other side of the change to the time of the summer or back
	compute_zone_bias();
}

// calculates day of week for provided date
int
scenario_time::day_of_week( int const Day, int const Month, int const Year ) const {

	// using Zeller's congruence, http://en.wikipedia.org/wiki/Zeller%27s_congruence
	int const q = Day;
	int const m = Month > 2 ? Month : Month + 12;
	int const y = Month > 2 ? Year : Year - 1;

	int const h = ( q + 26 * (m + 1) / 10 + y + y / 4 + 6 * ( y / 100 ) + y / 400 ) % 7;
	
/*	return ( (h + 5) % 7 ) + 1; iso week standard, with monday = 1
*/	return (h + 6) % 7 + 1; // sunday = 1 numbering method, used in north america, japan 
}

// calculates day of month for specified weekday of specified month of the year
int
scenario_time::day_of_month( int const Week, int const Weekday, int const Month, int const Year ) const {

	int day = 0;
	int dayoffset = weekdays( day_of_week( 1, Month, Year ), Weekday );

    day = ( Week - 1 ) * 7 + 1 + dayoffset;

    if( Week == 5 ) {
        // 5th week potentially indicates last week in the month, not necessarily actual 5th
        std::array<std::array<char, 13>, 2> const daytab = {{
            { 0, 31, 28, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 },
            { 0, 31, 29, 31, 30, 31, 30, 31, 31, 30, 31, 30, 31 }
        }};
        int const leap { is_leap( Year ) };

        while( day > daytab[ leap ][ Month ] ) {
            day -= 7;
        }
    }

	return day;
}

// returns number of days between specified days of week
int
scenario_time::weekdays( int const First, int const Second ) const {

    if( Second >= First ) { return Second - First; }
    else { return 7 - First + Second; }
}

// helper, converts provided time transition date to regular date
void
scenario_time::convert_transition_time( SYSTEMTIME &Time ) const {

    // NOTE: windows uses 0-6 range for days of week numbering, our methods use 1-7
    Time.wDay = static_cast<uint16_t>(day_of_month( Time.wDay, Time.wDayOfWeek + 1, Time.wMonth, m_time.wYear ));
}

bool
scenario_time::is_leap( int const Year ) const {

    return Year % 4 == 0 && (Year % 100 != 0 || Year % 400 == 0);

}
//---------------------------------------------------------------------------
