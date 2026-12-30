#include "stdafx.h"
#include "doctest.h"

#include "audio/railsingingmodel.h"

#include <algorithm>
#include <array>
#include <cmath>
#include <cstdlib>
#include <iterator>
#include <numbers>
#include <span>
#include <vector>

// the singing of the rails (sound.railsinging): the volume the rail by the listener sings with for a train along
// it, the pitch a moving listener hears it with, and the looped sound it's played with

namespace {

namespace rs = audio::rail_singing;

rs::tuning const tuning {};
double constexpr rate { 44100.0 };
double constexpr railReference { 12.5 }; // m, the distance the audio plays the rail in full within: its range of 200 m over 16

rs::path welded( double const Distance ) {
	return { Distance, 0.0, 0 };
}

rs::train running( double const Speed, double const AxleLoad = 20.0 ) {
	return { Speed, AxleLoad };
}

rs::loops const &sound() {
	static auto const made { rs::make_sound( 44100, 3 ) };
	return made;
}

std::vector<std::int16_t> const &loop( rs::part const Part ) {
	return sound()[ rs::index( Part ) ];
}

// the power of the samples at one frequency (the Goertzel filter), for the whole of the loop
double power_at( std::vector<std::int16_t> const &Samples, double const Frequency ) {
	auto const coefficient { 2.0 * std::cos( 2.0 * std::numbers::pi * Frequency / rate ) };
	auto previous { 0.0 };
	auto beforeprevious { 0.0 };
	for( auto const sample : Samples ) {
		auto const current { sample + coefficient * previous - beforeprevious };
		beforeprevious = previous;
		previous = current;
	}
	auto const count { static_cast<double>( Samples.size() ) };
	return ( previous * previous + beforeprevious * beforeprevious - coefficient * previous * beforeprevious ) / ( count * count );
}

// the mean power of the samples over a range of frequencies, every few hertz
double band_power( std::vector<std::int16_t> const &Samples, double const From, double const To ) {
	auto sum { 0.0 };
	auto count { 0 };
	auto frequency { From };
	while( frequency < To ) {
		sum += power_at( Samples, frequency );
		++count;
		frequency += 23.7;
	}
	return sum / count;
}

double root_mean_square( std::vector<std::int16_t> const &Samples ) {
	auto power { 0.0 };
	for( auto const sample : Samples ) {
		power += static_cast<double>( sample ) * sample;
	}
	return std::sqrt( power / static_cast<double>( Samples.size() ) );
}

} // namespace

TEST_CASE("rail singing: the farther the train along the rails, the quieter the rail") {
	auto const close { rs::gain( welded( 200.0 ), running( 100.0 ), tuning ) };
	auto const middle { rs::gain( welded( 400.0 ), running( 100.0 ), tuning ) };
	auto const distant { rs::gain( welded( 700.0 ), running( 100.0 ), tuning ) };
	CHECK(close > middle);
	CHECK(middle > distant);
	CHECK(distant > 0.0);
}

TEST_CASE("rail singing: the joints and the switches on the way take a part of the sound") {
	auto const plain { rs::gain( welded( 500.0 ), running( 100.0 ), tuning ) };
	auto const jointed { rs::gain( { 500.0, 5.0, 0 }, running( 100.0 ), tuning ) };
	auto const switched { rs::gain( { 500.0, 0.0, 2 }, running( 100.0 ), tuning ) };
	CHECK(jointed < plain);
	CHECK(switched < plain);
	CHECK(jointed == doctest::Approx( plain * std::pow( 10.0, -5.0 * tuning.loss.joint / 20.0 ) ));
	// a jointed line carries the sound a much shorter way than a welded one: rails of 25 m
	CHECK(rs::gain( welded( 1000.0 ), running( 100.0 ), tuning ) > 0.0);
	CHECK(rs::gain( { 1000.0, 40.0, 0 }, running( 100.0 ), tuning ) == 0.0);
	// a heavy, fast train on a welded line is heard from 2 km, as in the quiet of the night
	CHECK(rs::gain( welded( 2000.0 ), { 160.0, 20.0, 40.0 }, tuning ) > 0.0);
	CHECK(rs::gain( welded( 2000.0 ), running( 100.0 ), tuning ) == 0.0);
}

TEST_CASE("rail singing: a faster train sings louder, a standing or crawling one not at all") {
	CHECK(rs::gain( welded( 500.0 ), running( 0.0 ), tuning ) == 0.0);
	CHECK(rs::gain( welded( 500.0 ), running( tuning.speed.silent ), tuning ) == 0.0);
	// the rails stay silent up to 50 km/h, the least speed CNOSSOS-EU reckons the rolling noise from
	CHECK(rs::gain( welded( 500.0 ), running( 20.0 ), tuning ) == 0.0);
	CHECK(rs::gain( welded( 500.0 ), running( 50.0 ), tuning ) == 0.0);
	CHECK(rs::gain( welded( 500.0 ), running( 60.0 ), tuning ) > 0.0);
	CHECK(rs::gain( welded( 500.0 ), running( 80.0 ), tuning ) < rs::gain( welded( 500.0 ), running( 120.0 ), tuning ));
	// the direction of the run doesn't matter
	CHECK(rs::gain( welded( 500.0 ), running( -80.0 ), tuning ) == doctest::Approx( rs::gain( welded( 500.0 ), running( 80.0 ), tuning ) ));
}

namespace {

// the level of the source against that of 4 axles of 20 t at 100 km/h, dB
double source_level( double const Speed, double const AxleLoad ) {
	auto const reference { rs::gain( welded( 0.5 * tuning.fade.full_from ), running( tuning.speed.reference, tuning.load_reference ), tuning ) };
	return 20.0 * std::log10( rs::gain( welded( 0.5 * tuning.fade.full_from ), running( Speed, AxleLoad ), tuning ) / reference );
}

} // namespace

TEST_CASE("rail singing: the speed gives the volume of the rolling noise in the band of the singing, as CNOSSOS-EU does") {
	// the roughness of the rail and of a wheel with composite blocks and the contact filter of the load at the wavelength
	// the speed turns 1250 Hz into (Directive (EU) 2015/996, Annex II, Appendix G): for an axle of 20 t close to the 30 lg(v)
	// of rolling noise
	CHECK(source_level( 160.0, 20.0 ) == doctest::Approx( 6.38 ).epsilon( 0.01 ));
	CHECK(source_level( 200.0, 20.0 ) == doctest::Approx( 8.45 ).epsilon( 0.01 ));
	CHECK(source_level( 160.0, 20.0 ) == doctest::Approx( 30.0 * std::log10( 160.0 / 100.0 ) ).epsilon( 0.06 ));
	// from 50 to 70 km/h the sound comes in
	CHECK(source_level( 60.0, 20.0 ) == doctest::Approx( -12.3 ).epsilon( 0.01 ));
	CHECK(source_level( 80.0, 20.0 ) == doctest::Approx( -3.6 ).epsilon( 0.02 ));
	// no louder than the cap, however fast
	CHECK(rs::gain( welded( 0.5 * tuning.fade.full_from ), running( 1000.0 ), tuning )
		== doctest::Approx( rs::gain( welded( 0.5 * tuning.fade.full_from ), running( tuning.speed.reference ), tuning ) * tuning.source_cap ));
}

TEST_CASE("rail singing: a heavier axle sings a little quieter, its contact patch filtering the short roughness") {
	// the contact filter of Table G-2 for a wheel of 920 mm, read for the load of a wheel: 12 t of an EMU against 20 t of a
	// locomotive, the most the table tells (100 kN a wheel), so 22.5 t of a loaded wagon is as 20 t
	CHECK(source_level( 100.0, 12.0 ) == doctest::Approx( 1.94 ).epsilon( 0.01 ));
	CHECK(source_level( 100.0, 22.5 ) == doctest::Approx( -0.07 ).epsilon( 0.05 ));
	// the faster, the longer the wavelength and the less the filter takes: the loads come nearer each other
	CHECK(source_level( 200.0, 12.0 ) - source_level( 200.0, 20.0 ) < source_level( 100.0, 12.0 ) - source_level( 100.0, 20.0 ));
	// a load not known is taken as the reference one
	CHECK(rs::gain( welded( 500.0 ), running( 100.0, 0.0 ), tuning ) == doctest::Approx( rs::gain( welded( 500.0 ), running( 100.0 ), tuning ) ));
}

TEST_CASE("rail singing: every axle of a train adds to the sound as a sound power") {
	auto const locomotive { rs::gain( welded( 500.0 ), { 100.0, 20.0, 4.0 }, tuning ) };
	CHECK(rs::gain( welded( 500.0 ), { 100.0, 20.0, 16.0 }, tuning ) == doctest::Approx( 2.0 * locomotive ));
	CHECK(rs::gain( welded( 500.0 ), { 100.0, 20.0, 1000.0 }, tuning ) == doctest::Approx( tuning.axlesCap * locomotive ));
	// the axles farther along the train count less, the rail taking its loss on the way from them
	std::array const train { rs::AxleGroup { 0.0, 4.0 }, rs::AxleGroup { 100.0, 4.0 } };
	CHECK(rs::EffectiveAxles( train, 0.0 ) == doctest::Approx( 8.0 ));
	CHECK(rs::EffectiveAxles( train, 0.04 ) == doctest::Approx( 4.0 + 4.0 * std::pow( 10.0, -0.4 ) ));
	CHECK(rs::EffectiveAxles( std::span<rs::AxleGroup const> {}, 0.04 ) == 0.0);
}

TEST_CASE("rail singing: a long fast train doesn't drive any part of the sound past the full volume of a source") {
	// OpenAL holds the gain of a source at 1, so a louder part would be cut flat as the train nears
	auto const heard { rs::hear( welded( tuning.close.from ), { 160.0, 14.0, 40.0 }, tuning ) };
	CHECK(std::ranges::max( heard ) > 0.0);
	CHECK(std::ranges::max( heard ) <= 1.0);
}

TEST_CASE("rail singing: the distance takes the volume down as OpenAL does, clamped, with the rolloff of every source") {
	CHECK(tuning.rolloff == doctest::Approx( 1.75 ));
	// in full within the reference distance
	CHECK(rs::InverseDistance( 0.5 * railReference, railReference, tuning.rolloff ) == doctest::Approx( 1.0 ));
	CHECK(rs::InverseDistance( railReference, railReference, tuning.rolloff ) == doctest::Approx( 1.0 ));
	// AL_INVERSE_DISTANCE_CLAMPED: reference / ( reference + rolloff * ( distance - reference ) )
	CHECK(rs::InverseDistance( 2.0 * railReference, railReference, tuning.rolloff ) == doctest::Approx( 1.0 / 2.75 ));
	CHECK(rs::InverseDistance( 4.0 * railReference, railReference, tuning.rolloff ) == doctest::Approx( 1.0 / 6.25 ));
	// with a rolloff of 1 it is reference / distance
	CHECK(rs::InverseDistance( 4.0 * railReference, railReference, 1.0 ) == doctest::Approx( 0.25 ));
}

TEST_CASE("rail singing: a closed cab takes cabLoss of the singing, the soundproofing of the audio included") {
	// what a cab of the game soundproofs a sound from the outside with: EU07_SOUNDPROOFING_STRONG
	auto const strong { std::sqrt( 0.2 ) };
	auto const total { std::pow( 10.0, -tuning.cabLoss / 20.0 ) };
	// the audio takes the soundproofing as the gain and as the share of the reference distance it plays the source in full within
	auto const applied { [ strong ]( double const Distance ) {
		return strong * rs::InverseDistance( Distance, strong * railReference, tuning.rolloff ) / rs::InverseDistance( Distance, railReference, tuning.rolloff ); } };
	for( auto const distance : { 0.25 * railReference, 0.6 * railReference, railReference, 2.0 * railReference, 100.0 * railReference } ) {
		CAPTURE(distance);
		CHECK(rs::CabShare( strong, distance, railReference, tuning ) * applied( distance ) == doctest::Approx( total ));
	}
	// within the reference distance taken down by the soundproofing the audio takes it once, -7 dB, so the rest is -13 dB
	CHECK(20.0 * std::log10( rs::CabShare( strong, 0.25 * railReference, railReference, tuning ) ) == doctest::Approx( -13.0 ).epsilon( 0.01 ));
	// at the reference distance the rolloff takes the most, about -17 dB, so the rest is about -3 dB
	CHECK(20.0 * std::log10( rs::CabShare( strong, railReference, railReference, tuning ) ) == doctest::Approx( -3.0 ).epsilon( 0.02 ));
	// far away it is the soundproofing twice, -14 dB, so the rest is -6 dB
	CHECK(20.0 * std::log10( rs::CabShare( strong, 1000.0 * railReference, railReference, tuning ) ) == doctest::Approx( -6.0 ).epsilon( 0.02 ));
	// never louder than the audio plays it, however weak the soundproofing a vehicle sets
	CHECK(rs::CabShare( 0.01, 4.0 * railReference, railReference, tuning ) == doctest::Approx( 1.0 ));
	// a sound the audio silences stays as it is
	CHECK(rs::CabShare( 0.0, 4.0 * railReference, railReference, tuning ) == doctest::Approx( 1.0 ));
}

TEST_CASE("rail singing: the smacks grow with the load and the speed faster than the singing") {
	CHECK(rs::smack_share( running( 100.0, tuning.load_reference ), tuning ) == doctest::Approx( 1.0 ));
	CHECK(rs::smack_share( running( 100.0, 3.5 ), tuning ) < rs::smack_share( running( 100.0, 12.0 ), tuning ));
	CHECK(rs::smack_share( running( 60.0 ), tuning ) < rs::smack_share( running( 120.0 ), tuning ));
	CHECK(rs::smack_share( running( 400.0, 100.0 ), tuning ) == doctest::Approx( tuning.smack.cap ));
}

TEST_CASE("rail singing: the smacks of a far train are drawn out, of a near one short") {
	CHECK(rs::far_share( tuning.smacks_near - 100.0, tuning ) == 0.0);
	CHECK(rs::far_share( tuning.smacks_far + 100.0, tuning ) == 1.0);
	auto const between { rs::far_share( 0.5 * ( tuning.smacks_near + tuning.smacks_far ), tuning ) };
	CHECK(between > 0.0);
	CHECK(between < 1.0);
}

TEST_CASE("rail singing: near the train the singing is lost in its noise, 10-20 m from it nothing is heard") {
	CHECK(rs::gain( welded( tuning.close.from ), running( 100.0 ), tuning ) > 0.0);
	CHECK(rs::gain( welded( 0.5 * ( tuning.close.from + tuning.close.to ) ), running( 100.0 ), tuning ) < rs::gain( welded( tuning.close.from ), running( 100.0 ), tuning ));
	for( auto const distance : { 0.0, 10.0, 15.0, 20.0 } ) {
		CAPTURE(distance);
		auto const heard { rs::hear( welded( distance ), running( 160.0, 22.5 ), tuning ) };
		CHECK(std::ranges::all_of( heard, []( double const Volume ) { return Volume == 0.0; } ));
	}
}

TEST_CASE("rail singing: a listener standing still hears the rail at its own pitch") {
	auto const ahead { rs::hear( welded( 300.0 ), running( 120.0 ), tuning ) };
	CHECK(rs::ListenerPitch( 0.0, ahead, {}, 0.25, tuning ) == 1.0);
	// nothing heard, nothing shifted
	CHECK(rs::ListenerPitch( 30.0, {}, {}, 0.25, tuning ) == 1.0);
}

TEST_CASE("rail singing: a listener moving along the rail hears it higher towards the train, lower away from it") {
	auto const train { rs::hear( welded( 300.0 ), running( 120.0 ), tuning ) };
	auto const speed { 100.0 / 3.6 };
	// as OpenAL shifts a still source for a listener moving towards it: 1 + factor * v / c
	CHECK(rs::ListenerPitch( speed, train, {}, 0.25, tuning ) == doctest::Approx( 1.0 + 0.25 * speed / 343.3 ));
	CHECK(rs::ListenerPitch( -speed, train, {}, 0.25, tuning ) == doctest::Approx( 1.0 - 0.25 * speed / 343.3 ));
	// the train behind: the other way round
	CHECK(rs::ListenerPitch( speed, {}, train, 0.25, tuning ) == doctest::Approx( 1.0 - 0.25 * speed / 343.3 ));
	// as strong as the Doppler effect of the audio, none without it
	CHECK(rs::ListenerPitch( speed, train, {}, 1.0, tuning ) == doctest::Approx( 1.0 + speed / 343.3 ));
	CHECK(rs::ListenerPitch( speed, train, {}, 0.0, tuning ) == 1.0);
	// a train as loud on each side: the shifts of the two cancel out
	CHECK(rs::ListenerPitch( speed, train, train, 0.25, tuning ) == doctest::Approx( 1.0 ));
	// a louder train ahead takes the most of it: its share of the sound power, less that of the train behind
	auto const quieter { rs::hear( welded( 600.0 ), running( 120.0 ), tuning ) };
	auto const power { []( rs::heard const &Heard ) {
		auto sum { 0.0 };
		for( auto const volume : Heard ) {
			sum += volume * volume;
		}
		return sum; } };
	auto const share { ( power( train ) - power( quieter ) ) / ( power( train ) + power( quieter ) ) };
	CHECK(share > 0.0);
	CHECK(rs::ListenerPitch( speed, train, quieter, 0.25, tuning ) == doctest::Approx( 1.0 + 0.25 * speed * share / 343.3 ));
}

TEST_CASE("rail singing: the plums of a far train are rarer and quieter") {
	auto const near_by { rs::hear( welded( 60.0 ), running( 120.0 ), tuning ) };
	auto const far_away { rs::hear( welded( 1000.0 ), running( 120.0 ), tuning ) };
	auto const plums_near { rs::index( rs::part::plums_near ) };
	auto const plums_far { rs::index( rs::part::plums_far ) };
	auto const smacks { []( rs::heard const &Heard ) {
		return std::hypot( Heard[ rs::index( rs::part::smacks_near ) ], Heard[ rs::index( rs::part::smacks_far ) ] ); } };
	CHECK(near_by[ plums_far ] == doctest::Approx( 0.0 ));
	CHECK(far_away[ plums_near ] == doctest::Approx( 0.0 ));
	CHECK(far_away[ plums_far ] == doctest::Approx( smacks( far_away ) * std::pow( 10.0, tuning.plums.far_level / 20.0 ) ));
	// the far loop has fewer of them: less of the sound in it
	CHECK(root_mean_square( loop( rs::part::plums_far ) ) < 0.8 * root_mean_square( loop( rs::part::plums_near ) ));
}

TEST_CASE("rail singing: nothing is heard from beyond the search, and the sound comes in ever faster on the way from it") {
	CHECK(rs::gain( welded( tuning.search_distance + 1.0 ), running( 200.0 ), tuning ) == 0.0);
	CHECK(rs::smack_gain( welded( tuning.search_distance + 1.0 ), running( 200.0 ), tuning ) == 0.0);
	auto const coming { rs::smack_gain( welded( 0.5 * ( tuning.fade.full_from + tuning.search_distance ) ), running( 200.0 ), tuning ) };
	CHECK(coming > 0.0);
	CHECK(coming < rs::smack_gain( welded( tuning.fade.full_from ), running( 200.0 ), tuning ));
	// of the same 200 m of the way, the last ones before full bring more than the first ones: the dB grow ever faster. the
	// rail itself takes the same over both, so it doesn't count
	auto const level { []( double const Distance ) {
		return 20.0 * std::log10( rs::smack_gain( welded( Distance ), running( 200.0, 30.0 ), tuning ) ); } };
	auto const first { level( tuning.search_distance - 250.0 ) - level( tuning.search_distance - 50.0 ) };
	auto const last { level( tuning.fade.full_from ) - level( tuning.fade.full_from + 200.0 ) };
	CHECK(last > 2.0 * first);
	// in full at fade.full_from, without a step
	CHECK(level( tuning.fade.full_from ) - level( tuning.fade.full_from + 1.0 ) < 0.2);
}

TEST_CASE("rail singing: the smacks come out of the singing from farther away") {
	auto const ratio { []( double const Distance ) {
		return rs::smack_gain( welded( Distance ), running( 130.0 ), tuning ) / rs::gain( welded( Distance ), running( 130.0 ), tuning ); } };
	CHECK(ratio( 90.0 ) > ratio( 60.0 ));
	CHECK(ratio( 90.0 ) / ratio( 60.0 ) == doctest::Approx( std::pow( 10.0, ( 1.0 - tuning.smack.loss_share ) * tuning.loss.welded * 30.0 / 20.0 ) ));
	// still heard where the singing has gone below hearing
	CHECK(rs::gain( { 450.0, 0.0, 12 }, running( 130.0, 12.0 ), tuning ) == 0.0);
	CHECK(rs::smack_gain( { 450.0, 0.0, 12 }, running( 130.0, 12.0 ), tuning ) > 0.0);
}

TEST_CASE("rail singing: the two sides add up as sound powers") {
	auto const both { rs::combine( { 0.3, 0.6, 0.0, 0.0, 0.0 }, { 0.4, 0.8, 0.0, 0.0, 0.0 } ) };
	CHECK(both[ rs::index( rs::part::singing ) ] == doctest::Approx( 0.5 ));
	CHECK(both[ rs::index( rs::part::smacks_near ) ] == doctest::Approx( 1.0 ));
	CHECK(rs::combine( {}, {} )[ rs::index( rs::part::singing ) ] == 0.0);
}

TEST_CASE("rail singing: the sound is the same for the same seed, its loops all of one length") {
	auto const &first { sound() };
	auto const second { rs::make_sound( 44100, 3 ) };
	auto const other { rs::make_sound( 44100, 4 ) };
	for( auto const &samples : first ) {
		CHECK(samples.size() == rs::loop_length);
	}
	CHECK(first == second);
	CHECK(first[ rs::index( rs::part::singing ) ] != other[ rs::index( rs::part::singing ) ]);
	CHECK(rs::make_sound( 0, 3 )[ rs::index( rs::part::singing ) ].empty());
}

TEST_CASE("rail singing: what a near train gives peaks at -3 dB of the full scale") {
	auto const &loops { sound() };
	using enum rs::part;
	auto peak { 0 };
	for( std::size_t idx = 0; idx < rs::loop_length; ++idx ) {
		auto sum { 0 };
		for( auto const part : { singing, smacks_near, plums_near } ) {
			sum += loops[ rs::index( part ) ][ idx ];
		}
		peak = std::max( peak, std::abs( sum ) );
	}
	CHECK(peak == doctest::Approx( 0.7079 * 32767.0 ).epsilon( 0.001 ));
}

TEST_CASE("rail singing: the loops run into their starts without a jump") {
	for( auto const &samples : sound() ) {
		auto steepest { 0 };
		for( std::size_t idx = 1; idx < samples.size(); ++idx ) {
			steepest = std::max( steepest, std::abs( samples[ idx ] - samples[ idx - 1 ] ) );
		}
		CHECK(std::abs( samples.front() - samples.back() ) <= steepest);
	}
}

TEST_CASE("rail singing: the singing is of the close tones near 1.3 kHz and of the ring near 7.84 kHz") {
	auto const &singing { loop( rs::part::singing ) };
	auto const tones { band_power( singing, 1250.0, 1470.0 ) };
	auto const middle { band_power( singing, 3000.0, 5000.0 ) };
	auto const ring { band_power( singing, 7700.0, 7950.0 ) };
	auto const beside { band_power( singing, 6000.0, 6500.0 ) };
	CHECK(tones > 30.0 * middle);
	CHECK(ring > 5.0 * beside);
}

TEST_CASE("rail singing: the smacks are swells of the singing band now and then, the far ones drawn out") {
	auto const &nearby { loop( rs::part::smacks_near ) };
	auto const quiet { std::ranges::count_if( nearby, []( std::int16_t const Sample ) { return std::abs( Sample ) < 30; } ) };
	CHECK(static_cast<double>( quiet ) > 0.5 * static_cast<double>( nearby.size() ));
	CHECK(band_power( nearby, 1250.0, 1470.0 ) > 100.0 * band_power( nearby, 3000.0, 6000.0 ));
	// of the same peak but longer, the far ones carry more of the sound
	CHECK(root_mean_square( loop( rs::part::smacks_far ) ) > 1.3 * root_mean_square( nearby ));
}

TEST_CASE("rail singing: the plums are short falling tones near 1 kHz, one now and then") {
	auto const &plums { loop( rs::part::plums_near ) };
	auto const quiet { std::ranges::count_if( plums, []( std::int16_t const Sample ) { return Sample == 0; } ) };
	// one every 1-2 s, some 50 ms long: silence most of the time
	CHECK(static_cast<double>( quiet ) > 0.9 * static_cast<double>( plums.size() ));
	CHECK(band_power( plums, 900.0, 1350.0 ) > 100.0 * band_power( plums, 2500.0, 5000.0 ));
	// the tone falls: in the first part of a plum it's higher than in the last
	auto const start { static_cast<std::size_t>( std::distance( plums.begin(), std::ranges::find_if( plums, []( std::int16_t const Sample ) { return Sample != 0; } ) ) ) };
	REQUIRE(start + 2000 < plums.size());
	auto crossings { []( std::vector<std::int16_t> const &Samples, std::size_t const From, std::size_t const To ) {
		auto count { 0 };
		for( auto idx = From + 1; idx < To; ++idx ) {
			if( ( Samples[ idx - 1 ] < 0 ) != ( Samples[ idx ] < 0 ) ) { ++count; }
		}
		return count; } };
	CHECK(crossings( plums, start, start + 500 ) > crossings( plums, start + 1000, start + 1500 ));
}

TEST_CASE("rail singing: the sound is balanced over sixths of an octave from 25 Hz up to 20 kHz or half the rate") {
	struct expected {
		double sampleRate;
		std::size_t count;
		double last;
	};
	// 25 * 2^(57/6) = 18101.9 Hz is the last one under 20 kHz, 25 * 2^(52/6) = 10159.4 Hz the last one under 11025 Hz
	std::array const cases { expected { 44100.0, 58, 18101.934 }, expected { 48000.0, 58, 18101.934 },
	                         expected { 96000.0, 58, 18101.934 }, expected { 22050.0, 53, 10159.367 } };
	for( auto const &item : cases ) {
		CAPTURE(item.sampleRate);
		auto const centres { rs::BalanceCentres( item.sampleRate ) };
		REQUIRE(centres.size() == item.count);
		CHECK(centres.front() == 25.0);
		CHECK(centres.back() == doctest::Approx( item.last ).epsilon( 1e-6 ));
		for( std::size_t idx = 1; idx < centres.size(); ++idx ) {
			CHECK(centres[ idx ] / centres[ idx - 1 ] == doctest::Approx( std::pow( 2.0, 1.0 / 6.0 ) ).epsilon( 1e-12 ));
		}
	}
	CHECK(rs::BalanceCentres( 0.0 ).empty());
}
