#include "stdafx.h"
#include "environment/celestialbody.h"
#include "environment/degrees.h"
#include "utilities/utilities.h"
#include "simulation/simulationtime.h"

void celestial_body::init_time_zone()
{
	m_observer.timeZone = -1.0 * simulation::Time.zone_bias();
}

void celestial_body::setLocation(float const Longitude, float const Latitude)
{
	// convert fraction from geographical base of 6o minutes
	auto const degrees{[](float const Value) {
		auto const whole{static_cast<int>(Value)};
		return whole + (Value - static_cast<float>(whole)) * 100.0 / 60.0;
	}};
	m_observer.longitude = degrees(Longitude);
	m_observer.latitude = degrees(Latitude);
}

void celestial_body::set_observer(double const Longitude, double const Latitude)
{
	m_observer.longitude = Longitude;
	m_observer.latitude = Latitude;
}

void celestial_body::setTime(int const Hour, int const Minute, int const Second)
{
	m_observer.hour = std::clamp(Hour, -1, 23);
	m_observer.minute = std::clamp(Minute, -1, 59);
	m_observer.second = std::clamp(Second, -1, 59);
}

void celestial_body::setTemperature(float const Temperature)
{
	m_observer.temp = Temperature;
}

void celestial_body::setPressure(float const Pressure)
{
	m_observer.press = Pressure;
}

double celestial_body::day_number()
{
	SYSTEMTIME localtime = simulation::Time.data(); // time for the calculation

	if (m_observer.hour >= 0)
	{
		localtime.wHour = static_cast<uint16_t>(m_observer.hour);
	}
	if (m_observer.minute >= 0)
	{
		localtime.wMinute = static_cast<uint16_t>(m_observer.minute);
	}
	if (m_observer.second >= 0)
	{
		localtime.wSecond = static_cast<uint16_t>(m_observer.second);
	}

	double const localut = localtime.wHour + localtime.wMinute / 60.0 // too low resolution, noticeable skips
	                       + localtime.wSecond / 3600.0; // good enough in normal circumstances

	// Universal Coordinated (Greenwich standard) time
	m_observer.utime = localut - m_observer.timeZone;

	return 367 * localtime.wYear - 7 * (localtime.wYear + (localtime.wMonth + 9) / 12) / 4 + 275 * localtime.wMonth / 9 + localtime.wDay - 730530 +
	       (localut - m_observer.timeZone) / 24.0; // the orbital elements count days of universal time
}

void celestial_body::place_over_horizon(double const Daynumber)
{
	// Greenwich mean sidereal time (hours)
	// (Schlyter: GMST0 = sun's mean longitude + 180 degrees, for the day number counted from 2000 Jan 0.0 UT)
	m_observer.gmst = clamp_circular(6.5991604 + 0.0657098242 * Daynumber + m_observer.utime, 24.0);

	// local mean sidereal time (deg)
	m_observer.lmst = clamp_circular(m_observer.gmst * 15.0 + m_observer.longitude);

	// hour angle
	m_body.hrang = m_observer.lmst - m_body.rascen;

	if (m_body.hrang < -180.0)
	{
		m_body.hrang += 360.0; // (force it between -180 and 180 degrees)
	}
	else if (m_body.hrang > 180.0)
	{
		m_body.hrang -= 360.0;
	}

	double const tdatcd = std::cos(degtorad * m_body.declin);
	double const tdatch = std::cos(degtorad * m_body.hrang);
	double const tdatcl = std::cos(degtorad * m_observer.latitude);
	double const tdatsd = std::sin(degtorad * m_body.declin);
	double const tdatsl = std::sin(degtorad * m_observer.latitude);

	// cosine of the solar zenith angle (watch out for the roundoff errors)
	double const cz = std::clamp(tdatsd * tdatsl + tdatcd * tdatcl * tdatch, -1.0, 1.0);

	m_body.zenetr = std::acos(cz) * radtodeg;
	m_body.elevetr = 90.0 - m_body.zenetr;
}

void celestial_body::refract()
{
	double refcor = 0.0; // temporary refraction correction

	// if the sun is near zenith, the algorithm bombs; refraction near 0.
	if (m_body.elevetr <= 85.0)
	{
		double const tanelev = std::tan(degtorad * m_body.elevetr); // tangent of the solar elevation angle
		if (m_body.elevetr >= 5.0)
		{
			refcor = 58.1 / tanelev - 0.07 / std::pow(tanelev, 3) + 0.000086 / std::pow(tanelev, 5);
		}
		else if (m_body.elevetr >= -0.575)
		{
			refcor = 1735.0 + m_body.elevetr * (-518.2 + m_body.elevetr * (103.4 + m_body.elevetr * (-12.79 + m_body.elevetr * 0.711)));
		}
		else
		{
			refcor = -20.774 / tanelev;
		}

		double const prestemp = m_observer.press * 283.0 / (1013.0 * (273.0 + m_observer.temp)); // temporary pressure/temperature correction
		refcor *= prestemp / 3600.0;
	}

	// refracted solar elevation angle
	m_body.elevref = m_body.elevetr + refcor;

	// refracted solar zenith angle
	m_body.zenref = 90.0 - m_body.elevref;
}

// x to the west, y up, z to the north. the azimuth follows from the hour angle, the declination and the latitude; it is not the
// hour angle itself
void celestial_body::update_direction()
{
	auto const hourangle{glm::radians(m_body.hrang)};
	auto const declination{glm::radians(m_body.declin)};
	auto const latitude{glm::radians(m_observer.latitude)};
	auto const elevation{glm::radians(m_body.elevref)};
	auto const west{std::cos(declination) * std::sin(hourangle)};
	auto const north{std::cos(latitude) * std::sin(declination) - std::sin(latitude) * std::cos(declination) * std::cos(hourangle)};
	auto const horizontal{std::hypot(west, north)};
	if (horizontal < 1e-9)
	{
		m_position = {0.f, (m_body.elevref >= 0.0 ? 1.f : -1.f), 0.f};
		return;
	}
	auto const scale{std::cos(elevation) / horizontal};
	m_position = glm::normalize(glm::vec3(static_cast<float>(west * scale), static_cast<float>(std::sin(elevation)), static_cast<float>(north * scale)));
}

double celestial_body::irradiance()
{
	m_body.dayang = (simulation::Time.year_day() - 1) * 360.0 / 365.0;
	double const sd = std::sin(degtorad * m_body.dayang); // sine of the day angle
	double const cd = std::cos(degtorad * m_body.dayang); // cosine of the day angle or delination
	m_body.erv = 1.000110 + 0.034221 * cd + 0.001280 * sd;
	double const d2 = 2.0 * m_body.dayang;
	double const c2 = std::cos(degtorad * d2);
	double const s2 = std::sin(degtorad * d2);
	m_body.erv += 0.000719 * c2 + 0.000077 * s2;

	double const solcon = 1367.0; // Solar constant, 1367 W/sq m

	m_body.coszen = std::cos(degtorad * m_body.zenref);
	if (m_body.coszen > 0.0)
	{
		m_body.etrn = solcon * m_body.erv;
		m_body.etr = m_body.etrn * m_body.coszen;
	}
	else
	{
		m_body.etrn = 0.0;
		m_body.etr = 0.0;
	}
	return m_body.etr;
}
