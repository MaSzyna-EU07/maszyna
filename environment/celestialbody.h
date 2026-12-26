#pragma once

#include <glm/glm.hpp>

// a body on the sky of an observer on the ground: what the sun (cSun) and the moon (cMoon) have in common. where the body is among
// the stars is worked out by each of them; from there the way to its place over the horizon and to its light is the same
class celestial_body
{

  public:
	// returns vector pointing at the body
	glm::vec3 getDirection() const { return m_position; }
	// returns current elevation above horizon
	float getAngle() const { return static_cast<float>(m_body.elevref); }
	// local mean sidereal time, degrees, and the latitude of the observer, degrees north: what turns the stars
	double getSiderealTime() const { return m_observer.lmst; }
	double getLatitude() const { return m_observer.latitude; }
	// sets current time, overriding one acquired from the system clock
	void setTime(int Hour, int Minute, int Second);
	// sets current geographic location
	void setLocation(float Longitude, float Latitude);
	// the place of the observer in decimal degrees, east and north (setLocation takes degrees and minutes after the point)
	void set_observer(double Longitude, double Latitude);
	// sets ambient temperature in degrees C.
	void setTemperature(float Temperature);
	// sets surface pressure in milibars
	void setPressure(float Pressure);

  protected:
	struct celestialbody
	{ // main planet parameters
		double dayang{0.0}; // day angle (daynum*360/year-length) degrees
		double phlong{0.0}; // longitude of perihelion
		double mnlong{0.0}; // mean longitude, degrees
		double mnanom{0.0}; // mean anomaly, degrees
		double tranom{0.0}; // true anomaly, degrees
		double eclong{0.0}; // ecliptic longitude, degrees.
		double eclat{0.0}; // ecliptic latitude, degrees.
		double oblecl{0.0}; // obliquity of ecliptic.
		double declin{0.0}; // declination--zenith angle of solar noon at equator, degrees NORTH.
		double rascen{0.0}; // right ascension, degrees
		double hrang{0.0}; // hour angle--hour of sun from solar noon, degrees WEST
		double zenetr{0.0}; // solar zenith angle, no atmospheric correction (= ETR)
		double zenref{0.0}; // solar zenith angle, deg. from zenith, refracted
		double coszen{0.0}; // cosine of refraction corrected solar zenith angle
		double elevetr{0.0}; // solar elevation, no atmospheric correction (= ETR)
		double elevref{0.0}; // solar elevation angle, deg. from horizon, refracted.
		double distance{0.0}; // distance from earth, of the sun in AUs, of the moon in earth radii
		double erv{0.0}; // earth radius vector (multiplied to solar constant)
		double etr{0.0}; // extraterrestrial (top-of-atmosphere) W/sq m global horizontal solar irradiance
		double etrn{0.0}; // extraterrestrial (top-of-atmosphere) W/sq m direct normal solar irradiance
	};

	celestial_body() = default;
	~celestial_body() = default;

	celestialbody &elements() { return m_body; }
	celestialbody const &elements() const { return m_body; }
	// takes the time zone from the clock of the simulation
	void init_time_zone();
	// the days the orbital elements count from, at the current time; sets the universal time of the observer as well
	double day_number();
	// the hour angle and the elevation with no correction, from the declination and the right ascension
	void place_over_horizon(double Daynumber);
	// calculates position adjustment due to refraction
	void refract();
	// the direction to the body, from its hour angle, declination and refracted elevation
	void update_direction();
	// calculates light intensity at current moment, the one of the sun if it were where the body is, W/sq m
	double irradiance();

  private:
	struct observer
	{ // weather, time and position data in observer's location
		double latitude{52.0}; // latitude, degrees north (south negative). by default roughly the centre of Poland
		double longitude{19.0}; // longitude, degrees east (west negative)
		int hour{-1}; // current time, used for calculation of utime. if set to -1, time for
		int minute{-1}; // calculation will be obtained from the local clock
		int second{-1};
		double utime{0.0}; // universal (Greenwich) standard time
		double timeZone{0.0}; // time zone, east (west negative). USA:  Mountain = -7, Central = -6, etc.
		double gmst{0.0}; // Greenwich mean sidereal time, hours
		double lmst{0.0}; // local mean sidereal time, degrees
		double temp{15.0}; // ambient dry-bulb temperature, degrees C, used for refraction correction
		double press{1013.0}; // surface pressure, millibars, used for refraction correction and ampress
	};

	celestialbody m_body;
	observer m_observer;
	glm::vec3 m_position{0.f};
};
