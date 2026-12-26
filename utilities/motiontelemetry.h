#pragma once

#include <string>
#include <chrono>
#include <stdexcept>

#include "utilities/motionsamples.h"

class TDynamicObject;

// raised when the telemetry connection can not be set up
class motiontelemetry_error : public std::runtime_error
{
public:
	using std::runtime_error::runtime_error;
};

class motiontelemetry
{
public:
	struct conf_t
	{
		bool enable;
		std::string proto;
		std::string address;
		std::string port;
		float updatetime;
		bool includegravity;
		bool fwdposbased;
		bool latposbased;
		float axlebumpscale;
	};

private:
	int sock;
	std::chrono::time_point<std::chrono::high_resolution_clock> last_update;
	conf_t conf;
	motion_samples<TDynamicObject> samples;

public:
	motiontelemetry();
	motiontelemetry(motiontelemetry const &) = delete;
	motiontelemetry &operator=(motiontelemetry const &) = delete;
	~motiontelemetry();
	void update();
};
