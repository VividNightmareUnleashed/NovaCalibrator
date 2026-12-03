#include "../Driver/Logging.h"
#include "../Driver/PoseFilter.h"
#include "../Driver/ProtocolValidation.h"
#include "../Driver/ServerTrackedDeviceProvider.h"

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <initializer_list>
#include <limits>
#include <memory>
#include <string>
#include <vector>

// The pose filters of Driver/PoseFilter.h on made-up streams shaped like a
// lighthouse device's: a new pose every 4 ms, most of them sent a second time
// with the same pose time and the driver's correction.
namespace
{
using Check = void (*)(const char *, bool, const char *);
using namespace questcal::posefilter;

constexpr double Pi = 3.14159265358979323846;
constexpr double Tick = 0.004;

double Distance(const double a[3], const double b[3])
{
	return std::sqrt((a[0] - b[0]) * (a[0] - b[0]) + (a[1] - b[1]) * (a[1] - b[1]) + (a[2] - b[2]) * (a[2] - b[2]));
}

// The angle between two rotations, whatever their signs.
double Angle(const double a[4], const double b[4])
{
	double dot = std::fabs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
	if (dot > 1.0)
		dot = 1.0;
	return 2.0 * std::acos(dot);
}

void AboutZ(double angle, double out[4])
{
	out[0] = std::cos(0.5 * angle);
	out[1] = 0.0;
	out[2] = 0.0;
	out[3] = std::sin(0.5 * angle);
}

// A repeatable stand-in for noise: values in [-1, 1).
struct Noise
{
	uint32_t seed;
	double Next()
	{
		seed = seed * 1664525u + 1013904223u;
		return static_cast<double>(seed >> 8) / 8388608.0 - 1.0;
	}
};

// One device's stream through one filter. The capture time runs behind the
// pose time's clock by a delay that changes from sample to sample, as a real
// one does; the offset the driver reports makes up for it. The delays keep
// the capture times in order, as the driver's clock is.
struct Stream
{
	State state;
	Settings settings;
	double clock = 100.0;           // the time the device's own clock gives its poses
	Noise jitter{ 7u };
	bool velocities = true;         // false: the driver reports none
	bool poseTimeStands = false;    // true: the offset cancels the capture time

	// A new pose: the clock moves on by `seconds`.
	Pose New(const Pose &raw, double seconds = Tick)
	{
		clock += seconds;
		return Send(raw, 0.0055 + 0.001 * jitter.Next());
	}

	// The same pose time again, a moment later.
	Pose Again(const Pose &raw)
	{
		return Send(raw, 0.0072 + 0.0002 * jitter.Next());
	}

	Pose Send(Pose raw, double delay)
	{
		const double capture = clock + delay;
		raw.timeOffset = poseTimeStands ? -capture : -delay;
		if (!velocities)
			for (int i = 0; i < 3; ++i)
				raw.velocity[i] = raw.angularVelocity[i] = 0.0;
		Apply(state, settings, capture, true, raw);
		return raw;
	}
};

Settings Smooth(double minCutoff = 1.0, double gain = 160.0)
{
	Settings settings;
	settings.smooth = true;
	settings.minCutoffHz = settings.turnMinCutoffHz = minCutoff;
	settings.speedGain = gain;
	return settings;
}

// "Hide", which most of the scenarios below are about; "Soften" has its own.
Settings Release(double seconds = 0.1)
{
	Settings settings;
	settings.releaseCorrections = true;
	settings.hideJumps = true;
	settings.releaseSeconds = seconds;
	return settings;
}

Settings Soften()
{
	Settings settings = Release();
	settings.hideJumps = false;
	return settings;
}

bool SameBits(const Pose &a, const Pose &b)
{
	return memcmp(&a, &b, sizeof(Pose)) == 0;
}

// A device at rest whose driver shakes it: how much of the shake is left.
double ShakeLeft(const Settings &settings)
{
	Stream filtered;
	filtered.settings = settings;
	Noise noise{ 99u };
	double sumRaw = 0.0, sumFiltered = 0.0;
	Pose pose;
	for (int i = 0; i < 2500; ++i)
	{
		for (int axis = 0; axis < 3; ++axis)
			pose.position[axis] = 1.0 + 0.0001 * noise.Next();
		pose.velocity[0] = 0.002 * noise.Next();
		const Pose out = filtered.New(pose);
		// Half of the poses come again with a correction.
		Pose corrected = pose;
		corrected.position[1] += 0.00006 * noise.Next();
		const Pose last = i % 2 ? filtered.Again(corrected) : out;
		const Pose &sent = i % 2 ? corrected : pose;
		if (i >= 500)
		{
			const double rest[3] = { 1.0, 1.0, 1.0 };
			sumRaw += Distance(sent.position, rest) * Distance(sent.position, rest);
			sumFiltered += Distance(last.position, rest) * Distance(last.position, rest);
		}
	}
	return std::sqrt(sumFiltered / sumRaw);
}

// A device that moves along x at a steady speed: how away the output trails
// once it has settled.
double Trail(Stream &stream, double speed)
{
	Pose pose;
	pose.velocity[0] = speed;
	double trail = 0.0;
	for (int i = 0; i < 1500; ++i)
	{
		pose.position[0] = speed * Tick * i;
		const Pose out = stream.New(pose);
		trail = pose.position[0] - out.position[0];
		if (i % 2)
			stream.Again(pose);
	}
	return trail;
}

void SettingsScenarios(Check check)
{
	// Nothing on: every member of every sample as it came.
	Stream stream;
	Noise noise{ 5u };
	bool same = ChangesNothing(stream.settings);
	Pose pose;
	for (int i = 0; i < 400 && same; ++i)
	{
		for (int axis = 0; axis < 3; ++axis)
		{
			pose.position[axis] += 0.01 * noise.Next();
			pose.velocity[axis] = noise.Next();
			pose.angularVelocity[axis] = noise.Next();
			pose.angularAcceleration[axis] = noise.Next();
		}
		// A rotation that is not of unit length stays as it is.
		pose.rotation[0] = 0.7 + 0.1 * noise.Next();
		pose.rotation[2] = 0.7;
		Pose sent = pose;
		const Pose out = i % 3 ? stream.New(pose) : stream.Again(pose);
		sent.timeOffset = out.timeOffset;
		same = SameBits(out, sent);
	}
	check("pose filter: settings that change nothing leave every sample bit for bit", same, "");

	Settings bad[8];
	bad[0].minCutoffHz = 0.0;
	bad[1].turnMinCutoffHz = 1000.0;
	bad[2].speedGain = -1.0;
	bad[3].turnGain = std::numeric_limits<double>::infinity();
	bad[4].releaseSeconds = 0.0;
	bad[5].releaseSeconds = std::numeric_limits<double>::quiet_NaN();
	bad[6].predictionScale = 1.5;
	bad[7].predictionScale = -0.1;
	bool refused = Usable(Settings()) && Usable(Smooth(0.5, 80.0)) && Usable(Release(0.005));
	for (const Settings &settings : bad)
		refused = refused && !Usable(settings);
	check("pose filter: settings outside their limits are refused", refused, "");

	// The prediction scale: the three velocities and nothing else.
	Stream scaled;
	scaled.settings.predictionScale = 0.25;
	Pose moving;
	moving.position[0] = 0.5;
	moving.velocity[1] = 2.0;
	moving.angularVelocity[2] = -4.0;
	moving.angularAcceleration[0] = 8.0;
	scaled.New(moving);
	const Pose out = scaled.New(moving);
	const bool onlyVelocities = out.position[0] == 0.5 && out.rotation[0] == 1.0 && out.velocity[1] == 0.5 &&
		out.angularVelocity[2] == -1.0 && out.angularAcceleration[0] == 2.0 && !ChangesNothing(scaled.settings);
	check("pose filter: the prediction scale changes the velocities and nothing else", onlyVelocities, "");
}

void SmoothingScenarios(Check check)
{
	char detail[240];
	const double light = ShakeLeft(Smooth(2.0, 320.0)), medium = ShakeLeft(Smooth(1.0, 160.0)),
		strong = ShakeLeft(Smooth(0.5, 80.0));
	snprintf(detail, sizeof detail, "shake left: light %.3f, medium %.3f, strong %.3f", light, medium, strong);
	check("pose filter: a device at rest shakes less, and less again with a lower cutoff",
		light < 0.6 && medium < 0.4 && strong < medium && medium < light, detail);

	// The trail is v / (2 pi (cutoff + gain v)), under 1 / (2 pi gain) at every speed.
	bool within = true;
	std::string trails;
	for (const double speed : { 0.01, 0.05, 0.3, 1.0, 4.0 })
	{
		Stream stream;
		stream.settings = Smooth(1.0, 160.0);
		const double trail = Trail(stream, speed);
		const double cutoff = 1.0 + 160.0 * speed, most = speed / (2.0 * Pi * cutoff);
		// What a low-pass step leaves behind a ramp, exactly.
		const double expected = speed * Tick / std::expm1(2.0 * Pi * cutoff * Tick);
		within = within && trail <= most && std::fabs(trail - expected) <= 0.01 * expected + 1.0e-12 &&
			trail < 1.0 / (2.0 * Pi * 160.0);
		snprintf(detail, sizeof detail, "%s%.2f m/s: %.4f mm, at most %.3f", trails.empty() ? "" : ", ", speed,
			1000.0 * trail, 1000.0 * most);
		trails += detail;
	}
	check("pose filter: at a steady speed the smoothed position trails by no more than 1 / (2 pi gain)", within,
		trails.c_str());

	// A steady turn about z.
	bool turnWithin = true;
	std::string turns;
	for (const double rate : { 0.1, 1.0, 6.0 })
	{
		Stream stream;
		stream.settings = Smooth(1.0, 160.0);
		Pose pose;
		pose.angularVelocity[2] = rate;
		double behind = 0.0;
		for (int i = 0; i < 1500; ++i)
		{
			AboutZ(rate * Tick * i, pose.rotation);
			const Pose out = stream.New(pose);
			behind = Angle(out.rotation, pose.rotation);
		}
		const double cutoff = 1.0 + stream.settings.turnGain * rate, most = rate / (2.0 * Pi * cutoff);
		const double expected = rate * Tick / std::expm1(2.0 * Pi * cutoff * Tick);
		// An angle this near zero is known to about 1e-7 rad.
		turnWithin = turnWithin && behind <= most + 1.0e-7 && std::fabs(behind - expected) <= 0.01 * expected + 1.0e-7;
		snprintf(detail, sizeof detail, "%s%.1f rad/s: %.5f deg, at most %.4f", turns.empty() ? "" : ", ", rate,
			behind * 180.0 / Pi, most * 180.0 / Pi);
		turns += detail;
	}
	check("pose filter: a steady turn trails by no more than 1 / (2 pi turn gain)", turnWithin, turns.c_str());

	// A driver that reports no velocity: the speed worked out from the
	// positions opens the filter, late and less away.
	Stream silent;
	silent.settings = Smooth(1.0, 160.0);
	silent.velocities = false;
	const double silentTrail = Trail(silent, 1.0);
	snprintf(detail, sizeof detail, "trail at 1 m/s with no reported velocity: %.3f mm", 1000.0 * silentTrail);
	check("pose filter: a driver that reports no velocity is followed by the speed worked out from its positions",
		silentTrail > 0.0 && silentTrail < 0.0015, detail);

	// A pose time that never moves: after MaxSamePoseSeconds the capture time
	// is the clock, and the device is followed as closely as any other.
	Stream stuck;
	stuck.settings = Smooth(1.0, 160.0);
	stuck.settings.releaseCorrections = true;
	stuck.poseTimeStands = true;
	Pose pose;
	pose.velocity[0] = 1.0;
	double worst = 0.0, last = 0.0;
	for (int i = 0; i < 1500; ++i)
	{
		pose.position[0] = Tick * i;
		const Pose out = stuck.New(pose);
		last = pose.position[0] - out.position[0];
		if (last > worst)
			worst = last;
	}
	snprintf(detail, sizeof detail, "worst %.2f mm behind, %.3f mm at the end", 1000.0 * worst, 1000.0 * last);
	check("pose filter: a stream whose pose time never moves is still followed",
		stuck.state.captureIsPoseTime && worst < 1.0 * (MaxSamePoseSeconds + 2.0 * Tick) + 0.002 && last < 0.0015, detail);

	// A device whose data is late sends its last pose again, with the same pose
	// time, for 120 ms (recorded on a lighthouse tracker). Its capture time is
	// its clock from then on, and its own pose time again once that has moved
	// for PoseTimeProofSeconds: a correction is then held as before.
	Stream late;
	late.settings = Release(0.1);
	Pose resting;
	resting.position[0] = 1.0;
	for (int i = 0; i < 50; ++i)
		late.New(resting);
	for (int i = 1; i <= 30; ++i)
		late.Send(resting, 0.0072 + i * Tick);
	const bool stopped = late.state.captureIsPoseTime;
	late.New(resting, 31 * Tick);
	for (int i = 0; i < 20; ++i)
		late.New(resting);
	const bool notYet = late.state.captureIsPoseTime;
	for (int i = 0; i < 10; ++i)
		late.New(resting);
	const bool back = !late.state.captureIsPoseTime;
	Pose nudged = resting;
	nudged.position[1] += 0.005;
	const double heldAgain = Distance(late.Again(nudged).position, resting.position);
	// A pose time that moves in steps of 60 ms is no clock at any time.
	State coarse;
	for (int i = 0; i < 1000; ++i)
	{
		const double capture = 10.0 + i * Tick;
		Pose stepped;
		stepped.timeOffset = 10.0 + 0.06 * std::floor(i / 15.0) - capture;
		Apply(coarse, Release(0.1), capture, true, stepped);
	}
	snprintf(detail, sizeof detail, "capture time after 120 ms of one pose time %d, 80 ms after the clock moved again %d, "
		"120 ms after %d; a 5 mm correction then goes out %.4f mm; steps of 60 ms: capture time %d",
		stopped, notYet, !back, 1000.0 * heldAgain, coarse.captureIsPoseTime);
	check("pose filter: a device whose data was late for a moment gets its pose time back, and a clock that stands does not",
		stopped && notYet && back && heldAgain < 0.0002 && coarse.captureIsPoseTime, detail);

	// The velocity goes out through the same filter as the pose: the runtime
	// carries the pose forward by it. The turn rate goes out as it came.
	Stream shaken;
	shaken.settings = Smooth(1.0, 160.0);
	Noise shake{ 5u };
	double rawSum = 0.0, outSum = 0.0;
	bool turnAsItCame = true;
	Pose quiet;
	for (int i = 0; i < 2500; ++i)
	{
		quiet.velocity[0] = 0.004 * shake.Next();
		quiet.angularVelocity[2] = 0.05 * shake.Next();
		const Pose out = shaken.New(quiet);
		turnAsItCame = turnAsItCame && out.angularVelocity[2] == quiet.angularVelocity[2];
		if (i >= 500)
		{
			rawSum += quiet.velocity[0] * quiet.velocity[0];
			outSum += out.velocity[0] * out.velocity[0];
		}
	}
	const double velocityLeft = std::sqrt(outSum / rawSum);
	Stream cruise;
	cruise.settings = Smooth(1.0, 160.0);
	Trail(cruise, 1.0);
	Pose moving;
	moving.velocity[0] = 1.0;
	moving.position[0] = Tick * 1500;
	const double cruising = cruise.New(moving).velocity[0];
	// Then it stops dead: no speed is reported from this pose on.
	Pose halted = moving;
	halted.velocity[0] = 0.0;
	const double atStop = cruise.New(halted).velocity[0];
	cruise.New(halted);
	const double afterStop = cruise.New(halted).velocity[0];
	snprintf(detail, sizeof detail, "%.0f%% of the velocity's shake left at rest; %.9f m/s out at a steady 1 m/s; "
		"%.4f m/s one pose after a dead stop and %.5f m/s two poses later", 100.0 * velocityLeft, cruising, atStop, afterStop);
	check("pose filter: the velocity that goes out shakes less at rest, is exact at a steady speed and stops with the device",
		velocityLeft < 0.25 && std::fabs(cruising - 1.0) < 1.0e-9 && atStop >= 0.0 && atStop < 0.03 && afterStop >= 0.0 &&
			afterStop < 0.002 && turnAsItCame, detail);
}

void ReleaseScenarios(Check check)
{
	char detail[240];
	Stream stream;
	stream.settings = Release(0.1);
	Pose pose;
	pose.position[0] = 2.0;
	for (int i = 0; i < 50; ++i)
		stream.New(pose);
	// The driver corrects the pose by 5 mm with no new pose time.
	Pose corrected = pose;
	corrected.position[1] += 0.005;
	const Pose atCorrection = stream.Again(corrected);
	const double stepOut = Distance(atCorrection.position, pose.position);
	double afterTenth = 0.0, afterSecond = 0.0;
	for (int i = 1; i <= 300; ++i)
	{
		const Pose out = stream.New(corrected);
		if (i == 25)
			afterTenth = Distance(out.position, corrected.position);
		afterSecond = Distance(out.position, corrected.position);
	}
	// Then the device itself moves 5 mm from one pose time to the next.
	Pose moved = corrected;
	moved.position[2] += 0.005;
	const Pose atMove = stream.New(moved);
	snprintf(detail, sizeof detail, "at the correction %.4f mm, %.3f mm left after 0.1 s, %.5f mm after 1.2 s; a movement "
		"is %.5f mm behind", 1000.0 * stepOut, 1000.0 * afterTenth, 1000.0 * afterSecond,
		1000.0 * Distance(atMove.position, moved.position));
	check("pose filter: a correction is let out slowly and a movement passes at once",
		stepOut < 0.0002 && afterTenth > 0.0012 && afterTenth < 0.0025 && afterSecond < 1.0e-6 &&
			Distance(atMove.position, moved.position) < 1.0e-6, detail);

	// The same for a turn: one degree about z.
	Stream turning;
	turning.settings = Release(0.1);
	Pose facing;
	for (int i = 0; i < 50; ++i)
		turning.New(facing);
	Pose turned = facing;
	AboutZ(Pi / 180.0, turned.rotation);
	const Pose atTurn = turning.Again(turned);
	const double turnStep = Angle(atTurn.rotation, facing.rotation);
	double turnTenth = 0.0, turnSecond = 0.0;
	for (int i = 1; i <= 300; ++i)
	{
		const Pose out = turning.New(turned);
		if (i == 25)
			turnTenth = Angle(out.rotation, turned.rotation);
		turnSecond = Angle(out.rotation, turned.rotation);
	}
	snprintf(detail, sizeof detail, "at the correction %.5f deg, %.4f deg left after 0.1 s, %.6f deg after 1.2 s",
		turnStep * 180.0 / Pi, turnTenth * 180.0 / Pi, turnSecond * 180.0 / Pi);
	check("pose filter: a turn correction is let out slowly",
		turnStep < 1.0e-9 && turnTenth > 0.25 * Pi / 180.0 && turnTenth < 0.5 * Pi / 180.0 &&
			turnSecond < 1.0e-6, detail);

	// More than the most that is held passes at once.
	Stream large;
	large.settings = Release(0.1);
	Pose start;
	for (int i = 0; i < 50; ++i)
		large.New(start);
	Pose away = start;
	away.position[0] = 0.08;
	AboutZ(0.3, away.rotation);
	const Pose atLarge = large.Again(away);
	const double held = Distance(atLarge.position, away.position), heldTurn = Angle(atLarge.rotation, away.rotation);
	snprintf(detail, sizeof detail, "held %.2f mm of 80 and %.4f rad of 0.3", 1000.0 * held, heldTurn);
	check("pose filter: more than the most that is held passes at once",
		held > 0.9 * MaxHeldMeters && held <= MaxHeldMeters * 1.0001 && heldTurn > 0.9 * MaxHeldRadians &&
			heldTurn <= MaxHeldRadians * 1.0001, detail);
}

// A jump on a new pose time: a step that the reported velocities do not
// account for, on a stream whose velocities have accounted for its movement.
void JumpScenarios(Check check)
{
	char detail[240];
	const auto sample = [](State &state, double time, double position, double velocity, bool normal = true,
		double offset = 0.0, bool valid = true) {
		vr::DriverPose_t pose{};
		pose.poseIsValid = valid;
		pose.result = normal ? vr::TrackingResult_Running_OK : vr::TrackingResult_Calibrating_OutOfRange;
		pose.qRotation.w = 1.0;
		pose.poseTimeOffset = offset;
		pose.vecPosition[0] = position;
		pose.vecVelocity[0] = velocity;
		questcal::driverfilter::Apply(Release(), state, time, pose);
		return pose.vecPosition[0];
	};
	// A stream that has shown what the rule asks of it. How a stream gets
	// there is checked by itself below.
	const auto trusted = []
	{
		State state;
		state.velocityTrust = 1.0;
		return state;
	};

	// The recorded hand: 30.6 mm in 4 ms at a reported 0.56 m/s.
	State hand = trusted();
	sample(hand, 1.0, 0.0, 0.56);
	const double first = sample(hand, 1.004, 0.0306, 0.56);
	const double later = sample(hand, 1.029, 0.0446, 0.56);
	// 25 ms on, little of the 28 mm is out: it goes out at a speed that comes in
	// over a tenth of a second and grows with what is held and with the hand's
	// own speed. The same jump of a hand at rest goes out slower still.
	const double heldAtJump = 0.0306 - first;
	const double ease = 0.025 / ReleaseEaseSeconds, eased = ease * ease * (3.0 - 2.0 * ease);
	const double outMoving = (ReleaseFloorSpeed + eased * (heldAtJump / ReleaseStillSeconds + HideSpeedShare * 0.56)) * 0.025;
	State restingHand = trusted();
	sample(restingHand, 1.0, 0.0, 0.0);
	const double restFirst = sample(restingHand, 1.004, 0.0306, 0.0);
	const double restLater = sample(restingHand, 1.029, 0.0306, 0.0);
	snprintf(detail, sizeof detail, "at the jump %.2f mm of 30.6 goes out; 25 ms later %.2f mm more at 0.56 m/s and %.2f mm at rest",
		first * 1000.0, (heldAtJump - (0.0446 - later)) * 1000.0, (restLater - restFirst) * 1000.0);
	check("pose filter: a jump on a new pose time lets through what the velocities account for and lets the rest out slowly, faster while the device moves",
		std::abs(first - 0.00224) < 1e-10 && std::abs(0.0446 - later - (heldAtJump - outMoving)) < 1e-9 &&
			std::abs(restFirst) < 1e-10 && restLater - restFirst > 0.0005 && restLater - restFirst < outMoving, detail);

	bool follows = true;
	for (double hz : { 45.0, 90.0, 250.0 })
	{
		State swing = trusted();
		double x = 0.0, v = 0.0;
		sample(swing, 1.0, x, v);
		for (int i = 1; i < 70; ++i)
		{
			const double next = 4.0 * std::sin(i * 0.3);
			x += (v + next) * 0.5 / hz;
			follows = follows && sample(swing, 1.0 + i / hz, x, next) == x;
			v = next;
		}
	}
	check("pose filter: a fast hand that accelerates and reverses passes as it came at 45, 90 and 250 Hz", follows, "");

	const auto pair = [&](double interval, double step, double speed, bool before = true, bool after = true) {
		State state = trusted();
		sample(state, 1.0, 0.0, speed, before);
		return sample(state, 1.0 + interval, step, speed, after);
	};
	const double frame = 1.0 / 45.0;
	check("pose filter: a 45 Hz stream has room for more acceleration, and a jump past it is still held",
		pair(frame, 0.025, 0.12) == 0.025 && std::abs(pair(frame, 0.055, 0.12) - 0.015) < 1e-10, "");
	// Earn just enough trust to hold a 40 mm step. That step takes trust
	// below the threshold, then the next (limited) report returns to rest.
	State threshold;
	for (int i = 0; i <= 54; ++i)
		sample(threshold, i * frame, i * frame * 0.4, 0.4);
	const double rest = (54 * 0.4 + 0.2) * frame;
	sample(threshold, 55 * frame, rest, 0.0);
	const double beforeJump = threshold.velocityTrust;
	const double atJump = sample(threshold, 56 * frame, rest + 0.04, 0.0);
	const double afterJump = threshold.velocityTrust;
	const double atReturn = sample(threshold, 57 * frame, rest, 0.0, false);
	const double atRest = sample(threshold, 58 * frame, rest, 0.0);
	const double nextJump = sample(threshold, 59 * frame, rest + 0.04, 0.0);
	snprintf(detail, sizeof detail, "trust %.4f to %.4f, output on return %.3f mm from rest",
		beforeJump, afterJump, (atReturn - rest) * 1000.0);
	check("pose filter: a held 45 Hz jump cancels on reversal after trust falls below threshold",
		beforeJump >= TrustedVelocities && afterJump < TrustedVelocities && std::abs(atJump - rest) < 1e-10 &&
		std::abs(atReturn - rest) < 1e-10 && std::abs(atRest - rest) < 1e-10 && nextJump == rest + 0.04, detail);
	check("pose filter: a device at rest that jumps is held, with no speed to measure the jump against",
		std::abs(pair(Tick, 0.035, 0.0)) < 1e-10, "a step of 35 mm in 4 ms from rest is no movement");
	check("pose filter: a long interval, a device in another place and limited tracking at either end are not judged",
		pair(0.06, 0.045, 0.2) == 0.045 && pair(Tick, 0.25, 0.3) == 0.25 && pair(Tick, 0.035, 0.2, false) == 0.035 &&
			pair(Tick, 0.035, 0.2, true, false) == 0.035, "");

	// The caller's word that the step is the device's own (nothing near it
	// moved with it): the jump is judged whatever the tracking at its two ends,
	// with SteamVR's own result for a device that lost its base stations, and
	// held to the limits of a recovery.
	const auto lone = [](State &state, double time, double position, bool normal, double offset = 0.0) {
		vr::DriverPose_t pose{};
		pose.poseIsValid = true;
		pose.result = normal ? vr::TrackingResult_Running_OK : vr::TrackingResult_Calibrating_InProgress;
		pose.qRotation.w = 1.0;
		pose.poseTimeOffset = offset;
		pose.vecPosition[0] = position;
		questcal::driverfilter::Apply(Release(), state, time, pose, true);
		return pose.vecPosition[0];
	};
	const auto lonePair = [&](double step, bool before, bool after) {
		State state = trusted();
		sample(state, 1.0, 0.0, 0.0, before);
		return lone(state, 1.0 + Tick, step, after);
	};
	snprintf(detail, sizeof detail, "35 mm in limited tracking goes out %.3f mm; 120 mm goes out %.1f mm with the word "
		"and %.1f mm without; 200 mm goes out %.1f mm", 1000.0 * lonePair(0.035, false, false),
		1000.0 * lonePair(0.12, true, true), 1000.0 * pair(Tick, 0.12, 0.0), 1000.0 * lonePair(0.2, true, true));
	check("pose filter: a jump that is the device's own is held whole in limited tracking too, up to fifteen centimetres",
		std::abs(lonePair(0.035, false, false)) < 1e-10 && std::abs(lonePair(0.035, true, false)) < 1e-10 &&
			std::abs(lonePair(0.035, false, true)) < 1e-10 && std::abs(lonePair(0.12, true, true)) < 1e-10 &&
			pair(Tick, 0.12, 0.0) == 0.12 && lonePair(0.2, true, true) == 0.2, detail);

	// "Soften" keeps the pose near the device: a jump goes out over 25 ms, an
	// own step is held to eight centimetres, and that limit is given once and
	// again a fifth of a second later, so that one step after another does not
	// keep the pose that far behind.
	const auto soft = [](State &state, double time, double position, double velocity, bool own) {
		vr::DriverPose_t pose{};
		pose.poseIsValid = true;
		pose.result = vr::TrackingResult_Running_OK;
		pose.qRotation.w = 1.0;
		pose.vecPosition[0] = position;
		pose.vecVelocity[0] = velocity;
		questcal::driverfilter::Apply(Soften(), state, time, pose, own);
		return pose.vecPosition[0];
	};
	State softHand = trusted();
	soft(softHand, 1.0, 0.0, 0.56, false);
	const double softFirst = soft(softHand, 1.004, 0.0306, 0.56, false);
	const double softLater = soft(softHand, 1.029, 0.0446, 0.56, false);
	State softOwn = trusted();
	soft(softOwn, 3.0, 0.0, 0.0, false);
	const double softHold = soft(softOwn, 3.0 + Tick, 0.12, 0.0, true);
	for (int i = 2; i <= 25; ++i)
		soft(softOwn, 3.0 + i * Tick, 0.12, 0.0, false);
	const double softSoon = soft(softOwn, 3.0 + 26 * Tick, 0.24, 0.0, true);
	for (int i = 27; i <= 75; ++i)
		soft(softOwn, 3.0 + i * Tick, 0.24, 0.0, false);
	const double softAfterWait = soft(softOwn, 3.0 + 76 * Tick, 0.36, 0.0, true);
	snprintf(detail, sizeof detail, "a jump of 28 mm: %.2f mm left 25 ms later; own steps of 120 mm: %.1f mm behind at the "
		"first, %.1f mm 0.1 s later, %.1f mm 0.3 s later", (0.0446 - softLater) * 1000.0, (0.12 - softHold) * 1000.0,
		(0.24 - softSoon) * 1000.0, (0.36 - softAfterWait) * 1000.0);
	check("pose filter: \"Soften\" lets a jump out over 25 ms and holds an own step to eight centimetres, once in a fifth of a second",
		std::abs(softFirst - 0.00224) < 1e-10 && std::abs(0.0446 - softLater - (0.0306 - softFirst) / std::exp(1.0)) < 1e-9 &&
			std::abs(softHold - 0.04) < 1e-10 && softSoon > 0.235 && std::abs(softAfterWait - 0.28) < 1e-6, detail);

	// One such step after another: together they are held to fifteen
	// centimetres, the rest of a step passes, and a later step does not cut
	// what the earlier one was allowed.
	State twice = trusted();
	sample(twice, 3.0, 0.0, 0.0);
	const double firstHold = lone(twice, 3.0 + Tick, 0.12, true);
	for (int i = 2; i <= 25; ++i)
		sample(twice, 3.0 + i * Tick, 0.12, 0.0);
	const double soon = lone(twice, 3.0 + 26 * Tick, 0.24, true);
	for (int i = 27; i <= 75; ++i)
		sample(twice, 3.0 + i * Tick, 0.24, 0.0);
	const double afterWait = lone(twice, 3.0 + 76 * Tick, 0.36, true);
	// The same for a correction on a repeated pose time.
	State repeated = trusted();
	sample(repeated, 5.0, 0.0, 0.0);
	const double firstCorrection = lone(repeated, 5.0002, 0.06, true, -0.0002);
	for (int i = 1; i <= 25; ++i)
		sample(repeated, 5.0 + i * Tick, 0.06, 0.0);
	const double soonCorrection = lone(repeated, 5.0 + 25 * Tick + 0.0002, 0.12, true, -0.0002);
	snprintf(detail, sizeof detail, "jumps of 120 mm: %.1f mm behind at the first, %.1f mm 0.1 s later, %.1f mm 0.3 s "
		"later; corrections of 60 mm: %.1f mm behind, then %.1f mm 0.1 s later", 1000.0 * (0.12 - firstHold),
		1000.0 * (0.24 - soon), 1000.0 * (0.36 - afterWait), 1000.0 * (0.06 - firstCorrection), 1000.0 * (0.12 - soonCorrection));
	check("pose filter: own steps one after another are held to fifteen centimetres in all",
		std::abs(firstHold) < 1e-10 && std::abs(0.24 - soon - MaxHiddenHeldMeters) < 1e-10 &&
			std::abs(0.36 - afterWait - MaxHiddenHeldMeters) < 1e-10 && std::abs(firstCorrection) < 1e-10 &&
			0.12 - soonCorrection > 0.10 && 0.12 - soonCorrection < 0.12, detail);

	// A jump, a correction after it at the same pose time, then tracking that
	// gets worse: what is held goes on out with time.
	State repeat = trusted();
	sample(repeat, 2.0, 0.0, 0.3);
	const double newTime = sample(repeat, 2.004, 0.060, 0.3);
	const double sameTime = sample(repeat, 2.005, 0.075, 0.3, true, -0.001);
	const double limited = sample(repeat, 2.008, 0.077, 0.3, false);
	const double after = sample(repeat, 2.058, 0.092, 0.3, false);
	// It all goes out while tracking stays limited: three seconds at rest.
	double lastOut = 0.0;
	bool onlyOut = true;
	for (int i = 1; i <= 150; ++i)
	{
		const double out = sample(repeat, 2.058 + i * 0.02, 0.092, 0.0, false);
		onlyOut = onlyOut && out >= (i == 1 ? after : lastOut) - 1e-12 && out <= 0.092 + 1e-12;
		lastOut = out;
	}
	snprintf(detail, sizeof detail, "held %.2f, %.2f and %.2f mm, then %.3f mm 50 ms later and %.4f mm 3 s later",
		(0.060 - newTime) * 1000.0, (0.075 - sameTime) * 1000.0, (0.077 - limited) * 1000.0, (0.092 - after) * 1000.0,
		(0.092 - lastOut) * 1000.0);
	check("pose filter: a jump and a correction beside it share one limit, and limited tracking does not end the hold",
		std::abs(0.060 - newTime - MaxMotionHeldMeters) < 1e-10 && std::abs(0.075 - sameTime - MaxMotionHeldMeters) < 1e-10 &&
			std::abs(0.077 - limited - MaxMotionHeldMeters) < 1e-10 && 0.092 - after > 0.03 &&
			0.092 - after <= MaxMotionHeldMeters + 1e-12 && onlyOut && 0.092 - lastOut < 0.0005, detail);

	// A jump that the driver undoes, in either order of the two kinds of
	// change: the pose stays on its side of where the device is.
	State undone = trusted();
	sample(undone, 3.0, 0.0, 0.0);
	const double jumped = sample(undone, 3.004, 0.030, 0.0);
	const double back = sample(undone, 3.005, 0.0, 0.0, true, -0.001);
	State other = trusted();
	sample(other, 4.0, 0.0, 0.0);
	const double corrected = sample(other, 4.001, 0.030, 0.0, true, -0.001);
	const double returned = sample(other, 4.004, 0.0, 0.0);
	const double settled = sample(other, 4.054, 0.0, 0.0);
	snprintf(detail, sizeof detail, "jump then correction: %.3f then %.3f mm; correction then jump: %.3f, %.3f, then %.3f mm",
		jumped * 1000.0, back * 1000.0, corrected * 1000.0, returned * 1000.0, settled * 1000.0);
	check("pose filter: a jump the driver takes back leaves the pose on no far side",
		std::abs(jumped) < 1e-10 && back >= 0.0 && back < 0.002 && std::abs(corrected - 0.010) < 1e-10 &&
			returned > 0.010 && returned < 0.012 && settled >= 0.0 && settled < returned, detail);

	// The same on poses the rule does not judge. The driver undoes a held
	// jump while tracking is limited, undoes a correction held at the larger
	// limit of a recovery the same way, and undoes a held jump by a step too
	// large to hold: each time what is held is taken back with it.
	State unjudged = trusted();
	sample(unjudged, 6.0, 0.0, 0.0);
	const double heldJump = sample(unjudged, 6.004, 0.030, 0.0);
	const double trustBefore = unjudged.velocityTrust;
	const double undoneLimited = sample(unjudged, 6.008, 0.0, 0.0, false);
	// 30 mm in 4 ms with no velocity reported counts against the stream's
	// velocities on a judged pair. This one is no evidence either way.
	const bool noEvidence = unjudged.velocityTrust == trustBefore;
	const double stillLimited = sample(unjudged, 6.012, 0.0, 0.0, false);
	const auto recovering = [](State &state, double time, double position, bool normal, double offset, bool recovered) {
		vr::DriverPose_t pose{};
		pose.poseIsValid = true;
		pose.result = normal ? vr::TrackingResult_Running_OK : vr::TrackingResult_Calibrating_OutOfRange;
		pose.qRotation.w = 1.0;
		pose.poseTimeOffset = offset;
		pose.vecPosition[0] = position;
		questcal::driverfilter::Apply(Release(), state, time, pose, recovered);
		return pose.vecPosition[0];
	};
	State foot = trusted();
	recovering(foot, 7.0, 0.0, false, 0.0, false);
	const double recoveredAt = recovering(foot, 7.0002, 0.1036, true, -0.0002, true);
	const double lostAgain = recovering(foot, 7.004, 0.0, false, 0.0, false);
	State gone = trusted();
	sample(gone, 8.0, 0.0, 0.0);
	sample(gone, 8.004, 0.030, 0.0);
	const double elsewhere = sample(gone, 8.008, -0.070, 0.0);
	snprintf(detail, sizeof detail,
		"jump held at %.2f mm, undone under limited tracking: %.2f then %.2f mm; recovery held at %.2f mm, lost again: %.2f mm; "
		"a 100 mm step back over a 30 mm hold: %.2f mm of -70",
		heldJump * 1000.0, undoneLimited * 1000.0, stillLimited * 1000.0, recoveredAt * 1000.0, lostAgain * 1000.0,
		elsewhere * 1000.0);
	check("pose filter: a jump or a recovery undone on a pose the rule does not judge is taken back, not left on the far side",
		std::abs(heldJump) < 1e-10 && std::abs(undoneLimited) < 1e-10 && noEvidence && std::abs(stillLimited) < 1e-10 &&
			std::abs(recoveredAt) < 1e-10 && std::abs(lostAgain) < 1e-10 &&
			std::abs(elsewhere + 0.070) < 1e-10, detail);

	// What a stream has to show. A jump before it has shown anything passes;
	// after a second and a half of movement its velocities account for, a jump
	// is held, and an invalid pose does not make the stream show it again.
	State learner;
	sample(learner, 5.0, 0.0, 0.5);
	const double early = sample(learner, 5.004, 0.032, 0.5);
	double x = 0.032, t = 5.004;
	for (int i = 0; i < 375; ++i)
	{
		t += Tick;
		x += 0.5 * Tick;
		sample(learner, t, x, 0.5);
	}
	const double earned = learner.velocityTrust;
	t += Tick;
	x += 0.5 * Tick;
	const double held = x - sample(learner, t, x + 0.030, 0.5);
	x += 0.030;
	sample(learner, t + Tick, x, 0.5, true, 0.0, false);
	sample(learner, t + 2.0 * Tick, x, 0.0);
	const double again = sample(learner, t + 3.0 * Tick, x + 0.030, 0.0);
	snprintf(detail, sizeof detail, "passed %.1f mm at first; trust %.3f after 1.5 s; then held %.1f mm, and %.1f mm after a break",
		early * 1000.0, earned, (0.030 + held) * 1000.0, (x + 0.030 - again) * 1000.0);
	check("pose filter: a stream is judged for jumps once its velocities have accounted for its movement, breaks or not",
		early == 0.032 && earned >= TrustedVelocities && std::abs(held) < 1e-9 && std::abs(again - x) < 1e-9, detail);

	// Streams whose velocities do not account for the movement: none at all, a
	// fifth of the true ones, and true ones 50 ms late. A hand swings 30 cm
	// each way 2.5 times a second for four seconds at 90 poses a second, and
	// every pose passes as it came. A stream whose velocities are 6% short, as
	// a recorded Quest Pro's are, passes that swing too and has a jump held:
	// one at the end of a swing, where the hand is slow. (In the middle of it,
	// at 4.7 m/s, 30 mm are less than the speeds leave open in 11 ms.)
	const double swing = 0.3, turn = 2.0 * Pi * 2.5;
	const int poses = 351;
	const auto swings = [&](double share, double late, double *trust) {
		State state;
		bool same = true;
		for (int i = 0; i < poses; ++i)
		{
			const double at = i / 90.0;
			const double position = swing * std::sin(turn * at);
			same = sample(state, 10.0 + at, position, share * swing * turn * std::cos(turn * (at - late))) == position && same;
		}
		if (trust)
			*trust = state.velocityTrust;
		return std::make_pair(same, state);
	};
	double none = 0.0, small = 0.0, late = 0.0, close = 0.0;
	const bool noneSame = swings(0.0, 0.0, &none).first, smallSame = swings(0.2, 0.0, &small).first,
		lateSame = swings(1.0, 0.05, &late).first;
	auto quest = swings(0.94, 0.0, &close);
	const double end = poses / 90.0, atEnd = swing * std::sin(turn * end) + 0.030;
	const double questHeld = atEnd - sample(quest.second, 10.0 + end, atEnd, 0.94 * swing * turn * std::cos(turn * end));
	snprintf(detail, sizeof detail,
		"trust with no velocities %.2f, a fifth %.2f, 50 ms late %.2f, 6%% short %.2f; held %.1f mm of a 30 mm jump there",
		none, small, late, close, questHeld * 1000.0);
	check("pose filter: a stream whose velocities do not account for its movement has no step taken for a jump",
		noneSame && smallSame && lateSame && none < 0.01 && small < 0.01 && late < TrustedVelocities &&
			quest.first && close >= TrustedVelocities && questHeld > 0.025, detail);
}

void RestartScenarios(Check check)
{
	char detail[240];
	const auto settle = [](Stream &stream)
	{
		Pose pose;
		pose.velocity[0] = 0.01;
		for (int i = 0; i < 100; ++i)
		{
			pose.position[0] = 0.01 * Tick * i;
			stream.New(pose);
		}
	};
	// A pose that cannot be used goes out as it came, and the next good one is
	// a first pose again: it is not smoothed toward the old place.
	const double nan = std::numeric_limits<double>::quiet_NaN();
	int passed = 0, restarted = 0;
	for (int kind = 0; kind < 5; ++kind)
	{
		Stream stream;
		stream.settings = Smooth(0.5, 80.0);
		stream.settings.releaseCorrections = true;
		settle(stream);
		Pose bad;
		bad.position[0] = 5.0;
		bool usable = true;
		double capture = stream.clock + 0.01;
		if (kind == 0)
			bad.position[1] = nan;
		else if (kind == 1)
			bad.rotation[0] = 0.0;
		else if (kind == 2)
			bad.velocity[2] = std::numeric_limits<double>::infinity();
		else if (kind == 3)
			usable = false;
		else
			capture = nan;
		Pose out = bad;
		Apply(stream.state, stream.settings, capture, usable, out);
		passed += SameBits(out, bad) && !stream.state.primed;
		Pose good;
		good.position[0] = 5.0;
		const Pose first = stream.New(good);
		restarted += first.position[0] == 5.0;
	}
	snprintf(detail, sizeof detail, "%d of 5 passed untouched, %d of 5 started again", passed, restarted);
	check("pose filter: a pose that cannot be used passes untouched and starts the filter again",
		passed == 5 && restarted == 5, detail);

	// A silence, a capture clock that goes back, and a pose time that jumps.
	int fresh = 0;
	for (int kind = 0; kind < 3; ++kind)
	{
		Stream stream;
		stream.settings = Smooth(0.5, 80.0);
		settle(stream);
		Pose jumped;
		jumped.position[0] = 3.0;
		Pose out = jumped;
		if (kind == 0)
			out = stream.New(jumped, RestartSeconds + 0.05);
		else if (kind == 1)
		{
			out.timeOffset = -0.006;
			Apply(stream.state, stream.settings, stream.clock - 1.0, true, out);
		}
		else
		{
			out.timeOffset = 1.0;
			Apply(stream.state, stream.settings, stream.clock + 0.01, true, out);
		}
		fresh += out.position[0] == 3.0 && stream.state.primed;
	}
	snprintf(detail, sizeof detail, "%d of 3 started again at the new pose", fresh);
	check("pose filter: a silence, a clock that goes back and a jump of the pose time start the filter again",
		fresh == 3, detail);

	// The rotation goes out with unit length and the sign it came with.
	Stream signs;
	signs.settings = Smooth(1.0, 160.0);
	signs.settings.releaseCorrections = true;
	bool kept = true;
	Pose pose;
	pose.angularVelocity[2] = 1.0;
	for (int i = 0; i < 600 && kept; ++i)
	{
		AboutZ(Tick * i, pose.rotation);
		const double sign = (i / 37) % 2 ? -1.0 : 1.0;
		for (int k = 0; k < 4; ++k)
			pose.rotation[k] *= sign * 1.02;        // the driver's is a little long
		const Pose out = i % 2 ? signs.Again(pose) : signs.New(pose);
		const double length = std::sqrt(out.rotation[0] * out.rotation[0] + out.rotation[1] * out.rotation[1] +
			out.rotation[2] * out.rotation[2] + out.rotation[3] * out.rotation[3]);
		const double dot = out.rotation[0] * pose.rotation[0] + out.rotation[1] * pose.rotation[1] +
			out.rotation[2] * pose.rotation[2] + out.rotation[3] * pose.rotation[3];
		// The first pose of a stream goes out as it came.
		kept = i == 0 || (std::fabs(length - 1.0) < 1.0e-9 && dot > 0.0);
	}
	check("pose filter: a filtered rotation has unit length and the sign it came with", kept, "");

	// Streams of every kind at once, good and bad samples mixed: what goes out
	// is finite, and a device that then stays in one place gets its walk.
	bool finite = true, arrives = true;
	Noise noise{ 2024u };
	for (int trial = 0; trial < 40; ++trial)
	{
		Stream stream;
		stream.settings.smooth = noise.Next() > -0.5;
		stream.settings.releaseCorrections = noise.Next() > -0.5;
		stream.settings.minCutoffHz = 0.05 + 4.0 * (noise.Next() + 1.0);
		stream.settings.turnMinCutoffHz = 0.05 + 4.0 * (noise.Next() + 1.0);
		stream.settings.speedGain = 300.0 * (noise.Next() + 1.0);
		stream.settings.turnGain = 300.0 * (noise.Next() + 1.0);
		stream.settings.releaseSeconds = 0.005 + 0.4 * (noise.Next() + 1.0);
		stream.velocities = noise.Next() > 0.0;
		stream.poseTimeStands = noise.Next() > 0.5;
		arrives = arrives && Usable(stream.settings);
		Pose walk;
		for (int i = 0; i < 600; ++i)
		{
			for (int axis = 0; axis < 3; ++axis)
			{
				walk.position[axis] += 0.02 * noise.Next();
				walk.velocity[axis] = 5.0 * noise.Next();
				walk.angularVelocity[axis] = 10.0 * noise.Next();
			}
			for (int k = 0; k < 4; ++k)
				walk.rotation[k] = noise.Next();
			walk.rotation[0] += 0.01;
			Pose out;
			const double pick = noise.Next();
			if (pick > 0.9)
			{
				out = walk;
				out.position[0] = pick > 0.95 ? std::numeric_limits<double>::quiet_NaN() : walk.position[0];
				Apply(stream.state, stream.settings, stream.clock, pick > 0.95, out);
				continue;
			}
			out = pick > 0.2 ? stream.New(walk, Tick * (1.0 + 4.0 * (noise.Next() + 1.0))) : stream.Again(walk);
			for (int axis = 0; axis < 3; ++axis)
				finite = finite && std::isfinite(out.position[axis]);
			for (int k = 0; k < 4; ++k)
				finite = finite && std::isfinite(out.rotation[k]);
		}
		Pose rest = walk;
		AboutZ(0.3, rest.rotation);
		for (int axis = 0; axis < 3; ++axis)
			rest.velocity[axis] = rest.angularVelocity[axis] = 0.0;
		Pose out;
		for (int i = 0; i < 20000; ++i)
			out = stream.New(rest);
		arrives = arrives && Distance(out.position, rest.position) < 1.0e-6 && Angle(out.rotation, rest.rotation) < 1.0e-6;
	}
	check("pose filter: mixed streams give finite poses, and a device that stays in one place gets its pose",
		finite && arrives, finite ? (arrives ? "" : "a pose did not arrive") : "a value was not finite");
}

// A lighthouse device's poses are in the space of the base station it tracks
// from, and it can take another one for its own from one pose to the next: the
// space is then another, by meters, and the device is where it was in the room.
// Recorded 2026-11-29 23:13:22.805, on a pose time sent again: a tracker's
// space went 2.2 m and 54 deg, its place in it 1.515 m, and with the filter's
// state left in the old space's numbers the pose went out 1.516 m from the
// device for 1.2 ms (736 mm for 12.1 ms on another tracker 9 s later).
void SpaceScenarios(Check check)
{
	char text[700];
	// The new space from the old one: half a radian about an axis off the
	// vertical, and a base station's distance away.
	const double turn[4] = { std::cos(0.25), 0.6 * std::sin(0.25), 0.8 * std::sin(0.25), 0.0 };
	const double shift[3] = { 1.3, -0.4, 2.1 };
	const auto over = [&](Pose pose)
	{
		detail::Rotate(turn, pose.position, pose.position);
		for (int i = 0; i < 3; ++i)
			pose.position[i] += shift[i];
		detail::Rotate(turn, pose.velocity, pose.velocity);
		detail::Rotate(turn, pose.angularVelocity, pose.angularVelocity);
		detail::Rotate(turn, pose.angularAcceleration, pose.angularAcceleration);
		double turned[4];
		detail::Multiply(turn, pose.rotation, turned);
		for (int i = 0; i < 4; ++i)
			pose.rotation[i] = turned[i];
		return pose;
	};
	// A hand that moves and turns, with the velocities that go with it. At
	// 1.6 s it jumps 30 mm on a new pose time, and its driver then corrects it
	// by 15 mm and 0.02 rad on that pose time sent again.
	const auto hand = [](int i)
	{
		const double t = Tick * i;
		Pose pose;
		pose.position[0] = 0.3 * std::sin(2.0 * t);
		pose.position[1] = 0.2 * std::cos(3.0 * t);
		pose.position[2] = 0.1 * t;
		pose.velocity[0] = 0.6 * std::cos(2.0 * t);
		pose.velocity[1] = -0.6 * std::sin(3.0 * t);
		pose.velocity[2] = 0.1;
		AboutZ(0.5 * std::sin(t), pose.rotation);
		pose.angularVelocity[2] = 0.5 * std::cos(t);
		if (i >= 400)
			pose.position[1] += 0.030;
		return pose;
	};
	// `again`: the device's first pose in the new space comes on a pose time
	// sent again, as the recorded ones did, or on a new one.
	struct Carried
	{
		double held = 0.0, behind = 0.0;      // at the change: what is held, and how far the pose trails
		double position = 0.0, turn = 0.0, velocity = 0.0;   // the most the two streams differ by, from the change on
	};
	const auto carry = [&](bool again)
	{
		Stream stays, goes;
		stays.settings = goes.settings = Smooth(0.5, 80.0);
		stays.settings.releaseCorrections = goes.settings.releaseCorrections = true;
		stays.settings.hideJumps = goes.settings.hideJumps = true;
		stays.state.velocityTrust = goes.state.velocityTrust = 1.0;
		Carried result;
		for (int i = 0; i < 700; ++i)
		{
			const bool there = i > 402 || (i == 402 && !again);
			if (i == 402 && !again)
				ChangeSpace(goes.state, turn, shift);
			const Pose pose = hand(i);
			Pose kept = stays.New(pose), went = goes.New(there ? over(pose) : pose);
			if (i % 2 == 0 || i == 401)
			{
				Pose corrected = pose;
				corrected.position[0] += i == 401 ? 0.015 : 0.0003;
				if (i == 401)
				{
					double more[4], turned[4];
					AboutZ(0.02, more);
					detail::Multiply(corrected.rotation, more, turned);
					for (int k = 0; k < 4; ++k)
						corrected.rotation[k] = turned[k];
				}
				const bool thereNow = there || (i == 402 && again);
				if (i == 402 && again)
				{
					const double held[3] = { stays.state.heldPosition[0] + stays.state.heldMotion[0],
						stays.state.heldPosition[1] + stays.state.heldMotion[1],
						stays.state.heldPosition[2] + stays.state.heldMotion[2] };
					result.held = detail::Length3(held);
					result.behind = Distance(kept.position, pose.position);
					ChangeSpace(goes.state, turn, shift);
				}
				kept = stays.Again(corrected);
				went = goes.Again(thereNow ? over(corrected) : corrected);
			}
			if (i == 402 && !again)
			{
				const double held[3] = { stays.state.heldPosition[0] + stays.state.heldMotion[0],
					stays.state.heldPosition[1] + stays.state.heldMotion[1],
					stays.state.heldPosition[2] + stays.state.heldMotion[2] };
				result.held = detail::Length3(held);
				result.behind = Distance(kept.position, pose.position);
			}
			if (i < 402)
				continue;
			const Pose expected = over(kept);
			result.position = (std::max)(result.position, Distance(went.position, expected.position));
			result.turn = (std::max)(result.turn, Angle(went.rotation, expected.rotation));
			result.velocity = (std::max)(result.velocity, Distance(went.velocity, expected.velocity));
		}
		return result;
	};
	const Carried onAgain = carry(true), onNew = carry(false);
	snprintf(text, sizeof text, "with %.1f mm held and the pose %.1f mm behind at the change: on a pose time sent again "
		"the two differ by at most %.2e m, %.2e rad and %.2e m/s; on a new pose time by %.2e m, %.2e rad and %.2e m/s",
		1000.0 * onAgain.held, 1000.0 * onAgain.behind, onAgain.position, onAgain.turn, onAgain.velocity, onNew.position,
		onNew.turn, onNew.velocity);
	// Angle reads no turn finer than a few times 1e-8 rad.
	check("pose filter: a filter taken over to another space gives what it gives a stream that stayed in its space",
		onAgain.held > 0.015 && onAgain.behind > 0.015 && onAgain.position < 1.0e-9 && onAgain.turn < 1.0e-6 &&
			onAgain.velocity < 1.0e-9 && onNew.held > 0.015 && onNew.position < 1.0e-9 && onNew.turn < 1.0e-6 &&
			onNew.velocity < 1.0e-9, text);

	// Which of the two a change of space is, read off the device's own two
	// poses (driverfilter::FollowSpace). The two spaces are the recorded
	// tracker's: S-5's and S-9's, as the pose dumps of that session have them.
	const auto unit = [](vr::HmdQuaternion_t q)
	{
		const double length = std::sqrt(q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z);
		return vr::HmdQuaternion_t{ q.w / length, q.x / length, q.y / length, q.z / length };
	};
	const vr::HmdQuaternion_t oldTurn = unit({ 0.8809, -0.1438, -0.4425, -0.0865 });
	const vr::HmdQuaternion_t newTurn = unit({ 0.9634, -0.2676, -0.0096, 0.0117 });
	const double oldPlace[3] = { -1.994, 1.535, -0.186 }, newPlace[3] = { 0.187, 1.673, 0.209 };
	const auto inSpace = [](const vr::HmdQuaternion_t &q, const double place[3], const double local[3], double out[3])
	{
		const double turnOf[4] = { q.w, q.x, q.y, q.z };
		detail::Rotate(turnOf, local, out);
		for (int i = 0; i < 3; ++i)
			out[i] += place[i];
	};
	const auto fromRoom = [](const vr::HmdQuaternion_t &q, const double place[3], const double room[3], double out[3])
	{
		const double back[4] = { q.w, -q.x, -q.y, -q.z };
		const double apart[3] = { room[0] - place[0], room[1] - place[1], room[2] - place[2] };
		detail::Rotate(back, apart, out);
	};
	const auto roomOf = [&](const vr::DriverPose_t &pose, double out[3])
	{
		inSpace(pose.qWorldFromDriverRotation, pose.vecWorldFromDriverTranslation, pose.vecPosition, out);
	};
	// A pose in the old space at the recorded place, and the same device
	// `step` further along x in the room, in the new space.
	const auto inOld = [&](double x = 1.100)
	{
		vr::DriverPose_t pose{};
		pose.poseIsValid = pose.deviceIsConnected = true;
		pose.result = vr::TrackingResult_Running_OK;
		pose.qRotation.w = pose.qDriverFromHeadRotation.w = 1.0;
		pose.qWorldFromDriverRotation = oldTurn;
		for (int i = 0; i < 3; ++i)
			pose.vecWorldFromDriverTranslation[i] = oldPlace[i];
		pose.vecPosition[0] = x;
		pose.vecPosition[1] = -0.221;
		pose.vecPosition[2] = -2.521;
		return pose;
	};
	const auto inNew = [&](const vr::DriverPose_t &old, double step)
	{
		vr::DriverPose_t pose = old;
		double room[3];
		roomOf(old, room);
		room[0] += step;
		pose.qWorldFromDriverRotation = newTurn;
		for (int i = 0; i < 3; ++i)
			pose.vecWorldFromDriverTranslation[i] = newPlace[i];
		fromRoom(newTurn, newPlace, room, pose.vecPosition);
		// The same way in the room: the device's own turn in the new space.
		const double oldQ[4] = { oldTurn.w, oldTurn.x, oldTurn.y, oldTurn.z };
		const double back[4] = { newTurn.w, -newTurn.x, -newTurn.y, -newTurn.z };
		const double own[4] = { old.qRotation.w, old.qRotation.x, old.qRotation.y, old.qRotation.z };
		double inRoom[4], turned[4];
		detail::Multiply(oldQ, own, inRoom);
		detail::Multiply(back, inRoom, turned);
		pose.qRotation = { turned[0], turned[1], turned[2], turned[3] };
		double speed[3];
		detail::Rotate(oldQ, old.vecVelocity, speed);
		detail::Rotate(back, speed, pose.vecVelocity);
		return pose;
	};
	const Settings strong = [&]
	{
		Settings settings = Smooth(0.5, 80.0);
		settings.releaseCorrections = settings.hideJumps = true;
		return settings;
	}();
	const auto primed = [&](State &state, const vr::DriverPose_t &first)
	{
		vr::DriverPose_t pose = first;
		questcal::driverfilter::Apply(strong, state, 5.0, pose);
	};
	// Another base station's space, the device 94 mm from where it was in the
	// room (the recorded one): the state goes with it.
	State moved;
	const vr::DriverPose_t before = inOld();
	primed(moved, before);
	const vr::DriverPose_t after = inNew(before, 0.094);
	const bool went = questcal::driverfilter::FollowSpace(moved, before, after, 5.0);
	double wasAt[3], smoothAt[3];
	roomOf(before, wasAt);
	inSpace(newTurn, newPlace, moved.smoothPosition, smoothAt);
	const double ownStep = Distance(after.vecPosition, before.vecPosition);
	// The base station placed again, 100 mm and 2 deg, the device where it was in its space: the state stays.
	State placed;
	primed(placed, before);
	const State asItWas = placed;
	const auto sameState = [](const State &a, const State &b)
	{
		return memcmp(a.rawPosition, b.rawPosition, sizeof a.rawPosition) == 0 &&
			memcmp(a.smoothPosition, b.smoothPosition, sizeof a.smoothPosition) == 0 &&
			memcmp(a.newPosition, b.newPosition, sizeof a.newPosition) == 0 &&
			memcmp(a.rawVelocity, b.rawVelocity, sizeof a.rawVelocity) == 0 &&
			memcmp(a.smoothVelocity, b.smoothVelocity, sizeof a.smoothVelocity) == 0 &&
			memcmp(a.heldPosition, b.heldPosition, sizeof a.heldPosition) == 0 &&
			memcmp(a.heldMotion, b.heldMotion, sizeof a.heldMotion) == 0 &&
			memcmp(a.rawRotation, b.rawRotation, sizeof a.rawRotation) == 0 &&
			memcmp(a.smoothRotation, b.smoothRotation, sizeof a.smoothRotation) == 0 &&
			memcmp(a.newRotation, b.newRotation, sizeof a.newRotation) == 0 && a.primed == b.primed;
	};
	vr::DriverPose_t again = before;
	again.qWorldFromDriverRotation = unit({ oldTurn.w, oldTurn.x + 0.017, oldTurn.y, oldTurn.z });
	again.vecWorldFromDriverTranslation[0] += 0.1;
	const bool stayed = !questcal::driverfilter::FollowSpace(placed, before, again, 5.0) &&
		sameState(placed, asItWas);
	// The same while the device moves at 2 m/s against the station's new place, 4 ms on.
	State moving;
	vr::DriverPose_t fast = before;
	fast.vecVelocity[0] = -2.0;
	primed(moving, fast);
	vr::DriverPose_t fastAgain = again;
	fastAgain.vecVelocity[0] = -2.0;
	fastAgain.vecPosition[0] -= 2.0 * Tick;
	const bool stayedMoving = !questcal::driverfilter::FollowSpace(moving, fast, fastAgain, 5.0 + Tick);
	// And the other base station's space at that speed: the state goes.
	State movingOver;
	primed(movingOver, fast);
	vr::DriverPose_t fastOver = inNew(fast, 0.094);
	const bool wentMoving = questcal::driverfilter::FollowSpace(movingOver, fast, fastOver, 5.0 + Tick);
	// The same space, and a space with no rotation to read.
	State same, broken;
	primed(same, before);
	primed(broken, before);
	const bool sameStays = !questcal::driverfilter::FollowSpace(same, before, before, 5.0);
	vr::DriverPose_t bad = after;
	bad.qWorldFromDriverRotation = { 0.0, 0.0, 0.0, 0.0 };
	const bool startsAgain = !questcal::driverfilter::FollowSpace(broken, before, bad, 5.0) && !broken.primed;
	snprintf(text, sizeof text, "another station's space (%.0f mm in its space, 94 mm in the room): went %d, the "
		"smoothed place %.2e m from where it was in the room; the station placed again: stayed %d, at 2 m/s %d; another "
		"station's space at 2 m/s: went %d; the same space stays %d; no rotation starts again %d", 1000.0 * ownStep, went,
		Distance(smoothAt, wasAt), stayed, stayedMoving, wentMoving, sameStays, startsAgain);
	check("pose filter: the filter follows a device into another space, and stays when the space moves under the device",
		went && ownStep > 1.0 && Distance(smoothAt, wasAt) < 1.0e-9 && stayed && stayedMoving && wentMoving && sameStays &&
			startsAgain, text);

	// Through the driver, with "One Euro" strong and "Hide" as that session
	// had them. Fifty poses at rest, each sent again 0.2 ms later; then the
	// device's pose in the other station's space, 94 mm on in the room, first
	// on a pose time sent again.
	const auto driven = [&](bool otherStation, bool withMove, double &atChange, double &furthest, double &atEnd,
		double &turnAtChange, std::vector<double> *local)
	{
		auto driver = std::make_unique<ServerTrackedDeviceProvider>();
		protocol::SetRuntimeState plan;
		plan.filterMask = uint64_t{ 1 } << 3;
		plan.filter.smooth = 1;
		plan.filter.minCutoffHz = plan.filter.turnMinCutoffHz = 0.5;
		plan.filter.speedGain = 80.0;
		plan.filter.turnGain = 50.0;
		plan.filter.releaseCorrections = protocol::ReleaseHide;
		bool sent = driver->TrySetRuntimeState(plan);
		const vr::DriverPose_t rest = inOld();
		const vr::DriverPose_t there = otherStation ? inNew(rest, 0.094) : again;
		double start[3], end[3], lastOut[3] = {};
		vr::HmdQuaternion_t lastTurn{ 1.0, 0.0, 0.0, 0.0 };
		roomOf(rest, start);
		roomOf(there, end);
		atChange = furthest = atEnd = turnAtChange = 0.0;
		for (int i = 0; i < 600 && sent; ++i)
		{
			for (int repeat = 0; repeat < 2; ++repeat)
			{
				const bool changed = (otherStation || withMove) && (i > 50 || (i == 50 && repeat == 1));
				vr::DriverPose_t pose = changed ? there : rest;
				// A slow drift along z for 0.8 s, so that the smoothing has something to trail.
				pose.vecPosition[2] += 0.00005 * (i < 200 ? i : 200);
				driver->SetPoseTimeForTest(20.0 + Tick * i + 0.0002 * repeat);
				pose.poseTimeOffset = -0.0002 * repeat;
				driver->HandleDevicePoseUpdated(3, pose);
				double out[3];
				roomOf(pose, out);
				const double worldTurn = [&]
				{
					const double a[4] = { pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x,
						pose.qWorldFromDriverRotation.y, pose.qWorldFromDriverRotation.z };
					const double b[4] = { pose.qRotation.w, pose.qRotation.x, pose.qRotation.y, pose.qRotation.z };
					const double c[4] = { lastTurn.w, lastTurn.x, lastTurn.y, lastTurn.z };
					double now[4];
					detail::Multiply(a, b, now);
					const double angle = Angle(now, c);
					lastTurn = { now[0], now[1], now[2], now[3] };
					return angle;
				}();
				if (i == 50 && repeat == 1)
				{
					atChange = Distance(out, lastOut);
					turnAtChange = worldTurn;
				}
				if (i > 50 || (i == 50 && repeat == 1))
					furthest = (std::max)(furthest, (std::max)(Distance(out, start), Distance(out, end)));
				if (local)
					for (int axis = 0; axis < 3; ++axis)
						local->push_back(pose.vecPosition[axis]);
				for (int axis = 0; axis < 3; ++axis)
					lastOut[axis] = out[axis];
				if (i == 599 && repeat == 1)
				{
					double raw[3];
					vr::DriverPose_t last = changed ? there : rest;
					last.vecPosition[2] += 0.00005 * 200;
					roomOf(last, raw);
					atEnd = Distance(out, raw);
				}
			}
		}
		return sent;
	};
	double atChange = 0.0, furthest = 0.0, atEnd = 0.0, turnAtChange = 0.0;
	const bool drove = driven(true, false, atChange, furthest, atEnd, turnAtChange, nullptr);
	// 94 mm apart and 10 mm of drift along z: no pose is further from the two places than that.
	snprintf(text, sizeof text, "at the change the pose goes out %.4f mm and %.2e rad from the one before; no pose is "
		"more than %.1f mm from the device's two places; %.4f mm from the device 2.2 s later", 1000.0 * atChange,
		turnAtChange, 1000.0 * furthest, 1000.0 * atEnd);
	check("pose filter: a tracker that takes another base station on a pose time sent again stays where it is in the room",
		drove && atChange < 1.0e-6 && turnAtChange < 1.0e-6 && furthest < 0.13 && atEnd < 1.0e-4, text);

	// The base station placed again under the same stream: the filter gives
	// the poses it gives with no move, number for number.
	std::vector<double> withMove, without;
	double unused[4] = {};
	const bool both = driven(false, true, unused[0], unused[1], unused[2], unused[3], &withMove) &&
		driven(false, false, unused[0], unused[1], unused[2], unused[3], &without);
	size_t differ = 0;
	for (size_t i = 0; i < withMove.size() && i < without.size(); ++i)
		differ += withMove[i] != without[i];
	snprintf(text, sizeof text, "%zu of %zu numbers differ", differ, withMove.size());
	check("pose filter: a base station placed again leaves the filtered pose in its space as it was",
		both && withMove.size() == 3600 && without.size() == 3600 && differ == 0, text);
}

// "Hide" over a device's first poses after a silence
// (ServerTrackedDeviceProvider::HideTrackingReturn).
void TrackingReturnScenarios(Check check)
{
	// Dec 1: the right controller returned 1.4 m away after 660 ms, then
	// changed its position by 1.91 m at the same pose time, 74 us later.
	// Following the first return alone, or counting repeated poses as
	// confirmation, would send the hand out into the room.
	const auto replay = [](uint32_t mode, bool smooth, bool invalid, bool newFrame, bool firstNear)
	{
		auto driver = std::make_unique<ServerTrackedDeviceProvider>();
		protocol::SetRuntimeState plan;
		plan.filterMask = uint64_t{1} << 3;
		plan.filter.releaseCorrections = mode;
		plan.filter.smooth = smooth;
		driver->TrySetRuntimeState(plan);
		auto send = [&](double t, double x, double offset, bool limited = false) {
			vr::DriverPose_t p{};
			p.poseIsValid = !(invalid && limited);
			p.deviceIsConnected = true;
			p.result = limited ? vr::TrackingResult_Calibrating_OutOfRange : vr::TrackingResult_Running_OK;
			p.qRotation.w = p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = 1.0;
			p.vecWorldFromDriverTranslation[0] = newFrame && t >= 2.0 ? 1.0 : 0.0;
			p.vecPosition[0] = x;
			p.vecVelocity[0] = 4.0;
			p.vecAcceleration[0] = 2.0;
			p.poseTimeOffset = offset;
			driver->SetPoseTimeForTest(t);
			driver->HandleDevicePoseUpdated(3, p);
			return p;
		};
		send(1.33, 0.0, 0.0);
		send(1.34, 0.0, 0.0, true);
		const auto first = send(2.0, firstNear ? 0.0 : 1.4, 0.0);
		send(2.000074, -0.51, -0.000074);
		const auto wrong = send(2.06, -0.51, 0.0);
		// The step to the right place is a far one too: the position waits
		// 100 ms after it, then takes 150 ms.
		double peakStep = 0.0, old = wrong.vecPosition[0];
		for (int i = 1; i <= 80; ++i)
		{
			const auto p = send(2.06 + i * Tick, 0.35, 0.0);
			peakStep = std::max(peakStep, std::abs(p.vecPosition[0] - old));
			old = p.vecPosition[0];
		}
		struct Result { double first, wrong, prediction, peakStep, final; };
		return Result{ first.vecPosition[0], wrong.vecPosition[0],
			std::abs(wrong.vecVelocity[0]) + std::abs(wrong.vecAcceleration[0]), peakStep, old };
	};
	bool hidden = true, settled = true;
	for (bool smooth : { false, true })
		for (bool invalid : { false, true })
			for (bool firstNear : { false, true })
			{
				const auto r = replay(protocol::ReleaseHide, smooth, invalid, false, firstNear);
				hidden = hidden && r.first == 0.0 && r.wrong == 0.0 && r.prediction == 0.0;
				settled = settled && r.peakStep < 0.025 && std::abs(r.final - 0.35) < 0.001;
			}
	check("pose filter: Hide rejects contradictory returning hand positions even at the same pose time", hidden, "");
	check("pose filter: a recovered hand reaches its new position without a delayed snap", settled, "");
	const auto soften = replay(protocol::ReleaseSoften, true, false, false, false);
	const auto off = replay(0, true, false, false, false);
	const auto frame = replay(protocol::ReleaseHide, true, false, true, false);
	check("pose filter: recovery blending is specific to Hide and to positions in the same frame",
		soften.first == 1.4 && off.first == 1.4 && frame.first == 1.4, "");

	// The hold is for a return after a short silence. After a longer one the
	// place the device was last shown at is no guide to where it is: recorded
	// returns after 4 to 18 s were right from their first pose, and the hold
	// kept each up to a meter away for 0.2 to 0.4 s more.
	const auto returnsAt = [](double silence, bool invalid)
	{
		auto driver = std::make_unique<ServerTrackedDeviceProvider>();
		protocol::SetRuntimeState plan;
		plan.filterMask = uint64_t{ 1 } << 3;
		plan.filter.releaseCorrections = protocol::ReleaseHide;
		plan.filter.smooth = 1;
		driver->TrySetRuntimeState(plan);
		// The device comes back a quarter turn about z from where it was.
		vr::DriverPose_t back{};
		for (int i = 0; i < 3; ++i)
		{
			vr::DriverPose_t p{};
			p.deviceIsConnected = true;
			p.poseIsValid = !(invalid && i == 1);
			p.result = i == 1 ? vr::TrackingResult_Calibrating_OutOfRange : vr::TrackingResult_Running_OK;
			p.qRotation.w = p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = 1.0;
			if (i == 2)
				p.qRotation.w = p.qRotation.z = std::sqrt(0.5);
			p.vecPosition[0] = i == 2 ? 1.4 : 0.0;
			driver->SetPoseTimeForTest(i == 0 ? 1.0 : i == 1 ? 1.01 : 1.01 + silence);
			driver->HandleDevicePoseUpdated(3, p);
			back = p;
		}
		return back;
	};
	bool shortHeld = true, longFollowed = true, turned = true;
	for (bool invalid : { false, true })
	{
		const auto held = returnsAt(1.9, invalid);
		shortHeld = shortHeld && held.vecPosition[0] == 0.0;
		longFollowed = longFollowed && returnsAt(2.1, invalid).vecPosition[0] == 1.4;
		// The orientation a device comes back with is the one it keeps: the one
		// from before the silence is not held with the position.
		turned = turned && std::abs(held.qRotation.w - std::sqrt(0.5)) < 1e-12 &&
			std::abs(held.qRotation.z - std::sqrt(0.5)) < 1e-12 && held.qRotation.x == 0.0 && held.qRotation.y == 0.0;
	}
	check("pose filter: Hide holds a far return after a short silence and follows one after a long silence at once",
		shortHeld && longFollowed, "");
	check("pose filter: a held return keeps the orientation its poses report", turned, "");

	// Device 3 with "Hide" alone, one pose at a time.
	struct Stream
	{
		std::unique_ptr<ServerTrackedDeviceProvider> driver = std::make_unique<ServerTrackedDeviceProvider>();
		Stream()
		{
			protocol::SetRuntimeState plan;
			plan.filterMask = uint64_t{ 1 } << 3;
			plan.filter.releaseCorrections = protocol::ReleaseHide;
			driver->TrySetRuntimeState(plan);
		}
		double Send(double t, double x, bool limited = false)
		{
			vr::DriverPose_t p{};
			p.poseIsValid = p.deviceIsConnected = true;
			p.result = limited ? vr::TrackingResult_Calibrating_OutOfRange : vr::TrackingResult_Running_OK;
			p.qRotation.w = p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = 1.0;
			p.vecPosition[0] = x;
			driver->SetPoseTimeForTest(t);
			driver->HandleDevicePoseUpdated(3, p);
			return p.vecPosition[0];
		}
	};

	// Limited tracking after a silence keeps the watch open: most recorded
	// holds began on the first pose with normal tracking after it, up to 0.8 s
	// after the silence. Half a second of normal tracking closes it.
	const auto afterSilence = [](bool limited)
	{
		Stream stream;
		for (int i = 0; i < 5; ++i)
			stream.Send(1.0 + Tick * i, 0.0);
		for (int i = 0; i < 125; ++i)
			stream.Send(1.216 + Tick * i, 0.0, limited);
		return stream.Send(1.216 + Tick * 125, 0.4);
	};
	check("pose filter: limited tracking after a silence keeps the watch for a far step open",
		afterSilence(true) == 0.0 && afterSilence(false) == 0.4, "");

	// Poses that go on stepping far after the return, from one side to the
	// other every 40 ms for `seconds` and then to 0.3 m: the position stays
	// until they have agreed for 100 ms, and half a second at the most. On
	// 2026-12-02 a tracker's far steps went on for 108 ms after the first.
	const auto contested = [](double seconds)
	{
		Stream stream;
		stream.Send(1.0, 0.0);
		stream.Send(1.004, 0.0, true);
		const int sides = static_cast<int>(seconds / Tick + 0.5);
		// The last pose that is surely held: the one before 100 ms after the
		// last far step, or before half a second after the first.
		const int held = std::min(sides + 25, 125) - 1;
		struct Result { bool stays = true; double peakStep = 0.0, last = 0.0, lastPlace = 0.0; } result;
		double before = 0.0;
		for (int i = 0; i <= 300; ++i)
		{
			const double x = i >= sides ? 0.3 : i / 10 % 2 == 0 ? 0.9 : -0.5;
			const double shown = stream.Send(1.3 + Tick * i, x);
			if (i <= held)
				result.stays = result.stays && shown == 0.0;
			else
				result.peakStep = std::max(result.peakStep, std::abs(shown - before));
			before = result.last = shown;
			result.lastPlace = x;
		}
		return result;
	};
	const auto agreed = contested(0.3), never = contested(2.0);
	check("pose filter: Hide keeps a held position while its poses still step far, half a second at the most",
		agreed.stays && agreed.peakStep < 0.025 && std::abs(agreed.last - 0.3) < 1e-6 &&
		never.stays && std::abs(never.last - never.lastPlace) < 1e-6, "");

	// A silence while a position is still on its way is a return of its own:
	// on 2026-12-01 the controller went silent 98 ms into one hold and came
	// back 660 ms later, 1.4 m off. The new hold starts from where the output
	// is, whatever is left of the one before it.
	Stream stream;
	stream.Send(1.0, 0.0);
	stream.Send(1.004, 0.0, true);
	for (int i = 0; i <= 30; ++i)
		stream.Send(1.3 + Tick * i, 0.9);
	const double onItsWay = stream.Send(1.3 + Tick * 31, 0.9, true);
	const double back = stream.Send(1.3 + Tick * 31 + 0.66, -0.8);
	check("pose filter: a silence during a hold begins a new hold from where the output is",
		onItsWay > 0.0 && onItsWay < 0.1 && back == onItsWay, "");

	// A fast swing can travel more than the recovery threshold between two
	// good poses. Include a gap between good samples and the first samples
	// after it, while a contradictory update would still be watched.
	auto driver = std::make_unique<ServerTrackedDeviceProvider>();
	protocol::SetRuntimeState plan;
	plan.filterMask = uint64_t{1} << 3;
	plan.filter.releaseCorrections = protocol::ReleaseHide;
	driver->TrySetRuntimeState(plan);
	bool follows = true;
	for (int i = 0; i < 20; ++i)
	{
		const double t = 0.025 * i + (i >= 10 ? 0.3 : 0.0);
		vr::DriverPose_t p{};
		p.poseIsValid = p.deviceIsConnected = true;
		p.result = vr::TrackingResult_Running_OK;
		p.qRotation.w = p.qWorldFromDriverRotation.w = p.qDriverFromHeadRotation.w = 1.0;
		p.vecPosition[0] = 8.0 * t;
		p.vecVelocity[0] = 8.0;
		driver->SetPoseTimeForTest(t);
		driver->HandleDevicePoseUpdated(3, p);
		follows = follows && p.vecPosition[0] == 8.0 * t && p.vecVelocity[0] == 8.0;
	}
	check("pose filter: Hide follows a fast hand through uninterrupted tracking and a gap between good poses", follows, "");
}

// The filters inside the driver: the settings arrive in a runtime state, and
// each device's poses pass through its filter on the way to the runtime.
void DriverScenarios(Check check)
{
	if (!LogFile)
		LogFile = stderr;   // the LOG macro writes unconditionally
	char detail[240];
	const auto still = []
	{
		vr::DriverPose_t pose{};
		pose.poseIsValid = true;
		pose.deviceIsConnected = true;
		pose.result = vr::TrackingResult_Running_OK;
		pose.qRotation.w = pose.qWorldFromDriverRotation.w = pose.qDriverFromHeadRotation.w = 1.0;
		return pose;
	};
	// Device 3 is smoothed, device 4 is not, device 5 has its velocities cut.
	auto provider = std::make_unique<ServerTrackedDeviceProvider>();
	protocol::SetRuntimeState runtime;
	runtime.filterMask = uint64_t{ 1 } << 3;
	runtime.filter.smooth = 1;
	runtime.filter.speedGain = runtime.filter.turnGain = 0.0;
	runtime.predictionCut[5] = 0.75;
	protocol::RejectReason reason = protocol::RejectReason::StaleSession;
	bool accepted = provider->TrySetRuntimeState(runtime, &reason) && reason == protocol::RejectReason::None;
	double atStep[6] = {}, velocityAtStep[6] = {};
	for (int i = 0; i < 60; ++i)
	{
		provider->SetPoseTimeForTest(Tick * i);
		for (uint32_t id = 3; id <= 5; ++id)
		{
			vr::DriverPose_t pose = still();
			pose.vecPosition[0] = i >= 10 ? 0.1 : 0.0;
			pose.vecVelocity[1] = 2.0;
			provider->HandleDevicePoseUpdated(id, pose);
			if (i == 10)
			{
				atStep[id] = pose.vecPosition[0];
				velocityAtStep[id] = pose.vecVelocity[1];
			}
		}
	}
	// One step of a 1 Hz low-pass filter over 4 ms.
	const double expected = 0.1 * -std::expm1(-2.0 * Pi * 1.0 * Tick);
	snprintf(detail, sizeof detail, "at the step: device 3 at %.5f m (a filter step is %.5f), device 4 at %.3f, device 5 "
		"at %.3f with velocity %.2f of 2", atStep[3], expected, atStep[4], atStep[5], velocityAtStep[5]);
	check("pose filter: the driver filters the devices in the mask, and cuts the velocities it is told to",
		accepted && std::fabs(atStep[3] - expected) < 1.0e-9 && atStep[4] == 0.1 && atStep[5] == 0.1 &&
			velocityAtStep[3] == 2.0 && velocityAtStep[4] == 2.0 && velocityAtStep[5] == 0.5, detail);

	// Settings outside the limits refuse the whole state, and the filters stay
	// as they were.
	int refused = 0;
	for (int kind = 0; kind < 6; ++kind)
	{
		protocol::SetRuntimeState bad = runtime;
		bad.filterMask = ~uint64_t{ 0 };
		if (kind == 0)
			bad.filter.smooth = 2;
		else if (kind == 1)
			bad.filter.releaseCorrections = 7;
		else if (kind == 2)
			bad.filter.minCutoffHz = 0.0;
		else if (kind == 3)
			bad.filter.turnGain = std::numeric_limits<double>::quiet_NaN();
		else if (kind == 4)
			bad.filter.releaseSeconds = 30.0;
		else
			bad.predictionCut[63] = 1.5;
		reason = protocol::RejectReason::None;
		questcal::driverinput::PoseFilterState out;
		refused += !provider->TrySetRuntimeState(bad, &reason) && reason == protocol::RejectReason::InvalidValues &&
			!questcal::driverinput::ValidatePoseFilters(bad, out) && out.filterMask == 0;
	}
	const auto stepAgain = [&](uint32_t id)
	{
		// A silence starts the filter again; then a step shows whether it is on.
		provider->SetPoseTimeForTest(10.0);
		vr::DriverPose_t pose = still();
		provider->HandleDevicePoseUpdated(id, pose);
		provider->SetPoseTimeForTest(10.0 + Tick);
		pose = still();
		pose.vecPosition[0] = 0.1;
		provider->HandleDevicePoseUpdated(id, pose);
		return pose.vecPosition[0];
	};
	const double keptOn = stepAgain(3), keptOff = stepAgain(4);
	snprintf(detail, sizeof detail, "%d of 6 refused; after them device 3 steps to %.5f m and device 4 to %.3f", refused,
		keptOn, keptOff);
	check("pose filter: the driver refuses a state whose filter settings are outside the limits, and keeps its filters",
		refused == 6 && std::fabs(keptOn - expected) < 1.0e-9 && keptOff == 0.1, detail);

	// With the calibration on the same device: the filter works on the pose as
	// its driver made it, and the calibration then moves the result.
	auto both = std::make_unique<ServerTrackedDeviceProvider>();
	protocol::SetRuntimeState calibrated = runtime;
	calibrated.enabledMask = uint64_t{ 1 } << 3;
	calibrated.transform.generation = 1;
	calibrated.transform.translation.v[0] = 0.3;
	accepted = both->TrySetRuntimeState(calibrated);
	double worldAtStep = 0.0, worldAtEnd = 0.0;
	for (int i = 0; i < 2000; ++i)
	{
		both->SetPoseTimeForTest(Tick * i);
		vr::DriverPose_t pose = still();
		pose.vecPosition[0] = i >= 10 ? 0.1 : 0.0;
		both->HandleDevicePoseUpdated(3, pose);
		worldAtEnd = pose.vecWorldFromDriverTranslation[0] + pose.vecPosition[0];
		if (i == 10)
			worldAtStep = worldAtEnd;
	}
	snprintf(detail, sizeof detail, "at the step %.5f m (0.3 + %.5f), at rest %.9f m", worldAtStep, expected, worldAtEnd);
	check("pose filter: the calibration moves the filtered pose",
		accepted && std::fabs(worldAtStep - (0.3 + expected)) < 1.0e-9 && std::fabs(worldAtEnd - 0.4) < 1.0e-9, detail);

	// A pose another driver changed on its way to the pose hook, with the pose
	// before it at hand: a device that is post-processed here gets every part of
	// its own motion back and keeps the rest of what that driver made of it.
	auto behind = std::make_unique<ServerTrackedDeviceProvider>();
	accepted = behind->TrySetRuntimeState(runtime);
	vr::DriverPose_t own = still();
	own.poseTimeOffset = -0.011;
	own.qRotation.w = 0.8;
	own.qRotation.y = 0.6;
	for (int i = 0; i < 3; ++i)
	{
		own.vecPosition[i] = 0.2 + i;
		own.vecVelocity[i] = 2.0 + i;
		own.vecAcceleration[i] = 3.0 + i;
		own.vecAngularVelocity[i] = 4.0 + i;
		own.vecAngularAcceleration[i] = 8.0 + i;
	}
	const auto changedByOther = [&]
	{
		vr::DriverPose_t pose = own;
		pose.poseTimeOffset = 0.0;
		pose.qRotation = still().qRotation;
		for (int i = 0; i < 3; ++i)
		{
			pose.vecPosition[i] += 0.5;
			pose.vecVelocity[i] = pose.vecAcceleration[i] = 0.0;
			pose.vecAngularVelocity[i] = pose.vecAngularAcceleration[i] = 0.0;
		}
		pose.deviceIsConnected = false;
		pose.vecWorldFromDriverTranslation[2] = 7.0;
		return pose;
	};
	behind->SetPoseTimeForTest(1.0);
	// Device 5 has its velocities cut to a quarter; device 4 has no filter.
	vr::DriverPose_t cut = changedByOther(), plain = changedByOther(), same = own;
	behind->HandleDevicePoseUpdated(5, cut, {}, false, &own);
	const uint32_t afterCut = behind->OwnMotionRestored();
	behind->HandleDevicePoseUpdated(4, plain, {}, false, &own);
	const uint32_t afterPlain = behind->OwnMotionRestored();
	// A pose that driver left as it was is not counted.
	behind->SetPoseTimeForTest(1.0 + Tick);
	behind->HandleDevicePoseUpdated(5, same, {}, false, &own);
	const uint32_t afterSame = behind->OwnMotionRestored();
	bool ownMotion = cut.poseTimeOffset == own.poseTimeOffset && cut.qRotation.w == 0.8 && cut.qRotation.y == 0.6;
	bool otherKept = plain.poseTimeOffset == 0.0 && plain.qRotation.w == 1.0;
	for (int i = 0; i < 3; ++i)
	{
		ownMotion = ownMotion && cut.vecPosition[i] == own.vecPosition[i] &&
			cut.vecVelocity[i] == own.vecVelocity[i] * 0.25 && cut.vecAcceleration[i] == own.vecAcceleration[i] &&
			cut.vecAngularVelocity[i] == own.vecAngularVelocity[i] * 0.25 &&
			cut.vecAngularAcceleration[i] == own.vecAngularAcceleration[i] * 0.25;
		otherKept = otherKept && plain.vecPosition[i] == own.vecPosition[i] + 0.5 && plain.vecVelocity[i] == 0.0;
	}
	const bool restKept = !cut.deviceIsConnected && cut.vecWorldFromDriverTranslation[2] == 7.0 && cut.poseIsValid;
	snprintf(detail, sizeof detail, "accepted %d; filtered device: own motion %d (x %.2f, velocity %.3f), the rest kept "
		"%d; device with no filter keeps the other driver's pose %d (x %.2f); counted %u, %u, %u; published %u",
		accepted, ownMotion, cut.vecPosition[0], cut.vecVelocity[0], restKept, otherKept, plain.vecPosition[0],
		afterCut, afterPlain, afterSame, behind->PublishedForTest());
	check("pose filter: a filtered device gets its own motion back from a pose another driver changed",
		accepted && ownMotion && restKept && otherKept && afterCut == 1 && afterPlain == 1 && afterSame == 1 &&
			behind->PublishedForTest() == 0, detail);

	// The recorded foot's correction of 103.6 mm as its tracking came back,
	// with a peer that steps with it before or after (peerOrder), with peers
	// of its own tracking system or of another, and with its next pose `next`
	// later.
	// `limited` is the tracking result the device has before it (normal
	// tracking: the correction comes with no loss before it), and `later`
	// takes its ten poses after the two.
	uint32_t jumps = protocol::ReleaseHide;
	const auto recovery = [&](int peerOrder, uint32_t last, double step, bool newTimestamp, bool sharedSpace = true,
		double next = Tick, vr::ETrackingResult limited = vr::TrackingResult_Calibrating_OutOfRange,
		std::vector<double> *later = nullptr) {
		auto driver = std::make_unique<ServerTrackedDeviceProvider>();
		protocol::SetRuntimeState plan;
		plan.filterMask = uint64_t{1} << 3;
		plan.filter.releaseCorrections = jumps;
		driver->TrySetRuntimeState(plan);
		const auto send = [&](uint32_t id, double at, double x, bool lost, double age) {
			driver->SetPoseTimeForTest(at);
			auto pose = still();
			pose.vecPosition[0] = x;
			pose.poseTimeOffset = age;
			if (lost)
				pose.result = limited;
			driver->HandleDevicePoseUpdated(id, pose);
			return pose.vecPosition[0];
		};
		for (uint32_t id = 3; id <= last; ++id)
		{
			driver->SetDeviceClassForTest(id, vr::TrackedDeviceClass_GenericTracker, id == 3 || sharedSpace ? 1 : 2);
			send(id, 1.0, 0.0, false, 0.0);
		}
		driver->ResendQuietPosesForTest();
		for (int i = 1; i <= 30; ++i)
			for (uint32_t id = 3; id <= last; ++id)
				send(id, 1.0 + i * Tick, 0.0, id == 3, 0.0);
		const double at = 1.0 + 30 * Tick;
		if (peerOrder < 0)
			send(4, at + 0.0001, step, false, 0.0);
		const double first = send(3, at + 0.0002, step, false, newTimestamp ? 0.0 : -0.0002);
		if (peerOrder > 0)
			send(4, at + 0.0003, step, false, 0.0);
		const double second = send(3, at + next, step, false, 0.0);
		if (later)
			for (int i = 1; i <= 10; ++i)
				later->push_back(send(3, at + next + i * Tick, step, false, 0.0));
		return std::make_pair(first, second);
	};
	const auto isolated = recovery(0, 13, 0.1036, false);
	// The driver is asked for "Soften" or for "Hide": 80 mm of the 103.6 are held, or all of it.
	jumps = protocol::ReleaseSoften;
	const auto softened = recovery(0, 13, 0.1036, false);
	jumps = protocol::ReleaseHide;
	snprintf(detail, sizeof detail, "of 103.6 mm, %.1f mm goes out at once with \"Soften\" and %.2f mm with \"Hide\"",
		softened.first * 1000.0, isolated.first * 1000.0);
	check("pose filter: a valid out-of-range recovery beside two steady trackers is held whole and let out slowly",
		std::abs(isolated.first) < 1e-8 && isolated.second > isolated.first && isolated.second < 0.001 &&
			std::abs(softened.first - 0.0236) < 1e-8 && softened.second > softened.first && softened.second < 0.04, detail);
	// A peer that stepped before it leaves the ordinary hold. One that steps
	// after it takes the extra hold back over some poses: in one pose it was
	// a step of 84 mm, which is the step the hold is there to remove.
	std::vector<double> withdrawn;
	const auto followed = recovery(1, 5, 0.1036, false, true, Tick, vr::TrackingResult_Calibrating_OutOfRange, &withdrawn);
	double largestRelease = followed.second - followed.first;
	bool onlyForward = followed.second > followed.first;
	for (size_t i = 0; i < withdrawn.size(); ++i)
	{
		const double before = i == 0 ? followed.second : withdrawn[i - 1];
		onlyForward = onlyForward && withdrawn[i] >= before;
		if (withdrawn[i] - before > largestRelease)
			largestRelease = withdrawn[i] - before;
	}
	snprintf(detail, sizeof detail, "%.1f mm behind at the recovery, %.1f mm a pose after the peer's step (%.1f mm with no "
		"such step), %.1f mm 40 ms later; the largest release in one pose %.1f mm", (0.1036 - followed.first) * 1000.0,
		(0.1036 - followed.second) * 1000.0, (0.1036 - isolated.second) * 1000.0, (0.1036 - withdrawn.back()) * 1000.0,
		largestRelease * 1000.0);
	check("pose filter: a peer step before the recovery leaves the ordinary hold, and one after it takes the extra hold back over a few poses",
		recovery(-1, 5, 0.1036, false).first > 0.08 && followed.second > isolated.second + 0.005 && followed.second < 0.06 &&
			onlyForward && largestRelease < 0.012 && withdrawn.back() > 0.06, detail);
	// SteamVR's lighthouse driver calls a device that lost its base stations
	// "calibrating in progress", and makes corrections as large in normal
	// tracking: both are held as the out-of-range recovery is.
	const double inProgress = recovery(0, 13, 0.1036, false, true, Tick, vr::TrackingResult_Calibrating_InProgress).first;
	const double normalTracking = recovery(0, 13, 0.06, false, true, Tick, vr::TrackingResult_Running_OK).first;
	const double normalSparse = recovery(0, 3, 0.06, false, true, Tick, vr::TrackingResult_Running_OK).first;
	snprintf(detail, sizeof detail, "104 mm after \"calibrating in progress\" goes out %.1f mm; 60 mm in normal tracking "
		"goes out %.2f mm beside steady trackers and %.1f mm with none", inProgress * 1000.0, normalTracking * 1000.0,
		normalSparse * 1000.0);
	check("pose filter: a correction beside two steady trackers is held as a recovery whatever the tracking result before it",
		std::abs(inProgress) < 1e-8 && std::abs(normalTracking) < 1e-8 && std::abs(normalSparse - 0.04) < 1e-8,
		detail);
	// The peers move at a meter a second through the correction, as a dancing
	// player's do. With that speed reported they are steady and the correction
	// is held whole. With none reported their way is a step of their own, and
	// the ordinary limit stays.
	const auto beside = [&](bool reported) {
		auto driver = std::make_unique<ServerTrackedDeviceProvider>();
		protocol::SetRuntimeState plan;
		plan.filterMask = uint64_t{1} << 3;
		plan.filter.releaseCorrections = protocol::ReleaseHide;
		driver->TrySetRuntimeState(plan);
		const auto send = [&](uint32_t id, double at, double x, double velocity, double age) {
			driver->SetPoseTimeForTest(at);
			auto pose = still();
			pose.vecPosition[0] = x;
			pose.vecVelocity[0] = velocity;
			pose.poseTimeOffset = age;
			driver->HandleDevicePoseUpdated(id, pose);
			return pose.vecPosition[0];
		};
		for (uint32_t id = 3; id <= 6; ++id)
		{
			driver->SetDeviceClassForTest(id, vr::TrackedDeviceClass_GenericTracker, 1);
			send(id, 1.0, 0.0, id == 3 || !reported ? 0.0 : 1.0, 0.0);
		}
		driver->ResendQuietPosesForTest();
		for (int i = 1; i <= 30; ++i)
		{
			send(3, 1.0 + i * Tick, 0.0, 0.0, 0.0);
			for (uint32_t id = 4; id <= 6; ++id)
				send(id, 1.0 + i * Tick, i * Tick, reported ? 1.0 : 0.0, 0.0);
		}
		return send(3, 1.0 + 30 * Tick + 0.0002, 0.06, 0.0, -0.0002);
	};
	const double besideMoving = beside(true), besideStepping = beside(false);
	snprintf(detail, sizeof detail, "60 mm goes out %.2f mm beside trackers that move at 1 m/s and report it, %.1f mm beside "
		"trackers that report no speed for the same way", besideMoving * 1000.0, besideStepping * 1000.0);
	check("pose filter: peers that move as their velocities say are steady, and peers that step are not",
		std::abs(besideMoving) < 1e-8 && std::abs(besideStepping - 0.04) < 1e-8, detail);
	// 25.1 ms on, the peers' poses are too old to count and the recovery is
	// still watched: peers that say nothing are not peers that moved.
	const auto unasked = recovery(0, 13, 0.1036, false, true, 0.0251);
	snprintf(detail, sizeof detail, "%.1f mm behind at the recovery and %.1f mm behind 25 ms later",
		(0.1036 - unasked.first) * 1000.0, (0.1036 - unasked.second) * 1000.0);
	check("pose filter: peers that cannot be asked do not withdraw the extra hold",
		unasked.second > unasked.first && unasked.second < 0.06, detail);
	check("pose filter: sparse peers, a new movement sample and a large relocation keep the ordinary limits",
		recovery(0, 3, 0.1036, false).first > 0.08 && recovery(0, 5, 0.1036, true).first == 0.1036 &&
		recovery(0, 5, 0.25, false).first >= 0.229 && recovery(0, 5, 0.1036, false, false).first > 0.08, "");

	// The headset and a tracker in the mask, with "Hide" asked for both: the
	// headset (OpenVR id 0) is smoothed when "One Euro" runs, and "Jumps" never
	// holds it back (driverfilter::ForDevice), where it holds the tracker's.
	const auto headsetAndTracker = [&](bool smooth, bool newTimes, double step, double &headsetOut, double &trackerOut,
		double &headsetVelocity) {
		auto driver = std::make_unique<ServerTrackedDeviceProvider>();
		protocol::SetRuntimeState plan;
		plan.filterMask = (uint64_t{ 1 } << vr::k_unTrackedDeviceIndex_Hmd) | (uint64_t{ 1 } << 3);
		plan.filter.smooth = smooth ? 1u : 0u;
		plan.filter.speedGain = plan.filter.turnGain = 0.0;
		plan.filter.releaseCorrections = protocol::ReleaseHide;
		const bool sent = driver->TrySetRuntimeState(plan);
		driver->SetDeviceClassForTest(vr::k_unTrackedDeviceIndex_Hmd, vr::TrackedDeviceClass_HMD, 1);
		driver->SetDeviceClassForTest(3, vr::TrackedDeviceClass_GenericTracker, 1);
		const auto send = [&](uint32_t id, double at, double x, double age, double *velocity) {
			driver->SetPoseTimeForTest(at);
			auto pose = still();
			pose.vecPosition[0] = x;
			pose.vecVelocity[1] = 2.0;
			pose.poseTimeOffset = age;
			driver->HandleDevicePoseUpdated(id, pose);
			if (velocity)
				*velocity = pose.vecVelocity[1];
			return pose.vecPosition[0];
		};
		for (uint32_t id : { vr::k_unTrackedDeviceIndex_Hmd, 3u })
			send(id, 1.0, 0.0, 0.0, nullptr);
		driver->ResendQuietPosesForTest();
		for (int i = 1; i <= 30; ++i)
			for (uint32_t id : { vr::k_unTrackedDeviceIndex_Hmd, 3u })
				send(id, 1.0 + i * Tick, 0.0, 0.0, nullptr);
		// The step on a new pose time, or on the last pose time sent again.
		const double at = 1.0 + (newTimes ? 31 * Tick : 30 * Tick + 0.0002), age = newTimes ? 0.0 : -0.0002;
		headsetOut = send(vr::k_unTrackedDeviceIndex_Hmd, at, step, age, &headsetVelocity);
		trackerOut = send(3, at, step, age, nullptr);
		return sent;
	};
	double headsetHeld = 0.0, trackerHeld = 0.0, headsetSmooth = 0.0, trackerSmooth = 0.0, velocity = 0.0, unused = 0.0;
	const bool heldSent = headsetAndTracker(false, false, 0.06, headsetHeld, trackerHeld, unused);
	const bool smoothSent = headsetAndTracker(true, true, 0.1, headsetSmooth, trackerSmooth, velocity);
	snprintf(detail, sizeof detail, "a 60 mm correction with \"Hide\": the headset goes out %.2f mm, the tracker %.2f mm; "
		"a 100 mm step with \"One Euro\" too: the headset at %.5f m (a filter step is %.5f), velocity %.2f of 2",
		headsetHeld * 1000.0, trackerHeld * 1000.0, headsetSmooth, expected, velocity);
	check("pose filter: the driver smooths the headset with \"One Euro\" and never holds it back with \"Jumps\"",
		heldSent && smoothSent && headsetHeld == 0.06 && std::abs(trackerHeld - 0.04) < 1e-8 &&
			std::fabs(headsetSmooth - expected) < 1.0e-9 && velocity == 2.0, detail);
}

} // namespace

void RunPoseFilterScenarios(Check check)
{
	SettingsScenarios(check);
	SmoothingScenarios(check);
	ReleaseScenarios(check);
	JumpScenarios(check);
	RestartScenarios(check);
	SpaceScenarios(check);
	DriverScenarios(check);
	TrackingReturnScenarios(check);
}
