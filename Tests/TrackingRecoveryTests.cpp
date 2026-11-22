#include "../Overlay/ContinuousAlignment.h"
#include "../Overlay/JumpDetector.h"
#include "../Overlay/TrackingStreamDigest.h"
#include "../Overlay/LighthouseFrameWatch.h"
#include "../common/MathConstants.h"

#include <cmath>
#include <cstdio>
#include <functional>
#include <string>
#include <utility>
#include <vector>

namespace
{
constexpr double QpcSeconds = 1e-6;

protocol::DevicePoseSample Sample(uint32_t id, double time, double shift)
{
	protocol::DevicePoseSample s{};
	s.sampleTimeQpc = static_cast<int64_t>(time / QpcSeconds + 0.5);
	s.deviceId = id;
	s.deviceIsConnected = true;
	s.poseIsValid = true;
	s.trackingResult = vr::TrackingResult_Running_OK;
	s.rotation = s.worldFromDriverRotation = { 1, 0, 0, 0 };
	s.position[0] = shift + 0.3 * id;
	s.position[1] = 1.5;
	return s;
}

struct Deltas
{
	int count = 0;
	double total = 0.0;   // summed x shift of every accepted delta
	JumpDetector::UniverseDelta last;
};

// Pushes make(frame, id) for every id on each 10 ms frame and collects the
// accepted deltas.
Deltas Drive(const std::vector<uint32_t> &ids, int frames,
             const std::function<protocol::DevicePoseSample(int, uint32_t)> &make)
{
	JumpDetector detector(QpcSeconds);
	Deltas r;
	for (int frame = 0; frame <= frames; ++frame)
	{
		for (auto id : ids)
			detector.Push(make(frame, id));
		JumpDetector::UniverseDelta delta;
		while (detector.PollDelta(delta))
		{
			++r.count;
			r.total += delta.translation.x();
			r.last = delta;
		}
	}
	return r;
}

// A device whose position repeats bit for bit is, on the engine, a
// controller the static prior has locked still; `moving` adds the
// sub-millimetre motion a tracking controller always carries.
Deltas Replay(const std::function<double(int, uint32_t)> &shift, const std::vector<uint32_t> &ids,
              int frames = 300, bool moving = false)
{
	return Drive(ids, frames, [&](int frame, uint32_t id)
	{
		auto s = Sample(id, 1.0 + frame * 0.01, shift(frame, id));
		if (moving)
			s.position[2] = 1e-5 * std::sin(700.0 * (1.0 + frame * 0.01) + id);
		return s;
	});
}

// Headset-only replay with a living headset: a slow turn so the heading
// changes every frame, and (unless `heldPosition`, or from frame `heldFrom`
// on) sub-millimetre SLAM noise so the position never repeats bit-for-bit.
// Frames in [skipFrom, skipTo) are not pushed, which the detector reads as a
// stream gap. Every `holeEvery`th frame is a driver queue drop instead: not
// pushed, and reported as a hole the way the runtime monitor reports one.
// Notes are drained into `log` when given.
int ReplaySolo(int frames, const std::function<double(int)> &shift,
               const std::function<double(int)> &yawStep, bool heldPosition,
               int skipFrom = -1, int skipTo = -1,
               std::vector<std::string> *log = nullptr,
               JumpDetector::UniverseDelta *last = nullptr,
               int holeEvery = 0, bool driftFollowed = false, int heldFrom = -1)
{
	JumpDetector detector(QpcSeconds);
	detector.SetDriftFollowed(driftFollowed);
	int count = 0;
	for (int frame = 0; frame <= frames; ++frame)
	{
		if (frame >= skipFrom && frame < skipTo)
			continue;
		if (holeEvery > 0 && frame > 0 && frame % holeEvery == 0)
		{
			detector.NoteStreamHole();
			continue;
		}
		double time = 1.0 + frame * 0.01;
		auto s = Sample(0, time, shift(frame));
		double yaw = 0.1 * time + yawStep(frame);
		s.rotation = { std::cos(yaw / 2), 0, std::sin(yaw / 2), 0 };
		if (!heldPosition && (heldFrom < 0 || frame < heldFrom))
			s.position[2] = 1e-5 * std::sin(time * 700.0);
		detector.Push(s);
		JumpDetector::UniverseDelta delta;
		while (detector.PollDelta(delta))
		{
			++count;
			if (last) *last = delta;
		}
		std::string note;
		while (detector.PollNote(note))
			if (log) log->push_back(note);
	}
	return count;
}

// The headset step applied alone at 22:34:13 on 2026-10-24, as the detailed
// log printed the samples around it (ms from the step, x y z m, yaw deg).
// Its frame came 43.9 ms after the one before, in a stream near 76 Hz, inside
// a Virtual Desktop hand-off stall; the recalibration 26 s later moved the
// base stations 18.1 cm, about the 15.5 cm this step had moved them.
struct LoggedSample
{
	double ms, x, y, z, yawDeg;
};
const LoggedSample LateFrameStep[] = {
	{ -174.9, -0.4142, 1.6880, 0.7100, 11.536 }, { -92.8, -0.4145, 1.6867, 0.7111, 13.191 },
	{ -77.3, -0.4142, 1.6863, 0.7153, 13.795 }, { -66.1, -0.4150, 1.6866, 0.7167, 13.889 },
	{ -55.0, -0.4160, 1.6866, 0.7177, 13.925 }, { -43.9, -0.4180, 1.6866, 0.7185, 13.877 },
	{ 0.0, -0.4626, 1.6921, 0.7234, 11.439 }, { 47.5, -0.4837, 1.6963, 0.7212, 10.375 },
	{ 69.7, -0.4872, 1.6965, 0.7207, 10.210 }, { 91.9, -0.4903, 1.6975, 0.7203, 10.033 },
	{ 142.8, -0.4997, 1.6988, 0.7187, 9.579 }, { 165.1, -0.5028, 1.6997, 0.7179, 9.485 },
	{ 187.8, -0.5063, 1.7003, 0.7168, 9.406 },
};

// Replays LateFrameStep after 70 s of steady 13 ms frames at its first pose,
// ending before the 0.2 s pre-window so the fit sees only logged samples,
// then carries the last logged motion on until the post-step window closes.
// Returns the deltas applied; notes are drained into `log`.
// `asThatBuild` judges it with no limit on what an interval can hide, as the
// build of that day did.
int ReplayLoggedLateStep(std::vector<std::string> &log, bool asThatBuild)
{
	JumpDetector::Config policy;
	if (asThatBuild)
		policy.hiddenAngularAcceleration = policy.hiddenAcceleration = 0.0;
	JumpDetector detector(QpcSeconds, policy);
	const double step = 72.0;
	int count = 0;
	auto push = [&](double time, double x, double y, double z, double yawDeg)
	{
		auto s = Sample(0, time, x);
		s.position[1] = y;
		s.position[2] = z;
		const double yaw = yawDeg * questcal::Pi / 180.0;
		s.rotation = { std::cos(yaw / 2), 0, std::sin(yaw / 2), 0 };
		detector.Push(s);
		JumpDetector::UniverseDelta delta;
		while (detector.PollDelta(delta))
			++count;
		std::string note;
		while (detector.PollNote(note))
			log.push_back(note);
	};
	const LoggedSample &first = LateFrameStep[0];
	for (double t = 1.0; t < step - 0.205; t += 0.013)
		push(t, first.x + 1e-5 * std::sin(t * 700.0), first.y, first.z, first.yawDeg + 0.2 * std::sin(t));
	for (const auto &l : LateFrameStep)
		push(step + l.ms / 1000.0, l.x, l.y, l.z, l.yawDeg);
	const size_t n = sizeof LateFrameStep / sizeof LateFrameStep[0];
	const LoggedSample &a = LateFrameStep[n - 2], &b = LateFrameStep[n - 1];
	const double span = (b.ms - a.ms) / 1000.0;
	for (double after = 0.022; after < 0.4; after += 0.022)
		push(step + b.ms / 1000.0 + after, b.x + (b.x - a.x) / span * after, b.y + (b.y - a.y) / span * after,
			b.z + (b.z - a.z) / span * after, b.yawDeg + (b.yawDeg - a.yawDeg) / span * after);
	return count;
}

// The last line containing `text`, or "" when none does.
std::string LastWith(const std::vector<std::string> &lines, const char *text)
{
	std::string found;
	for (const auto &l : lines)
		if (l.find(text) != std::string::npos)
			found = l;
	return found;
}

bool Has(const std::vector<std::string> &lines, const char *text)
{
	return !LastWith(lines, text).empty();
}

double YawDegrees(const Eigen::Quaterniond &q)
{
	return 2.0 * std::atan2(q.y(), q.w()) * 180.0 / questcal::Pi;
}

questcal::ContinuousAlignment Aligner()
{
	questcal::ContinuousAlignment result;
	questcal::MountExtrinsic mount;
	mount.valid = true;
	result.SetExtrinsic(mount);
	return result;
}

void Pair(questcal::ContinuousAlignment &aligner, double time, double offset)
{
	questcal::PoseSample h, t;
	h.time = t.time = time;
	h.pos.x() = offset;
	aligner.PushReference(h);
	aligner.PushTarget(t);
	aligner.Update(questcal::RingTime(time), Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 1.0, 0.0);
}

void Warm(questcal::ContinuousAlignment &aligner, double offset)
{
	for (int i = 0; i <= 1000; ++i)
		Pair(aligner, 1.0 + i * 0.01, offset);
}
}

void RunTrackingRecoveryScenarios(void (*check)(const char *, bool, const char *))
{
	using CA = questcal::ContinuousAlignment;
	// A slot SteamVR hands to another device starts over: ForgetDevice drops
	// what the watch knew of the old device, so the new one's frame is not
	// taken for a move, and drops only that device's pending moves.
	{
		LighthouseFrameWatch watch;
		watch.Note(Sample(1, 10.0, 0.0), QpcSeconds, false);
		watch.Note(Sample(2, 10.0, 0.0), QpcSeconds, false);
		auto moved1 = Sample(1, 10.1, 0.0), moved2 = Sample(2, 10.1, 0.0);
		moved1.worldFromDriverTranslation[0] = moved2.worldFromDriverTranslation[0] = 0.5;
		watch.Note(moved1, QpcSeconds, false);
		watch.Note(moved2, QpcSeconds, false);
		watch.ForgetDevice(1);
		const auto pending = watch.TakeMoves();
		auto other = Sample(1, 10.2, 0.0);
		other.worldFromDriverTranslation[0] = -0.4;
		watch.Note(other, QpcSeconds, false);
		const auto after = watch.TakeMoves();
		check("lighthouse frame: a reused slot neither keeps nor makes the old device's moves",
			pending.size() == 1 && pending[0].id == 2 && after.empty(), "");
	}
	// Moves nobody takes are bounded: past the limit they are dropped, and the
	// overflow is reported once, so the caller stops trusting partial frames.
	{
		LighthouseFrameWatch watch;
		watch.Note(Sample(1, 10.0, 0.0), QpcSeconds, false);
		int noted = 0;
		for (int i = 1; i <= 300; ++i)
		{
			auto s = Sample(1, 10.0 + 0.01 * i, 0.0);
			s.worldFromDriverTranslation[0] = (i & 1) ? 0.5 : 0.0;
			watch.Note(s, QpcSeconds, false);
			++noted;
		}
		const bool overflowed = watch.TakeMoveOverflow();
		const bool reportedOnce = !watch.TakeMoveOverflow();
		const size_t kept = watch.TakeMoves().size();
		char detail[96];
		snprintf(detail, sizeof detail, "%d frame changes noted, %zu moves kept", noted, kept);
		check("lighthouse frame: an untaken move queue overflows once and stays bounded",
			overflowed && reportedOnce && kept > 0 && kept < 300, detail);
	}
	Deltas r = Replay([](int f, uint32_t) { return f >= 150 ? .15 : 0.; }, {0, 1});
	check("recovery: 15 cm HMD/controller reset, no mounted tracker",
		r.count == 1 && std::abs(r.last.translation.x() - .15) < 1e-8, "matching persistent pose steps, unchanged WFD");

	check("recovery: isolated moderate HMD error waits",
		Replay([](int f, uint32_t id) { return f >= 150 && id == 0 ? .15 : 0.; }, {0, 1}).count == 0,
		"no corroborating controller");
	check("recovery: moderate reset never uses solo fallback",
		Replay([](int f, uint32_t) { return f >= 150 ? .15 : 0.; }, {0}).count == 0, "HMD only");
	check("recovery: moderate reset needs tight agreement",
		Replay([](int f, uint32_t id) { return f >= 150 ? (id == 0 ? .15 : .21) : 0.; }, {0, 1}).count == 0,
		"6 cm disagreement");
	check("recovery: controllers cannot move the HMD universe",
		Replay([](int f, uint32_t id) { return f >= 150 && id != 0 ? .4 : 0.; }, {0, 1, 2}).count == 0,
		"two controllers reset, HMD remains continuous");
	check("recovery: shared one-frame glitch is not a reset",
		Replay([](int f, uint32_t) { return f == 150 ? .15 : 0.; }, {0, 1}).count == 0, "both streams immediately return");
	r = Replay([](int f, uint32_t) { return (f >= 100 ? .15 : 0.) + (f >= 230 ? -.12 : 0.); }, {0, 1});
	check("recovery: distinct moderate resets each apply once",
		r.count == 2 && std::abs(r.last.translation.x() + .12) < 1e-8, "no duplicate compensation");
	check("recovery: distinct resets inside one second",
		Replay([](int f, uint32_t) { return (f >= 100 ? .15 : 0.) + (f >= 160 ? -.12 : 0.); }, {0, 1}).count == 2,
		"each has a clean window after the preceding reset");
	for (bool reset : {false, true})
	{
		r = Drive({0, 1}, 300, [&](int i, uint32_t id)
		{
			double captureTime = 1 + i * .01;
			double horizon = i >= 150 ? .06 - .01 * id : 0;
			double speed = 1.2 - .1 * id;
			auto s = Sample(id, captureTime, reset && i >= 150 ? .15 : 0);
			s.poseTimeOffset = horizon;
			s.position[0] += speed * (captureTime + horizon);
			s.velocity[0] = speed;
			return s;
		});
		check(reset ? "recovery: reset survives a prediction horizon change"
		            : "recovery: prediction horizon change is not a reset",
			reset ? r.count == 1 && std::abs(r.last.translation.x() - .15) < 1e-8 : r.count == 0,
			"different device speeds and horizons; pose validity time includes driver offset");
	}
	r = Drive({0, 1}, 300, [](int i, uint32_t id)
	{
		double time = 1 + i * .01;
		auto s = Sample(id, time, i >= 150 ? .15 : 0.);
		s.position[0] += .1 * std::sin(3 * time + id) + .001 * std::sin(77 * time + id);
		s.velocity[0] = .3 * std::cos(3 * time + id);
		return s;
	});
	check("recovery: moderate reset during independent device motion",
		r.count == 1 && std::abs(r.last.translation.x() - .15) < .005,
		"different trajectories plus millimetre tracking noise");
	r = Drive({0, 1}, 300, [](int i, uint32_t id)
	{
		double angle = i >= 150 ? 3 * questcal::Pi / 180 : 0;
		auto s = Sample(id, 1 + i * .01, 0);
		s.rotation = {std::cos(angle / 2), 0, std::sin(angle / 2), 0};
		s.position[2] = -std::sin(angle) * s.position[0];
		s.position[0] *= std::cos(angle);
		return s;
	});
	check("recovery: corroborated small yaw reset", r.count == 1, "3 degrees, shared rigid reference change");

	// Quest Pro controllers are separate tracking frontends on the shared map
	// and may keep the previous frame for up to 30 s after a headset map
	// switch. An HMD step nobody confirmed at once is held for that follow-up,
	// stamped with the HMD's jump time, and never applied alone while
	// controllers stay continuous.
	r = Replay([](int f, uint32_t id) { return f >= (id == 0 ? 150 : 1350) ? .4 : 0.; }, {0, 1}, 3500);
	check("recovery: controller follows a headset map switch 12 s later",
		r.count == 1 && std::abs(r.last.translation.x() - .4) < 1e-8 && std::abs(r.last.time.seconds - 2.5) < 1e-6 &&
		std::abs(r.last.confirmationLagSeconds - 12.0) < 1e-6 && r.last.devicesAgreeing == 2,
		"held HMD candidate confirmed by the late controller step; delta keeps the HMD jump time");
	check("recovery: headset step no controller follows expires",
		Replay([](int f, uint32_t id) { return f >= 150 && id == 0 ? .4 : 0.; }, {0, 1}, 3500, true).count == 0,
		"controller tracking and continuous for 33 s");
	check("recovery: late controller step must match the headset step",
		Replay([](int f, uint32_t id) { return f >= (id == 0 ? 150 : 1350) ? (id == 0 ? .4 : .25) : 0.; }, {0, 1}, 3500).count == 0,
		"15 cm disagreement 12 s later");
	check("recovery: controller step after the follow-up window does not confirm",
		Replay([](int f, uint32_t id) { return f >= (id == 0 ? 150 : 3300) ? .4 : 0.; }, {0, 1}, 3600, true).count == 0,
		"tracking controller, 31.5 s later");
	// Inside the window, in its last fit window: the controller's step is
	// fitted after the deadline, and the held headset step waits for that fit
	// rather than expiring first.
	r = Replay([](int f, uint32_t id) { return f >= (id == 0 ? 150 : 3160) ? .4 : 0.; }, {0, 1}, 3500, true);
	check("recovery: a controller step at the end of the follow-up window confirms",
		r.count == 1 && std::abs(r.last.translation.x() - .4) < 1e-8 &&
		std::abs(r.last.confirmationLagSeconds - 30.1) < 1e-6,
		"tracking controller, 30.1 s later; its step is fitted 0.1 s past the deadline");
	// Three switches of one size, the controller following the first 30.1 s
	// later, as above, and the others a second after the headset. Had the
	// first expired before that step was fitted, the step would have
	// confirmed the second switch, and the controller's step for the second
	// the third.
	r = Replay([](int f, uint32_t id)
	{
		if (id == 0) return (f >= 150 ? .4 : 0.) + (f >= 3200 ? .4 : 0.) + (f >= 3400 ? .4 : 0.);
		return (f >= 3160 ? .4 : 0.) + (f >= 3300 ? .4 : 0.) + (f >= 3500 ? .4 : 0.);
	}, {0, 1}, 3700, true);
	check("recovery: three switches of one size are each confirmed by their own follow-up",
		r.count == 3 && std::abs(r.total - 1.2) < 1e-8 && std::abs(r.last.confirmationLagSeconds - 1.0) < 1e-6,
		"tracking controller, 30.1 s, 1 s and 1 s after each headset step");

	// Two headset map switches 3 s apart. The first controller follows the
	// first switch late (5.4 s); the second controller's follow-up of the
	// first switch was lost (a fit spoilt by motion), so its next step, the
	// second switch's, leads that switch by 0.5 s. Accepting the first switch
	// must leave the second its confirmation: it was not evidence of the
	// first, even though it came before the step that confirmed it.
	r = Replay([](int f, uint32_t id)
	{
		if (id == 0) return (f >= 150 ? .4 : 0.) + (f >= 450 ? .25 : 0.);
		if (id == 1) return f >= 440 ? .4 : 0.;
		return f >= 400 ? .25 : 0.;
	}, {0, 1, 2}, 900, true);
	check("recovery: accepting one map switch keeps the next switch's confirmation",
		r.count == 2 && std::abs(r.total - .65) < 1e-8 && std::abs(r.last.translation.x() - .25) < 1e-8,
		"first switch confirmed 2.9 s late by one controller, second confirmed 0.5 s early by the other");

	// The same switch from a controller whose sample of the frame comes after
	// the headset's: its step is still being fitted when the switch is
	// accepted on the other controller's lead. Fitted, it is that switch's
	// evidence, already used, and must not confirm the headset's next step of
	// the same size 3 s later, which nothing else confirms.
	r = Replay([](int f, uint32_t id)
	{
		if (id == 0) return (f >= 150 ? .4 : 0.) + (f >= 450 ? .4 : 0.);
		if (id == 1) return f >= 100 ? .4 : 0.;
		return f >= 150 ? .4 : 0.;
	}, {0, 1, 2}, 900, true);
	check("recovery: a step still being fitted at an accept does not confirm the next one",
		r.count == 1 && std::abs(r.total - .4) < 1e-8,
		"switch led by one controller and matched in its frame by the other; the next switch has no evidence of its own");

	// That controller follows the switch only after it was accepted. It owed
	// the switch a follow-up, so its step is that follow-up and confirms
	// nothing more; with no other step behind it, the headset's next switch of
	// the same size waits for its own.
	r = Replay([](int f, uint32_t id)
	{
		if (id == 0) return (f >= 150 ? .4 : 0.) + (f >= 450 ? .4 : 0.);
		if (id == 1) return f >= 100 ? .4 : 0.;
		return f >= 175 ? .4 : 0.;
	}, {0, 1, 2}, 900, true);
	check("recovery: a follow-up after the accept does not confirm the next switch",
		r.count == 1 && std::abs(r.total - .4) < 1e-8,
		"switch accepted on one controller's lead, the other following 0.05 s after the accept; the next switch has no evidence of its own");

	// Having followed, the controller steps again 0.5 s ahead of the
	// headset's next switch of the same size: a new step, which confirms it.
	r = Replay([](int f, uint32_t id)
	{
		if (id == 0) return (f >= 150 ? .4 : 0.) + (f >= 450 ? .4 : 0.);
		if (id == 1) return f >= 100 ? .4 : 0.;
		return (f >= 175 ? .4 : 0.) + (f >= 400 ? .4 : 0.);
	}, {0, 1, 2}, 900, true);
	check("recovery: a device that has followed a switch confirms the next one",
		r.count == 2 && std::abs(r.total - .8) < 1e-8,
		"the controller's follow-up used up, its next step of the same size leads the headset's next switch by 0.5 s");

	// A controller lying still is locked by the engine's static prior and
	// cannot step until the hand moves. The follow-up clock pauses while every
	// other device is locked, so the same 31.5 s step confirms, and a locked
	// controller that never moves keeps the candidate waiting.
	r = Replay([](int f, uint32_t id) { return f >= (id == 0 ? 150 : 3300) ? .4 : 0.; }, {0, 1}, 3600);
	check("recovery: a locked controller confirms the headset step when it moves",
		r.count == 1 && std::abs(r.last.translation.x() - .4) < 1e-8 &&
		std::abs(r.last.confirmationLagSeconds - 31.5) < 1e-6, "position bit-identical for 33 s, then the step");
	check("recovery: a locked controller's later step must still match",
		Replay([](int f, uint32_t id) { return f >= (id == 0 ? 150 : 3300) ? (id == 0 ? .4 : .25) : 0.; }, {0, 1}, 3600).count == 0,
		"15 cm disagreement after the lock");

	// The controller frontend's anchor follower has no grace, so inside the
	// headset smoother's 5 s grace the controllers snap first. A matching
	// controller step up to 5 s ahead confirms the headset's, with a negative
	// lag; further ahead it does not.
	r = Replay([](int f, uint32_t id) { return f >= (id == 0 ? 450 : 150) ? .4 : 0.; }, {0, 1}, 900, true);
	check("recovery: controller step 3 s ahead confirms the headset step",
		r.count == 1 && std::abs(r.last.translation.x() - .4) < 1e-8 &&
		std::abs(r.last.time.seconds - 5.5) < 1e-6 && std::abs(r.last.confirmationLagSeconds + 3.0) < 1e-6,
		"delta keeps the HMD jump time; lag reported as -3.0 s");
	check("recovery: controller step 6 s ahead does not confirm",
		Replay([](int f, uint32_t id) { return f >= (id == 0 ? 750 : 150) ? .4 : 0.; }, {0, 1}, 1200, true).count == 0,
		"beyond the 5 s grace");
	check("recovery: leading controller step must match the headset step",
		Replay([](int f, uint32_t id) { return f >= (id == 0 ? 450 : 150) ? (id == 0 ? .4 : .25) : 0.; }, {0, 1}, 900, true).count == 0,
		"15 cm disagreement 3 s ahead");
	r = Replay([](int f, uint32_t id) { return f >= (id == 0 ? 150 : 1350) ? .15 : 0.; }, {0, 1}, 3500);
	check("recovery: moderate headset step waits for the follow-up too",
		r.count == 1 && std::abs(r.last.translation.x() - .15) < 1e-8, "tight agreement, 12 s apart");
	check("recovery: large solo step still applies at once",
		Replay([](int f, uint32_t) { return f >= 150 ? .4 : 0.; }, {0}, 3500).count == 1, "no controller to wait for");
	// Two headset steps 3 s apart, each followed by the controller 12 s later:
	// accepting the first must not discard the second, still waiting.
	{
		r = Replay([](int f, uint32_t id)
		{
			return (f >= (id == 0 ? 150 : 1350) ? .4 : 0.) + (f >= (id == 0 ? 450 : 1650) ? .4 : 0.);
		}, {0, 1}, 3500, true);
		char detail[96];
		snprintf(detail, sizeof detail, "%d deltas, %.3f m of 0.800 m compensated", r.count, r.total);
		check("recovery: a second held headset step survives the first's confirmation",
			r.count == 2 && std::abs(r.total - .8) < 1e-6, detail);
	}

	// Headset-only: below the solo floor a persistent HMD step is applied on
	// the fit alone once the stream has been steady for a minute and the
	// pre-window shows no held position (the engine's 3DoF fallback holds the
	// last tracked position bit-for-bit under a moving IMU heading).
	{
		auto none = [](int) { return 0.; };
		auto lateStep = [](int f) { return f >= 9000 ? .08 : 0.; };
		auto twoSteps = [](int f) { return (f >= 500 ? .08 : 0.) + (f >= 1500 ? .08 : 0.); };
		JumpDetector::UniverseDelta delta;
		std::vector<std::string> log;

		int count = ReplaySolo(9200, lateStep, none, false, -1, -1, &log, &delta);
		check("headset-only: 8 cm step after 90 s of steady tracking applies alone",
			count == 1 && std::abs(delta.translation.x() - .08) < 1e-6 && delta.devicesAgreeing == 1 &&
			Has(log, "accepted alone"), "clean fit, stream steady, position never repeated");

		count = ReplaySolo(2300, [](int f) { return f >= 2000 ? .08 : 0.; }, none, false, -1, -1, &log);
		check("headset-only: 8 cm step 20 s after the stream started is refused",
			count == 0 && Has(log, "stream steady under 60 s"),
			"a wake or a stream restart re-zeroes inside the first minute");

		// Past the 30 cm solo floor the same early step applies at once, and the
		// log must not say otherwise (2026-10-15: "not accepted alone" over a
		// 0.72 m step it then compensated).
		log.clear();
		count = ReplaySolo(2300, [](int f) { return f >= 2000 ? .4 : 0.; }, none, false, -1, -1, &log);
		check("headset-only: 40 cm step 20 s after the stream started applies, and says nothing else",
			count == 1 && !Has(log, "not accepted alone"), "the solo floor, not the steady minute, decides it");

		count = ReplaySolo(11600, [](int f) { return f >= 11300 ? .08 : 0.; }, none, false, 9000, 9300);
		check("headset-only: 8 cm step 20 s after a stream gap is refused", count == 0, "3 s gap, then 20 s of stream");

		log.clear();
		count = ReplaySolo(9200, lateStep, none, true, -1, -1, &log);
		check("headset-only: step after a held position is refused",
			count == 0 && Has(log, "position was held before the step (3DoF)"),
			"position bit-constant while the heading moved: the 3DoF-to-6DoF snap");

		// The other way round: the fallback starts at the step. Entering 3DoF
		// applies the engine's pending correction and holds the position from
		// there, so the fit after the step reads a point the head has left
		// (the weekly sweep, seed 1442538: a 3.7 cm frame step read as 5.9 cm
		// and applied alone). Neither solo path applies such a step, whatever
		// its size.
		log.clear();
		count = ReplaySolo(9200, lateStep, none, false, -1, -1, &log, nullptr, 0, false, 9000);
		check("headset-only: step into a held position is refused",
			count == 0 && Has(log, "position held from the step on (3DoF)"),
			"8 cm step, then the position bit-constant while the heading moved: the 6DoF-to-3DoF entry");
		log.clear();
		count = ReplaySolo(9200, [](int f) { return f >= 9000 ? .4 : 0.; }, none, false, -1, -1, &log, nullptr, 0, false, 9000);
		check("headset-only: a step past the solo floor into a held position is refused too",
			count == 0 && Has(log, "position held from the step on (3DoF)"),
			"40 cm step into the hold: the size does not make the held fit a frame measurement");

		// A frame change turns about the map's points, so the head moves
		// with the heading: 3 deg about a point 57 cm away moves it 3 cm.
		auto lateTurn = [](int f) { return f >= 9000 ? 3.0 * questcal::Pi / 180.0 : 0.; };
		count = ReplaySolo(9200, [](int f) { return f >= 9000 ? .03 : 0.; }, lateTurn, false, -1, -1, nullptr, &delta);
		check("headset-only: 3 deg yaw step alone applies after steady tracking",
			count == 1 && std::abs(YawDegrees(delta.rotation) - 3.0) < 0.05, "3 deg with the head moved 3 cm, above the 2 deg floor");

		// The heading alone stepping, the head still, while the user turns
		// under the smoother's yaw dead zone: the drift catch-up. Refused,
		// unless continuous alignment has followed the drift, in which case
		// the calibration carries it and the step is compensated.
		log.clear();
		count = ReplaySolo(9200, none, lateTurn, false, -1, -1, &log);
		check("headset-only: a 3 deg turn about the head is refused as a drift catch-up",
			count == 0 && Has(log, "a turn about the head"),
			"heading stepped, head still: the smoother cancelling heading drift");

		count = ReplaySolo(9200, none, lateTurn, false, -1, -1, nullptr, &delta, 0, true);
		check("headset-only: the same turn is compensated while continuous alignment follows drift",
			count == 1 && std::abs(YawDegrees(delta.rotation) - 3.0) < 0.05, "the calibration already carries the drift");

		count = ReplaySolo(9200, [](int f) { return f >= 9000 ? .03 : 0.; }, none, false);
		check("headset-only: 3 cm step stays below the floor", count == 0, "under 5 cm and 2 deg nothing is applied");

		// Refused steps are summed in the log, to compare with the drift a
		// recalibration removes.
		log.clear();
		count = ReplaySolo(1800, twoSteps, none, false, -1, -1, &log);
		std::string total = LastWith(log, "ignored");
		check("headset-only: ignored steps are totalled in the log",
			count == 0 && total.find("2 ignored this session") != std::string::npos &&
			total.find("shift 0.160 m in total") != std::string::npos,
			total.c_str());

		// With a dozen devices on the ring the driver drops an isolated pose
		// every few seconds (186 holes in one 57 minute session). A hole breaks
		// continuity and nothing else: it must not restart the steady clock.
		log.clear();
		count = ReplaySolo(9300, [](int f) { return f >= 9050 ? .08 : 0.; }, none, false, -1, -1, &log, &delta, 1800);
		check("stream holes: 8 cm step still applies alone with a pose lost every 18 s",
			count == 1 && std::abs(delta.translation.x() - .08) < 1e-6 && Has(log, "accepted alone"),
			"five holes in 90 s, the last 0.5 s before the step");

		count = ReplaySolo(9200, lateStep, none, false, -1, -1, nullptr, nullptr, 1800);
		check("stream holes: a step across a hole is never measured", count == 0,
			"the lost pose is the one at the step");

		log.clear();
		count = ReplaySolo(1800, twoSteps, none, false, -1, -1, &log, nullptr, 700);
		total = LastWith(log, "ignored");
		check("stream holes: ignored steps keep totalling across holes",
			count == 0 && total.find("2 ignored this session") != std::string::npos &&
			total.find("shift 0.160 m in total") != std::string::npos,
			total.c_str());

		count = ReplaySolo(11600, [](int f) { return f >= 11300 ? .08 : 0.; }, none, false, 9000, 9300, nullptr, nullptr, 1800);
		check("stream holes: a real stream gap still restarts the steady clock", count == 0,
			"3 s gap, then 20 s of stream with holes");

		check("stream holes: the monitors ride through a few poses only",
			ringpose::MonitorGapTolerable(0, false) && ringpose::MonitorGapTolerable(2, false) &&
			ringpose::MonitorGapTolerable(ringpose::MaxToleratedMonitorGap, false) &&
			!ringpose::MonitorGapTolerable(ringpose::MaxToleratedMonitorGap + 1, false) &&
			!ringpose::MonitorGapTolerable(1, true),
			"a larger hole or a session boundary resets them");

		// The stream itself can stall without a driver queue drop: Virtual
		// Desktop's frame hand-off stalls deliver the headset's next pose late.
		// A step on such a frame straddles the stall and is never applied alone.
		log.clear();
		count = ReplaySolo(9200, lateStep, none, false, 8999, 9000, &log);
		check("late frame: 8 cm step on a frame that came late is not applied alone",
			count == 0 && Has(log, "its frame came late (20.0 ms, usually 10.0 ms)"),
			"one frame missing right before the step, no driver drop reported");
		count = ReplaySolo(9200, lateStep, none, false, 8000, 8001);
		check("late frame: a late frame a second before the step changes nothing", count == 1,
			"only the frame carrying the step is judged");

		// Two rules refuse it. The late-frame rule does when the step is
		// judged as that build judged it. A 43.9 ms interval can also hide
		// 5.5 degrees and 29 mm of the head's own motion, more than the frame
		// pair shows, so the candidate is no longer raised at all.
		log.clear();
		count = ReplayLoggedLateStep(log, true);
		check("late frame: the step of 2026-10-24 22:34:13 replays as logged",
			Has(log, "yaw -3.94 deg, shift 0.034 m, device moved 0.053 m"), LastWith(log, "pose discontinuity").c_str());
		const bool refusedAsLate = count == 0 && Has(log, "its frame came late (43.9 ms");
		log.clear();
		count = ReplayLoggedLateStep(log, false);
		check("late frame: and is no longer applied alone",
			refusedAsLate && count == 0 && !Has(log, "pose discontinuity"),
			"refused as late under that build's limits, and not raised under today's");

		// A step whose heading barely moved is no turn about the head: it is a
		// small displacement and joins the ignored total. A one-frame 2.2 deg
		// spike raises the candidate; the fit then finds 8 mm and 0.08 deg.
		log.clear();
		count = ReplaySolo(1800, [](int f) { return f >= 500 ? .008 : 0.; },
			[](int f) { return f == 500 ? 2.2 * questcal::Pi / 180.0 : f > 500 ? -.08 * questcal::Pi / 180.0 : 0.; },
			false, -1, -1, &log);
		check("headset-only: a step that barely turned is totalled, not called a drift catch-up",
			count == 0 && !Has(log, "a turn about the head") && Has(log, "1 ignored this session"),
			LastWith(log, "pose discontinuity").c_str());
	}
	// A held headset step has both fit windows behind it, so a hole during the
	// wait for the controller says nothing about it; an invalid headset frame
	// still revokes it.
	for (bool hole : { true, false })
	{
		JumpDetector detector(QpcSeconds);
		for (int i = 0; i <= 1400; ++i)
		{
			if (hole && i == 800)
			{
				detector.NoteStreamHole();
				continue;
			}
			auto hmd = Sample(0, 1 + i * .01, i >= 150 ? .4 : 0);
			hmd.poseIsValid = hole || i != 800;
			detector.Push(hmd);
			detector.Push(Sample(1, 1 + i * .01, i >= 1350 ? .4 : 0));
		}
		JumpDetector::UniverseDelta delta;
		const bool accepted = detector.PollDelta(delta);
		if (hole)
			check("stream holes: a held headset step survives a hole", accepted &&
				std::abs(delta.translation.x() - .4) < 1e-8 && delta.devicesAgreeing == 2,
				"hole 6.5 s into the hold, controller follows at 12 s");
		else
			check("recovery: tracking loss during the hold revokes it", !accepted,
				"one invalid HMD frame 6.5 s in, controller follows at 12 s");
	}

	// The HMD candidate has finished fitting, then loses tracking before a
	// delayed controller reaches agreement. Ready evidence must expire too.
	{
		JumpDetector detector(QpcSeconds);
		for (int i = 0; i <= 124; ++i)
		{
			detector.Push(Sample(0, 1 + i * .01, i >= 100 ? .4 : 0));
			detector.Push(Sample(1, 1 + i * .01, i >= 120 ? .4 : 0));
		}
		auto invalid = Sample(0, 2.25, .4);
		invalid.poseIsValid = false;
		detector.Push(invalid);
		for (int i = 125; i < 160; ++i)
			detector.Push(Sample(1, 1 + i * .01, .4));
		JumpDetector::UniverseDelta delta;
		check("recovery: tracking loss revokes ready jump evidence", !detector.PollDelta(delta), "delayed agreement after invalid HMD frame");
	}

	// Headset-only is a fact of the step. A 6 cm headset step on a stream
	// steady for 70 s, with a controller that tracked through it and did not
	// step: the controller's to confirm. Its poses then stop for 1.5 s ten
	// seconds into the hold. With one device left the step was once taken for
	// a headset-only one and applied at that moment; it stays unconfirmed, as
	// it does when the controller tracks throughout. With no controller at
	// all it is applied alone, as before.
	{
		const auto run = [](double lostFrom, double lostUntil, bool controller)
		{
			JumpDetector detector(QpcSeconds);
			int deltas = 0;
			const double dt = 1.0 / 72.0;
			for (int i = 0; i < 72 * 110; ++i)
			{
				const double rel = i * dt, time = 1000.0 + rel;
				auto hmd = Sample(0, time, 0.0);
				hmd.position[0] = 0.05 * std::sin(0.5 * rel) + (rel >= 70.0 ? 0.06 : 0.0);
				hmd.position[2] = 0.03 * std::cos(0.4 * rel);
				hmd.velocity[0] = 0.025 * std::cos(0.5 * rel);
				hmd.velocity[2] = -0.012 * std::sin(0.4 * rel);
				detector.Push(hmd);
				if (controller)
				{
					// Moving, so it is not locked still, and never stepping.
					auto hand = Sample(1, time + 0.003, 0.0);
					hand.position[0] = 0.3 + 0.1 * std::sin(0.7 * rel);
					hand.position[2] = 0.2 + 0.1 * std::cos(0.6 * rel);
					hand.velocity[0] = 0.07 * std::cos(0.7 * rel);
					hand.velocity[2] = -0.06 * std::sin(0.6 * rel);
					if (rel >= lostFrom && rel < lostUntil)
					{
						hand.poseIsValid = false;
						hand.trackingResult = vr::TrackingResult_Running_OutOfRange;
					}
					detector.Push(hand);
				}
				JumpDetector::UniverseDelta delta;
				while (detector.PollDelta(delta))
					++deltas;
			}
			return deltas;
		};
		const int tracked = run(1e9, 1e9, true);
		const int lost = run(80.0, 81.5, true);
		const int alone = run(1e9, 1e9, false);
		char detail[160];
		snprintf(detail, sizeof detail,
			"deltas: %d with the controller tracking, %d with its poses gone for 1.5 s in the hold, %d with no controller",
			tracked, lost, alone);
		check("recovery: a controller going quiet in the hold does not make the step headset-only",
			tracked == 0 && lost == 0 && alone == 1, detail);
	}
	{
		auto aligner = Aligner();
		Warm(aligner, .015);
		bool before = aligner.CorrectionEligible();
		Pair(aligner, 11.01, .165);
		CA::Correction correction;
		check("recovery: first suspected jump revokes queued correction",
			before && !aligner.CorrectionEligible() && !aligner.PollCorrection(correction), "do not wait for the second jump observation");
	}
	{
		auto aligner = Aligner();
		Warm(aligner, .015);
		Pair(aligner, 11.3, .03);
		CA::Correction correction;
		check("recovery: 300 ms tracking gap drops the old estimate",
			aligner.ObservationCount() < 2 && !aligner.CorrectionEligible() && !aligner.PollCorrection(correction), "post-gap samples must refill a fresh window");
	}
	{
		// The overlay skips a pose the pair's device reports as not tracking
		// instead of starting over (CalibrationContinuous.cpp): a few stray
		// frames keep the window and its estimate, and the 300 ms case above
		// still clears it. On 2026-10-08 the headset tracker's 48,762 rejected
		// poses had cleared the window 48,769 times.
		auto aligner = Aligner();
		Warm(aligner, .015);
		const size_t before = aligner.ObservationCount();
		const bool trackingBefore = aligner.GetState() == CA::State::Tracking && aligner.CorrectionEligible();
		// The frames at 11.01 and 11.02 were rejected and skipped.
		Pair(aligner, 11.03, .015);
		Pair(aligner, 11.04, .015);
		char detail[96];
		snprintf(detail, sizeof detail, "observations %zu -> %zu, state %d, eligible %d", before,
			aligner.ObservationCount(), static_cast<int>(aligner.GetState()), aligner.CorrectionEligible());
		check("recovery: two skipped frames keep the window and its estimate",
			trackingBefore && aligner.ObservationCount() >= before && aligner.GetState() == CA::State::Tracking &&
			aligner.CorrectionEligible(), detail);
	}
	{
		auto aligner = Aligner();
		Warm(aligner, .15);
		for (int i = 1101; i <= 1400; ++i)
			Pair(aligner, i * .01, .15);
		bool frozen = aligner.GetState() == CA::State::Frozen;
		aligner.Reset(CA::ResetReason::StreamGap);
		check("recovery: tracking loss does not clear a mount fault",
			frozen && aligner.GetState() == CA::State::Frozen, "fresh sustained recovery evidence remains necessary");
	}

	// Detailed logging: the detector's detail lines carry each candidate's
	// evidence and every drop reason, and only while asked for.
	{
		// A living headset (slow turn, sub-millimetre noise) that steps by
		// `step` m at frame 9000; `glitch` makes that a one-frame spike instead;
		// `holeAt` reports a driver queue drop at that frame.
		auto run = [](bool detailed, double step, bool glitch, int holeAt)
		{
			JumpDetector detector(QpcSeconds);
			detector.SetDetailed(detailed);
			std::vector<std::string> lines;
			for (int frame = 0; frame <= 9200; ++frame)
			{
				if (frame == holeAt)
				{
					detector.NoteStreamHole();
					continue;
				}
				double time = 1.0 + frame * 0.01;
				double shift = glitch ? (frame == 9000 ? step : 0.) : (frame >= 9000 ? step : 0.);
				auto s = Sample(0, time, shift);
				double yaw = 0.1 * time;
				s.rotation = { std::cos(yaw / 2), 0, std::sin(yaw / 2), 0 };
				s.position[2] = 1e-5 * std::sin(time * 700.0);
				detector.Push(s);
				JumpDetector::UniverseDelta delta;
				while (detector.PollDelta(delta)) {}
				std::string line;
				while (detector.PollNote(line)) {}
				while (detector.PollDetail(line))
					lines.push_back(line);
			}
			return lines;
		};

		auto quiet = run(false, .08, false, -1);
		check("detailed log: nothing gathered while off", quiet.empty(), "detail is opt-in");

		auto step = run(true, .08, false, -1);
		check("detailed log: a step's evidence is written",
			Has(step, "candidate on device 0 at") && Has(step, "frame jump 0.080 m") &&
			Has(step, "fitted: before (") && Has(step, "fit rms before") && Has(step, "samples around the step on device 0"),
			step.empty() ? "no lines" : step.back().substr(0, 120).c_str());

		auto spike = run(true, .08, true, -1);
		check("detailed log: a glitch's candidate says why it was dropped",
			Has(spike, "dropped: fit not clean"), spike.empty() ? "no lines" : spike.back().substr(0, 120).c_str());

		// One line per candidate: the glitch's jump back falls inside it and is
		// counted on that line, not written as a line of its own (a line per
		// such jump was 89% of a tester's session log).
		{
			int candidateLines = 0;
			bool oneLine = false;
			for (const auto &line : spike)
				if (line.rfind("candidate on device 0 at", 0) == 0)
				{
					candidateLines++;
					oneLine = line.find("frame jump 0.080 m") != std::string::npos &&
						line.find("more frame jump(s) inside it") != std::string::npos &&
						line.find("dropped: fit not clean") != std::string::npos;
				}
			char lineDetail[160];
			snprintf(lineDetail, sizeof lineDetail, "%d candidate line(s), %zu line(s) in all",
				candidateLines, spike.size());
			check("detailed log: one line per candidate, with the jumps inside it counted",
				candidateLines == 1 && oneLine && !Has(spike, "falls inside"), lineDetail);
		}

		auto hole = run(true, .08, false, 9010);
		check("detailed log: a candidate lost to a driver queue drop says so",
			Has(hole, "dropped: a driver queue drop"), hole.empty() ? "no lines" : hole.back().substr(0, 120).c_str());
	}

	// A driver queue drop names no device. One that took another device's
	// pose leaves the headset's interval ordinary, so its step's fit survives;
	// only a drop that took the headset's own frame costs it (the case above).
	// On 2026-10-08 a twenty-device rig dropped a pose every 0.37 s, and the
	// old rule broke every device's history for each one.
	{
		auto run = [](int holeAt, bool frameLost)
		{
			JumpDetector detector(QpcSeconds);
			detector.SetDetailed(true);
			std::vector<std::string> lines;
			for (int frame = 0; frame <= 9200; ++frame)
			{
				if (frame == holeAt)
				{
					detector.NoteStreamHole();
					if (frameLost)
						continue;
				}
				double time = 1.0 + frame * 0.01;
				auto s = Sample(0, time, frame >= 9000 ? .08 : 0.);
				double yaw = 0.1 * time;
				s.rotation = { std::cos(yaw / 2), 0, std::sin(yaw / 2), 0 };
				s.position[2] = 1e-5 * std::sin(time * 700.0);
				detector.Push(s);
				JumpDetector::UniverseDelta delta;
				while (detector.PollDelta(delta)) {}
				std::string line;
				while (detector.PollNote(line)) {}
				while (detector.PollDetail(line))
					lines.push_back(line);
			}
			return lines;
		};
		auto others = run(9010, false);
		auto own = run(9010, true);
		check("stream holes: a drop that took another device's pose leaves the headset's fit",
			!Has(others, "dropped: a driver queue drop") && Has(others, "fitted: before (") &&
			Has(own, "dropped: a driver queue drop"),
			others.empty() ? "no lines" : others.back().substr(0, 120).c_str());
	}

	// Logging only. A headset step shaped like a drift catch-up names the
	// devices whose own frames jumped with it: controllers that share the
	// headset's correction take its catch-up too, self-tracked ones stay
	// continuous. A 3 deg turn about the head at 91 s, the controllers 30 and
	// 60 cm away either keeping their frame or taking the same turn. A
	// controller that takes the turn `follow` frames later confirms the step
	// too, and the line then says that it stepped later, not with the headset.
	{
		auto run = [](bool shared, std::vector<std::string> &log, int follow = 0)
		{
			JumpDetector detector(QpcSeconds);
			int count = 0;
			for (int frame = 0; frame <= 12400; ++frame)
			{
				const double time = 1.0 + frame * 0.01;
				const Eigen::Quaterniond turn(Eigen::AngleAxisd(frame >= 9000 ? 3.0 * questcal::Pi / 180.0 : 0.0,
					Eigen::Vector3d::UnitY()));
				for (uint32_t id = 0; id < 3; ++id)
				{
					auto s = Sample(id, time, 0.0);
					s.position[2] = 1e-5 * std::sin(time * 700.0 + id);
					const double yaw = id == 0 ? 0.1 * time : 0.0;
					Eigen::Quaterniond rotation(Eigen::AngleAxisd(yaw, Eigen::Vector3d::UnitY()));
					Eigen::Vector3d position(s.position[0], s.position[1], s.position[2]);
					if (id == 0 || shared)
					{
						// About the head, which stands on the vertical through the origin.
						rotation = turn * rotation;
						position = turn * position;
					}
					else if (id == 1 && follow > 0 && frame >= 9000 + follow)
					{
						const Eigen::Quaterniond late(Eigen::AngleAxisd(3.0 * questcal::Pi / 180.0, Eigen::Vector3d::UnitY()));
						rotation = late * rotation;
						position = late * position;
					}
					s.rotation = { rotation.w(), rotation.x(), rotation.y(), rotation.z() };
					for (int k = 0; k < 3; ++k)
						s.position[k] = position[k];
					detector.Push(s);
					JumpDetector::UniverseDelta delta;
					while (detector.PollDelta(delta))
						++count;
					std::string note;
					while (detector.PollNote(note))
						log.push_back(note);
				}
			}
			return count;
		};
		std::vector<std::string> own, shared;
		const int ownCount = run(false, own), sharedCount = run(true, shared);
		check("diagnostics: a refused drift catch-up names the devices that stayed continuous",
			ownCount == 0 && Has(own,
				"pose discontinuity on device 0 expired as a drift catch-up (1 this session); 0 other device(s) jumped with it, 2 stayed continuous"),
			LastWith(own, "drift catch-up").c_str());
		check("diagnostics: a drift catch-up the controllers jumped with names them",
			sharedCount == 1 && Has(shared,
				"pose discontinuity on device 0, shaped like a drift catch-up, confirmed by devices that jumped with it: 2 other device(s) jumped with it, 0 stayed continuous"),
			LastWith(shared, "drift catch-up").c_str());
		std::vector<std::string> followed;
		const int followedCount = run(false, followed, 500);
		check("diagnostics: a drift catch-up a controller confirms later names it and the wait, not a jump with the headset",
			followedCount == 1 && Has(followed,
				"pose discontinuity on device 0, shaped like a drift catch-up, confirmed by device 1 5.0 s later: 0 other device(s) jumped with it, 2 stayed continuous"),
			LastWith(followed, "drift catch-up").c_str());
	}

	// Logging only: once a session, the frame a device's angular velocity is
	// reported in, judged against the orientation's own rate. A headset
	// pitched 0.5 rad turns at 1 rad/s about the vertical and reports that
	// rate in its own frame, then in the world's.
	{
		auto run = [](bool deviceFrame)
		{
			JumpDetector detector(QpcSeconds);
			std::vector<std::string> log;
			const Eigen::Quaterniond pitch(Eigen::AngleAxisd(0.5, Eigen::Vector3d::UnitX()));
			for (int frame = 0; frame <= 400; ++frame)
			{
				const double time = 1.0 + frame * 0.01;
				auto s = Sample(0, time, 0.0);
				s.position[2] = 1e-5 * std::sin(time * 700.0);
				const Eigen::Quaterniond rotation = Eigen::AngleAxisd(time, Eigen::Vector3d::UnitY()) * pitch;
				s.rotation = { rotation.w(), rotation.x(), rotation.y(), rotation.z() };
				const Eigen::Vector3d rate = deviceFrame
					? Eigen::Vector3d(rotation.conjugate() * Eigen::Vector3d::UnitY()) : Eigen::Vector3d::UnitY();
				for (int k = 0; k < 3; ++k)
					s.angularVelocity[k] = rate[k];
				detector.Push(s);
				JumpDetector::UniverseDelta delta;
				while (detector.PollDelta(delta)) {}
				std::string note;
				while (detector.PollNote(note))
					log.push_back(note);
			}
			return log;
		};
		const auto device = run(true), world = run(false);
		int lines = 0;
		for (const auto &l : device)
			lines += l.find("angular velocity on device") != std::string::npos;
		check("diagnostics: the angular velocity's frame is logged once a session",
			lines == 1 && Has(device, "angular velocity on device 0 is reported in the device frame") &&
			Has(world, "angular velocity on device 0 is reported in the world frame"),
			LastWith(device, "angular velocity").c_str());
	}

	// The stream digest: one line per device a minute with what the
	// transport did. A 90 Hz headset for 61 s with every 13th frame
	// re-predicted (velocities repeated, position moved on), 20 frames of
	// held position under a moving heading, one 150 ms gap, two invalid
	// frames and one driver queue drop.
	{
		TrackingStreamDigest digest;
		digest.Flush(0.0);
		double time = 1.0;
		Eigen::Vector3d pos(0.3, 1.6, 0.4);
		protocol::DevicePoseSample previous{};
		int repredicted = 0;
		for (int frame = 0; frame < 61 * 90; ++frame)
		{
			time += frame == 3000 ? 0.15 : 1.0 / 90.0;
			auto s = Sample(0, time, 0.0);
			const double yaw = 0.2 * time;
			s.rotation = { std::cos(yaw / 2), 0, std::sin(yaw / 2), 0 };
			const bool held = frame >= 1000 && frame < 1020;
			if (!held)
				pos.x() += 0.001;
			for (int k = 0; k < 3; ++k)
				s.position[k] = pos[k];
			s.velocity[0] = 0.09 + 1e-4 * std::sin(frame * 1.3);
			s.angularVelocity[1] = 0.2 + 1e-4 * std::cos(frame * 0.7);
			if (frame % 13 == 0 && frame > 0 && !held && frame != 3000)
			{
				for (int k = 0; k < 3; ++k)
				{
					s.velocity[k] = previous.velocity[k];
					s.angularVelocity[k] = previous.angularVelocity[k];
				}
				++repredicted;
			}
			if (frame == 4000 || frame == 4001)
				s.poseIsValid = false;
			digest.Note(s, QpcSeconds);
			if (s.poseIsValid)
				previous = s;
		}
		digest.NoteDrops(1);
		auto lines = digest.Flush(61.0);
		const std::string line = lines.empty() ? std::string() : lines.front();
		char expect[64];
		snprintf(expect, sizeof expect, "re-predicted %d (", repredicted);
		const bool counts = line.find(expect) != std::string::npos &&
			line.find("position repeated 20 (20 under a moving heading)") != std::string::npos &&
			line.find("1 over 100 ms") != std::string::npos && line.find("2 invalid") != std::string::npos &&
			line.find("angular velocity alone repeated 0") != std::string::npos;
		check("detailed log: the stream digest counts what the transport did",
			lines.size() == 2 && counts && lines[1] == "driver queue drops over the last minute: 1 (1 pose(s))",
			line.substr(0, 200).c_str());
		check("detailed log: the digest waits a minute between lines", digest.Flush(90.0).empty(), "next line at 121 s");
	}

	// The continuous loop's loss message names the stream that stopped. At
	// 22:04:24 on 2026-09-26 the headset's (a Steam Link stream reset) had
	// been gone 2.3 s while the tracker's kept coming.
	{
		using ringpose::StoppedStream;
		const double now = 1000.0;
		const bool named =
			ringpose::WhichStreamStopped(now, now - 2.3, now - 0.002) == StoppedStream::Headset &&
			ringpose::WhichStreamStopped(now, now - 0.003, now - 2.1) == StoppedStream::Tracker &&
			ringpose::WhichStreamStopped(now, now - 2.3, now - 2.1) == StoppedStream::Both &&
			ringpose::WhichStreamStopped(now, now - 0.003, now - 0.002) == StoppedStream::Neither &&
			// A stream never accepted this session has stopped.
			ringpose::WhichStreamStopped(now, 0.0, now - 0.002) == StoppedStream::Headset &&
			ringpose::WhichStreamStopped(now, std::nan(""), now - 0.002) == StoppedStream::Headset;
		check("continuous loss: the stream that stopped is the one named", named, "");
	}

	// The lighthouse frame watch. Three base stations publish every 0.5 s
	// (identity local pose, worldFromDriver = their pose); the headset
	// tracker (9) walks and a second tracker (10) stands still, both in
	// station 1's frame, at 250 Hz for nine seconds. A universe move applies
	// one world delta (62 deg of yaw over 78.6 deg of tilt, as on 2026-09-24)
	// to every worldFromDriver and leaves the local poses on their paths.
	{
		using Pose = std::pair<Eigen::Quaterniond, Eigen::Vector3d>;
		const double deg = 3.14159265358979323846 / 180.0;
		const Pose identity(Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero());
		auto compose = [](const Pose &a, const Pose &b)
		{
			return Pose((a.first * b.first).normalized(), a.first * b.second + a.second);
		};
		auto inverse = [](const Pose &a)
		{
			Eigen::Quaterniond r = a.first.conjugate();
			return Pose(r, -(r * a.second));
		};
		auto rot = [&](double yawDeg, double pitchDeg)
		{
			return Eigen::Quaterniond(Eigen::AngleAxisd(yawDeg * deg, Eigen::Vector3d::UnitY()) *
				Eigen::AngleAxisd(pitchDeg * deg, Eigen::Vector3d::UnitX()));
		};
		auto sample = [](uint32_t id, double time, const Pose &wfd, const Pose &local, const Eigen::Vector3d &vel)
		{
			auto s = Sample(id, time, 0.0);
			s.worldFromDriverRotation = { wfd.first.w(), wfd.first.x(), wfd.first.y(), wfd.first.z() };
			s.rotation = { local.first.w(), local.first.x(), local.first.y(), local.first.z() };
			for (int k = 0; k < 3; ++k)
			{
				s.worldFromDriverTranslation[k] = wfd.second[k];
				s.position[k] = local.second[k];
				s.velocity[k] = vel[k];
			}
			return s;
		};
		const Pose stations[3] = {
			Pose(rot(30, -30), Eigen::Vector3d(-2.6, 2.2, -0.3)),
			Pose(rot(150, -35), Eigen::Vector3d(1.4, 2.3, -3.9)),
			Pose(rot(-115, -25), Eigen::Vector3d(0.2, 2.1, 2.5)),
		};
		const Pose delta(rot(62, 78.6), Eigen::Vector3d(0.4, -1.1, 2.0));

		struct Result
		{
			std::vector<LighthouseFrameWatch::Report> reports;
			std::string line;
			std::vector<LighthouseFrameWatch::Move> moves;
		};
		// `moves`: universe moves; `reexpressAt`: tracker 10 changes to station
		// 2's frame without moving; `jumpAt`: tracker 9's local pose jumps 30 cm.
		auto run = [&](const std::vector<double> &moves, double reexpressAt, double jumpAt)
		{
			LighthouseFrameWatch watch;
			Result out;
			const Eigen::Vector3d walk(0.2, 0.0, 0.1);
			double nextStation = 1.0;
			for (int i = 0; i <= 9 * 250; ++i)
			{
				const double time = 1.0 + i / 250.0;
				Pose world = identity;
				for (double at : moves)
					if (time >= at)
						world = compose(delta, world);
				Pose s[3];
				for (int k = 0; k < 3; ++k)
					s[k] = compose(world, stations[k]);

				Pose local9(rot(20, 0), Eigen::Vector3d(0.5, -1.0, 2.5) + walk * (time - 1.0));
				if (jumpAt >= 0.0 && time >= jumpAt)
					local9.second.x() += 0.3;
				watch.Note(sample(9, time, s[0], local9, walk), QpcSeconds, false);

				const Pose local10(Eigen::Quaterniond::Identity(), Eigen::Vector3d(-0.4, -1.8, 2.2));
				if (reexpressAt >= 0.0 && time >= reexpressAt)
					watch.Note(sample(10, time, s[1], compose(inverse(s[1]), compose(s[0], local10)),
						Eigen::Vector3d::Zero()), QpcSeconds, false);
				else
					watch.Note(sample(10, time, s[0], local10, Eigen::Vector3d::Zero()), QpcSeconds, false);

				if (time >= nextStation)
				{
					for (int k = 0; k < 3; ++k)
						watch.Note(sample(1 + k, time, s[k], identity, Eigen::Vector3d::Zero()), QpcSeconds, true);
					nextStation += 0.5;
				}
				for (const auto &r : watch.Flush())
				{
					out.reports.push_back(r);
					out.line = LighthouseFrameWatch::Describe(r, 9);
				}
				for (const auto &m : watch.TakeMoves())
					out.moves.push_back(m);
			}
			return out;
		};

		auto still = run({}, -1.0, -1.0);
		check("lighthouse frame: nothing reported while no frame changes",
			still.reports.empty(), still.line.c_str());

		auto moved = run({ 5.0 }, -1.0, -1.0);
		bool whole = moved.reports.size() == 1;
		if (whole)
		{
			const auto &report = moved.reports[0];
			whole = report.moved == 5 && report.movedBaseStations == 3 && report.reExpressed == 0 &&
				report.unclear == 0 &&
				std::abs(report.yawDeg - 62.0) < 0.01 && std::abs(report.tiltDeg - 78.6) < 0.01 &&
				report.spreadDeg < 1e-6 && report.spreadM < 1e-6 && report.largestShiftM > 1.0 &&
				moved.line.find("5 device(s) (3 base station(s), the headset tracker among them)") != std::string::npos;
		}
		check("lighthouse frame: a universe move is one report, every device, one delta",
			whole, moved.line.c_str());

		auto twice = run({ 3.0, 7.0 }, -1.0, -1.0);
		check("lighthouse frame: moves seconds apart are reported apart",
			twice.reports.size() == 2 && twice.reports[0].moved == 5 && twice.reports[1].moved == 5,
			twice.line.c_str());

		auto reexpressed = run({}, 5.0, -1.0);
		check("lighthouse frame: a pose put in another station's frame is not a move",
			reexpressed.reports.size() == 1 && reexpressed.reports[0].moved == 0 &&
			reexpressed.reports[0].reExpressed == 1 &&
			reexpressed.line.find("re-expressed their pose in another frame without moving") != std::string::npos,
			reexpressed.line.c_str());

		auto jumped = run({}, -1.0, 5.0);
		check("lighthouse frame: a tracker's own jump is not a frame change",
			jumped.reports.empty(), jumped.line.c_str());

		auto both = run({ 5.0 }, -1.0, 5.0);
		check("lighthouse frame: a tracker that jumps with the move is set apart",
			both.reports.size() == 1 && both.reports[0].moved == 4 && both.reports[0].unclear == 1 &&
			both.line.find("headset tracker") == std::string::npos &&
			both.line.find("1 whose own pose jumped as well") != std::string::npos,
			both.line.c_str());

		LighthouseFrameWatch::Report refined;
		refined.moved = refined.movedBaseStations = 1;
		refined.largestShiftM = 0.004;
		refined.yawDeg = 0.02;
		refined.tiltDeg = 0.01;
		check("lighthouse frame: a station refined by millimetres stays in the detailed log",
			!LighthouseFrameWatch::Notable(refined) &&
			!moved.reports.empty() && LighthouseFrameWatch::Notable(moved.reports[0]), "");

		// Each tracker whose frame moved is handed out at once with its own
		// exact delta; base stations are not, and neither is a pose that was
		// only re-expressed. One whose own pose jumped with the move is handed
		// out with the frame's delta once another device shows the frame moved
		// (its own jump stays with the loop).
		{
			auto movesOf = [](const Result &r, uint32_t id)
			{
				std::vector<LighthouseFrameWatch::Move> out;
				for (const auto &m : r.moves)
					if (m.id == id)
						out.push_back(m);
				return out;
			};
			auto exact = [&](const LighthouseFrameWatch::Move &m)
			{
				return m.rotation.angularDistance(delta.first) < 1e-9 &&
					(m.translation - delta.second).norm() < 1e-9 && m.time >= 5.0 && m.time < 5.01;
			};
			const auto tracker = movesOf(moved, 9);
			const auto stillMoves = movesOf(moved, 10);
			const bool universe = moved.moves.size() == 2 && tracker.size() == 1 && stillMoves.size() == 1 &&
				exact(tracker[0]) && exact(stillMoves[0]) && tracker[0].shiftM > 1.0;
			const bool twoApart = twice.moves.size() == 4 && movesOf(twice, 9).size() == 2;
			const bool none = reexpressed.moves.empty() && jumped.moves.empty();
			const auto jumpedWith = movesOf(both, 9);
			const bool apart = jumpedWith.size() == 1 && jumpedWith[0].ownJump && !jumpedWith[0].returned &&
				exact(jumpedWith[0]) && movesOf(both, 10).size() == 1 && !tracker.empty() && !tracker[0].ownJump;
			char buf[160];
			snprintf(buf, sizeof buf, "moves %zu (tracker %zu, still %zu), twice %zu, re-expressed %zu, jumped %zu, both %zu",
				moved.moves.size(), tracker.size(), stillMoves.size(), twice.moves.size(),
				reexpressed.moves.size(), jumped.moves.size(), both.moves.size());
			check("lighthouse frame: a moved tracker's own delta is handed out at once",
				universe && twoApart && none && apart, buf);
		}

		// SteamVR switches the headset tracker (9) off at 3 s and re-solves a
		// station while it is off; the tracker is back at `backAt`, in station
		// 1's frame or in station 2's. Only the stations publish meanwhile, or
		// a second tracker (10) in station 1's frame as well. A station re-solve
		// moves that station alone (1.3 deg, 10 cm, as FD626122's did).
		{
			const Pose resolve(rot(0.5, 1.3), Eigen::Vector3d(0.09, 0.01, -0.05));
			const Pose local9(rot(20, 0), Eigen::Vector3d(0.5, -1.0, 2.5));
			auto away = [&](int movedStation, const std::vector<double> &movesAt, int backIn, bool companion,
				double backAt)
			{
				LighthouseFrameWatch watch;
				Result out;
				double nextStation = 1.0;
				for (int i = 0; i <= 12 * 250; ++i)
				{
					const double time = 1.0 + i / 250.0;
					Pose s[3];
					for (int k = 0; k < 3; ++k)
					{
						s[k] = stations[k];
						for (double at : movesAt)
							if (k == movedStation && time >= at)
								s[k] = compose(resolve, s[k]);
					}
					if (time < 3.0)
					{
						watch.Note(sample(9, time, s[0], local9, Eigen::Vector3d::Zero()), QpcSeconds, false);
					}
					else if (time < backAt)
					{
						// Switched off: disconnected, and no pose.
						auto off = sample(9, time, s[0], local9, Eigen::Vector3d::Zero());
						off.deviceIsConnected = false;
						off.poseIsValid = false;
						off.trackingResult = static_cast<uint32_t>(vr::TrackingResult_Uninitialized);
						watch.Note(off, QpcSeconds, false);
					}
					else
					{
						// Where station 1's frame now puts it, or the same pose
						// expressed in station 2's frame as it stood.
						const Pose local = backIn == 0 ? local9 :
							compose(inverse(s[1]), compose(stations[0], local9));
						watch.Note(sample(9, time, s[backIn], local, Eigen::Vector3d::Zero()), QpcSeconds, false);
					}
					if (companion)
						watch.Note(sample(10, time, s[0], Pose(Eigen::Quaterniond::Identity(),
							Eigen::Vector3d(-0.4, -1.8, 2.2)), Eigen::Vector3d::Zero()), QpcSeconds, false);
					if (time >= nextStation)
					{
						for (int k = 0; k < 3; ++k)
							watch.Note(sample(1 + k, time, s[k], identity, Eigen::Vector3d::Zero()), QpcSeconds, true);
						nextStation += 0.5;
					}
					watch.Flush();
					for (const auto &m : watch.TakeMoves())
						if (m.id == 9)
							out.moves.push_back(m);
				}
				return out;
			};
			// One move per re-solve, each `f`, handed at the return `at` and
			// stamped with when its station moved (`movedAt`).
			auto exactly = [&](const Result &got, const Pose &f, double at, const std::vector<double> &movedAt)
			{
				if (got.moves.size() != movedAt.size())
					return false;
				for (size_t k = 0; k < got.moves.size(); ++k)
				{
					const auto &m = got.moves[k];
					if (!m.returned || m.ownJump || m.rotation.angularDistance(f.first) >= 1e-9 ||
						(m.translation - f.second).norm() >= 1e-9 || std::abs(m.time - at) >= 0.01 ||
						m.frameTime < movedAt[k] - 1e-9 || m.frameTime > movedAt[k] + 0.02 || m.shiftM <= 0.05)
						return false;
				}
				return true;
			};

			const Result once = away(0, { 6.0 }, 0, false, 9.0);
			const Result awayTwice = away(0, { 5.0, 7.0 }, 0, true, 9.0);
			const Result late = away(0, { 8.99 }, 0, false, 9.0);
			const Result elsewhere = away(0, { 6.0 }, 1, true, 9.0);
			const Result otherStation = away(1, { 6.0 }, 0, true, 9.0);
			const Result nothing = away(0, {}, 0, true, 9.0);
			char buf[240];
			snprintf(buf, sizeof buf, "once %zu, twice %zu (moved at %.2f, %.2f), station published after it %zu, "
				"back in another frame %zu, another station moved %zu, nothing moved %zu",
				once.moves.size(), awayTwice.moves.size(),
				awayTwice.moves.size() > 0 ? awayTwice.moves[0].frameTime : -1.0,
				awayTwice.moves.size() > 1 ? awayTwice.moves[1].frameTime : -1.0, late.moves.size(),
				elsewhere.moves.size(), otherStation.moves.size(), nothing.moves.size());
			check("lighthouse frame: a station re-solved while the tracker was off is handed out when it is back in that frame",
				exactly(once, resolve, 9.0, { 6.0 }) && exactly(awayTwice, resolve, 9.0, { 5.0, 7.0 }) &&
				exactly(late, resolve, 9.0, { 8.99 }) && elsewhere.moves.empty() && otherStation.moves.empty() &&
				nothing.moves.empty(), buf);
		}

		// Every tracker in a re-solved station's frame is handed the move,
		// hidden ones included. Trackers 10 and 11 are in station 1's frame,
		// reported not connected while they track (as Standable passes on the
		// body trackers it hides), 12 is in it normally and 13 is in station 2's.
		// Station 1 is re-solved at 4 s and station 2 at 7 s. 12 and 13 publish
		// at 125 Hz on alternate ticks, so 12 reports station 1's move a tick
		// after 10 and 11 do.
		{
			const Pose resolve(rot(0.5, 1.3), Eigen::Vector3d(0.09, 0.01, -0.05));
			LighthouseFrameWatch watch;
			const Pose local(Eigen::Quaterniond::Identity(), Eigen::Vector3d(-0.4, -1.8, 2.2));
			std::vector<LighthouseFrameWatch::Move> moves;
			int hiddenMoves = 0;
			int slotMoves = 0;
			for (int i = 0; i <= 9 * 250; ++i)
			{
				const double time = 1.0 + i / 250.0;
				const Pose s1 = time >= 4.0 ? compose(resolve, stations[0]) : stations[0];
				const Pose s2 = time >= 7.0 ? compose(resolve, stations[1]) : stations[1];
				for (uint32_t id : { 10u, 11u })
				{
					auto hidden = sample(id, time, s1, local, Eigen::Vector3d::Zero());
					hidden.deviceIsConnected = false;
					watch.Note(hidden, QpcSeconds, false);
				}
				// 14 reports the same, but outside the target system: a body
				// estimator's unused slot (Standable's, live 2026-10-08), gone.
				auto slot = sample(14, time, s1, local, Eigen::Vector3d::Zero());
				slot.deviceIsConnected = false;
				watch.Note(slot, QpcSeconds, false, /*hiddenTracking=*/false);
				if (i % 2 == 1)
					watch.Note(sample(12, time, s1, local, Eigen::Vector3d::Zero()), QpcSeconds, false);
				if (i % 2 == 0)
				{
					watch.Note(sample(13, time, s2, local, Eigen::Vector3d::Zero()), QpcSeconds, false);
					watch.Note(sample(2, time, s2, identity, Eigen::Vector3d::Zero()), QpcSeconds, true);
				}
				watch.Note(sample(1, time, s1, identity, Eigen::Vector3d::Zero()), QpcSeconds, true);
				for (const auto &m : watch.TakeMoves())
				{
					moves.push_back(m);
					if (m.id == 10 || m.id == 11)
						++hiddenMoves;
					if (m.id == 14)
						++slotMoves;
				}
				watch.Flush();
			}
			auto movedAt = [&moves](uint32_t id, double from, double to)
			{
				for (const auto &m : moves)
					if (m.id == id && m.time >= from && m.time < to)
						return true;
				return false;
			};
			const bool stationOne = movedAt(10, 4.0, 4.001) && movedAt(11, 4.0, 4.001) && movedAt(12, 4.003, 4.005);
			const bool stationTwo = movedAt(13, 7.0, 7.001);
			// When the trackers started, for the case the log cannot say when
			// SteamVR set up its universe: the first tracking device, hidden
			// ones included and base stations aside, until a reset.
			const double since = watch.TrackingSince();
			watch.Reset();
			const bool clearedByReset = watch.TrackingSince() > 1e299;
			watch.Note(sample(1, 20.0, stations[0], identity, Eigen::Vector3d::Zero()), QpcSeconds, true);
			const bool stationAside = watch.TrackingSince() > 1e299;
			char buf[160];
			snprintf(buf, sizeof buf, "moves %zu (hidden %d, slot %d), station 1's %d, station 2's %d; "
				"tracking since %.3f, reset %d, station aside %d",
				moves.size(), hiddenMoves, slotMoves, stationOne, stationTwo, since, clearedByReset, stationAside);
			check("lighthouse frame: every tracker in a re-solved station's frame is handed the move, hidden ones included",
				moves.size() == 4 && hiddenMoves == 2 && slotMoves == 0 && stationOne && stationTwo &&
				std::abs(since - 1.0) < 1e-6 && clearedByReset && stationAside, buf);
		}
	}
}
