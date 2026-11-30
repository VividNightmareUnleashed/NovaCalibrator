#pragma once

#include <cmath>
#include <cstdint>

// Post-processing of one device's driver poses, as plain arithmetic: the
// driver's pose path and the test harness run the same code. Nothing here
// waits or allocates. A pose it cannot use (a value that is not finite, a
// rotation of no length, a device with no valid pose) passes through as it
// came, and the device's filter starts again.
//
// What the filters stand on, measured on a recorded lighthouse session:
//
//  - A lighthouse device makes a new pose 250 times a second, and sends many
//    of them again, up to twelve times within a few milliseconds, with the
//    same pose time (capture time plus poseTimeOffset) and a small change.
//    That change is the driver's own correction from its base-station
//    measurements. A new pose time can carry a correction too: one recorded
//    hand moved 31 mm in 4 ms while its reported speed was under 1 m/s.
//  - The capture time jitters by milliseconds; the pose time does not. Every
//    interval a filter uses is a pose-time interval.
//  - The velocities a driver reports follow the movement with no measurable
//    delay. They can open a low-pass filter the moment the device moves, where
//    a speed worked out from the positions is late and noisy.
//  - Those velocities also account for the movement. Between two poses 4 ms
//    apart they leave a thousandth of the travel as a rule, and more than
//    half of it in one moving pair of 200. A Quest Pro on the same session
//    (90 poses a second) leaves 6% as a rule and more than half in one pair
//    of 110.
//
// A driver that does none of this (a pose time that never moves, no
// velocities, velocities that do not fit the movement) must still get poses
// that follow the device: see MaxSamePoseSeconds, the worked-out speed and
// TrustedVelocities below.
namespace questcal
{
namespace posefilter
{

// What one device's filter does. Every member is checked by Usable() before
// it reaches Apply.
struct Settings
{
	// Smoothing: a low-pass filter whose cutoff rises with the speed the
	// driver reports (the "One Euro" filter, with the reported speed in the
	// place of its own estimate). At a steady speed v the output trails by
	// v / (2 pi (minCutoffHz + speedGain v)), which is never more than
	// 1 / (2 pi speedGain) meters: 1 mm at a gain of 160.
	bool smooth = false;
	double minCutoffHz = 1.0;            // the cutoff of a device at rest
	double speedGain = 160.0;            // Hz for each m/s
	double turnMinCutoffHz = 1.0;
	double turnGain = 100.0;             // Hz for each rad/s: at most 1 / (2 pi turnGain) rad behind

	// Corrections let out slowly: a correction the driver makes is held back
	// and let out over this time. A jump on a new pose time, which the
	// reported velocities do not account for, is held back too and let out
	// sooner (MotionReleaseSeconds).
	bool releaseCorrections = false;
	// With releaseCorrections: what is held goes out so that it is not seen
	// ("Hide"), where it otherwise goes out fast and stays near the device's
	// own place ("Soften"). See ReleaseFloorSpeed.
	bool hideJumps = false;
	double releaseSeconds = 0.1;

	// The reported velocities times this, as the add-on "OpenVR-SmoothTracking"
	// does: under 1 lowers the runtime's motion prediction. 1 changes nothing.
	double predictionScale = 1.0;
};

namespace limits
{
constexpr double MinCutoffHz = 0.05, MaxCutoffHz = 100.0;
constexpr double MaxGain = 10000.0;
constexpr double MinReleaseSeconds = 0.005, MaxReleaseSeconds = 1.0;
} // namespace limits

inline bool Usable(const Settings &s)
{
	const auto within = [](double value, double low, double high)
	{
		return std::isfinite(value) && value >= low && value <= high;
	};
	return within(s.minCutoffHz, limits::MinCutoffHz, limits::MaxCutoffHz) &&
		within(s.turnMinCutoffHz, limits::MinCutoffHz, limits::MaxCutoffHz) &&
		within(s.speedGain, 0.0, limits::MaxGain) && within(s.turnGain, 0.0, limits::MaxGain) &&
		within(s.releaseSeconds, limits::MinReleaseSeconds, limits::MaxReleaseSeconds) &&
		within(s.predictionScale, 0.0, 1.0);
}

inline bool ChangesNothing(const Settings &s)
{
	return !s.smooth && !s.releaseCorrections && s.predictionScale == 1.0;
}

// The part of a driver pose a filter reads and writes. Rotation is w, x, y, z.
struct Pose
{
	double position[3] = { 0.0, 0.0, 0.0 };
	double rotation[4] = { 1.0, 0.0, 0.0, 0.0 };
	double velocity[3] = { 0.0, 0.0, 0.0 };
	double angularVelocity[3] = { 0.0, 0.0, 0.0 };
	double angularAcceleration[3] = { 0.0, 0.0, 0.0 };
	double timeOffset = 0.0;             // poseTimeOffset, seconds
};

// Two samples whose pose times differ by less than this are one pose sent
// twice. A recorded lighthouse device repeats within a microsecond and makes
// a new pose every 4 ms.
constexpr double SamePoseSeconds = 1.0e-4;
// A silence or a time step longer than this starts the filter again: nothing
// is smoothed or held across it.
constexpr double RestartSeconds = 0.25;
// The longest interval one smoothing step covers.
constexpr double MaxStepSeconds = 0.1;
// A recorded lighthouse device sends one pose time for 0.3 ms as a rule and
// 12 ms at the most. A stream whose pose time stands for longer than this
// while its poses keep coming does not say when they are from: from then on
// its capture time is its pose time.
constexpr double MaxSamePoseSeconds = 0.05;
// A lighthouse device whose data is late sends its last pose again, with the
// same pose time, until the data comes: recorded for 105 to 127 ms, on five
// devices of eight within an hour. That is a clock that stopped, not a stream
// without one. A stream read by its capture time gets its own pose time back
// once that has not stood for longer than MaxSamePoseSeconds through this
// long.
constexpr double PoseTimeProofSeconds = 0.1;
// The most that is held back. More than this passes at once, so a stream that
// is misread as all corrections still follows the device this closely.
constexpr double MaxHeldMeters = 0.02;
// The correction a device makes when its tracking comes back can be larger:
// one recorded foot moved 104 mm at one pose time after half a second out
// of range. A device in normal tracking does it too: one recorded hand made
// dozens of corrections of 2 to 15 cm in 85 minutes, and its jumps while its
// tracking was limited were as large. The filter cannot tell that from the room
// moving, so only its caller, which sees the other devices, asks for this
// limit (`alone`), for a correction and for a jump on a new pose time alike.
// "Soften" holds MaxRecoveryHeldMeters of it, and the part over MaxHeldMeters
// goes out over RecoveryDecaySeconds. "Hide" holds the whole of such a step,
// and of several one after another MaxHiddenHeldMeters: one recorded hand
// made three within 20 ms, 15 cm in all, and with 8 cm held the rest went out
// as two steps of 14 and 19 mm. Its limit stays for as long as that much is
// held, and no longer. A correction over MaxRecoveryStepMeters is never held
// this far by either.
constexpr double MaxRecoveryHeldMeters = 0.08;
constexpr double MaxHiddenHeldMeters = 0.15;
constexpr double MaxRecoveryStepMeters = 0.15;
constexpr double RecoveryDecaySeconds = 0.045;
// A caller that finds the device's peers moved too takes that larger limit
// back (WithdrawRecovery). What it held goes out over this time: at once, it
// was a step of up to 6 cm in one pose ("Soften") or 13 cm ("Hide"), which is
// the step the hold is for.
constexpr double RecoveryWithdrawSeconds = 0.010;
constexpr double HiddenWithdrawSeconds = 0.030;
// "Soften" gives the larger limit once, and again only this long after: a
// device that finds its place again makes one correction after another for a
// third of a second (recorded: 91 mm over 359 ms), and a limit renewed by
// each of them kept the pose that far behind for all of it. "Hide" is meant
// to.
constexpr double RecoveryAgainSeconds = 0.2;
// "Hide": what is held goes out so that it is not seen. Up to ReleaseFloorSpeed it
// goes out as fast as its own release time gives (a correction of a few
// millimeters is out in a tenth of a second, as it always was). More than
// that goes out at a speed that grows with how much is held, over
// ReleaseStillSeconds for a device at rest, and with the device's own speed,
// HideSpeedShare of it: a hand that moves at a meter a second takes 35 cm a
// second more without it showing, and one at rest gives 8 cm back in a little
// over a second. Let out over a tenth of a second, fastest first, the same 8 cm
// was a slide of 80 cm a second with a corner at its start. The speed comes
// in over ReleaseEaseSeconds after a jump was added, so the slide has no
// corner either.
constexpr double ReleaseFloorSpeed = 0.03;       // m/s
constexpr double ReleaseStillSeconds = 1.0;
constexpr double HideSpeedShare = 0.35;
constexpr double ReleaseEaseSeconds = 0.1;
// An addition to what is held over this much is a jump, which starts the ease.
constexpr double HeldJumpMeters = 0.003;
constexpr double MaxHeldRadians = 0.05;
// A jump on a new pose time: the part of a step that the velocities reported
// at its two ends do not account for. It counts over MotionNoiseMeters plus
// what an acceleration of MotionAccelerationAllowance (m/s^2) hides in the
// interval (0.8 mm in 4 ms, 24 mm in 22 ms), and only when it is more than
// three times what the reported speeds cover. More than
// MaxMotionResidualMeters is the device in another place and passes at
// once. Two poses further apart than MaxMotionInterval, or received further
// apart than MaxMotionArrivalGap, are not compared.
constexpr double MaxMotionInterval = 0.027;
constexpr double MaxMotionArrivalGap = 0.035;
constexpr double MotionNoiseMeters = 0.008;
constexpr double MotionAccelerationAllowance = 100.0;
constexpr double MaxMotionResidualMeters = 0.08;
constexpr double MaxMotionHeldMeters = 0.04;
constexpr double MotionReleaseSeconds = 0.025;
// That rule stands on velocities that account for the movement, and a stream
// has to show that its velocities do: a driver can report none, or ones that
// are late or too small, and its every fast movement would count as a jump.
// A pair of poses faster than MovingSpeed is evidence, for the stream when
// the velocities leave at most ExplainedShare of its travel and against it
// otherwise. The evidence is averaged over VelocityTrustSeconds of movement,
// and the rule acts while TrustedVelocities of it is for the stream.
constexpr double MovingSpeed = 0.25;             // m/s
constexpr double ExplainedShare = 0.5;
constexpr double VelocityTrustSeconds = 0.5;
constexpr double TrustedVelocities = 0.9;
// The speed worked out from the positions counts only above these, and is
// averaged over this time: at rest it is noise.
constexpr double WorkedOutSpeedFloor = 0.02;     // m/s
constexpr double WorkedOutTurnFloor = 0.05;      // rad/s
constexpr double WorkedOutSeconds = 0.05;

struct State
{
	bool primed = false;
	// What is known of the stream, which outlives a break in it.
	bool captureIsPoseTime = false;      // the stream's pose time does not move: see MaxSamePoseSeconds
	double velocityTrust = 0.0;          // how far its velocities account for its movement: see TrustedVelocities
	// The driver's own pose time of the previous sample, the capture time at
	// which that pose time first came, and the capture time since which it has
	// not stood for longer than MaxSamePoseSeconds: see PoseTimeProofSeconds.
	double driverPoseTime = 0.0;
	double driverPoseSince = 0.0;
	double clockMovingSince = 0.0;
	double captureTime = 0.0;            // of the previous sample
	double poseTime = 0.0;
	double poseTimeSince = 0.0;          // the capture time at which that pose time first came
	double rawPosition[3] = { 0.0, 0.0, 0.0 };       // the previous sample as it came
	double rawVelocity[3] = { 0.0, 0.0, 0.0 };
	double rawRotation[4] = { 1.0, 0.0, 0.0, 0.0 };
	// A step can be measured from the previous sample: it had normal tracking
	// and a pose time that was not behind the one before it.
	bool motionReference = false;
	// The corrections not let out yet: a displacement, and a turn as a
	// rotation vector in the device's own frame.
	double heldPosition[3] = { 0.0, 0.0, 0.0 };
	double heldTurn[3] = { 0.0, 0.0, 0.0 };
	// How far over MaxHeldMeters the held displacement may be, after a
	// correction the caller called a recovery at the capture time recoveryTime.
	double recoveryAllowance = 0.0;
	double recoveryTime = 0.0;
	bool recoveryWithdrawn = false;      // see RecoveryWithdrawSeconds
	double heldSince = 0.0;              // the capture time at which a jump was last added to what is held
	// The jumps on new pose times not let out yet.
	double heldMotion[3] = { 0.0, 0.0, 0.0 };
	// The smoothed pose.
	double smoothPosition[3] = { 0.0, 0.0, 0.0 };
	double smoothRotation[4] = { 1.0, 0.0, 0.0, 0.0 };
	// The smoothed velocity, which goes out with it: the runtime and the game
	// carry the pose forward by it, so its noise is on the screen as much as
	// the pose's. Measured on eight recorded devices 30 ms ahead: 0.078 mm of
	// shake over 10 Hz with the velocity as reported, 0.047 mm with this one,
	// 0.042 mm with no carrying forward at all. The turn rate goes out as it
	// came: smoothed the same way it gave 8% less shake over 10 Hz and 9% more
	// under it.
	double smoothVelocity[3] = { 0.0, 0.0, 0.0 };
	// The last pose with a new pose time, and the speeds worked out from one
	// such pose to the next.
	double newPoseTime = 0.0;
	double newPosition[3] = { 0.0, 0.0, 0.0 };
	double newRotation[4] = { 1.0, 0.0, 0.0, 0.0 };
	double workedOutVelocity[3] = { 0.0, 0.0, 0.0 };
	double workedOutTurn = 0.0;
};

namespace detail
{

inline double Length3(const double v[3])
{
	return std::sqrt(v[0] * v[0] + v[1] * v[1] + v[2] * v[2]);
}

inline bool Finite(const double *values, int count)
{
	for (int i = 0; i < count; ++i)
		if (!std::isfinite(values[i]))
			return false;
	return true;
}

inline void Multiply(const double a[4], const double b[4], double out[4])
{
	const double w = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
	const double x = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
	const double y = a[0] * b[2] + a[2] * b[0] + a[3] * b[1] - a[1] * b[3];
	const double z = a[0] * b[3] + a[3] * b[0] + a[1] * b[2] - a[2] * b[1];
	out[0] = w;
	out[1] = x;
	out[2] = y;
	out[3] = z;
}

// conjugate(a) * b: the turn from a to b, in a's own frame.
inline void TurnBetween(const double a[4], const double b[4], double out[4])
{
	const double conjugate[4] = { a[0], -a[1], -a[2], -a[3] };
	Multiply(conjugate, b, out);
}

// v turned by the unit quaternion q. `out` may be `v`.
inline void Rotate(const double q[4], const double v[3], double out[3])
{
	const double tx = 2.0 * (q[2] * v[2] - q[3] * v[1]);
	const double ty = 2.0 * (q[3] * v[0] - q[1] * v[2]);
	const double tz = 2.0 * (q[1] * v[1] - q[2] * v[0]);
	const double x = v[0] + q[0] * tx + (q[2] * tz - q[3] * ty);
	const double y = v[1] + q[0] * ty + (q[3] * tx - q[1] * tz);
	const double z = v[2] + q[0] * tz + (q[1] * ty - q[2] * tx);
	out[0] = x;
	out[1] = y;
	out[2] = z;
}

// The rotation vector of a unit quaternion, the short way round.
inline void Log(const double q[4], double out[3])
{
	const double sign = q[0] < 0.0 ? -1.0 : 1.0;
	const double v[3] = { sign * q[1], sign * q[2], sign * q[3] };
	const double sine = Length3(v);
	if (sine < 1.0e-12)
	{
		out[0] = 2.0 * v[0];
		out[1] = 2.0 * v[1];
		out[2] = 2.0 * v[2];
		return;
	}
	const double scale = 2.0 * std::atan2(sine, sign * q[0]) / sine;
	out[0] = v[0] * scale;
	out[1] = v[1] * scale;
	out[2] = v[2] * scale;
}

inline void Exp(const double r[3], double out[4])
{
	const double angle = Length3(r);
	const double scale = angle < 1.0e-12 ? 0.5 : std::sin(0.5 * angle) / angle;
	out[0] = std::cos(0.5 * angle);
	out[1] = r[0] * scale;
	out[2] = r[1] * scale;
	out[3] = r[2] * scale;
}

inline bool Normalize(double q[4])
{
	const double length = std::sqrt(q[0] * q[0] + q[1] * q[1] + q[2] * q[2] + q[3] * q[3]);
	if (!(length > 1.0e-6) || !std::isfinite(length))
		return false;
	for (int i = 0; i < 4; ++i)
		q[i] /= length;
	return true;
}

inline void LimitLength(double v[3], double most)
{
	const double length = Length3(v);
	if (length > most)
		for (int i = 0; i < 3; ++i)
			v[i] *= most / length;
}

// A change that goes against what is held takes it back first: that part
// leaves both. A jump the driver makes and then undoes is held in one account
// and undone in the other, and the two limits would otherwise cut a part of
// one and leave the pose on the far side of where it is.
inline void TakeBack(double held[3], double change[3])
{
	const double length = Length3(held);
	if (!(length > 0.0))
		return;
	const double along = (change[0] * held[0] + change[1] * held[1] + change[2] * held[2]) / length;
	if (!(along < 0.0))
		return;
	const double taken = -along < length ? -along : length;
	for (int i = 0; i < 3; ++i)
	{
		const double part = taken * held[i] / length;
		held[i] -= part;
		change[i] += part;
	}
}

// The step from the previous pose to this one, `seconds` of pose time later:
// what it says of the stream's velocities, and the jump in it, if any.
// `judged` is false for a pair the rule does not hold a jump of (tracking is
// limited at one end, the poses arrived too far apart, the pose time is the
// capture time). Such a pair is no evidence about the velocities and adds
// nothing to what is held, but a jump in it still undoes what is held against
// it: a driver that makes a jump and undoes it on a pose with limited tracking
// would otherwise leave the pose on the far side by the whole hold.
// `alone` is the caller's word that nothing near the device moved with it:
// the pair is then judged whatever its tracking. `larger` holds it to the
// larger limits of a recovery, of which `largest` is the most held. `most` is
// what may be held now when it is more than the rule's own limit: a hold that
// was allowed is not cut by the next small jump. True when a jump was held to
// the larger limits.
inline bool HoldUnexplainedStep(State &state, const Pose &pose, double seconds, bool judged, bool alone = false,
	bool larger = false, double largest = MaxRecoveryHeldMeters, double most = 0.0)
{
	double step[3], unexplained[3];
	for (int i = 0; i < 3; ++i)
	{
		step[i] = pose.position[i] - state.rawPosition[i];
		unexplained[i] = step[i] - 0.5 * (state.rawVelocity[i] + pose.velocity[i]) * seconds;
	}
	const double travel = Length3(step), error = Length3(unexplained);
	// The step is judged by what the stream showed before it.
	const bool trusted = state.velocityTrust >= TrustedVelocities;
	if (judged && travel >= MovingSpeed * seconds)
	{
		const double share = -std::expm1(-seconds / VelocityTrustSeconds);
		state.velocityTrust += share * ((error <= ExplainedShare * travel ? 1.0 : 0.0) - state.velocityTrust);
	}
	if (!(error > MotionNoiseMeters + 0.5 * MotionAccelerationAllowance * seconds * seconds))
		return false;
	// Fast movement leaves more: a velocity that is a little off is off by
	// more meters. At rest the speeds cover nothing and the limit above decides.
	const double meanSpeed = 0.5 * (Length3(state.rawVelocity) + Length3(pose.velocity));
	if (error <= 3.0 * meanSpeed * seconds)
		return false;
	// A jump, of any size: the part that goes against what is held undoes it.
	TakeBack(state.heldPosition, unexplained);
	TakeBack(state.heldMotion, unexplained);
	// What is left of it is held when the stream's velocities are trusted, the
	// pair is judged and the device is not simply in another place. Taking a
	// hold back, above, asks none of that: a held jump is itself evidence
	// against the velocities and can take the stream under TrustedVelocities,
	// and the driver's undoing of it must still take the hold back.
	if (!trusted || !(judged || alone) || error > (larger ? MaxRecoveryStepMeters : MaxMotionResidualMeters))
		return false;
	for (int i = 0; i < 3; ++i)
		state.heldMotion[i] += unexplained[i];
	LimitLength(state.heldMotion, larger ? largest : most > MaxMotionHeldMeters ? most : MaxMotionHeldMeters);
	return larger;
}

// Lets a part of what is held out: what `seconds` of its release time give,
// and no more than `most` meters.
inline void LetOut(double held[3], double sinceCapture, double seconds, double most)
{
	const double length = Length3(held);
	if (!(length > 0.0))
		return;
	double out = length * -std::expm1(-sinceCapture / seconds);
	if (out > most)
		out = most;
	for (int i = 0; i < 3; ++i)
		held[i] *= (length - out) / length;
}

// 1 - exp(-2 pi cutoff dt): how far a low-pass step moves to its input.
inline double Blend(double cutoffHz, double seconds)
{
	return -std::expm1(-6.283185307179586 * cutoffHz * seconds);
}

} // namespace detail

inline void Reset(State &state)
{
	state = State();
}

// Starts the filter again after a break in the stream. What is known of the
// stream outlives the break: a device that goes in and out of tracking must
// not learn it again each time.
inline void Restart(State &state)
{
	const bool captureIsPoseTime = state.captureIsPoseTime;
	const double velocityTrust = state.velocityTrust;
	const double driverPoseTime = state.driverPoseTime, driverPoseSince = state.driverPoseSince;
	const double clockMovingSince = state.clockMovingSince;
	Reset(state);
	state.captureIsPoseTime = captureIsPoseTime;
	state.velocityTrust = velocityTrust;
	state.driverPoseTime = driverPoseTime;
	state.driverPoseSince = driverPoseSince;
	state.clockMovingSince = clockMovingSince;
}

// Keeps what the stream's own clock showed with this sample, and says whether
// a stream read by its capture time has earned its pose time back. Called
// for every sample that can be used, before its pose time is read.
inline bool ClockProven(State &state, double captureSeconds, double driverTime)
{
	// A capture clock that went back proves nothing of what came before it.
	if (captureSeconds < state.driverPoseSince || captureSeconds < state.clockMovingSince)
		state.driverPoseSince = state.clockMovingSince = captureSeconds;
	const bool moved = driverTime - state.driverPoseTime >= SamePoseSeconds;
	if (moved)
	{
		// The pose time before this one stood until now.
		if (captureSeconds - state.driverPoseSince > MaxSamePoseSeconds)
			state.clockMovingSince = captureSeconds;
		state.driverPoseSince = captureSeconds;
	}
	else if (driverTime < state.driverPoseTime - SamePoseSeconds ||
		captureSeconds - state.driverPoseSince > MaxSamePoseSeconds)
	{
		// It went back, or it stands: the proof starts again.
		state.clockMovingSince = captureSeconds;
		if (driverTime < state.driverPoseTime - SamePoseSeconds)
			state.driverPoseSince = captureSeconds;
	}
	const double before = state.driverPoseTime;
	state.driverPoseTime = driverTime;
	if (!state.captureIsPoseTime || !moved || captureSeconds - state.clockMovingSince < PoseTimeProofSeconds)
		return false;
	// The filter's times go over to the driver's clock: the previous sample's
	// pose time is the one its driver gave it.
	state.captureIsPoseTime = false;
	state.poseTime = state.newPoseTime = before;
	return true;
}

// Takes the larger limit of a recovery back: the device's peers moved with it,
// so the correction was not its own. The limit goes down over
// RecoveryWithdrawSeconds, and what is held over it goes out with it.
inline void WithdrawRecovery(State &state)
{
	if (state.recoveryAllowance > 0.0)
		state.recoveryWithdrawn = true;
}

// The space the device's poses are in changed under the filter, as when a
// lighthouse device takes another base station for its own: a place p of the
// old space is rotation * p + translation in the new one, and `rotation` is
// of unit length. What the state holds of the old space goes over to the new
// one, so the smoothed pose and what is held carry on from where they were in
// the room. Left in the old space's numbers they went out in the new space:
// on a recorded session a tracker was shown 0.56 to 1.5 m from its place for
// 1 to 12 ms, four times, each on a pose time sent again, where the smoothing
// covers no time and the pose stays the one before. The held turn is in the
// device's own frame, which no space changes.
inline void ChangeSpace(State &state, const double rotation[4], const double translation[3])
{
	using namespace detail;
	if (!state.primed)
		return;
	double *const places[] = { state.rawPosition, state.smoothPosition, state.newPosition };
	for (double *place : places)
	{
		Rotate(rotation, place, place);
		for (int i = 0; i < 3; ++i)
			place[i] += translation[i];
	}
	double *const directions[] = { state.rawVelocity, state.smoothVelocity, state.workedOutVelocity, state.heldPosition,
		state.heldMotion };
	for (double *direction : directions)
		Rotate(rotation, direction, direction);
	double *const turns[] = { state.rawRotation, state.smoothRotation, state.newRotation };
	for (double *turn : turns)
	{
		double moved[4];
		Multiply(rotation, turn, moved);
		if (Normalize(moved))
			for (int i = 0; i < 4; ++i)
				turn[i] = moved[i];
	}
}

// Scales what the runtime predicts with. The add-on "OpenVR-SmoothTracking"
// scales these three and leaves the linear acceleration alone.
inline void ScalePrediction(Pose &pose, double scale)
{
	for (int i = 0; i < 3; ++i)
	{
		pose.velocity[i] *= scale;
		pose.angularVelocity[i] *= scale;
		pose.angularAcceleration[i] *= scale;
	}
}

// Filters one sample of one device in place. `captureSeconds` is a clock that
// only goes forward (the driver's performance counter, in seconds) read when
// the sample arrived; `usable` is false for a device with no valid pose.
// `settings` must have passed Usable(). `normalTracking` is false for a pose
// the driver made without normal tracking: it is filtered as any other, but
// no jump is measured to it or from it. `alone` says that the step this pose
// makes is the device's own, more than its velocities account for, and that
// nothing near it moved with it: see MaxRecoveryHeldMeters.
inline void Apply(State &state, const Settings &settings, double captureSeconds, bool usable, Pose &pose,
	bool alone = false, bool normalTracking = true)
{
	using namespace detail;
	double rotation[4] = { pose.rotation[0], pose.rotation[1], pose.rotation[2], pose.rotation[3] };
	if (!usable || !std::isfinite(captureSeconds) || !std::isfinite(pose.timeOffset) || !Finite(pose.position, 3) ||
		!Finite(pose.rotation, 4) || !Finite(pose.velocity, 3) || !Finite(pose.angularVelocity, 3) ||
		!Finite(pose.angularAcceleration, 3) || !Normalize(rotation))
	{
		Restart(state);
		return;
	}

	ClockProven(state, captureSeconds, captureSeconds + pose.timeOffset);
	double poseTime = state.captureIsPoseTime ? captureSeconds : captureSeconds + pose.timeOffset;
	const double sinceCapture = captureSeconds - state.captureTime;
	bool restart = !state.primed || !(sinceCapture >= 0.0) || sinceCapture > RestartSeconds ||
		std::fabs(poseTime - state.poseTime) > RestartSeconds;
	bool again = !restart && std::fabs(poseTime - state.poseTime) < SamePoseSeconds;
	if (again && captureSeconds - state.poseTimeSince > MaxSamePoseSeconds)
	{
		// The pose time stands still while poses keep coming: it is no clock.
		state.captureIsPoseTime = true;
		state.clockMovingSince = captureSeconds;
		poseTime = captureSeconds;
		state.poseTime = state.captureTime;
		state.newPoseTime = state.captureTime;
		again = false;
	}
	if (!again)
		state.poseTimeSince = captureSeconds;

	if (restart)
	{
		Restart(state);
		state.primed = true;
		poseTime = state.captureIsPoseTime ? captureSeconds : captureSeconds + pose.timeOffset;
		for (int i = 0; i < 3; ++i)
		{
			state.rawPosition[i] = state.smoothPosition[i] = state.newPosition[i] = pose.position[i];
			state.rawVelocity[i] = state.smoothVelocity[i] = pose.velocity[i];
		}
		state.motionReference = normalTracking;
		for (int i = 0; i < 4; ++i)
			state.rawRotation[i] = state.smoothRotation[i] = state.newRotation[i] = rotation[i];
		state.captureTime = state.poseTimeSince = captureSeconds;
		state.poseTime = state.newPoseTime = poseTime;
		ScalePrediction(pose, settings.predictionScale);
		return;
	}

	// The speeds worked out from one new pose to the next, for a driver that
	// reports none.
	const double step = again ? 0.0 : (poseTime > state.poseTime ? poseTime - state.poseTime : 0.0);
	if (!again)
	{
		const double sinceNew = poseTime - state.newPoseTime;
		if (sinceNew >= SamePoseSeconds)
		{
			const double share = -std::expm1(-sinceNew / WorkedOutSeconds);
			for (int i = 0; i < 3; ++i)
			{
				const double velocity = (pose.position[i] - state.newPosition[i]) / sinceNew;
				state.workedOutVelocity[i] += share * (velocity - state.workedOutVelocity[i]);
			}
			double turn[4], turned[3];
			TurnBetween(state.newRotation, rotation, turn);
			Log(turn, turned);
			state.workedOutTurn += share * (Length3(turned) / sinceNew - state.workedOutTurn);
			state.newPoseTime = poseTime;
			for (int i = 0; i < 3; ++i)
				state.newPosition[i] = pose.position[i];
			for (int i = 0; i < 4; ++i)
				state.newRotation[i] = rotation[i];
		}
	}

	// Corrections: what the driver changed with no new pose time is held back,
	// with the jumps on new pose times, and what is held back goes out with
	// time. It goes out whatever the stream does next: a hold that ended when
	// tracking got worse would give the jump back as a step.
	double releasedPosition[3] = { pose.position[0], pose.position[1], pose.position[2] };
	double releasedRotation[4] = { rotation[0], rotation[1], rotation[2], rotation[3] };
	if (settings.releaseCorrections)
	{
		const double keep = std::exp(-sinceCapture / settings.releaseSeconds);
		for (int i = 0; i < 3; ++i)
			state.heldTurn[i] *= keep;
		// See ReleaseFloorSpeed. The speed is the device's reported one: the
		// one worked out from its positions has the jump itself in it.
		const double age = captureSeconds - state.heldSince;
		const double eased = !(age < ReleaseEaseSeconds) ? 1.0 : !(age > 0.0) ? 0.0
			: (age / ReleaseEaseSeconds) * (age / ReleaseEaseSeconds) * (3.0 - 2.0 * age / ReleaseEaseSeconds);
		const double heldBefore[3] = { state.heldPosition[0] + state.heldMotion[0], state.heldPosition[1] + state.heldMotion[1],
			state.heldPosition[2] + state.heldMotion[2] };
		const double mostOut = (ReleaseFloorSpeed + eased * (Length3(heldBefore) / ReleaseStillSeconds +
			HideSpeedShare * Length3(pose.velocity))) * sinceCapture;
		const bool hide = settings.hideJumps;
		if (hide)
		{
			LetOut(state.heldPosition, sinceCapture, settings.releaseSeconds, mostOut);
			LetOut(state.heldMotion, sinceCapture, MotionReleaseSeconds, mostOut);
		}
		else
		{
			const double keepJump = std::exp(-sinceCapture / MotionReleaseSeconds);
			for (int i = 0; i < 3; ++i)
			{
				state.heldPosition[i] *= keep;
				state.heldMotion[i] *= keepJump;
			}
		}
		const double heldNow[3] = { state.heldPosition[0] + state.heldMotion[0], state.heldPosition[1] + state.heldMotion[1],
			state.heldPosition[2] + state.heldMotion[2] };
		if (hide)
		{
			// The larger limit goes down with what is held, and fast when the
			// caller took it back.
			const double over = Length3(heldNow) - MaxHeldMeters;
			if (state.recoveryAllowance > over)
				state.recoveryAllowance = over > 0.0 ? over : 0.0;
			if (state.recoveryWithdrawn)
				state.recoveryAllowance *= std::exp(-sinceCapture / HiddenWithdrawSeconds);
		}
		else
			state.recoveryAllowance *= std::exp(-sinceCapture /
				(state.recoveryWithdrawn ? RecoveryWithdrawSeconds : RecoveryDecaySeconds));
		const double sincePose = poseTime - state.poseTime;
		// See RecoveryAgainSeconds. A capture clock that went back starts the
		// filter again, and with it this.
		const bool larger = alone && (hide || !(captureSeconds - state.recoveryTime < RecoveryAgainSeconds));
		const double largest = hide ? MaxHiddenHeldMeters : MaxRecoveryHeldMeters;
		if (again)
		{
			double correction[3] = { pose.position[0] - state.rawPosition[0], pose.position[1] - state.rawPosition[1],
				pose.position[2] - state.rawPosition[2] };
			TakeBack(state.heldMotion, correction);
			for (int i = 0; i < 3; ++i)
				state.heldPosition[i] += correction[i];
			double held[4], turn[4], both[4];
			Exp(state.heldTurn, held);
			TurnBetween(state.rawRotation, rotation, turn);
			Multiply(held, turn, both);
			Log(both, state.heldTurn);
			if (larger)
			{
				state.recoveryAllowance = largest - MaxHeldMeters;
				state.recoveryTime = captureSeconds;
				state.recoveryWithdrawn = false;
			}
		}
		else if (sincePose > 0.0 && sincePose <= MaxMotionInterval)
		{
			const bool timed = !state.captureIsPoseTime && sinceCapture <= MaxMotionArrivalGap;
			if (HoldUnexplainedStep(state, pose, sincePose, timed && state.motionReference && normalTracking,
				timed && alone, timed && larger, largest, hide ? MaxHeldMeters + state.recoveryAllowance : 0.0))
			{
				state.recoveryAllowance = largest - MaxHeldMeters;
				state.recoveryTime = captureSeconds;
				state.recoveryWithdrawn = false;
			}
		}
		const double mostHeld = MaxHeldMeters + state.recoveryAllowance;
		LimitLength(state.heldPosition, mostHeld);
		LimitLength(state.heldTurn, MaxHeldRadians);
		const double back[3] = { -state.heldTurn[0], -state.heldTurn[1], -state.heldTurn[2] };
		double unturn[4];
		Exp(back, unturn);
		Multiply(rotation, unturn, releasedRotation);
		// A correction and a jump side by side can be one event: together they
		// hold no more than the larger of their two limits.
		double offset[3] = { state.heldPosition[0] + state.heldMotion[0], state.heldPosition[1] + state.heldMotion[1],
			state.heldPosition[2] + state.heldMotion[2] };
		LimitLength(offset, mostHeld > MaxMotionHeldMeters ? mostHeld : MaxMotionHeldMeters);
		if (Length3(offset) - Length3(heldNow) > HeldJumpMeters)
			state.heldSince = captureSeconds;
		for (int i = 0; i < 3; ++i)
			releasedPosition[i] -= offset[i];
	}
	else
	{
		state.recoveryAllowance = 0.0;
		state.recoveryWithdrawn = false;
		for (int i = 0; i < 3; ++i)
			state.heldPosition[i] = state.heldTurn[i] = state.heldMotion[i] = 0.0;
	}

	if (settings.smooth)
	{
		const double seconds = step < MaxStepSeconds ? step : MaxStepSeconds;
		double speed = Length3(pose.velocity);
		const double workedOut = Length3(state.workedOutVelocity) - WorkedOutSpeedFloor;
		if (workedOut > speed)
			speed = workedOut;
		const double blend = Blend(settings.minCutoffHz + settings.speedGain * speed, seconds);
		// The smoothed position takes each pose's position alone: it is not
		// moved on by the reported velocity from one pose to the next. Tried
		// on the same recording, that trails by nothing (2.5 ms as it is), and
		// a planted device shakes by 0.154 mm where it shook by 0.098 mm,
		// because the velocity's noise is added up.
		for (int i = 0; i < 3; ++i)
			state.smoothPosition[i] += blend * (releasedPosition[i] - state.smoothPosition[i]);
		// The velocity goes out through the same filter. A hand that stops dead
		// reports no speed at once, and the speed worked out from its positions
		// holds the cutoff up for the poses it takes the velocity to fall: the
		// runtime does not carry the pose on with a speed the hand no longer has.
		for (int i = 0; i < 3; ++i)
			state.smoothVelocity[i] += blend * (pose.velocity[i] - state.smoothVelocity[i]);

		double turnRate = Length3(pose.angularVelocity);
		if (state.workedOutTurn - WorkedOutTurnFloor > turnRate)
			turnRate = state.workedOutTurn - WorkedOutTurnFloor;
		const double turnBlend = Blend(settings.turnMinCutoffHz + settings.turnGain * turnRate, seconds);
		double toInput[4], vector[3], part[4], next[4];
		TurnBetween(state.smoothRotation, releasedRotation, toInput);
		Log(toInput, vector);
		for (int i = 0; i < 3; ++i)
			vector[i] *= turnBlend;
		Exp(vector, part);
		Multiply(state.smoothRotation, part, next);
		if (Normalize(next))
			for (int i = 0; i < 4; ++i)
				state.smoothRotation[i] = next[i];
		else
			for (int i = 0; i < 4; ++i)
				state.smoothRotation[i] = releasedRotation[i];
	}
	else
	{
		for (int i = 0; i < 3; ++i)
		{
			state.smoothPosition[i] = releasedPosition[i];
			state.smoothVelocity[i] = pose.velocity[i];
		}
		for (int i = 0; i < 4; ++i)
			state.smoothRotation[i] = releasedRotation[i];
	}

	for (int i = 0; i < 3; ++i)
	{
		state.rawPosition[i] = pose.position[i];
		state.rawVelocity[i] = pose.velocity[i];
	}
	state.motionReference = normalTracking && (again || poseTime > state.poseTime);
	for (int i = 0; i < 4; ++i)
		state.rawRotation[i] = rotation[i];
	state.captureTime = captureSeconds;
	state.poseTime = poseTime;

	if (settings.smooth || settings.releaseCorrections)
	{
		// The rotation goes out with the sign it came in with.
		double out[4] = { state.smoothRotation[0], state.smoothRotation[1], state.smoothRotation[2],
			state.smoothRotation[3] };
		if (out[0] * rotation[0] + out[1] * rotation[1] + out[2] * rotation[2] + out[3] * rotation[3] < 0.0)
			for (int i = 0; i < 4; ++i)
				out[i] = -out[i];
		const bool ok = Finite(state.smoothPosition, 3) && Finite(out, 4) && Finite(state.smoothVelocity, 3);
		if (!ok)
		{
			// Arithmetic on finite input should not get here. If it does, the
			// pose goes out as it came and the filter starts again.
			Reset(state);
			ScalePrediction(pose, settings.predictionScale);
			return;
		}
		for (int i = 0; i < 3; ++i)
			pose.position[i] = state.smoothPosition[i];
		for (int i = 0; i < 4; ++i)
			pose.rotation[i] = out[i];
		if (settings.smooth)
			for (int i = 0; i < 3; ++i)
				pose.velocity[i] = state.smoothVelocity[i];
	}
	ScalePrediction(pose, settings.predictionScale);
}

} // namespace posefilter
} // namespace questcal
