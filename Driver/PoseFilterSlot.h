#pragma once

#include "AtomicSnapshot.h"
#include "PoseFilter.h"
#include "../common/Protocol.h"
#include "../common/TransformLimits.h"

#include <openvr_driver.h>

// One device's pose filter inside the driver: the settings the IPC thread
// writes and the pose threads read, and the step that runs Driver/PoseFilter.h
// on a driver pose.
namespace questcal
{
namespace driverfilter
{

// The protocol's limits are the filter's own.
static_assert(protocol::limits::MinFilterCutoffHz == posefilter::limits::MinCutoffHz &&
	protocol::limits::MaxFilterCutoffHz == posefilter::limits::MaxCutoffHz &&
	protocol::limits::MaxFilterGain == posefilter::limits::MaxGain &&
	protocol::limits::MinFilterReleaseSeconds == posefilter::limits::MinReleaseSeconds &&
	protocol::limits::MaxFilterReleaseSeconds == posefilter::limits::MaxReleaseSeconds,
	"common/TransformLimits.h and Driver/PoseFilter.h disagree on the pose filter's limits");

// The settings are not under the runtime state's sequence counter. Each value
// is one lock-free atom, and every value the IPC thread stores has passed
// validation, so a pose that reads a setting mid-change filters with a mix of
// two good settings for that one pose, which Usable() below accepts or the
// pose leaves untouched.
struct AtomicSettings
{
	std::atomic<uint32_t> smooth{ 0 };
	std::atomic<uint32_t> releaseCorrections{ 0 };
	atomicsnapshot::Double minCutoffHz{ 1.0 };
	atomicsnapshot::Double speedGain{ 160.0 };
	atomicsnapshot::Double turnMinCutoffHz{ 1.0 };
	atomicsnapshot::Double turnGain{ 100.0 };
	atomicsnapshot::Double releaseSeconds{ 0.1 };
	atomicsnapshot::Double predictionScale{ 1.0 };

	// `filtered` is the device's bit in SetRuntimeState::filterMask.
	void Store(const protocol::PoseFilter &filter, bool filtered, double predictionCut) noexcept
	{
		smooth.store(filtered && filter.smooth ? 1u : 0u, std::memory_order_release);
		releaseCorrections.store(filtered ? filter.releaseCorrections : 0u, std::memory_order_release);
		minCutoffHz.store(filter.minCutoffHz, std::memory_order_release);
		speedGain.store(filter.speedGain, std::memory_order_release);
		turnMinCutoffHz.store(filter.turnMinCutoffHz, std::memory_order_release);
		turnGain.store(filter.turnGain, std::memory_order_release);
		releaseSeconds.store(filter.releaseSeconds, std::memory_order_release);
		predictionScale.store(1.0 - predictionCut, std::memory_order_release);
	}

	posefilter::Settings Load() const noexcept
	{
		posefilter::Settings settings;
		settings.smooth = smooth.load(std::memory_order_acquire) != 0;
		const uint32_t release = releaseCorrections.load(std::memory_order_acquire);
		settings.releaseCorrections = release != 0;
		settings.hideJumps = release == protocol::ReleaseHide;
		settings.minCutoffHz = minCutoffHz.load(std::memory_order_acquire);
		settings.speedGain = speedGain.load(std::memory_order_acquire);
		settings.turnMinCutoffHz = turnMinCutoffHz.load(std::memory_order_acquire);
		settings.turnGain = turnGain.load(std::memory_order_acquire);
		settings.releaseSeconds = releaseSeconds.load(std::memory_order_acquire);
		settings.predictionScale = predictionScale.load(std::memory_order_acquire);
		return settings;
	}
};

// The settings a device's poses are filtered with. "Jumps" never acts on the
// headset, whatever the overlay sends: a correction held back there moves the
// player's view away from where the head is. "One Euro" and the prediction cut
// still act on it when its bit is in the mask.
inline posefilter::Settings ForDevice(posefilter::Settings settings, uint32_t openVRID) noexcept
{
	if (openVRID == vr::k_unTrackedDeviceIndex_Hmd)
	{
		settings.releaseCorrections = false;
		settings.hideJumps = false;
	}
	return settings;
}

// The settings make the filter act on a device's poses: the device is one
// this driver post-processes.
inline bool Acts(const posefilter::Settings &settings) noexcept
{
	return !posefilter::ChangesNothing(settings) && posefilter::Usable(settings);
}

// Gives `pose` the motion of `own`, the same pose as the device's own driver
// sent it, and returns whether that changed it. `pose` is what another
// module's code ahead of the pose hook made of it (OpenVR-SmoothTracking
// smooths it and takes its velocities down), so this takes that code's
// post-processing off again. Everything that is not motion stays as that code
// left it: whether the pose is valid and the device connected (Standable hides
// a tracker that way), the tracking result, and the space the device is in.
inline bool TakeOwnMotion(vr::DriverPose_t &pose, const vr::DriverPose_t &own) noexcept
{
	bool changed = pose.poseTimeOffset != own.poseTimeOffset ||
		pose.qRotation.w != own.qRotation.w || pose.qRotation.x != own.qRotation.x ||
		pose.qRotation.y != own.qRotation.y || pose.qRotation.z != own.qRotation.z;
	for (int i = 0; i < 3; ++i)
		changed = changed || pose.vecPosition[i] != own.vecPosition[i] ||
			pose.vecVelocity[i] != own.vecVelocity[i] || pose.vecAcceleration[i] != own.vecAcceleration[i] ||
			pose.vecAngularVelocity[i] != own.vecAngularVelocity[i] ||
			pose.vecAngularAcceleration[i] != own.vecAngularAcceleration[i];
	if (!changed)
		return false;
	pose.poseTimeOffset = own.poseTimeOffset;
	pose.qRotation = own.qRotation;
	for (int i = 0; i < 3; ++i)
	{
		pose.vecPosition[i] = own.vecPosition[i];
		pose.vecVelocity[i] = own.vecVelocity[i];
		pose.vecAcceleration[i] = own.vecAcceleration[i];
		pose.vecAngularVelocity[i] = own.vecAngularVelocity[i];
		pose.vecAngularAcceleration[i] = own.vecAngularAcceleration[i];
	}
	return true;
}

// Called before Apply with the device's pose before this one, `last`, for a
// pose whose driver space is not that pose's. Either the space moved under
// the device (SteamVR placed a base station again: the device is where it was
// in its space, and the filter's state is right as it is), or the device is
// in another space (it took another base station for its own: it is where it
// was in the room, and its place in its space is a new one). The state
// follows the device in whichever of the two it moved less in, by what its
// reported velocities do not account for. `captureSeconds` is the one Apply
// gets for `pose`. True when the state went over to the new space; with a
// space no rotation can be read from, the filter starts again.
inline bool FollowSpace(posefilter::State &state, const vr::DriverPose_t &last, const vr::DriverPose_t &pose,
	double captureSeconds)
{
	using namespace posefilter::detail;
	if (!state.primed || !last.poseIsValid || !pose.poseIsValid)
		return false;
	double from[4] = { last.qWorldFromDriverRotation.w, last.qWorldFromDriverRotation.x, last.qWorldFromDriverRotation.y,
		last.qWorldFromDriverRotation.z };
	double to[4] = { pose.qWorldFromDriverRotation.w, pose.qWorldFromDriverRotation.x, pose.qWorldFromDriverRotation.y,
		pose.qWorldFromDriverRotation.z };
	const double *const fromPlace = last.vecWorldFromDriverTranslation, *const toPlace = pose.vecWorldFromDriverTranslation;
	bool same = true;
	for (int i = 0; i < 4; ++i)
		same = same && from[i] == to[i];
	for (int i = 0; i < 3; ++i)
		same = same && fromPlace[i] == toPlace[i];
	if (same)
		return false;
	if (!Finite(from, 4) || !Finite(to, 4) || !Finite(fromPlace, 3) || !Finite(toPlace, 3) || !Normalize(from) ||
		!Normalize(to))
	{
		posefilter::Restart(state);
		return false;
	}

	// The time the device moved for between the two poses: none on a pose time
	// sent again.
	double seconds = (state.captureIsPoseTime ? captureSeconds : captureSeconds + pose.poseTimeOffset) - state.poseTime;
	seconds = !(seconds > 0.0) ? 0.0 : seconds > posefilter::RestartSeconds ? posefilter::RestartSeconds : seconds;
	double was[3], is[3], wasSpeed[3], isSpeed[3], own[3], room[3];
	Rotate(from, last.vecPosition, was);
	Rotate(to, pose.vecPosition, is);
	Rotate(from, last.vecVelocity, wasSpeed);
	Rotate(to, pose.vecVelocity, isSpeed);
	for (int i = 0; i < 3; ++i)
	{
		own[i] = pose.vecPosition[i] - last.vecPosition[i] - 0.5 * (last.vecVelocity[i] + pose.vecVelocity[i]) * seconds;
		room[i] = is[i] + toPlace[i] - was[i] - fromPlace[i] - 0.5 * (wasSpeed[i] + isSpeed[i]) * seconds;
	}
	if (!(Length3(room) < Length3(own)))
		return false;

	// The new space from the old one.
	const double back[4] = { to[0], -to[1], -to[2], -to[3] };
	const double apart[3] = { fromPlace[0] - toPlace[0], fromPlace[1] - toPlace[1], fromPlace[2] - toPlace[2] };
	double rotation[4], translation[3];
	Multiply(back, from, rotation);
	Rotate(back, apart, translation);
	if (!Normalize(rotation))
	{
		posefilter::Restart(state);
		return false;
	}
	posefilter::ChangeSpace(state, rotation, translation);
	return true;
}

// Filters one driver pose in place with `settings`, one Load() of the device's
// slot. `state` belongs to the device and is the caller's to guard;
// `captureSeconds` is the driver's clock at the pose's arrival. poseTimeOffset
// is read and left as it is.
//
// A pose counts as usable when its driver calls it valid. Whether the device
// is "connected" does not: Standable hides physical trackers by reporting
// them disconnected while their poses stay valid and in use. `recovered` is
// posefilter::Apply's, and only a caller that sees the other devices sets it.
inline void Apply(const posefilter::Settings &settings, posefilter::State &state, double captureSeconds,
	vr::DriverPose_t &pose, bool recovered = false)
{
	if (!Acts(settings))
	{
		if (state.primed || state.captureIsPoseTime || state.velocityTrust != 0.0)
			posefilter::Reset(state);
		return;
	}

	posefilter::Pose filtered;
	filtered.timeOffset = pose.poseTimeOffset;
	filtered.rotation[0] = pose.qRotation.w;
	filtered.rotation[1] = pose.qRotation.x;
	filtered.rotation[2] = pose.qRotation.y;
	filtered.rotation[3] = pose.qRotation.z;
	for (int i = 0; i < 3; ++i)
	{
		filtered.position[i] = pose.vecPosition[i];
		filtered.velocity[i] = pose.vecVelocity[i];
		filtered.angularVelocity[i] = pose.vecAngularVelocity[i];
		filtered.angularAcceleration[i] = pose.vecAngularAcceleration[i];
	}
	posefilter::Apply(state, settings, captureSeconds, pose.poseIsValid, filtered, recovered,
		pose.result == vr::TrackingResult_Running_OK);
	pose.qRotation.w = filtered.rotation[0];
	pose.qRotation.x = filtered.rotation[1];
	pose.qRotation.y = filtered.rotation[2];
	pose.qRotation.z = filtered.rotation[3];
	for (int i = 0; i < 3; ++i)
	{
		pose.vecPosition[i] = filtered.position[i];
		pose.vecVelocity[i] = filtered.velocity[i];
		pose.vecAngularVelocity[i] = filtered.angularVelocity[i];
		pose.vecAngularAcceleration[i] = filtered.angularAcceleration[i];
	}
}

} // namespace driverfilter
} // namespace questcal
