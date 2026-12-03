#include "ServerTrackedDeviceProvider.h"
#include "Logging.h"
#include "InterfaceHookInjector.h"
#include "RuntimePose.h"
#include "ProtocolValidation.h"

#include <algorithm>
#include <cmath>
#include <utility>

// Vertical displacement applied to a hidden device's forwarded pose.
static constexpr double HiddenPoseOffsetY = 1000.0;   // meters
static constexpr uint64_t PoseRingRetryIntervalMs = 1000;
// How often RunFrame looks for a quiet device to re-send (ResendQuietPoses).
static constexpr double ResendPassSeconds = 0.1;
// A device whose own driver sent a pose this recently gets the calibration
// with its next one.
static constexpr double ResendQuietSeconds = 0.5;
// Smaller differences are the slew's rounding, not a calibration change.
static constexpr double ResendMinMoveMeters = 1e-5;
static constexpr double ResendMinTurnRadians = 1e-5;
static constexpr uint64_t ResendLogIntervalMs = 60000;
// What a device's peers are asked about a correction (PeersNear). A peer
// counts when its newest pose is this fresh and this near, and is steady when
// its reported velocities account for its way from its two kept positions,
// the older of them at most PeerWindowSeconds old, to within
// PeerSteadyMeters. A peer that only moves is steady: a rule that asked it to
// stand still found a dancing player's every device disturbed, and on a
// recorded session held 207 one-pose steps over a centimeter where this one
// holds 98.
static constexpr double PeerFreshSeconds = 0.025;
static constexpr double PeerReachMeters = 1.25;
static constexpr double PeerSteadyMeters = 0.015;
static constexpr double PeerStepSeconds = 1.0 / 60.0;
static constexpr double PeerWindowSeconds = 0.060;
// For this long after a recovery, a peer that moves takes the larger hold
// back: another driver thread can deliver the same movement a moment later.
static constexpr double RecoveryWatchSeconds = 0.025;
// The driver's own space did not move between two poses.
static constexpr double SameSpaceMeters = 0.001;
static constexpr double SameSpaceRadians = 0.001;
// The right controller returned after 660 ms and reported positions 1.91 m
// apart at one pose time. Its contradictory positions lasted about 100 ms.
static constexpr double ReturnGapSeconds = 0.100;
static constexpr double ReturnSettleSeconds = 0.100;
// Another far step while a device is held starts that time again, from where
// the output then is: its poses do not agree with each other yet. On three
// recorded returns the far steps went on for 31, 91 and 108 ms after the
// first. This long after the hold began the position goes to where the poses
// are whatever they do, so a stream that never agrees does not keep a device
// in one place.
static constexpr double MaxReturnSettleSeconds = 0.5;
// A silence longer than this opens no watch: the place the device was last
// shown at says nothing of where it is now, and its return is followed as it
// comes. On four recorded sessions 13 returns after 4 to 18 s without a valid
// pose were right from their first pose, 18 cm to 1.04 m from that place, and
// the hold kept each there for 0.2 to 0.4 s more. The returns with
// contradictory positions came after 0.12 to 0.66 s.
static constexpr double MaxReturnGapSeconds = 2.0;
// Large relocations need more time than a few centimeters. Bound the wait
// for a genuinely new hand position even when the previous position was far away.
static constexpr double MinReturnBlendSeconds = 0.150, MaxReturnBlendSeconds = 0.450;
static constexpr double ReturnTravelMetersPerSecond = 3.0;
// How long a device is kept where it was after its driver's space moved under
// it (HeldFrame), and how far it may have moved in that space with the same
// pose to count as having stayed. The overlay's answer took 7 to 66 ms on a
// recorded session.
static constexpr double FrameHoldSeconds = 0.25;
static constexpr double FrameHoldOwnStepMeters = 0.02;
static constexpr double FrameHoldOwnTurnRadians = 0.1;

namespace
{
struct WorldPose
{
	vr::HmdVector3d_t position;
	vr::HmdQuaternion_t rotation;
};

// Where the runtime puts a driver pose.
WorldPose World(const vr::DriverPose_t &pose)
{
	const auto rotated = questcal::driverpose::RotateVector(pose.qWorldFromDriverRotation, pose.vecPosition);
	return { questcal::driverpose::Add(rotated.v, pose.vecWorldFromDriverTranslation),
		questcal::driverpose::Multiply(pose.qWorldFromDriverRotation, pose.qRotation) };
}

double Distance(const double (&a)[3], const double (&b)[3])
{
	double sum = 0.0;
	for (int i = 0; i < 3; ++i)
		sum += (a[i] - b[i]) * (a[i] - b[i]);
	return std::sqrt(sum);
}

double Distance(const vr::HmdVector3d_t &a, const vr::HmdVector3d_t &b)
{
	return Distance(a.v, b.v);
}

// The angle of conj(a) * b, which neither quaternion's length changes: the
// lighthouse driver's rotations are unit only to float precision, and
// 2 acos(a . a) made a station whose |q|^2 fell 1e-8 short "turn" 3e-4 rad on
// every pass, re-sending it ten times a second all session (2026-10-15).
double Turn(const vr::HmdQuaternion_t &a, const vr::HmdQuaternion_t &b)
{
	const double scalar = a.w * b.w + a.x * b.x + a.y * b.y + a.z * b.z;
	const double x = a.w * b.x - b.w * a.x - (a.y * b.z - a.z * b.y);
	const double y = a.w * b.y - b.w * a.y - (a.z * b.x - a.x * b.z);
	const double z = a.w * b.z - b.w * a.z - (a.x * b.y - a.y * b.x);
	return 2.0 * std::atan2(std::sqrt(x * x + y * y + z * z), std::abs(scalar));
}
} // namespace

vr::EVRInitError ServerTrackedDeviceProvider::Init(vr::IVRDriverContext *pDriverContext)
{
	TRACE("ServerTrackedDeviceProvider::Init()");
	// Pose callbacks can begin on other driver threads as soon as the global
	// host detour is enabled. Initialize every callback-visible member first.
	LARGE_INTEGER started;
	QueryPerformanceCounter(&started);
	driverSessionId = static_cast<uint64_t>(started.QuadPart);
	recoveryState = {};
	LARGE_INTEGER freq;
	QueryPerformanceFrequency(&freq);   // never fails on XP or later
	qpcToSeconds = 1.0 / static_cast<double>(freq.QuadPart);

	bool poseRingCreated = poseRing.Create(QUESTCALIBRATOR_SHMEM_NAME);
	poseRingReady.store(poseRingCreated, std::memory_order_release);
	lastPoseRingCreateAttemptMs = GetTickCount64();
	if (!poseRingCreated)
	{
		// Non-fatal: calibration transforms still apply, but the overlay will
		// fall back to runtime-predicted poses instead of raw driver poses.
		LOG("Failed to create pose ring shared memory (error %u)", GetLastError());
	}

	// Install the context detour before OpenVR initializes its cached interfaces.
	// InitServerDriverContext requests IVRServerDriverHost_006 through the
	// detour, so the check below proves a pose hook exists, not that every
	// device driver is routed through it: a driver that resolved its host
	// interface before this detour existed forwards poses untouched. Only the
	// `01novacalibrator` manifest name orders this driver first.
	if (!InjectHooks(this, pDriverContext))
		return FailInit(vr::VRInitError_Driver_Failed);

	vr::EVRInitError contextError = vr::InitServerDriverContext(pDriverContext);
	if (contextError != vr::VRInitError_None)
		return FailInit(contextError);

	if (!IsPoseUpdateHookInstalled())
	{
		LOG("No supported IVRServerDriverHost pose hook was installed");
		return FailInit(vr::VRInitError_Driver_Failed);
	}

	IPCServer::RequestSink sink;
	sink.setDeviceTransform = [this](const protocol::SetDeviceTransform &transform)
	{
		protocol::RejectReason reason = protocol::RejectReason::None;
		TrySetDeviceTransform(transform, &reason);
		return reason;
	};
	sink.setRuntimeState = [this](const protocol::SetRuntimeState &state)
	{
		protocol::RejectReason reason = protocol::RejectReason::None;
		TrySetRuntimeState(state, &reason);
		return reason;
	};
	sink.poseHookMask = [] { return PoseUpdateHookMask(); };
	sink.hookStatus = []
	{
		RefreshPoseHookOrder();
		return PoseHookStatus();
	};
	sink.getRuntimeState = [this](protocol::Response &response) { GetRuntimeState(response); };
	if (!server.Run(std::move(sink)))
	{
		LOG("IPC server could not establish its control listener");
		return FailInit(vr::VRInitError_Driver_Failed);
	}

	return vr::VRInitError_None;
}

void ServerTrackedDeviceProvider::Teardown()
{
	server.Stop();
	// Hooks may be live even when Init failed (InjectHooks refuses while a
	// previous Init's hooks remain). Wait for the detours to leave the driver
	// before the ring goes away, or a pose thread still publishing would write
	// into an unmapped view.
	const bool released = DisableHooks();
	poseRingReady.store(false, std::memory_order_release);
	traceActive.store(false, std::memory_order_release);
	// The IPC thread has stopped; write what it would have.
	FlushFrameLog();
	if (released)
	{
		poseRing.Close();
		traceRing.Close();
	}
	else
	{
		// A pose thread may still reach the ring, so leak the mapping; the next
		// writer's PID + creation-time liveness proof covers an owner that never
		// closes.
		LOG("The pose ring mapping is retained for the pose callback still inside the driver");
	}
}

vr::EVRInitError ServerTrackedDeviceProvider::FailInit(vr::EVRInitError error)
{
	Teardown();
	vr::CleanupDriverContext();
	return error;
}

void ServerTrackedDeviceProvider::Cleanup()
{
	TRACE("ServerTrackedDeviceProvider::Cleanup()");
	Teardown();
	VR_CLEANUP_SERVER_DRIVER_CONTEXT();
}

void ServerTrackedDeviceProvider::RunFrame()
{
	PollTraceRequest();
	ResendQuietPoses();

	if (poseRingReady.load(std::memory_order_acquire))
		return;

	uint64_t now = GetTickCount64();
	if (now - lastPoseRingCreateAttemptMs < PoseRingRetryIntervalMs)
		return;
	// Zero wait budget: this is vrserver's driver frame loop, shared with every
	// other driver.
	if (poseRing.Create(QUESTCALIBRATOR_SHMEM_NAME, 0))
	{
		poseRingReady.store(true, std::memory_order_release);
		LOG("Pose ring shared memory became available after retry");
	}
	// Stamped after the attempt so a slow failure does not eat its own interval.
	lastPoseRingCreateAttemptMs = GetTickCount64();
}

void ServerTrackedDeviceProvider::FlushFrameLog()
{
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
	{
		if (!frameLogReady[id].load(std::memory_order_acquire))
			continue;
		const FrameLogRecord record = frameLog[id];
		frameLogReady[id].store(false, std::memory_order_release);
		if (!LogFile)
			continue;
		LOG("frame applied device %u QPC %lld connected %d: raw p %.6f %.6f %.6f q %.6f %.6f %.6f %.6f; "
			"output before hiding p %.6f %.6f %.6f q %.6f %.6f %.6f %.6f (base generation %u)",
			id, record.qpc, record.connected,
			record.inputPosition.v[0], record.inputPosition.v[1], record.inputPosition.v[2],
			record.inputRotation.w, record.inputRotation.x, record.inputRotation.y, record.inputRotation.z,
			record.outputPosition.v[0], record.outputPosition.v[1], record.outputPosition.v[2],
			record.outputRotation.w, record.outputRotation.x, record.outputRotation.y, record.outputRotation.z,
			record.generation);
	}

	// At most a line a minute, so a long session's corrections leave the log's
	// tail to everything else.
	const uint64_t nowMs = GetTickCount64();
	if (resentPoses.load(std::memory_order_acquire) != 0 &&
		(lastResendLogMs == 0 || nowMs - lastResendLogMs >= ResendLogIntervalMs))
	{
		lastResendLogMs = nowMs;
		const uint32_t resent = resentPoses.exchange(0, std::memory_order_acq_rel);
		const uint64_t devices = resentDevices.exchange(0, std::memory_order_acq_rel);
		const uint32_t largest = largestResendMoveMicrometers.exchange(0, std::memory_order_acq_rel);
		if (LogFile)
			LOG("base station poses re-sent as the calibration moved: %u (device mask %llx, largest move %.3f mm)",
				resent, static_cast<unsigned long long>(devices), largest / 1000.0);
	}
}

double ServerTrackedDeviceProvider::NowSeconds() const
{
#ifdef QUESTCAL_DRIVER_PROVIDER_TEST_SEAM
	if (poseTimeForTest >= 0.0)
		return poseTimeForTest;
#endif
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	return static_cast<double>(now.QuadPart) * qpcToSeconds;
}

vr::ETrackedDeviceClass ServerTrackedDeviceProvider::DeviceClass(uint32_t openVRID)
{
	if (deviceClasses[openVRID] != vr::TrackedDeviceClass_Invalid)
		return deviceClasses[openVRID];
#ifdef QUESTCAL_DRIVER_PROVIDER_TEST_SEAM
	deviceClasses[openVRID] = deviceClassForTest[openVRID];
#else
	if (vr::CVRPropertyHelpers *properties = vr::VRProperties())
	{
		vr::ETrackedPropertyError error = vr::TrackedProp_Success;
		const int32_t value = properties->GetInt32Property(
			properties->TrackedDeviceToPropertyContainer(openVRID), vr::Prop_DeviceClass_Int32, &error);
		if (error == vr::TrackedProp_Success)
			deviceClasses[openVRID] = static_cast<vr::ETrackedDeviceClass>(value);
	}
#endif
	if (deviceClasses[openVRID] == vr::TrackedDeviceClass_GenericTracker ||
		deviceClasses[openVRID] == vr::TrackedDeviceClass_Controller)
		bodyDevices.fetch_or(uint64_t{ 1 } << openVRID, std::memory_order_release);
	return deviceClasses[openVRID];
}

// Called under the pose mutex of `id`, by its pose thread.
ServerTrackedDeviceProvider::Peers ServerTrackedDeviceProvider::PeersNear(uint32_t id, const vr::DriverPose_t &pose,
	bool targetSpace, double now)
{
	const uint64_t system = trackingSystems[id].load(std::memory_order_acquire);
	if (!system)
		return Peers::Unknown;
	const auto where = World(pose).position;
	const uint64_t others = bodyDevices.load(std::memory_order_acquire) & ~(uint64_t{ 1 } << id);
	int steady = 0;
	for (uint32_t i = 0; i < vr::k_unMaxTrackedDeviceCount; ++i)
	{
		if (!(others & (uint64_t{ 1 } << i)) || trackingSystems[i].load(std::memory_order_acquire) != system)
			continue;
		// Never wait on another device's pose thread. A peer whose pose is going
		// through says nothing this time, which is not the same as a peer that
		// moved.
		std::unique_lock<std::mutex> lock(poseMutexes[i], std::try_to_lock);
		if (!lock.owns_lock())
			continue;
		const PeerMotion &peer = peerMotion[i];
		const RuntimePoseRecord &last = runtimePoses[i];
		if (peer.targetSpace != targetSpace || !last.seen || now < last.receivedAt ||
			now - last.receivedAt > PeerFreshSeconds)
			continue;
		const auto at = World(last.raw).position;
		if (!(Distance(at, where) < PeerReachMeters))
			continue;
		if (!last.raw.poseIsValid || last.raw.result != vr::TrackingResult_Running_OK)
			return Peers::Disturbed;
		if (peer.before < 0.0 || now - peer.before > PeerWindowSeconds)
			continue;
		const vr::HmdVector3d_t velocity = questcal::driverpose::RotateVector(last.raw.qWorldFromDriverRotation,
			last.raw.vecVelocity);
		const auto unexplained = [](const vr::HmdVector3d_t &from, const vr::HmdVector3d_t &fromVelocity,
			const vr::HmdVector3d_t &to, const vr::HmdVector3d_t &toVelocity, double seconds)
		{
			double sum = 0.0;
			for (int axis = 0; axis < 3; ++axis)
			{
				const double off = to.v[axis] - from.v[axis] - 0.5 * (fromVelocity.v[axis] + toVelocity.v[axis]) * seconds;
				sum += off * off;
			}
			return std::sqrt(sum);
		};
		if (!(unexplained(peer.position, peer.velocity, at, velocity, last.receivedAt - peer.at) < PeerSteadyMeters) ||
			!(unexplained(peer.previous, peer.previousVelocity, peer.position, peer.velocity, peer.at - peer.before) <
				PeerSteadyMeters))
			return Peers::Disturbed;
		++steady;
	}
	return steady >= 2 ? Peers::Steady : Peers::Unknown;
}

// Whether the step `raw` makes from the device's last pose is the device's
// own: more than its reported velocities account for, with the driver's
// space where it was and at least two peers near it steady. Such a step is a
// correction of its tracking, whatever its tracking result says, and the
// filter may hold more of it (posefilter::Apply's `alone`). On a repeated pose
// time it counts over MaxHeldMeters, which the filter holds without asking;
// on a new pose time over MotionNoiseMeters, the least it takes for a jump.
// SteamVR's lighthouse driver reports a device that lost its base stations
// for a moment as Calibrating_InProgress with a valid pose (5,042 such spells
// on eight recorded devices in 85 minutes, and no out-of-range result), and
// corrections as large come in normal tracking, so the result is not asked.
// For RecoveryWatchSeconds after such a step a peer that moves takes the
// larger hold back. Called under the device's pose mutex, before its record
// takes this pose.
bool ServerTrackedDeviceProvider::SteppedAlone(uint32_t id, const vr::DriverPose_t &raw, bool targetSpace,
	double now)
{
	using namespace questcal::posefilter;
	State &state = poseFilterStates[id];
	const RuntimePoseRecord &last = runtimePoses[id];
	bool counts = false;
	if (raw.poseIsValid && last.seen && last.raw.poseIsValid && state.primed && !state.captureIsPoseTime &&
		now >= last.receivedAt && now - last.receivedAt <= PeerFreshSeconds)
	{
		const double sincePose = now + raw.poseTimeOffset - state.poseTime;
		const bool again = std::abs(sincePose) < SamePoseSeconds;
		if (again || (sincePose > 0.0 && sincePose <= MaxMotionInterval))
		{
			double unexplained[3];
			for (int i = 0; i < 3; ++i)
				unexplained[i] = raw.vecPosition[i] - last.raw.vecPosition[i] -
					(again ? 0.0 : 0.5 * (last.raw.vecVelocity[i] + raw.vecVelocity[i]) * sincePose);
			const double step = detail::Length3(unexplained);
			counts = step > (again ? MaxHeldMeters : MotionNoiseMeters) && step <= MaxRecoveryStepMeters &&
				Distance(raw.vecWorldFromDriverTranslation, last.raw.vecWorldFromDriverTranslation) < SameSpaceMeters &&
				Turn(raw.qWorldFromDriverRotation, last.raw.qWorldFromDriverRotation) < SameSpaceRadians;
		}
	}
	const bool watched = state.recoveryAllowance > 0.0 && now - state.recoveryTime < RecoveryWatchSeconds;
	if (!counts && !watched)
		return false;
	const Peers peers = PeersNear(id, raw, targetSpace, now);
	if (watched && peers == Peers::Disturbed)
		WithdrawRecovery(state);
	return counts && peers == Peers::Steady;
}

// A quiet interval with limited or missing tracking makes the first positions
// suspect, when it was short (MaxReturnGapSeconds). Only a large step in that
// interval or immediately afterwards starts the hold. The ordinary filter
// keeps running underneath it, so there is a current pose to blend into when
// tracking settles.
// Only the position is held. The orientation goes out as the poses report it:
// on 18 recorded holds the orientation a device came back with was the one it
// kept, through the wrong positions too, and up to 79 degrees from the one
// before the silence, which is the stale one.
void ServerTrackedDeviceProvider::HideTrackingReturn(uint32_t id, const vr::DriverPose_t &raw,
	vr::DriverPose_t &pose, double now)
{
	auto &state = trackingReturns[id];
	const auto &last = runtimePoses[id];
	if (!pose.poseIsValid)
	{
		if (!pose.deviceIsConnected)
			state = {};
		return;
	}
	if (!poseFilterStates[id].primed || !std::isfinite(now) || now < state.lastValid)
	{
		state = {};
		return;
	}
	const double elapsed = now - state.lastValid;
	const bool normal = raw.result == vr::TrackingResult_Running_OK;
	const bool gap = state.lastValid >= 0.0 && elapsed >= ReturnGapSeconds && elapsed <= MaxReturnGapSeconds;
	if (gap || (!normal && now <= state.watchUntil))
		state.watchUntil = now + ReturnSettleSeconds;
	if (now <= state.watchUntil || state.blendStart >= 0.0)
	{
		// Coordinates on opposite sides of a base-station change cannot be
		// compared or blended. FollowSpace and HeldFrame handle that change.
		if (!(Distance(raw.vecWorldFromDriverTranslation, state.framePosition.v) < SameSpaceMeters) ||
			!(Turn(raw.qWorldFromDriverRotation, state.frameRotation) < SameSpaceRadians))
		{
			state.watchUntil = state.blendStart = -1.0;
		}
		else if (normal && (!gap || !last.raw.poseIsValid || last.raw.result != vr::TrackingResult_Running_OK))
		{
			// A gap between good poses can include a genuine hand movement.
			// Accept the first one, then check its corrections. Once updates
			// resume, allow the travel the reported speed can account for.
			const double travel = gap ? 0.0 : elapsed * std::max(questcal::posefilter::detail::Length3(raw.vecVelocity),
				questcal::posefilter::detail::Length3(last.raw.vecVelocity));
			// Compare measurements: a small correction on top of motion Hide
			// already holds must not count as another large input step.
			const double step = last.raw.poseIsValid ? Distance(raw.vecPosition, last.raw.vecPosition) :
				Distance(raw.vecPosition, state.shown.v);
			if (step > questcal::posefilter::MaxRecoveryStepMeters + travel)
			{
				// A hold begins on the first far step of a watch. A watch that
				// is open while a position is held came with another silence,
				// and that is a return of its own.
				if (state.blendStart < 0.0 || now <= state.watchUntil)
				{
					state.from = state.shown;
					state.heldSince = now;
					state.blendStart = now + ReturnSettleSeconds;
					state.blendSeconds = 0.0;
				}
				else if (now < state.heldSince + MaxReturnSettleSeconds)
				{
					// See MaxReturnSettleSeconds. A step that comes while the
					// position is on its way is held from where that is.
					if (now > state.blendStart)
					{
						state.from = state.shown;
						state.blendSeconds = 0.0;
					}
					state.blendStart = std::min(now + ReturnSettleSeconds, state.heldSince + MaxReturnSettleSeconds);
				}
				state.watchUntil = -1.0;
			}
		}
	}
	if (state.blendStart >= 0.0)
	{
		const double age = now - state.blendStart;
		// Choose the duration from the recovered position, after the bad
		// samples have passed. Keep it fixed once the blend begins.
		if (age > 0.0 && state.blendSeconds == 0.0)
			state.blendSeconds = std::clamp(Distance(pose.vecPosition, state.from.v) / ReturnTravelMetersPerSecond,
				MinReturnBlendSeconds, MaxReturnBlendSeconds);
		const double t = age > 0.0 ? age / state.blendSeconds : 0.0;
		if (t < 1.0)
		{
			const double share = t * t * (3.0 - 2.0 * t);
			for (int i = 0; i < 3; ++i)
			{
				pose.vecPosition[i] = (1.0 - share) * state.from.v[i] + share * pose.vecPosition[i];
				// Predict only the share of the measured motion being shown.
				pose.vecVelocity[i] *= share;
				pose.vecAcceleration[i] *= share;
			}
		}
		else
			state.blendStart = -1.0;
	}
	std::copy_n(pose.vecPosition, 3, state.shown.v);
	std::copy_n(raw.vecWorldFromDriverTranslation, 3, state.framePosition.v);
	state.frameRotation = raw.qWorldFromDriverRotation;
	state.lastValid = now;
}

// The frame correction this pose gets. When a tracker's or controller's
// driver space moved since its last pose while the device stayed where it was
// in that space, SteamVR placed a base station again. The overlay answers
// that with a new frame correction, and until it came the device was shown
// where the move put it: 6 to 17.6 cm away for 7 to 66 ms (up to 39 poses),
// every device at once, six times in one recorded session. Such a device is
// kept where it was until the overlay's answer, which is a frame correction
// other than the one it had, or for FrameHoldSeconds: the overlay leaves some
// moves alone on purpose (the universe's setup, a knocked station's
// correction), and those show that much later. A device that came back in
// another base station's space moved in its space too, and is not kept.
// Under the device's pose mutex, before its record takes this pose.
protocol::FrameCorrection ServerTrackedDeviceProvider::HeldFrame(uint32_t id, const vr::DriverPose_t &raw,
	const DeviceTransform &tf, double now)
{
	FrameHold &hold = frameHolds[id];
	if (hold.active && (!tf.control.enabled || !(hold.answered == tf.frame) || !(now >= hold.since) || now >= hold.until))
		hold.active = false;
	const RuntimePoseRecord &last = runtimePoses[id];
	if (tf.control.enabled && (bodyDevices.load(std::memory_order_acquire) & (uint64_t{ 1 } << id)) != 0 &&
		raw.poseIsValid && raw.result == vr::TrackingResult_Running_OK && last.seen && last.raw.poseIsValid &&
		last.raw.result == vr::TrackingResult_Running_OK && now >= last.receivedAt &&
		now - last.receivedAt <= PeerFreshSeconds &&
		(!(Distance(raw.vecWorldFromDriverTranslation, last.raw.vecWorldFromDriverTranslation) < SameSpaceMeters) ||
			!(Turn(raw.qWorldFromDriverRotation, last.raw.qWorldFromDriverRotation) < SameSpaceRadians)))
	{
		const double seconds = now - last.receivedAt;
		double own[3];
		for (int i = 0; i < 3; ++i)
			own[i] = raw.vecPosition[i] - last.raw.vecPosition[i] -
				0.5 * (last.raw.vecVelocity[i] + raw.vecVelocity[i]) * seconds;
		if (questcal::posefilter::detail::Length3(own) < FrameHoldOwnStepMeters &&
			Turn(raw.qRotation, last.raw.qRotation) < FrameHoldOwnTurnRadians)
		{
			// The move, undone: the space the device was in, from the one it is in.
			const vr::HmdQuaternion_t &to = raw.qWorldFromDriverRotation;
			const vr::HmdQuaternion_t back = questcal::driverpose::Multiply(last.raw.qWorldFromDriverRotation,
				vr::HmdQuaternion_t{ to.w, -to.x, -to.y, -to.z });
			const vr::HmdVector3d_t moved = questcal::driverpose::RotateVector(back, raw.vecWorldFromDriverTranslation);
			const vr::HmdVector3d_t offset{ { last.raw.vecWorldFromDriverTranslation[0] - moved.v[0],
				last.raw.vecWorldFromDriverTranslation[1] - moved.v[1],
				last.raw.vecWorldFromDriverTranslation[2] - moved.v[2] } };
			if (hold.active)
			{
				// A second move while the first is kept: both are undone, the newer first.
				const vr::HmdVector3d_t carried = questcal::driverpose::RotateVector(hold.rotation, offset.v);
				hold.translation = questcal::driverpose::Add(carried.v, hold.translation.v);
				hold.rotation = questcal::driverpose::Multiply(hold.rotation, back);
			}
			else
			{
				hold.rotation = back;
				hold.translation = offset;
				hold.answered = tf.frame;
			}
			hold.active = true;
			hold.since = now;
			hold.until = now + FrameHoldSeconds;
		}
		else
			hold.active = false;
	}
	if (!hold.active)
		return tf.frame;
	protocol::FrameCorrection frame;
	frame.rotation = questcal::driverpose::Multiply(tf.frame.rotation, hold.rotation);
	const vr::HmdVector3d_t carried = questcal::driverpose::RotateVector(tf.frame.rotation, hold.translation.v);
	frame.translation = questcal::driverpose::Add(carried.v, tf.frame.translation.v);
	return frame;
}

// Keeps the device's two positions for its peers, each with its velocity. Under its pose mutex.
void ServerTrackedDeviceProvider::NotePeerMotion(uint32_t id, const vr::DriverPose_t &raw, bool targetSpace,
	double now)
{
	PeerMotion &peer = peerMotion[id];
	const bool tracking = raw.poseIsValid && raw.result == vr::TrackingResult_Running_OK;
	if (!tracking || peer.targetSpace != targetSpace || now < peer.at || now - peer.at > PeerWindowSeconds)
		peer = {};
	peer.targetSpace = targetSpace;
	if (tracking && now - peer.at >= PeerStepSeconds)
	{
		peer.before = peer.at;
		peer.previous = peer.position;
		peer.previousVelocity = peer.velocity;
		peer.at = now;
		peer.position = World(raw).position;
		peer.velocity = questcal::driverpose::RotateVector(raw.qWorldFromDriverRotation, raw.vecVelocity);
	}
}

// RunFrame's: asks SteamVR once for the name of a tracker's or controller's
// tracking system, and again for as long as SteamVR has none. A name longer
// than any SteamVR has leaves the device with none, and PeersNear then never
// counts it.
void ServerTrackedDeviceProvider::ReadTrackingSystem(uint32_t id)
{
#ifdef QUESTCAL_DRIVER_PROVIDER_TEST_SEAM
	(void)id;
#else
	if ((trackingSystemsRead & (uint64_t{ 1 } << id)) != 0)
		return;
	vr::CVRPropertyHelpers *properties = vr::VRProperties();
	if (!properties)
		return;
	char name[128];
	vr::ETrackedPropertyError error = vr::TrackedProp_Success;
	const uint32_t size = properties->GetStringProperty(properties->TrackedDeviceToPropertyContainer(id),
		vr::Prop_TrackingSystemName_String, name, sizeof name, &error);
	if (error != vr::TrackedProp_Success || size < 2 || size > sizeof name)
		return;
	// FNV-1a over the name, and never the zero that stands for no name.
	uint64_t code = 14695981039346656037ull;
	for (uint32_t i = 0; i + 1 < size && name[i] != '\0'; ++i)
		code = (code ^ static_cast<unsigned char>(name[i])) * 1099511628211ull;
	trackingSystemsRead |= uint64_t{ 1 } << id;
	trackingSystems[id].store(code ? code : 1, std::memory_order_release);
#endif
}

void ServerTrackedDeviceProvider::ResendQuietPoses()
{
	const double passTime = NowSeconds();
	if (passTime >= lastResendPass && passTime - lastResendPass < ResendPassSeconds)
		return;
	lastResendPass = passTime;

	const uint64_t recorded = recordedDevices.load(std::memory_order_acquire);
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
	{
		// Base stations alone: every other device sends poses many times a
		// second, each taking the calibration as it stands.
		if ((recorded & (uint64_t{ 1 } << id)) == 0)
			continue;
		const vr::ETrackedDeviceClass deviceClass = DeviceClass(id);
		if (observeRecoveryPeers.load(std::memory_order_acquire) &&
			(deviceClass == vr::TrackedDeviceClass_GenericTracker || deviceClass == vr::TrackedDeviceClass_Controller))
			ReadTrackingSystem(id);
		if (deviceClass != vr::TrackedDeviceClass_TrackingReference)
			continue;

		vr::DriverPose_t pose{};
		PoseHostCall host;
		uint32_t received = 0;
		{
			// Never wait on a pose thread from SteamVR's frame loop: a device
			// whose own pose is going through gets the calibration with it.
			std::unique_lock<std::mutex> lock(poseMutexes[id], std::try_to_lock);
			if (!lock.owns_lock())
				continue;
			RuntimePoseRecord &record = runtimePoses[id];
			const double now = NowSeconds();
			if (!record.host.host || !record.host.original ||
				!record.raw.poseIsValid || !record.raw.deviceIsConnected ||
				(!resendOwed[id] && now - record.receivedAt < ResendQuietSeconds))
				continue;
			// Its own pose went through here but has not reached the runtime yet,
			// under the calibration it was handled with. A re-send now could get
			// there first and be overwritten by it, and would still count as
			// sent: wait for a pass after it has landed.
			if (IsPoseInFlight(id))
				continue;

			// As HandleDevicePoseUpdated transforms it, from the device's own
			// newest pose; nothing goes to the pose ring.
			pose = record.raw;
			DeviceTransform tf;
			protocol::SetAlignmentField field;
			ReadRuntimeState(id, tf, field);
			questcal::driverpose::ApplyRuntimePose(pose, tf.calibration, tf.frame,
				field, now, baseState[id], fieldState[id]);
			if (tf.control.hidden)
				pose.vecWorldFromDriverTranslation[1] += HiddenPoseOffsetY;

			const WorldPose before = World(record.sent);
			const WorldPose after = World(pose);
			const double moved = Distance(before.position, after.position);
			if (!resendOwed[id] && !(moved > ResendMinMoveMeters) &&
				!(Turn(before.rotation, after.rotation) > ResendMinTurnRadians))
				continue;

			record.sent = pose;
			host = record.host;
			received = record.received;
			const uint32_t micrometers = static_cast<uint32_t>(std::min(moved * 1e6, 4e9));
			uint32_t largest = largestResendMoveMicrometers.load(std::memory_order_relaxed);
			while (largest < micrometers &&
				!largestResendMoveMicrometers.compare_exchange_weak(largest, micrometers,
					std::memory_order_relaxed))
			{
			}
		}

		if (traceActive.load(std::memory_order_acquire))
		{
			LARGE_INTEGER stamp;
			QueryPerformanceCounter(&stamp);
			TracePose(id, questcal::stagetrace::Stage::Resent, received, pose, stamp.QuadPart);
		}
		ResendPose(host, id, pose);
		resentDevices.fetch_or(uint64_t{ 1 } << id, std::memory_order_relaxed);
		resentPoses.fetch_add(1, std::memory_order_release);

		// The device's own pose may have come through meanwhile and reached the
		// runtime before this older one: send again, from the newest, next pass.
		std::unique_lock<std::mutex> lock(poseMutexes[id], std::try_to_lock);
		resendOwed[id] = !lock.owns_lock() || runtimePoses[id].received != received;
	}
}

bool ServerTrackedDeviceProvider::TrySetDeviceTransform(const protocol::SetDeviceTransform &newTransform,
	protocol::RejectReason *reason)
{
	FlushFrameLog();
	protocol::SetDeviceTransform sanitized;
	if (!questcal::driverinput::ValidateAndSanitize(newTransform, sanitized))
	{
		LOG("SetDeviceTransform: rejected invalid transform for device id %u", newTransform.openVRID);
		if (reason)
			*reason = protocol::RejectReason::InvalidValues;
		return false;
	}
	if (reason)
		*reason = protocol::RejectReason::None;

	auto &slot = transforms[sanitized.openVRID];
	// The IPC thread is the single writer. Odd means a coherent generation is
	// in flight; payload stores are atomic so a failed reader attempt is safe.
	runtimeSequence.fetch_add(1, std::memory_order_acq_rel);
	slot.Store(sanitized);
	runtimeSequence.fetch_add(1, std::memory_order_release);
	return true;
}

bool ServerTrackedDeviceProvider::TrySetRuntimeState(const protocol::SetRuntimeState &newState,
	protocol::RejectReason *reason)
{
	// The overlay sends its complete state about once a second, so a frame
	// change reaches the log within about that.
	FlushFrameLog();
	if (newState.expectedSessionId != 0 && newState.expectedSessionId != driverSessionId)
	{
		if (reason)
			*reason = protocol::RejectReason::StaleSession;
		return false;
	}
	protocol::SetRuntimeState sanitized;
	if (!questcal::driverinput::ValidateAndSanitize(newState, sanitized))
	{
		LOG("SetRuntimeState: rejected invalid state (enabled=%llx, hidden=%llx, anchors=%u)",
			static_cast<unsigned long long>(newState.enabledMask),
			static_cast<unsigned long long>(newState.hiddenMask),
			newState.field.anchorCount);
		if (reason)
			*reason = protocol::RejectReason::InvalidValues;
		return false;
	}
	questcal::driverinput::PoseFilterState filters;
	if (!questcal::driverinput::ValidatePoseFilters(newState, filters))
	{
		LOG("SetRuntimeState: rejected invalid pose filters (mask=%llx)",
			static_cast<unsigned long long>(newState.filterMask));
		if (reason)
			*reason = protocol::RejectReason::InvalidValues;
		return false;
	}
	if (reason)
		*reason = protocol::RejectReason::None;

	if (sanitized.enabledMask != 0 && sanitized.frameProfileKey != 0)
		recoveryState = sanitized;
	runtimeSequence.fetch_add(1, std::memory_order_acq_rel);
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
	{
		protocol::SetDeviceTransform transform = sanitized.transform;
		transform.openVRID = id;
		transform.enabled = (sanitized.enabledMask >> id) & 1;
		transform.hidden = (sanitized.hiddenMask >> id) & 1;
		auto &slot = transforms[id];
		slot.Store(transform, sanitized.frames[id]);
	}

	alignmentField.Store(sanitized.field);
	runtimeSequence.fetch_add(1, std::memory_order_release);

	// The pose filters are not part of that transaction: PoseFilterSlot.h says
	// why a pose may read them mid-change.
	for (uint32_t id = 0; id < vr::k_unMaxTrackedDeviceCount; ++id)
		poseFilters[id].Store(filters.filter, ((filters.filterMask >> id) & 1) != 0, filters.predictionCut[id]);
	observeRecoveryPeers.store(filters.filterMask && filters.filter.releaseCorrections, std::memory_order_release);
	return true;
}

void ServerTrackedDeviceProvider::ReadRuntimeState(uint32_t openVRID,
	DeviceTransform &out, protocol::SetAlignmentField &field)
{
    const auto snapshot = questcal::runtimesnapshot::Read(runtimeSequence,
        transforms[openVRID], alignmentField, lastGood[openVRID]);
    out = snapshot.transform;
    field = snapshot.field;
}

static protocol::DevicePoseSample SampleFromDriver(uint32_t openVRID, const vr::DriverPose_t &pose,
	int64_t qpc)
{
	protocol::DevicePoseSample sample;
	sample.sampleTimeQpc = qpc;
	sample.deviceId = openVRID;
	sample.trackingResult = static_cast<uint32_t>(pose.result);
	sample.poseIsValid = pose.poseIsValid;
	sample.deviceIsConnected = pose.deviceIsConnected;
	sample.poseTimeOffset = pose.poseTimeOffset;
	sample.worldFromDriverRotation = pose.qWorldFromDriverRotation;
	sample.rotation = pose.qRotation;
	for (int i = 0; i < 3; ++i)
	{
		sample.worldFromDriverTranslation[i] = pose.vecWorldFromDriverTranslation[i];
		sample.position[i] = pose.vecPosition[i];
		sample.velocity[i] = pose.vecVelocity[i];
		sample.angularVelocity[i] = pose.vecAngularVelocity[i];
	}
	return sample;
}

void ServerTrackedDeviceProvider::PollTraceRequest()
{
	const auto now = GetTickCount64();
	if (now - lastTracePoll < 100)
		return;
	lastTracePoll = now;
	const HANDLE request = OpenEventA(SYNCHRONIZE, FALSE, questcal::stagetrace::Request);
	const bool active = request && WaitForSingleObject(request, 0) == WAIT_OBJECT_0 &&
		traceRing.Create(questcal::stagetrace::Ring, 0);
	if (request)
		CloseHandle(request);
	traceActive.store(active, std::memory_order_release);
}

void ServerTrackedDeviceProvider::TracePose(uint32_t id, questcal::stagetrace::Stage stage, uint64_t sequence,
	const vr::DriverPose_t &pose, int64_t qpc)
{
	using namespace questcal::stagetrace;
	static_assert(vr::k_unMaxTrackedDeviceCount == 64);
	auto sample = SampleFromDriver(Tag(id, stage, sequence), pose, qpc);
	traceRing.Publish(sample);
	const auto &q = pose.qDriverFromHeadRotation;
	const auto &v = pose.vecDriverFromHeadTranslation;
	if (q.w != 1 || q.x != 0 || q.y != 0 || q.z != 0 || v[0] != 0 || v[1] != 0 || v[2] != 0)
	{
		const auto head = static_cast<Stage>(static_cast<uint32_t>(stage) + static_cast<uint32_t>(Stage::InputHead));
		sample.deviceId = Tag(id, head, sequence);
		sample.rotation = q;
		std::copy_n(v, 3, sample.position);
		traceRing.Publish(sample);
	}
}

void ServerTrackedDeviceProvider::PublishSample(uint32_t openVRID, const vr::DriverPose_t &pose, int64_t qpc)
{
	const auto sample = SampleFromDriver(openVRID, pose, qpc);
#ifdef QUESTCAL_DRIVER_PROVIDER_TEST_SEAM
	lastPublishedForTest = sample;
	publishedForTest.fetch_add(1, std::memory_order_relaxed);
#endif
	if (poseRingReady.load(std::memory_order_acquire))
		poseRing.Publish(sample);
}

void ServerTrackedDeviceProvider::PublishRawPose(uint32_t openVRID, const vr::DriverPose_t &pose)
{
	if (openVRID >= vr::k_unMaxTrackedDeviceCount)
		return;
	std::lock_guard<std::mutex> poseLock(poseMutexes[openVRID]);
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);
	PublishSample(openVRID, pose, now.QuadPart);
}

void ServerTrackedDeviceProvider::HandleDevicePoseUpdated(uint32_t openVRID, vr::DriverPose_t &pose,
	const PoseHostCall &host, bool publish, const vr::DriverPose_t *own)
{
	if (openVRID >= vr::k_unMaxTrackedDeviceCount)
		return;
	std::lock_guard<std::mutex> poseLock(poseMutexes[openVRID]);

	// Publish the raw driver-space pose for the solver, stamped at capture.
	//
	// INVARIANT: this publish must stay ABOVE every pose mutation below,
	// including the poseTimeOffset shift. If the ring recorded rewritten poses,
	// the next solve would find ~zero residual offset and the full-replace
	// transform would erase the latency correction on every recalibration.
	LARGE_INTEGER now;
	QueryPerformanceCounter(&now);

	if (publish)
		PublishSample(openVRID, pose, now.QuadPart);
	const bool trace = traceActive.load(std::memory_order_acquire) && host.original;
	if (trace)
		TracePose(openVRID, questcal::stagetrace::Stage::Input, runtimePoses[openVRID].received + 1ull, pose, now.QuadPart);

	// Another module's code changed this pose on its way here, and `own` is
	// the pose before it. A device this driver post-processes gets its own
	// driver's motion back, so that code's post-processing has no effect on it;
	// any other device keeps what that code made of its pose. The settings are
	// loaded once: a pose gets its motion back exactly when a filter then acts.
	const questcal::posefilter::Settings filter = questcal::driverfilter::ForDevice(poseFilters[openVRID].Load(), openVRID);
	if (own && questcal::driverfilter::Acts(filter) && questcal::driverfilter::TakeOwnMotion(pose, *own))
		ownMotionRestored.fetch_add(1, std::memory_order_relaxed);

	const vr::DriverPose_t raw = pose;
	DeviceTransform tf;
	protocol::SetAlignmentField field;
	ReadRuntimeState(openVRID, tf, field);
	const bool logFrame = LogFile && tf.control.enabled && pose.poseIsValid &&
		!(lastLoggedFrame[openVRID] == tf.frame) &&
		!frameLogReady[openVRID].load(std::memory_order_acquire);
	vr::HmdVector3d_t inputPosition{};
	vr::HmdQuaternion_t inputRotation{};
	if (logFrame)
	{
		const auto rotated = questcal::driverpose::RotateVector(pose.qWorldFromDriverRotation, pose.vecPosition);
		inputPosition = questcal::driverpose::Add(rotated.v, pose.vecWorldFromDriverTranslation);
		inputRotation = questcal::driverpose::Multiply(pose.qWorldFromDriverRotation, pose.qRotation);
	}

	double nowSeconds = static_cast<double>(now.QuadPart) * qpcToSeconds;
#ifdef QUESTCAL_DRIVER_PROVIDER_TEST_SEAM
	if (poseTimeForTest >= 0.0)
		nowSeconds = poseTimeForTest;
#endif

	// Post-processing works on the pose as the device's own driver made it,
	// before the calibration moves it. The pose ring already has it raw.
	const bool body = observeRecoveryPeers.load(std::memory_order_acquire) &&
		(bodyDevices.load(std::memory_order_acquire) & (uint64_t{ 1 } << openVRID)) != 0;
	const bool alone = body && filter.releaseCorrections &&
		SteppedAlone(openVRID, raw, tf.control.enabled, nowSeconds);
	// A device that is in another driver space than at its last pose takes its
	// filter with it, before the filter reads this pose.
	if (runtimePoses[openVRID].seen)
		questcal::driverfilter::FollowSpace(poseFilterStates[openVRID], runtimePoses[openVRID].raw, raw, nowSeconds);
	questcal::driverfilter::Apply(filter, poseFilterStates[openVRID], nowSeconds, pose, alone);
	if (filter.hideJumps)
		HideTrackingReturn(openVRID, raw, pose, nowSeconds);
	else if (trackingReturns[openVRID].lastValid >= 0.0)
		trackingReturns[openVRID] = {};
	if (body)
		NotePeerMotion(openVRID, raw, tf.control.enabled, nowSeconds);

	questcal::driverpose::ApplyRuntimePose(pose, tf.calibration, HeldFrame(openVRID, raw, tf, nowSeconds),
		field, nowSeconds, baseState[openVRID], fieldState[openVRID]);

	if (logFrame)
	{
		// Written by the IPC thread on its next request (FlushFrameLog).
		auto &record = frameLog[openVRID];
		const auto rotated = questcal::driverpose::RotateVector(pose.qWorldFromDriverRotation, pose.vecPosition);
		record.qpc = static_cast<long long>(now.QuadPart);
		record.connected = pose.deviceIsConnected;
		record.generation = tf.control.generation;
		record.inputPosition = inputPosition;
		record.inputRotation = inputRotation;
		record.outputPosition = questcal::driverpose::Add(rotated.v, pose.vecWorldFromDriverTranslation);
		record.outputRotation = questcal::driverpose::Multiply(pose.qWorldFromDriverRotation, pose.qRotation);
		frameLogReady[openVRID].store(true, std::memory_order_release);
		lastLoggedFrame[openVRID] = tf.frame;
	}

	// Hide the HMD-mounted continuous-calibration tracker from applications:
	// it keeps a valid pose (an invalid one would make SteamVR flag it lost) but
	// far above the play area, out of reach of games' tracker auto-assignment.
	if (tf.control.hidden)
		pose.vecWorldFromDriverTranslation[1] += HiddenPoseOffsetY;

	RuntimePoseRecord &record = runtimePoses[openVRID];
	record.raw = raw;
	record.sent = pose;
	record.host = host;
	record.receivedAt = nowSeconds;
	++record.received;
	if (trace)
	{
		LARGE_INTEGER stamp;
		QueryPerformanceCounter(&stamp);
		TracePose(openVRID, questcal::stagetrace::Stage::Submitted, record.received, pose, stamp.QuadPart);
	}
	if (!record.seen)
	{
		record.seen = true;
		recordedDevices.fetch_or(uint64_t{ 1 } << openVRID, std::memory_order_release);
	}
}
