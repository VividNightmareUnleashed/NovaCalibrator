#pragma once

#include <cstddef>
#include <cstdint>

#ifndef _OPENVR_API
#include <openvr_driver.h>
#endif

#define QUESTCALIBRATOR_PIPE_NAME "\\\\.\\pipe\\QuestCalibratorDriver"
// Versioned by PoseRing::LayoutVersion, independently of the pipe protocol: a
// named mapping outlives the process that made it, so an old name could strand
// an upgraded driver behind an incompatible overlay-held mapping.
#define QUESTCALIBRATOR_SHMEM_NAME "Local\\QuestCalibratorPoseRing.v6.layout5"

namespace protocol
{
	// The handshake requires exact version equality, so every bump costs users a
	// driver reinstall and a SteamVR restart. v11 starts every connection with
	// the version probe (VersionProbe.h), so the two ends of a partial update
	// report a version mismatch instead of a frame of the wrong size, says why a
	// request was refused, and reports which devices reach the pose hook. v12
	// reports another module's code running ahead of the hooks. v13 carries the
	// pose filters, and counts the poses whose motion that code had changed and
	// that got their own back. v14 gives PoseFilter::releaseCorrections a third
	// value: a v13 driver refuses a state that holds it, and a refused state
	// ends the calibration, where a version mismatch only asks for a restart.
	const uint32_t Version = 14;
	const uint32_t PoseHook005 = 1u << 0;
	const uint32_t PoseHook006 = 1u << 1;
	// IVRDriverContext::GetGenericInterface, in HookStatus's hook masks only.
	const uint32_t ContextHook = 1u << 2;

	enum RequestType : uint32_t
	{
		RequestInvalid,
		RequestHandshake,
		RequestSetDeviceTransform,
		RequestSetRuntimeState,
		RequestGetRuntimeState,
	};

	enum ResponseType : uint32_t
	{
		ResponseInvalid,
		ResponseHandshake,
		ResponseSuccess,
		ResponseRuntimeState,
	};

	// Why a request was answered with ResponseInvalid.
	enum class RejectReason : uint32_t
	{
		None,
		// The connection has no same-version handshake.
		NoHandshake,
		// The driver does not handle this request type.
		UnknownRequest,
		// The values failed the driver's trust boundary.
		InvalidValues,
		// The state was built for another driver session
		// (SetRuntimeState::expectedSessionId).
		StaleSession,
	};

	// For logs and error messages. The value may come off the wire from a
	// peer that has more reasons.
	inline const char *RejectReasonText(RejectReason reason)
	{
		switch (reason)
		{
		case RejectReason::None:
			return "no reason given";
		case RejectReason::NoHandshake:
			return "the connection has no same-version handshake";
		case RejectReason::UnknownRequest:
			return "the driver does not handle this request";
		case RejectReason::InvalidValues:
			return "its values failed the driver's trust boundary";
		case RejectReason::StaleSession:
			return "it was built for another driver session";
		}
		return "a reason this release does not know";
	}

	struct Protocol
	{
		uint32_t version = Version;
	};

	// Always a complete transform. Defaults are the neutral transform so a
	// value-initialized message is harmless.
	struct SetDeviceTransform
	{
		uint32_t openVRID = 0xFFFFFFFF;   // k_unTrackedDeviceIndexInvalid
		uint32_t enabled = 0;          // canonical wire flag: validation requires 0 or 1
		vr::HmdVector3d_t translation{ { 0.0, 0.0, 0.0 } };
		vr::HmdQuaternion_t rotation{ 1.0, 0.0, 0.0, 0.0 };
		double scale = 1.0;
		// Seconds added to DriverPose_t::poseTimeOffset. Positive declares the
		// pose newer, shortening vrserver's forward prediction (a delay); this is
		// how the solved inter-system time offset is applied to target devices.
		double timeOffset = 0.0;
		// Snap/slew discriminator (SetAlignmentField::generation works the same
		// way): a changed generation marks an intentional discontinuity
		// (recalibration, universe jump, profile edit) and the driver snaps; an
		// unchanged generation with a changed transform is a continuous-calibration
		// correction and the driver slews toward it.
		uint32_t generation = 0;
		// Displace this device's forwarded pose far away so applications ignore
		// it (the HMD-mounted continuous-calibration tracker). The raw pose the
		// overlay's solver consumes is published before the displacement.
		uint32_t hidden = 0;           // canonical wire flag: validation requires 0 or 1

		SetDeviceTransform() = default;

		SetDeviceTransform(uint32_t id, bool enabled)
			: openVRID(id), enabled(enabled) { }

		SetDeviceTransform(uint32_t id, bool enabled, vr::HmdVector3d_t translation, vr::HmdQuaternion_t rotation, double scale, double timeOffset = 0.0)
			: openVRID(id), enabled(enabled), translation(translation), rotation(rotation), scale(scale), timeOffset(timeOffset) { }
	};

	// One spatial-correction anchor: a small delta transform relative to the base
	// calibration, valid around `position` (reference/world space, meters).
	struct FieldAnchor
	{
		double position[3] = { 0.0, 0.0, 0.0 };
		vr::HmdQuaternion_t rotationDelta{ 1.0, 0.0, 0.0, 0.0 };
		double translationDelta[3] = { 0.0, 0.0, 0.0 };

		bool operator==(const FieldAnchor &other) const noexcept
		{
			return position[0] == other.position[0] &&
				position[1] == other.position[1] &&
				position[2] == other.position[2] &&
				rotationDelta.w == other.rotationDelta.w &&
				rotationDelta.x == other.rotationDelta.x &&
				rotationDelta.y == other.rotationDelta.y &&
				rotationDelta.z == other.rotationDelta.z &&
				translationDelta[0] == other.translationDelta[0] &&
				translationDelta[1] == other.translationDelta[1] &&
				translationDelta[2] == other.translationDelta[2];
		}
	};

	// Spatial correction field. The driver blends the anchor deltas with
	// Gaussian RBF weights over each device's own base-calibrated position and
	// applies blendedDelta ∘ base. `generation` snaps or slews exactly as
	// SetDeviceTransform::generation does.
	struct SetAlignmentField
	{
		static const uint32_t MaxAnchors = 8;

		uint32_t enabled = 0;          // canonical wire flag: validation requires 0 or 1
		uint32_t generation = 0;
		uint32_t anchorCount = 0;
		double sigmaMeters = 1.5;         // RBF falloff in the horizontal plane
		FieldAnchor anchors[MaxAnchors];

		bool operator==(const SetAlignmentField &other) const noexcept
		{
			if (enabled != other.enabled || generation != other.generation ||
				anchorCount != other.anchorCount || sigmaMeters != other.sigmaMeters)
				return false;
			for (uint32_t i = 0; i < MaxAnchors; ++i)
				if (!(anchors[i] == other.anchors[i]))
					return false;
			return true;
		}
	};

	// Maps one device's current raw world into the calibration's target space.
	// Frame changes snap independently of base/field slew. Translation is in
	// unscaled target meters; the base scale is applied afterwards.
	struct FrameCorrection
	{
		vr::HmdQuaternion_t rotation{ 1.0, 0.0, 0.0, 0.0 };
		vr::HmdVector3d_t translation{ { 0.0, 0.0, 0.0 } };

		bool operator==(const FrameCorrection &other) const noexcept
		{
			return rotation.w == other.rotation.w && rotation.x == other.rotation.x &&
				rotation.y == other.rotation.y && rotation.z == other.rotation.z &&
				translation.v[0] == other.translation.v[0] &&
				translation.v[1] == other.translation.v[1] &&
				translation.v[2] == other.translation.v[2];
		}
	};

	// PoseFilter::releaseCorrections: what is held of a jump goes out fast and
	// stays near the device's own place, or goes out so that it is not seen.
	constexpr uint32_t ReleaseSoften = 1, ReleaseHide = 2;

	// How the driver post-processes the forwarded poses of the devices in
	// SetRuntimeState::filterMask (Driver/PoseFilter.h says what each value
	// does). Defaults are the filter the overlay calls "Medium", switched off.
	struct PoseFilter
	{
		uint32_t smooth = 0;               // canonical wire flag: validation requires 0 or 1
		uint32_t releaseCorrections = 0;   // 0 off, ReleaseSoften or ReleaseHide: validation takes no other
		double minCutoffHz = 1.0;
		double speedGain = 160.0;          // Hz for each m/s
		double turnMinCutoffHz = 1.0;
		double turnGain = 100.0;           // Hz for each rad/s
		double releaseSeconds = 0.1;

		bool operator==(const PoseFilter &other) const noexcept
		{
			return smooth == other.smooth && releaseCorrections == other.releaseCorrections &&
				minCutoffHz == other.minCutoffHz && speedGain == other.speedGain &&
				turnMinCutoffHz == other.turnMinCutoffHz && turnGain == other.turnGain &&
				releaseSeconds == other.releaseSeconds;
		}
	};

	struct SetRuntimeState
	{
		uint64_t enabledMask = 0;
		uint64_t hiddenMask = 0;
		// The payload shared by every enabled slot. openVRID/enabled/hidden are
		// canonical placeholders; the driver derives their per-slot values from
		// the masks only after validating the complete message.
		SetDeviceTransform transform{ 0, true };
		SetAlignmentField field;
		FrameCorrection frames[vr::k_unMaxTrackedDeviceCount];
		// Session-bound recovery metadata. Keys identify a profile's target
		// space and physical serials; they are not authentication credentials.
		uint64_t frameProfileKey = 0;
		uint64_t frameSerialKeys[vr::k_unMaxTrackedDeviceCount] = {};
		uint64_t expectedSessionId = 0;
		// Post-processing of the forwarded poses. It does not depend on the
		// calibration: a device's bit in filterMask turns `filter` on for it
		// whether or not its slot is enabled, and the raw pose the overlay's
		// solver consumes is published before any of it. predictionCut is the
		// part taken off a device's reported velocities, 0 (nothing) to 1 (all):
		// it lowers the runtime's motion prediction for that device.
		uint64_t filterMask = 0;
		PoseFilter filter;
		double predictionCut[vr::k_unMaxTrackedDeviceCount] = {};
	};

	// Raw driver-space pose as captured by the pose hook inside vrserver, stamped
	// with QueryPerformanceCounter at capture. Protocol-owned because the overlay
	// compiles against openvr.h, which has no DriverPose_t.
	struct DevicePoseSample
	{
		int64_t sampleTimeQpc = 0;
		uint32_t deviceId = 0xFFFFFFFF;   // k_unTrackedDeviceIndexInvalid
		uint32_t trackingResult = 0;      // vr::ETrackingResult
		bool poseIsValid = false;
		bool deviceIsConnected = false;
		double poseTimeOffset = 0.0;      // seconds; driver's own age estimate for the pose
		vr::HmdQuaternion_t worldFromDriverRotation{ 1.0, 0.0, 0.0, 0.0 };
		double worldFromDriverTranslation[3] = { 0.0, 0.0, 0.0 };
		vr::HmdQuaternion_t rotation{ 1.0, 0.0, 0.0, 0.0 };   // driver-space orientation
		double position[3] = { 0.0, 0.0, 0.0 };               // driver-space position, meters
		double velocity[3] = { 0.0, 0.0, 0.0 };               // m/s
		double angularVelocity[3] = { 0.0, 0.0, 0.0 };        // rad/s
	};

	// What the pose hook has seen since the driver session began, so the app can
	// tell a device whose poses go around the hook (another driver resolved its
	// host interface first, or a host version this build does not hook).
	struct HookStatus
	{
		// Devices whose poses passed through the hook, bit per OpenVR id.
		uint64_t hookedDevices = 0;
		// Pose updates forwarded untouched because their DriverPose_t size is
		// not this build's.
		uint32_t mismatchedPoseUpdates = 0;
		// Pose updates forwarded untouched because they re-entered the hook for
		// the same device from inside the host call it forwards to.
		uint32_t reentrantPoseUpdates = 0;
		// Times the driver has checked whose code runs first in each hooked
		// function (once per handshake).
		uint32_t orderChecks = 0;
		// Hooks another module's code runs ahead of (PoseHook005, PoseHook006,
		// ContextHook), so it sees and can change what they receive: at the last
		// check, and at any check this session.
		uint32_t foreignAheadMask = 0;
		uint32_t foreignAheadSeenMask = 0;
		// Pose hooks whose observation hook, in the host's vtable ahead of that
		// code, records the raw poses for the pose ring; and pose hooks where one
		// is needed but could not be placed, or was itself overtaken.
		uint32_t observerMask = 0;
		uint32_t observerFailedMask = 0;
		// Raw poses the observation hooks recorded, and poses the pose hook
		// recorded itself while an observation hook was active because they did
		// not come through it (another host object, or a pose the module ahead
		// sent on its own).
		uint32_t observedPoseUpdates = 0;
		uint32_t unobservedPoseUpdates = 0;
		// Poses of post-processed devices (SetRuntimeState's filters) whose
		// motion that code had changed, and that got their own driver's motion
		// back from the observation hook's raw pose.
		uint32_t restoredPoseUpdates = 0;
		// File name of the module the first code ahead belongs to, UTF-8 and
		// NUL-terminated; empty when it belongs to none. The overlay accepts it
		// only up to the first NUL inside the array.
		char foreignModule[40] = {};
	};

	// Fixed-size wire messages; the whole struct crosses the pipe via sizeof.
	// Every field has an initializer (padding is not scrubbed; the pipe never
	// leaves this machine).
	struct Request
	{
		Protocol protocol;
		RequestType type = RequestInvalid;
		SetDeviceTransform setDeviceTransform;
		SetRuntimeState setRuntimeState;

		Request() = default;
		explicit Request(RequestType type) : type(type) { }
	};

	struct Response
	{
		ResponseType type = ResponseInvalid;
		Protocol protocol;
		uint32_t poseHookMask = 0;
		RejectReason rejectReason = RejectReason::None;
		uint64_t driverSessionId = 0;
		SetRuntimeState runtimeState;
		// Filled in a handshake's response.
		HookStatus hookStatus;

		Response() = default;
		explicit Response(ResponseType type) : type(type) { }
	};

	// The two ends get the OpenVR types from different headers (openvr_driver.h
	// vs openvr.h), so equal versions do not prove equal bytes; the version probe
	// compares the frame sizes as well. When one of these fires on purpose, bump
	// protocol::Version and update the size. x64 is the only target, so these
	// sizes are exact.
	static_assert(sizeof(SetDeviceTransform) == 88, "SetDeviceTransform wire layout changed");
	static_assert(sizeof(FieldAnchor) == 80, "FieldAnchor wire layout changed");
	static_assert(sizeof(SetAlignmentField) == 664, "SetAlignmentField wire layout changed");
	static_assert(sizeof(FrameCorrection) == 56, "FrameCorrection wire layout changed");
	static_assert(sizeof(PoseFilter) == 48, "PoseFilter wire layout changed");
	static_assert(sizeof(SetRuntimeState) == 5448, "SetRuntimeState wire layout changed");
	static_assert(sizeof(HookStatus) == 88, "HookStatus wire layout changed");
	static_assert(sizeof(Request) == 5544, "Request wire layout changed");
	static_assert(sizeof(Response) == 5560, "Response wire layout changed");
	// The fields each message starts with.
	static_assert(offsetof(Request, protocol) == 0 && offsetof(Request, type) == 4,
		"Request header layout changed");
	static_assert(offsetof(Response, type) == 0 && offsetof(Response, protocol) == 4 &&
		offsetof(Response, poseHookMask) == 8 && offsetof(Response, rejectReason) == 12 &&
		offsetof(Response, driverSessionId) == 16, "Response header layout changed");
	// Crosses the shared-memory ring: bump PoseRing::LayoutVersion instead.
	static_assert(sizeof(DevicePoseSample) == 192, "DevicePoseSample layout changed");
}
