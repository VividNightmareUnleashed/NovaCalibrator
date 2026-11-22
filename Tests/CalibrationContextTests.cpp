#include "../Overlay/Calibration.h"
#include "../Overlay/CalibrationDriver.h"
#include "../Overlay/CalibrationSpace.h"
#include "../Overlay/DriverWorker.h"
#include "../Overlay/Diagnostics.h"
#include "../Overlay/DiagnosticsPolicy.h"
#include "../Overlay/QualityBands.h"
#include "../Overlay/SessionLogTrim.h"
#include "../Overlay/UniverseVerdict.h"

#include <windows.h>

#include <cctype>
#include <filesystem>
#include <fstream>
#include <iterator>
#include <sstream>

bool TrackerRecoveryWarningScenario()
{
	CalibrationProfileState profile;
	profile.calibrationUnixTime = 100.0;
	const double now = profile.calibrationUnixTime + 86400.0;
	// Two consecutive bursts in the Quest 2 report. Even at maximum age
	// the bursts must neither start a warning nor corroborate a single slide.
	for (int i = 0; i < 39; ++i)
		profile.RecordLossRecovery(i < 26 ? 5u : 7u);
	const bool quiet = profile.discontinuousLossEvents == 39 && profile.headsetLossEvents == 0 &&
		profile.AlignmentDriftScoreAt(now) == 0.5;
	profile.driftSlideEvents = 1;
	profile.driftMaxSlideM = 0.04;
	const bool single = profile.AlignmentDriftScoreAt(now) < questcal::DriftStaleScore;
	++profile.driftSlideEvents;
	const bool sustained = profile.AlignmentDriftScoreAt(now) >= questcal::DriftStaleScore;
	profile.ClearDriftEvidence();
	for (int i = 0; i < 12; ++i)
		profile.RecordLossRecovery(vr::k_unTrackedDeviceIndex_Hmd);
	const bool headset = profile.discontinuousLossEvents == 12 && profile.headsetLossEvents == 12 &&
		profile.AlignmentDriftScoreAt(profile.calibrationUnixTime) >= questcal::DriftStaleScore;
	profile.ClearDriftEvidence();
	return quiet && single && sustained && headset && profile.headsetLossEvents == 0 &&
		profile.discontinuousLossEvents == 0 && profile.AlignmentDriftScoreAt(profile.calibrationUnixTime) == 0.0;
}

bool DiagnosticsExportScenario()
{
	const auto root = std::filesystem::temp_directory_path() /
		(L"QuestCalDiagnosticsTest-" + std::to_wstring(GetCurrentProcessId()) + L"-" + std::to_wstring(GetTickCount64()));
	std::filesystem::create_directory(root);
	const DWORD length = GetEnvironmentVariableW(L"LOCALAPPDATA", nullptr, 0);
	std::wstring previous(length, L'\0');
	if (length)
	{
		GetEnvironmentVariableW(L"LOCALAPPDATA", previous.data(), length);
		previous.resize(length - 1);
	}
	struct RestoreEnvironment
	{
		const std::wstring &previous;
		bool existed;
		~RestoreEnvironment() { SetEnvironmentVariableW(L"LOCALAPPDATA", existed ? previous.c_str() : nullptr); }
	} restore{ previous, length != 0 };
	if (!SetEnvironmentVariableW(L"LOCALAPPDATA", root.c_str()))
		return false;
	CalibrationContext ctx;
	ctx.lastResult.valid = true;
	ctx.lastResult.scaleCondition = 0.0001;
	ctx.mountExtrinsic.valid = true;
	LighthouseFrameWatch::Move frameMove;
	frameMove.id = 16;
	frameMove.time = 1.0;
	frameMove.translation.x() = 0.25;
	ctx.trackerFrames.Bind(16, "test-tracker");
	ctx.trackerFrames.Follow(frameMove);
	DiagnosticCapture capture;
	capture.poseStream.devices[16].received = 1;
	capture.poseStream.devices[16].latest.deviceId = 16;
	capture.poseStream.devices[16].latest.position[1] = -0.25;
	// 16 is in the headset tracker's frame without its correction; 17 has it.
	ctx.continuousEnabled = true;
	ctx.continuousTrackerId = 9;
	for (const uint32_t id : { 9u, 16u, 17u })
	{
		ctx.targetDeviceMask[id] = true;
		capture.frameGroup[id] = 9;
	}
	// Eleven older reports of each kind. Each kind is written in turn, and its
	// twelfth report keeps that kind's newest ten and leaves the others alone.
	struct Kind
	{
		DiagnosticsTrigger trigger;
		const char *ending;      // of the file name
		const char *firstLine;   // what ends the first line, after the time
	};
	const Kind kinds[] = {
		{ DiagnosticsTrigger::Request, ".txt", "" },
		{ DiagnosticsTrigger::SteamVrQuit, "-steamvr-quit.txt", " as SteamVR quit" },
		{ DiagnosticsTrigger::SteamVrCrash, "-steamvr-crash.txt", " after SteamVR stopped without quitting" },
		{ DiagnosticsTrigger::WindowClosed, "-window-closed.txt", " as the window closed" },
		{ DiagnosticsTrigger::FatalError, "-fatal-error.txt", " after a fatal error" },
	};
	constexpr size_t kindCount = std::size(kinds);
	const auto reports = root / L"NovaCalibrator" / L"diagnostics";
	std::filesystem::create_directories(reports);
	const auto oldReport = [&](int i, size_t kind) {
		const std::string ending = kinds[kind].ending;
		return reports / (L"NovaCalibrator-diagnostics-20000101-0000" + std::wstring(i < 10 ? L"0" : L"") +
			std::to_wstring(i) + std::wstring(ending.begin(), ending.end()));
	};
	const auto oldLeft = [&](size_t kind) {
		size_t left = 0;
		for (int i = 0; i < 11; ++i)
			left += std::filesystem::exists(oldReport(i, kind)) ? 1 : 0;
		return left;
	};
	const auto oldestGone = [&](size_t kind) {
		return !std::filesystem::exists(oldReport(0, kind)) && !std::filesystem::exists(oldReport(1, kind));
	};
	for (int i = 0; i < 11; ++i)
		for (size_t kind = 0; kind < kindCount; ++kind)
			std::ofstream(oldReport(i, kind)) << "old";
	std::string paths[kindCount], errors[kindCount];
	bool allSaved = true, pruned = true;
	for (size_t kind = 0; kind < kindCount; ++kind)
	{
		allSaved = WriteDiagnosticsFile(ctx, paths[kind], errors[kind], nullptr, capture, kinds[kind].trigger) &&
			errors[kind].empty() && allSaved;
		for (size_t other = 0; other < kindCount; ++other)
			pruned = pruned && (other <= kind ? oldLeft(other) == 9 && oldestGone(other) : oldLeft(other) == 11);
	}
	const auto endsWith = [](const std::string &text, const std::string &end) {
		return text.size() >= end.size() && text.compare(text.size() - end.size(), end.size(), end) == 0;
	};
	const std::string &path = paths[0];
	// What the log and the screen get instead of the full path.
	const bool shortened = PathForLog(path).rfind("%LOCALAPPDATA%\\NovaCalibrator\\diagnostics\\", 0) == 0 &&
		ShortenUserPath("C:\\Users\\Jo\\AppData\\Local\\x", "C:\\Users\\jo\\AppData\\Local", "C:\\Users\\jo") ==
			"%LOCALAPPDATA%\\x" &&
		ShortenUserPath("C:\\Users\\jo\\Desktop\\x", "C:\\Users\\jo\\AppData\\Local", "C:\\Users\\jo") ==
			"%USERPROFILE%\\Desktop\\x" &&
		ShortenUserPath("C:\\Users\\joanna\\x", "", "C:\\Users\\jo") == "C:\\Users\\joanna\\x";
	const auto take = [](const std::string &file) {
		std::string text;
		{
			std::ifstream in(std::filesystem::u8path(file), std::ios::binary);
			std::ostringstream contents;
			contents << in.rdbuf();
			text = contents.str();
		}
		std::filesystem::remove(std::filesystem::u8path(file));
		return text;
	};
	std::string texts[kindCount];
	for (size_t kind = 0; kind < kindCount; ++kind)
		texts[kind] = paths[kind].empty() ? std::string() : take(paths[kind]);
	for (int i = 0; i < 11; ++i)
		for (size_t kind = 0; kind < kindCount; ++kind)
			std::filesystem::remove(oldReport(i, kind));
	// Only remove the exact directories created by this fixture, never recursively.
	std::filesystem::remove(root / L"NovaCalibrator" / L"diagnostics");
	std::filesystem::remove(root / L"NovaCalibrator");
	std::filesystem::remove(root);
	// A request's name and first line end in its time; every other kind says
	// why, in the words the session log uses too.
	const auto endsInDigit = [](const std::string &text, size_t back) {
		return text.size() > back && std::isdigit(static_cast<unsigned char>(text[text.size() - 1 - back])) != 0;
	};
	bool named = true;
	for (size_t kind = 0; kind < kindCount; ++kind)
	{
		const std::string firstLine = texts[kind].substr(0, texts[kind].find('\n'));
		const std::string why = DiagnosticsTriggerText(kinds[kind].trigger);
		named = named && endsWith(paths[kind], kinds[kind].ending) &&
			(kind == 0 ? why.empty() && endsInDigit(firstLine, 0) && endsInDigit(paths[kind], 4)
				: " " + why == kinds[kind].firstLine && endsWith(firstLine, kinds[kind].firstLine)) &&
			texts[kind].find("\nformat: questcal-diagnostics/2\n") != std::string::npos;
	}
	const std::string &report = texts[0];
	return allSaved && shortened && pruned && named &&
		report.find("\nformat: questcal-diagnostics/2\n") != std::string::npos &&
		report.find("disable reason: None,") != std::string::npos &&
		report.find("SHA-256: unavailable") == std::string::npos &&
		report.find("[driver synchronization]") != std::string::npos &&
		report.find("[tracker frame corrections]") != std::string::npos &&
		report.find("device 16 test-tracker: rotation (w x y z) 1 0 0 0, translation (unscaled m) -0.25 0 0; "
			"frame 9 (the headset tracker's), correction differs from device 9's\n") != std::string::npos &&
		report.find("device 17 : rotation (w x y z) 1 0 0 0, translation (unscaled m) 0 0 0; "
			"frame 9 (the headset tracker's)\n") != std::string::npos &&
		report.find("devices whose correction differs from their frame's: 1\n") != std::string::npos &&
		report.find("frame corrections taken from the devices in a frame a device came into: 0\n") != std::string::npos &&
		report.find("scale identifiable: off, condition 0.0001") != std::string::npos &&
		report.find("mount rotation (w x y z)") != std::string::npos &&
		report.find("device 16: received 1") != std::string::npos &&
		report.find("local position (m) 0 -0.25 0") != std::string::npos &&
		report.find("[runtime poses at export]\nSteamVR unavailable") != std::string::npos;
}

bool ContinuousInputDiagnosticsScenario()
{
	CalibrationContext ctx;
	ctx.continuousTrackerId = 9;
	auto &input = ctx.continuousDiagnostics;
	protocol::DevicePoseSample raw{};
	raw.deviceId = 0;
	raw.sampleTimeQpc = 10000;
	raw.deviceIsConnected = raw.poseIsValid = true;
	raw.trackingResult = vr::TrackingResult_Running_OK;
	raw.rotation.w = raw.worldFromDriverRotation.w = 1.0;
	questcal::PoseSample composed;
	auto &device = input.devices[0];
	if (!device.Compose(raw, 0.001, composed))
		return false;
	raw.sampleTimeQpc = 10010;
	raw.poseIsValid = false;
	if (device.Compose(raw, 0.001, composed))
		return false;
	raw.poseIsValid = true;
	raw.rotation.w = 0.0;
	if (device.Compose(raw, 0.001, composed) || device.received != 3 ||
		device.accepted != 1 || device.trackingRejected != 1 || device.numericRejected != 1)
		return false;
	const std::string report = DescribeContinuousDiagnostics(ctx, 10.02);
	if (report.find("device 0: received 3, accepted 1, rejected tracking 1 / numeric 1") == std::string::npos ||
		report.find("device 9: received 0, accepted 0") == std::string::npos ||
		report.find("accepted capture age 20.0 ms") == std::string::npos)
		return false;
	ctx.Clear();
	ctx.continuousNoPause = true;
	const std::string afterReset = DescribeContinuousDiagnostics(ctx, 20.0);
	return input.devices[0].received == 3 &&
		afterReset.find("method: legacy") != std::string::npos &&
		afterReset.find("accepted capture age 10000.0 ms") != std::string::npos;
}

bool PoseStreamDiagnosticsScenario()
{
	PoseStreamHub hub;
	const int consumer = hub.CreateConsumer();
	protocol::DevicePoseSample raw{};
	raw.deviceId = 9;
	raw.sampleTimeQpc = 10000;
	hub.AppendSampleForTest(raw);
	raw.deviceId = 16;
	raw.position[1] = -0.25;
	hub.AppendSampleForTest(raw);
	hub.AppendGapForTest(7);
	raw.sampleTimeQpc = 10010;
	hub.AppendSampleForTest(raw);
	const auto snapshot = hub.ReadDiagnostics();
	if (snapshot.devices[9].received != 1 || snapshot.devices[16].received != 2 ||
		snapshot.devices[16].latest.position[1] != -0.25 || snapshot.gapMarkers != 1 || snapshot.reportedLoss != 7)
		return false;
	std::vector<protocol::DevicePoseSample> samples;
	if (hub.Drain(consumer, samples) != 0 || samples.size() != 2)
		return false;
	return hub.Drain(consumer, samples) == 7 && samples.size() == 1 &&
		samples.front().sampleTimeQpc == 10010 && hub.ReadDiagnostics().devices[16].received == 2;
}

bool TrackingQualityScenario()
{
	PoseStreamHub hub;
	protocol::DevicePoseSample s{};
	s.deviceId = 11;
	s.poseIsValid = true;
	s.deviceIsConnected = true;
	LARGE_INTEGER hz;
	QueryPerformanceFrequency(&hz);
	const auto feed = [&](int ms, bool good) {
		s.sampleTimeQpc = hz.QuadPart + hz.QuadPart * ms / 1000;
		s.trackingResult = good ? vr::TrackingResult_Running_OK : vr::TrackingResult_Calibrating_OutOfRange;
		hub.AppendSampleForTest(s);
	};
	feed(0, true);
	feed(10, false);
	s.deviceId = 3;
	feed(51, true);
	feed(55, true);
	s.deviceId = 4;
	feed(51, true);
	feed(55, false);
	s.deviceId = 11;
	feed(60, true);
	feed(70, false);
	hub.AppendGapForTest(1);
	feed(80, true);
	feed(90, false);
	feed(900, true);
	const auto q = hub.ReadDiagnostics().devices[11].quality;
	hub.AppendSessionBoundaryForTest();
	feed(910, false);
	feed(920, true);
	return q.recoveries == 1 && std::abs(q.lastDuration - 0.05) < 1e-5 && q.peersObserved == 2 && q.peersGood == 1 &&
		hub.ReadDiagnostics().devices[11].quality.recoveries == 0;
}

bool ContinuousWindowDiagnosticsScenario()
{
	using Engine = questcal::ContinuousAlignment;
	Engine engine;
	questcal::MountExtrinsic mount;
	mount.valid = true;
	engine.SetExtrinsic(mount);
	auto feed = [&](double time) {
		questcal::PoseSample sample;
		sample.time = time;
		engine.PushReference(sample);
		engine.PushTarget(sample);
		engine.Update(questcal::RingTime(time), Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 1.0, 0.0);
	};
	// Repeated loss prevents warmup; its evidence must survive the same resets.
	for (int interval = 0; interval < 3; ++interval)
	{
		for (int frame = 0; frame < 100; ++frame)
			feed(10.0 + interval + frame * 0.01);
		engine.Reset(Engine::ResetReason::StreamGap);
	}
	const auto starved = engine.GetDiagnostics();
	if (starved.resets[static_cast<size_t>(Engine::ResetReason::StreamGap)] != 3 ||
		starved.observations != 0 || starved.referenceSamples != 0 || starved.targetSamples != 0 ||
		starved.observationsKept == 0 || engine.GetState() != Engine::State::Inactive)
		return false;
	for (int frame = 0; frame < 700; ++frame)
		feed(20.0 + frame * 0.01);
	const auto recovered = engine.GetDiagnostics();
	return engine.GetState() == Engine::State::Tracking &&
		recovered.observations >= recovered.requiredObservations &&
		recovered.observationsKept > starved.observationsKept &&
		recovered.resets == starved.resets;
}

bool ContinuousPairingDiagnosticsScenario()
{
	using Engine = questcal::ContinuousAlignment;
	Engine engine;
	questcal::MountExtrinsic mount;
	mount.valid = true;
	engine.SetExtrinsic(mount);
	questcal::PoseSample sample;
	sample.time = 10.0;
	engine.PushTarget(sample);
	engine.Update(questcal::RingTime(10.0), Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 1.0, 0.0);
	if (engine.GetDiagnostics().referenceWaitUpdates != 1 || engine.GetDiagnostics().pendingTargets != 1)
		return false;
	sample.time = 9.99;
	engine.PushReference(sample);
	sample.time = 10.01;
	engine.PushReference(sample);
	engine.PushReference(sample);
	engine.Update(questcal::RingTime(10.01), Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 1.0, 0.0);
	sample.time = 10.02;
	sample.vel.x() = 10.0;
	engine.PushTarget(sample);
	engine.PushTarget(sample);
	engine.Update(questcal::RingTime(10.02), Eigen::Quaterniond::Identity(), Eigen::Vector3d::Zero(), 1.0, 0.0);
	const auto result = engine.GetDiagnostics();
	return result.observationsFormed == 1 && result.observationsKept == 1 &&
		result.referenceOutOfOrder == 1 && result.targetOutOfOrder == 1 &&
		result.targetSpeedRejected == 1 && result.referenceWaitUpdates == 1 &&
		result.pendingTargets == 0;
}

bool CalibrationEulerRoundTripScenario()
{
	for (double yaw : {-179.0, -90.0, -0.1, 0.0, 90.0, 179.0})
		for (double pitch : {-90.0, -89.9, 0.0, 89.9, 90.0})
		{
			CalibrationTransform transform;
			transform.rotation = CalibrationContext::RebuildRotationFromEuler(Eigen::Vector3d(yaw, pitch, 27.0));
			const auto rebuilt = CalibrationContext::RebuildRotationFromEuler(transform.RotationEulerDegrees());
			if (transform.rotation.angularDistance(rebuilt) > 1e-9)
				return false;
		}
	return true;
}

bool CalibrationContextResetScenario()
{
	CalibrationContext ctx;
	ctx.applyTimeOffset = false;
	ctx.solveScale = true;
	ctx.uiAdvanced = true;
	ctx.continuousEnabled = true;
	ctx.continuousTrackerSerial = "tracker";
	ctx.fieldEnabled = false;
	ctx.fieldGeneration = 9;
	ctx.baseGeneration = 11;
	ctx.pendingReferenceTrackingSystem = "pending";
	ctx.chaperone.valid = true;
	ctx.chaperone.geometry.push_back(vr::HmdQuad_t{});

	ctx.transform.translationMeters = Eigen::Vector3d(1, 2, 3);
	ctx.appliedTimeOffset = 0.02;
	ctx.fieldAnchors.push_back(CalibrationContext::FieldAnchor{});
	ctx.mountExtrinsic.valid = true;
	ctx.continuousTrackerId = 4;
	ctx.autoCorrectionsApplied = 3;
	ctx.jumpsCompensated = 2;
	ctx.driftScore = 0.7;
	ctx.referenceTrackingSystem = "reference";
	ctx.targetTrackingSystem = "target";
	ctx.enabled = true;
	ctx.validProfile = true;
	ctx.profileUniverseUnsafe = true;
	ctx.profileUniverseValid = true;
	ctx.profileHmdSerial = "hmd";
	ctx.lastResult.valid = true;
	ctx.continuousCorrectionGate.Offer({}, false);

	ctx.Clear();
	return !ctx.applyTimeOffset && ctx.solveScale && ctx.uiAdvanced &&
		ctx.continuousEnabled && ctx.continuousTrackerSerial == "tracker" &&
		!ctx.fieldEnabled && ctx.fieldGeneration == 10 &&
		ctx.baseGeneration == 11 &&
		ctx.pendingReferenceTrackingSystem == "pending" &&
		ctx.chaperone.valid && ctx.chaperone.geometry.size() == 1 &&
		ctx.transform.translationMeters.isZero() && ctx.appliedTimeOffset == 0.0 &&
		ctx.fieldAnchors.empty() && !ctx.mountExtrinsic.valid &&
		ctx.continuousTrackerId == vr::k_unTrackedDeviceIndexInvalid &&
		ctx.autoCorrectionsApplied == 0 && ctx.jumpsCompensated == 0 &&
		ctx.driftScore == 0.0 && ctx.referenceTrackingSystem.empty() &&
		ctx.targetTrackingSystem.empty() && !ctx.enabled && !ctx.validProfile &&
		!ctx.profileUniverseUnsafe && !ctx.profileUniverseValid &&
		ctx.profileHmdSerial.empty() && !ctx.lastResult.valid &&
		!ctx.continuousCorrectionGate.HasPending();
}

bool ControllerTriggerAxisScenario()
{
	vr::VRControllerState_t state{};
	std::array<int32_t, vr::k_unControllerStateAxisCount> types{};
	types[1] = vr::k_eControllerAxis_Trigger;
	types[3] = vr::k_eControllerAxis_Joystick;
	unsigned reads = 0;
	auto readAxisType = [&](vr::ETrackedDeviceProperty property)
	{
		++reads;
		return types.at(property - vr::Prop_Axis0Type_Int32);
	};
	if (questcal::ControllerTriggerPressed(state, readAxisType) || reads != 0)
		return false;

	state.rAxis[1].x = 1.0f;
	if (!questcal::ControllerTriggerPressed(state, readAxisType))
		return false;
	state.rAxis[1].x = 0.75f;
	state.rAxis[3].x = 1.0f;
	if (questcal::ControllerTriggerPressed(state, readAxisType))
		return false;

	types[1] = vr::k_eControllerAxis_None;
	types[4] = vr::k_eControllerAxis_Trigger;
	state.rAxis[4].x = 0.751f;
	if (!questcal::ControllerTriggerPressed(state, readAxisType))
		return false;

	return !questcal::ControllerTriggerPressed(state,
		[](vr::ETrackedDeviceProperty) { return vr::k_eControllerAxis_None; });
}

bool CalibrationContextCadenceScenario()
{
	CalibrationContext ctx;
	bool ok = true;
	auto expect = [&](double interval) { ok = ok && ctx.IdleUpdateInterval() == interval; };
	expect(1.0);
	ctx.enabled = ctx.validProfile = ctx.poseRingOpen = true;
	ctx.continuousEnabled = true;
	ctx.continuousTrackerSerial = "tracker";
	ctx.continuousTrackerId = 3;
	ctx.referenceDeviceMask[vr::k_unTrackedDeviceIndex_Hmd] = true;
	ctx.continuousNoPause = true;
	expect(0.05);
	ctx.poseRingOpen = false;
	expect(0.05);
	ctx.poseRingOpen = true;
	ctx.continuousTrackerSerial.clear();
	expect(0.05);

	ctx.continuousNoPause = false;
	ctx.mountExtrinsic.valid = true;
	ctx.continuousRequireTrigger = true;
	expect(0.05);
	ctx.continuousCorrectionGate.Offer({}, false);
	expect(0.05);
	ctx.continuousRequireTrigger = false;
	expect(0.05);
	ctx.continuousRequireTrigger = true;
	ctx.state = CalibrationState::Editing;
	expect(0.05);
	ctx.state = CalibrationState::None;
	ctx.continuousCorrectionGate.Clear();
	ctx.continuousEnabled = false;
	expect(0.05);
	ctx.enabled = false;
	expect(1.0);
	ctx.chaperone.valid = true;
	expect(0.05);
	ctx.chaperone.autoApply = false;
	expect(1.0);
	return ok;
}

bool CalibrationContextCorrectionBasisScenario()
{
	CalibrationContext ctx;
	questcal::ContinuousAlignment::Correction correction;
	correction.translation = Eigen::Vector3d(0.01, 0, 0);
	ctx.continuousCorrectionGate.Offer(correction, false);
	ctx.SetCalibration(Eigen::Quaterniond::Identity(), Eigen::Vector3d(1, 0, 0), 1.0);
	if (ctx.continuousCorrectionGate.HasPending() ||
		ctx.continuousCorrectionGate.Take(true, true, correction) || ctx.baseGeneration != 1)
		return false;

	ctx.continuousCorrectionGate.Offer(correction, false);
	ctx.SetCalibrationContinuous(Eigen::Quaterniond::Identity(), Eigen::Vector3d(2, 0, 0), 1.0);
	return !ctx.continuousCorrectionGate.HasPending() &&
		!ctx.continuousCorrectionGate.Take(true, true, correction) && ctx.baseGeneration == 1;
}

// The account and computer names are replaced where they stand as words, in
// any case, and nowhere inside another word, however short the name.
bool DiagnosticsAnonymisationScenario()
{
	using questcal::diagnostics::AnonymiseDiagnosticsText;
	const std::string report = AnonymiseDiagnosticsText(
		"Calibration by Al on BOX-7 at C:\\Users\\Al\\log; al_backup, Inbox, alpha\n",
		"C:\\Users\\Al", "Al", "BOX-7");
	return report == "Calibration by <user> on <pc> at <user>\\log; <user>_backup, Inbox, alpha\n" &&
		AnonymiseDiagnosticsText("j", "", "j", "") == "j";
}

// Empty slots are named as ranges, so a report lists them in one line.
bool DiagnosticsSlotRangesScenario()
{
	using questcal::diagnostics::SlotRanges;
	std::vector<uint32_t> all;
	for (uint32_t id = 2; id < 64; ++id)
		if (id != 7)
			all.push_back(id);
	return SlotRanges({}).empty() && SlotRanges({ 5 }) == "5" && SlotRanges({ 0, 1, 2, 4 }) == "0-2, 4" &&
		SlotRanges(all) == "2-6, 8-63";
}

// A long session keeps its first lines and its latest, with a line saying how
// many in between were left out, and the file stays within its budget.
bool SessionLogTrimScenario()
{
	questcal::SessionLogTrim trim(30, 30, 100);
	std::string file;
	bool compacted = false;
	for (int i = 0; i < 40; ++i)
	{
		const std::string line = "line " + std::to_string(i) + "\n";
		file += line;
		if (trim.Note(line))
		{
			file = trim.Compacted();
			compacted = true;
		}
		if (file.size() > 100)
			return false;
	}
	return compacted && file.rfind("line 0\nline 1\nline 2\nline 3\nline 4\n", 0) == 0 &&
		file.find(" lines left out]\n") != std::string::npos &&
		file.size() >= 8 && file.compare(file.size() - 8, 8, "line 39\n") == 0;
}

// A verdict that did not synchronize (the driver unreachable, a refused state,
// or a state answered on a reconnected pipe) leaves the hook mask the last
// synchronized verdict reported: its own comes from its handshake, which may
// have reached another driver instance than the one that answered, or none.
bool HookMaskFromSynchronizedVerdictsScenario()
{
	CalibrationContext ctx;
	questcal::DriverCompletion done;
	done.result.synchronized = true;
	done.result.poseHookMask = protocol::PoseHook006;
	questcal::ApplyCompletion(ctx, done);
	const bool taken = ctx.driverPoseHookMask == protocol::PoseHook006;

	done.result.synchronized = false;
	done.result.poseHookMask = 0;
	questcal::ApplyCompletion(ctx, done);
	const bool keptOverFailedHandshake = ctx.driverPoseHookMask == protocol::PoseHook006;

	done.result.poseHookMask = protocol::PoseHook005;
	questcal::ApplyCompletion(ctx, done);
	const bool keptOverOtherInstance = ctx.driverPoseHookMask == protocol::PoseHook006;

	done.result.synchronized = true;
	questcal::ApplyCompletion(ctx, done);
	return taken && keptOverFailedHandshake && keptOverOtherInstance &&
		ctx.driverPoseHookMask == protocol::PoseHook005;
}

// Editing or clearing the calibration under a run would drop the run without
// releasing the neutralization it holds in the driver.
bool CalibrationEditOrClearOnlyIdleScenario()
{
	CalibrationContext ctx;
	bool allowed = ctx.CanEditOrClear();
	for (const CalibrationState state : { CalibrationState::Begin, CalibrationState::Neutralizing,
		CalibrationState::Collecting, CalibrationState::Editing })
	{
		ctx.state = state;
		allowed = allowed && !ctx.CanEditOrClear();
	}
	ctx.state = CalibrationState::None;
	return allowed && ctx.CanEditOrClear();
}

// OverlayStubs.cpp's stand-in counts its calls.
extern int SavePendingChangesCalls;

// A session starts with no WFD transitions to follow, so the next start tells
// a change that was followed from one that was missed only by the WFD saved
// with the profile. An adoption that waited for the debounced save would be
// lost to a crash or a SteamVR kill in the seconds after it, and the next start
// would turn off a calibration that still fits: it is saved at once.
bool AdoptionSavedAtOnceScenario()
{
	CalibrationContext ctx;
	ctx.validProfile = true;
	ctx.chaperone.valid = true;
	questcal::WorldFromDriver adopted;
	adopted.rotation = Eigen::Quaterniond(Eigen::AngleAxisd(0.3, Eigen::Vector3d::UnitY()));
	adopted.translation = Eigen::Vector3d(0.4, 0.0, -0.2);
	const int before = SavePendingChangesCalls;
	questcal::AdoptProfileUniverse(ctx, adopted, 12.0);
	return SavePendingChangesCalls == before + 1 && ctx.profileUniverseValid &&
		ctx.profileWorldFromDriverTranslation.isApprox(adopted.translation) &&
		ctx.chaperone.worldFromDriverValid &&
		ctx.chaperone.worldFromDriverTranslation.isApprox(adopted.translation) &&
		ctx.persistence.profileDirty && ctx.persistence.settingsDirty;
}
