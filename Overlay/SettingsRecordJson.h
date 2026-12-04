#pragma once
#include "ProfileRecordJson.h"
#include "ChaperoneMath.h"
#include "LanguageCodes.h"
#include "PostProcessing.h"
#include <map>
#include <utility>
namespace questcal {
constexpr size_t DeviceNameMaxBytes = 32;
constexpr size_t DeviceNameMaxCount = 64;
struct ChaperoneRecord
{
	bool valid = false;
	bool autoApply = true;
	std::string ownerTrackingSystem;
	std::string ownerHmdSerial;
	bool worldFromDriverValid = false;
	Eigen::Quaterniond worldFromDriverRotation{ 1, 0, 0, 0 };
	Eigen::Vector3d worldFromDriverTranslation{ 0, 0, 0 };
	std::vector<vr::HmdQuad_t> geometry;
	vr::HmdMatrix34_t standingCenter{};
	vr::HmdVector2_t playSpaceSize{};
	double copyUnixTime = 0.0;
};

// The Settings record's schema, stored under "settings_version" as the
// Config record's is (see ConfigSchema); a record from before the key existed
// is schema 1. Schema 2 marks a record whose experimental switches are the
// player's own choice in Nova Calibrator (MigrateSettings).
constexpr int SettingsSchema = 2;

// The Motion Recorder's size cap is one of this many choices
// (MotionRecorder.h names their sizes), saved as its index.
constexpr int MotionRecorderCapChoices = 3;
constexpr int MotionRecorderCapDefault = 1;

// The Settings record's switches, each listed once: its member (named as in
// CalibrationContext), its key and its default. The record's members, the
// writer, the parser and Configuration.cpp's capture and apply all expand
// from this list, so adding a switch takes one line here and its member in
// CalibrationContext.
#define QUESTCAL_SETTINGS_SWITCHES(X) \
	X(uiAdvanced, "ui_advanced", false) \
	X(notifyPoorCalibration, "notify_poor_calibration", true) \
	X(chaperoneWarningAck, "chaperone_warning_ack", false) \
	X(solveScale, "solve_scale", false) \
	X(applyTimeOffset, "apply_time_offset", true) \
	X(detailedLogging, "detailed_logging", false) \
	X(automaticUpdates, "automatic_updates", false) \
	X(onboarded, "onboarded", false) \
	X(usesViveTracker3, "uses_vive_tracker_3", false) \
	X(usesTundraTracker, "uses_tundra_tracker", false) \
	X(usesIndexControllers, "uses_index_controllers", false) \
	X(usesViveTracker2018, "uses_vive_tracker_2018", false) \
	X(motionRecorderFull, "motion_recorder_full", false) \
	X(motionRecorderRaw, "motion_recorder_raw", false)

// The switches the settings screen marks "Experimental", by member. Records
// saved under the QuestCalibrator name come in with these off
// (Configuration.cpp, LoadProfile): the player never chose them in Nova
// Calibrator, and a tester's imported "solve_scale" put a playspace scale of
// about 3 percent on their calibrations.
#define QUESTCAL_EXPERIMENTAL_SETTINGS_SWITCHES(X) \
	X(solveScale)

// Turns the experimental switches off on anything that holds them (the record
// or CalibrationContext); true when one of them was on.
template <typename Switches>
inline bool TurnOffExperimentalSwitches(Switches &switches)
{
	bool changed = false;
#define QUESTCAL_SWITCH_OFF(member) changed = std::exchange(switches.member, false) || changed;
	QUESTCAL_EXPERIMENTAL_SETTINGS_SWITCHES(QUESTCAL_SWITCH_OFF)
#undef QUESTCAL_SWITCH_OFF
	return changed;
}

// Brings a Settings record written at `schema` up to date; true when it
// changed a switch. `previousNameRecords` says the PC holds records saved
// under the QuestCalibrator name, which Nova Calibrator's first start copied.
//
// Schema 1 to 2: until 1.2.4-rc.2 that copy kept the experimental switches,
// and the start that copied is the only one that turns them off. A PC that
// copied earlier still had "solve_scale" on after the update (three of three
// PCs in the logs of 2026-11-06), so the tester whose calibrations took a 3
// percent playspace scale would take it again. A schema 1 record on such a PC
// has them turned off once. The record is then saved at schema 2, and a
// switch the player turns on after that stays on.
template <typename Switches>
inline bool MigrateSettings(Switches &switches, int schema, bool previousNameRecords)
{
	return schema < 2 && previousNameRecords && TurnOffExperimentalSwitches(switches);
}

struct SettingsRecord
{
#define QUESTCAL_SWITCH_MEMBER(member, key, value) bool member = value;
	QUESTCAL_SETTINGS_SWITCHES(QUESTCAL_SWITCH_MEMBER)
#undef QUESTCAL_SWITCH_MEMBER
	PersistedCalibrationSpeed calibrationSpeed = PersistedCalibrationSpeed::Fast;
	int motionRecorderCap = MotionRecorderCapDefault;
	std::string language;
	std::map<std::string, std::string> deviceNames;
	postprocess::Settings postProcessing;
	ChaperoneRecord chaperone;
};

inline bool ValidateChaperoneRecord(const ChaperoneRecord &record,
	bool requireCompleteOwner, std::string &why)
{
	if (!record.valid)
		return true;
	if (requireCompleteOwner && !questcal::IsCompleteChaperoneOwner(
		record.ownerTrackingSystem, record.ownerHmdSerial,
		record.worldFromDriverValid))
	{
		why = "the protected chaperone has no complete headset/universe baseline";
		return false;
	}
	if (record.worldFromDriverValid && !questcal::IsValidUniverseBaseline(
		record.worldFromDriverRotation, record.worldFromDriverTranslation))
	{
		why = "the chaperone worldFromDriver baseline is invalid";
		return false;
	}
	if (!questcal::IsValidRecordUnixTime(record.copyUnixTime))
	{
		why = "the chaperone copy_time is invalid";
		return false;
	}
	if (!questcal::IsPlausibleChaperone(record.geometry, record.standingCenter,
		record.playSpaceSize))
	{
		why = "the chaperone geometry or standing transform is invalid";
		return false;
	}
	return true;
}

inline void ParseChaperone(SettingsRecord &settings, const picojson::object &obj)
{
	if (!HasTypedValue<picojson::object>(obj, "chaperone"))
		return;

	const auto &chaperone = obj.at("chaperone").get<picojson::object>();
	ChaperoneRecord parsed;
	if (HasTypedValue<bool>(chaperone, "auto_apply"))
		parsed.autoApply = chaperone.at("auto_apply").get<bool>();
	if (HasTypedValue<std::string>(chaperone, "owner_tracking_system"))
		parsed.ownerTrackingSystem = chaperone.at("owner_tracking_system").get<std::string>();
	if (HasTypedValue<std::string>(chaperone, "owner_hmd_serial"))
		parsed.ownerHmdSerial = chaperone.at("owner_hmd_serial").get<std::string>();

	bool hasWorldRotation = HasTypedValue<picojson::array>(
		chaperone, "world_from_driver_rotation_quat");
	bool hasWorldTranslation = HasTypedValue<picojson::array>(
		chaperone, "world_from_driver_translation_meters");
	if (hasWorldRotation != hasWorldTranslation)
		throw std::runtime_error("incomplete chaperone worldFromDriver baseline");
	if (hasWorldRotation)
	{
		const auto &rotation = chaperone.at(
			"world_from_driver_rotation_quat").get<picojson::array>();
		const auto &translation = chaperone.at(
			"world_from_driver_translation_meters").get<picojson::array>();
		if (rotation.size() != 4 || translation.size() != 3)
			throw std::runtime_error("malformed chaperone worldFromDriver baseline");

		Eigen::Quaterniond baselineRotation = QuatFromArray(rotation);
		Eigen::Vector3d baselineTranslation = Vec3FromArray(translation);
		// Before normalizing: normalized() of a degenerate quaternion is NaN.
		if (!questcal::IsValidUniverseBaseline(baselineRotation, baselineTranslation))
			throw std::runtime_error("invalid chaperone worldFromDriver baseline");

		parsed.worldFromDriverRotation = baselineRotation.normalized();
		parsed.worldFromDriverTranslation = baselineTranslation;
		parsed.worldFromDriverValid = true;
	}

	// Required, unlike the optional fields above.
	for (const char *required : { "play_space_size", "standing_center", "geometry" })
		if (!HasTypedValue<picojson::array>(chaperone, required))
			throw std::runtime_error(
				std::string("chaperone is missing the array ") + required);

	LoadFloatArray(chaperone.at("play_space_size"), parsed.playSpaceSize.v, 2);
	LoadFloatArray(chaperone.at("standing_center"),
		reinterpret_cast<float *>(parsed.standingCenter.m),
		sizeof(parsed.standingCenter.m) / sizeof(float));

	auto &geometry = chaperone.at("geometry").get<picojson::array>();

	// HmdQuad_t is twelve packed floats. Reject partial or absurd payloads
	// before allocating or filling the destination buffer.
	static_assert(sizeof(vr::HmdQuad_t) == 12 * sizeof(float), "quad representation changed");
	if (!IsValidChaperoneGeometryLength(geometry.size()))
		throw std::runtime_error("chaperone geometry has invalid length");

	parsed.geometry.resize(geometry.size() / 12);
	LoadFloatArray(chaperone.at("geometry"),
		reinterpret_cast<float *>(parsed.geometry.data()), geometry.size());

	if (HasTypedValue<double>(chaperone, "copy_time"))
		parsed.copyUnixTime = GetDouble(chaperone.at("copy_time"));

	parsed.valid = true;
	std::string why;
	if (!ValidateChaperoneRecord(parsed, false, why))
		throw std::runtime_error(why);
	settings.chaperone = std::move(parsed);
}

inline void WriteChaperone(const SettingsRecord &settings, picojson::object &obj)
{
	const auto &snapshot = settings.chaperone;
	if (!snapshot.valid)
		return;

	picojson::object chaperone;
	chaperone["auto_apply"].set<bool>(snapshot.autoApply);
	chaperone["owner_tracking_system"].set<std::string>(snapshot.ownerTrackingSystem);
	chaperone["owner_hmd_serial"].set<std::string>(snapshot.ownerHmdSerial);
	if (snapshot.worldFromDriverValid)
	{
		chaperone["world_from_driver_rotation_quat"].set<picojson::array>(
			QuatArray(snapshot.worldFromDriverRotation));
		chaperone["world_from_driver_translation_meters"].set<picojson::array>(
			Vec3Array(snapshot.worldFromDriverTranslation));
	}
	chaperone["play_space_size"].set<picojson::array>(FloatArray(snapshot.playSpaceSize.v, 2));
	chaperone["standing_center"].set<picojson::array>(FloatArray(
		reinterpret_cast<const float *>(snapshot.standingCenter.m),
		sizeof(snapshot.standingCenter.m) / sizeof(float)));
	chaperone["geometry"].set<picojson::array>(FloatArray(
		reinterpret_cast<const float *>(snapshot.geometry.data()),
		(sizeof(vr::HmdQuad_t) / sizeof(float)) * snapshot.geometry.size()));
	chaperone["copy_time"].set<double>(snapshot.copyUnixTime);
	obj["chaperone"].set<picojson::object>(std::move(chaperone));
}

// The Post Processing page's settings, under "post_processing". A field of
// the wrong type refuses the record, as everywhere in it (HasTypedValue). A
// strength this build does not know is dropped, not refused: it keeps its
// default and the rest of the record still loads, as for an unknown language.
// A device entry the page cannot use is skipped, and the device lists are
// bounded on read as on write.
inline void ParsePostProcessing(SettingsRecord &settings, const picojson::object &obj)
{
	if (!HasTypedValue<picojson::object>(obj, "post_processing"))
		return;
	const auto &stored = obj.at("post_processing").get<picojson::object>();
	postprocess::Settings parsed;
	if (HasTypedValue<bool>(stored, "enabled"))
		parsed.enabled = stored.at("enabled").get<bool>();
	if (HasTypedValue<double>(stored, "one_euro"))
	{
		const double strength = GetDouble(stored.at("one_euro"));
		if (strength >= 0.0 && strength < postprocess::StrengthCount && strength == std::floor(strength))
			parsed.oneEuro = static_cast<postprocess::Strength>(static_cast<int>(strength));
	}
	if (HasTypedValue<bool>(stored, "soften_jumps"))
		parsed.softenJumps = stored.at("soften_jumps").get<bool>();
	// A record from before "Hide" has none: its jumps stay softened.
	if (HasTypedValue<bool>(stored, "hide_jumps"))
		parsed.hideJumps = stored.at("hide_jumps").get<bool>();
	if (HasTypedValue<picojson::object>(stored, "filtered"))
		for (const auto &entry : stored.at("filtered").get<picojson::object>())
			if (entry.second.is<bool>())
				postprocess::SetFiltered(parsed, entry.first, entry.second.get<bool>());
	if (HasTypedValue<picojson::object>(stored, "classic"))
		for (const auto &entry : stored.at("classic").get<picojson::object>())
		{
			if (!entry.second.is<double>())
				continue;
			const double percent = GetDouble(entry.second);
			if (percent >= 0.0 && percent <= 100.0)
				postprocess::SetClassicPercent(parsed, entry.first, static_cast<int>(std::lround(percent)));
		}
	// A record from before "Classic" had a switch has none: "Classic" was on
	// when a device had a value, and stays on.
	parsed.classicEnabled = HasTypedValue<bool>(stored, "classic_enabled")
		? stored.at("classic_enabled").get<bool>() : !parsed.classic.empty();
	settings.postProcessing = std::move(parsed);
}

inline void WritePostProcessing(const SettingsRecord &settings, picojson::object &obj)
{
	const postprocess::Settings &source = settings.postProcessing;
	if (source == postprocess::Settings())
		return;
	picojson::object stored;
	double strength = static_cast<double>(static_cast<int>(source.oneEuro));
	stored["enabled"].set<bool>(source.enabled);
	stored["one_euro"].set<double>(strength);
	stored["soften_jumps"].set<bool>(source.softenJumps);
	if (source.hideJumps)
		stored["hide_jumps"].set<bool>(source.hideJumps);
	stored["classic_enabled"].set<bool>(source.classicEnabled);
	if (!source.filtered.empty())
	{
		picojson::object filtered;
		for (const auto &entry : source.filtered)
			filtered[entry.first].set<bool>(entry.second);
		stored["filtered"].set<picojson::object>(std::move(filtered));
	}
	if (!source.classic.empty())
	{
		picojson::object classic;
		for (const auto &entry : source.classic)
		{
			double percent = static_cast<double>(entry.second);
			classic[entry.first].set<double>(percent);
		}
		stored["classic"].set<picojson::object>(std::move(classic));
	}
	obj["post_processing"].set<picojson::object>(std::move(stored));
}

inline void WriteSettings(const SettingsRecord &record,
	uint32_t persistenceRevisionValue, std::ostream &out)
{
	picojson::object settings;
	double schema = SettingsSchema;
	double calibrationSpeed = static_cast<double>(record.calibrationSpeed);
	double persistenceRevision = static_cast<double>(persistenceRevisionValue);
	settings["persistence_revision"].set<double>(persistenceRevision);
	settings["settings_version"].set<double>(schema);
#define QUESTCAL_WRITE_SWITCH(member, key, value) settings[key].set<bool>(record.member);
	QUESTCAL_SETTINGS_SWITCHES(QUESTCAL_WRITE_SWITCH)
#undef QUESTCAL_WRITE_SWITCH
	settings["calibration_speed"].set<double>(calibrationSpeed);
	double motionRecorderCap = record.motionRecorderCap;
	settings["motion_recorder_cap"].set<double>(motionRecorderCap);
	if (!record.language.empty())
		settings["language"].set<std::string>(record.language);
	if (!record.deviceNames.empty())
	{
		picojson::object names;
		for (const auto &entry : record.deviceNames)
			names[entry.first].set<std::string>(entry.second);
		settings["device_names"].set<picojson::object>(std::move(names));
	}
	WritePostProcessing(record, settings);
	WriteChaperone(record, settings);

	picojson::value value;
	value.set<picojson::object>(std::move(settings));
	// ASCII only: the registry's ANSI calls must not see a code page's lead bytes.
	out << EscapeNonAsciiJson(value.serialize(true));
}

// `writtenSchema`, when given, takes the schema the record was written at.
inline PersistedRevision ParseSettingsUnchecked(SettingsRecord &settings, std::istream &stream,
	int *writtenSchema = nullptr)
{
	picojson::value value;
	std::string err = questcal::ParseRecordJson(value, stream);
	if (!err.empty())
		throw std::runtime_error(err);
	if (!value.is<picojson::object>())
		throw std::runtime_error("settings are not an object");
	const auto &obj = value.get<picojson::object>();
	PersistedRevision revision = ReadPersistenceRevision(obj);

	int schema = 1;
	if (HasTypedValue<double>(obj, "settings_version"))
	{
		double version = GetDouble(obj.at("settings_version"));
		if (!IsValidSettingsVersion(version))
			throw std::runtime_error("invalid settings_version");
		schema = static_cast<int>(version);
	}
	if (writtenSchema)
		*writtenSchema = schema;
#define QUESTCAL_PARSE_SWITCH(member, key, value) \
	if (HasTypedValue<bool>(obj, key)) \
		settings.member = obj.at(key).get<bool>();
	QUESTCAL_SETTINGS_SWITCHES(QUESTCAL_PARSE_SWITCH)
#undef QUESTCAL_PARSE_SWITCH
	// A code this build does not know is dropped, not refused: it reads as
	// "follow Windows", and the rest of the record still loads.
	if (HasTypedValue<std::string>(obj, "language"))
	{
		const std::string code = obj.at("language").get<std::string>();
		if (i18n::LanguageCodeIndex(code) >= 0)
			settings.language = code;
	}
	// A number that is none of the choices is dropped, as an unknown language
	// is: an optional module's preference never refuses the record.
	if (HasTypedValue<double>(obj, "motion_recorder_cap"))
	{
		const double cap = GetDouble(obj.at("motion_recorder_cap"));
		for (int choice = 0; choice < MotionRecorderCapChoices; ++choice)
			if (cap == static_cast<double>(choice))
				settings.motionRecorderCap = choice;
	}
	if (HasTypedValue<picojson::object>(obj, "device_names"))
	{
		// Bounded on read as on write: a hand-edited record cannot grow the
		// map or a name past what the UI is built for.
		for (const auto &entry : obj.at("device_names").get<picojson::object>())
		{
			if (!entry.second.is<std::string>() || entry.first.empty())
				continue;
			std::string name = entry.second.get<std::string>();
			if (name.empty() || name.size() > DeviceNameMaxBytes)
				continue;
			if (settings.deviceNames.size() >= DeviceNameMaxCount)
				break;
			settings.deviceNames[entry.first] = name;
		}
	}
	if (HasTypedValue<double>(obj, "calibration_speed"))
	{
		double speed = GetDouble(obj.at("calibration_speed"));
		if (!questcal::IsValidCalibrationSpeed(speed))
			throw std::runtime_error("invalid calibration_speed");
		settings.calibrationSpeed =
			static_cast<PersistedCalibrationSpeed>(static_cast<int>(speed));
	}
	// Absent means the defaults, as it does for a record from before the page.
	settings.postProcessing = postprocess::Settings();
	ParsePostProcessing(settings, obj);
	// Once Settings exists it is authoritative for chaperone state.  Absence
	// means deliberately unarmed, not "fall back to an old embedded snapshot".
	settings.chaperone = ChaperoneRecord();
	ParseChaperone(settings, obj);
	return revision;
}

inline PersistedRevision ParseSettings(SettingsRecord &destination, std::istream &stream,
	int *writtenSchema = nullptr)
{
    SettingsRecord parsed = destination;
    const auto revision = ParseSettingsUnchecked(parsed, stream, writtenSchema);
    destination = std::move(parsed);
    return revision;
}

} // namespace questcal
