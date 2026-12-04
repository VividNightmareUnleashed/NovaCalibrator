#pragma once

// Every sentence the Motion Recorder module shows a player, in English, in
// this one place, so that the wording can be read and changed as a whole. A
// change here is a change to the keys in lang/ja.txt and lang/it.txt
// (Tests/PoseRecordingTests.cpp fails when a string here has no entry there).
// The text follows ASD-STE100 as the rest of Nova Calibrator's does.

namespace questcal::motionrecorder::text
{

inline constexpr const char *PageTitle = "Motion Recorder";
// The tracking comparison: a link of the page, the tip on it, and the
// messages that say how a capture began and ended.
inline constexpr const char *TraceStart = "Compare tracking";
inline constexpr const char *TraceStop = "Stop comparison";
inline constexpr const char *TraceLine = "A comparison records 30 seconds of body motion from the driver, Nova Calibrator, and SteamVR in one file.";
inline constexpr const char *TraceWorking = "The comparison is active. It stops after 30 seconds.";
inline constexpr const char *TraceSaved = "The recording folder contains the comparison file.";
inline constexpr const char *TraceDriver = "The driver data is incomplete. Make sure that SteamVR uses the Nova Calibrator driver of the same version.";
inline constexpr const char *TraceLimit = "The comparison file reached its size limit.";
inline constexpr const char *TraceFailed = "The comparison failed. Make sure that SteamVR is on and that the disk has free space.";

// The row that starts and stops a recording.
inline constexpr const char *RowTitle = "Record motion";
inline constexpr const char *PrivacyLabel = "Privacy risk";
// Minutes, then GB.
inline constexpr const char *StatusPattern = "The recording is %d min long. It uses %.2f GB.";
// Minutes. While a recording of clips runs.
inline constexpr const char *OnForPattern = "The recording started %d min ago.";
// The two modes. AutomaticLine is on the card while a recording of clips
// runs. The 30 seconds are PoseRecordingLimits::clipBeforeSeconds
// (MotionRecorder.cpp checks it).
inline constexpr const char *ModeAutomatic = "Automatic";
inline constexpr const char *ModeFull = "Full";
inline constexpr const char *AutomaticLine =
	"Nova Calibrator saves a clip when a tracking problem occurs. Each clip starts 30 seconds before the problem.";
inline constexpr const char *SaveLast = "Save the last 30 seconds";
inline constexpr const char *StartButton = "Start recording";
inline constexpr const char *StopButton = "Stop recording";
inline constexpr const char *Sign = "Motion recording is on";

// The warning a player reads before a new recording starts. One entry is one
// paragraph; the sheet shows them in this order.
inline constexpr const char *const Disclaimer[] = {
	"Recording motion is very useful for debug purposes, but be aware this is akin to motion capture; all of your "
	"movements are saved exactly and can be played back.",
};
inline constexpr const char *CancelButton = "Cancel";

// The size cap.
inline constexpr const char *CapTitle = "Maximum recording size";
inline constexpr const char *CapLine =
	"One hour of recording can use 0.3 GB. When the file has this size, Nova Calibrator deletes the oldest part of "
	"the recording.";

// The file.
inline constexpr const char *OpenFolder = "Open recording folder";
inline constexpr const char *DeleteRecording = "Delete recording";
inline constexpr const char *DeleteTitle = "Delete the recording?";
inline constexpr const char *DeleteLine = "Nova Calibrator moves the recording file to the Recycle Bin.";

// Playback. RecordedPattern takes a date and a time; DevicesPattern a count,
// the plural's "s" and GB.
inline constexpr const char *RecordedPattern = "Recorded %s";
inline constexpr const char *DevicesPattern = "%d device%s, %.2f GB";
inline constexpr const char *ViewHint = "Drag to turn the view";
inline constexpr const char *LegendRecorded = "Recorded";
inline constexpr const char *LegendOff = "Off: nothing recorded";
inline constexpr const char *LegendLost = "Data lost";
inline constexpr const char *LegendEvent = "Event";

// What a mark in a recording says, by its name in the file
// (recording::markname, in that order).
inline constexpr const char *const MarkLines[] = {
	"You saved this clip.",
	"The headset playspace moved.",
	"A base station moved.",
	"A device lost tracking.",
	"A stationary device changed position.",
	"A device got tracking again in a different position.",
	"Continuous calibration stopped.",
	"Continuous calibration aligned the trackers again.",
};
inline constexpr const char *Live = "Live";
inline constexpr const char *LiveLine = "Nova Calibrator records now. Stop the recording to play it.";
inline constexpr const char *Reading = "Nova Calibrator reads the recording.";
inline constexpr const char *NoRecordingTitle = "No recording";
inline constexpr const char *NoRecordingLine = "Start a recording. Then you can play it here.";
inline constexpr const char *BadFileTitle = "Nova Calibrator cannot read the recording";
inline constexpr const char *BadFileLine = "The recording file is damaged. Delete the recording or start a new recording.";
inline constexpr const char *NoSamplesLine = "The last recording is empty. Start a new recording.";
inline constexpr const char *CutShortLine = "Nova Calibrator stopped during this recording. The end of the recording can be missing.";

// What a recorded device is called beside its dot.
inline constexpr const char *const DeviceNames[] = {
	"Headset", "Left hand", "Right hand", "Waist", "Chest", "Left foot", "Right foot", "Left knee", "Right knee",
	"Left elbow", "Right elbow", "Left shoulder", "Right shoulder", "Tracker", "Controller",
};

// Messages. The two that end in a path are the start of a sentence: the path
// follows (and, after CannotCreateIn, a period).
inline constexpr const char *SavedTo = "Nova Calibrator saved the recording to ";
inline constexpr const char *CannotCreateIn = "Nova Calibrator could not create the recording file in ";
inline constexpr const char *StoppedAtCap = "Nova Calibrator could not delete the oldest part of the recording. The recording stopped.";
inline constexpr const char *StoppedDiskFull =
	"The recording stopped because the disk is almost full. Delete files from the disk to make space.";
inline constexpr const char *WriteFailed =
	"Nova Calibrator could not write to the recording file. The recording stopped.";
inline constexpr const char *DiskTooFull =
	"Nova Calibrator did not start the recording. The disk must have more than 4 GB of free space.";
inline constexpr const char *NoData = "Nova Calibrator did not save a recording because it received no data.";
inline constexpr const char *NoClips = "No tracking problem occurred. Nova Calibrator saved no clip.";
inline constexpr const char *Deleted = "Nova Calibrator moved the recording to the Recycle Bin.";
inline constexpr const char *CannotDelete = "Nova Calibrator could not delete the recording file.";

// Every string above that is shown as it stands, for the test that each has a
// translation. The warning's paragraphs, the device names, the
// patterns and the two sentences that end in a path are checked beside it. A
// new string goes here.
inline constexpr const char *const Whole[] = {
	TraceStart, TraceStop, TraceLine, TraceWorking, TraceSaved, TraceDriver, TraceLimit, TraceFailed,
	PageTitle, RowTitle, PrivacyLabel, StartButton, StopButton, Sign,
	CancelButton, CapTitle, CapLine, OpenFolder, DeleteRecording, DeleteTitle, DeleteLine,
	ViewHint, LegendRecorded, LegendOff, LegendLost, Live, LiveLine, Reading, NoRecordingTitle, NoRecordingLine,
	BadFileTitle, BadFileLine, NoSamplesLine, CutShortLine, StoppedAtCap, StoppedDiskFull, WriteFailed,
	DiskTooFull, NoData, Deleted, CannotDelete, ModeAutomatic, ModeFull, AutomaticLine, SaveLast,
	LegendEvent, NoClips,
};

} // namespace questcal::motionrecorder::text
