# Modules

Most people install Nova Calibrator for the classic space calibrator, with
its improvements. Features the original calibrator never had, and that a
player may not want, ship as optional modules: the installer asks about each
one, and a plain install leaves them out.

A module is part of the same executable. It is not loaded or left out at
build time; the installer records which ones the player chose and the
overlay only turns on what was chosen.

## The modules

| Module | Status | What it controls |
| --- | --- | --- |
| Lighthouse | optional | Base station tools. So far one: the Lighthouse tab, each base station and which lighthouse devices see it (`docs/lighthouse-visibility.md`). More are planned. |
| Post Processing | optional | The Post Processing tab and the pose filters it sets in the driver: "One Euro", "Soften jumps" and "Classic" (`Overlay/PostProcessing.h`, `Driver/PoseFilter.h`). Without the module the driver is asked for no filter. |
| Motion Recorder | optional | For development and playtests. Its page records the driver's pose samples to one file (`docs/recording-format.md`) while the player has a recording on, as clips around tracking problems ("Automatic") or all of them ("Full"), and plays that file back. A recording shows how the player's body moves. |

What a module does not control stays core. Reading SteamVR's lighthouse
log, its session log lines, the `[base stations]` diagnostics section and
the rule that keeps a tracker's own base station changes out of the drift
evidence all run on every install, with or without the Lighthouse module:
they make calibration better whether or not the player looks at the tab.

So does the count of how often each device's tracking was limited, which the
pose stream hub keeps for every install (`PoseStreamHub::Diagnostics`): a
device is counted when its poses stay valid while its driver reports them out
of range, and again have normal tracking, with no gap in what the hub saw.
Settings → Support → Tracking quality shows it as one card for each tracked
device of the body, and the `[raw poses]` section of a diagnostics export has
the same numbers with how long the last time took and how many other devices
had normal tracking then.

## Module or core

Lighthouse is slim today and will grow, and so will any module after it.
Each new feature is sorted by one question: does it make the classic
calibrator better for someone who never asked for the module?

- **Core** if yes, and it changes nothing a classic user would notice
  beyond better calibration: shared data (the lighthouse log reader and
  `LighthouseVisibility`), rules that clean up calibration evidence, and
  diagnostics, which support needs from every install.
- **The module** if it is something the player sees or does that the
  original calibrator had not: new screens, controls, settings, overlays,
  notifications, or anything that acts on SteamVR's base stations. It
  checks `Modules::On(CalCtx.modules.<name>)` everywhere it shows up, not
  only on its tab.

Module features build on the core data; core never depends on a module.

## How a choice travels

1. `Install.ps1` asks about each module before it changes anything. On an
   upgrade the default is the previous install's choice, otherwise no.
   `-Lighthouse` and `-PostProcessing` install their module without
   asking; an `-Unattended` install gets only the modules named on its
   command line. The Motion Recorder is asked about differently, because of
   what it records: the answer is no unless the player presses Y within 10
   seconds, on an upgrade too, and no without a console to ask on.
   `-MotionRecorder` installs it without asking.
2. It records each choice as a DWORD, 1 or 0, under
   `HKLM\Software\NovaCalibrator\Modules` (values `Lighthouse`,
   `PostProcessing` and `MotionRecorder`). Running the installer again is
   how a player adds or removes a module.
3. At startup the overlay reads that key once (`ReadInstalledModules`,
   `Overlay/Modules.cpp`) into `CalCtx.modules`. A missing key or value
   means not installed. Everything a module gates asks `CalCtx.modules`.
4. `Uninstall.ps1` removes `HKLM\Software\NovaCalibrator` and the choices
   with it.

A manual install has no installer to ask; the install readme gives the
`reg add` line that turns a module on.

## What the player sees

- A module's page in the sidebar is greyed out until it is installed.
  Hovering it says the module is not installed and to select it during
  installation; a module that is not built is marked "Soon" and says "Work in
  progress".
- A diagnostics export has a `[modules]` section with each module's
  status (`installed`, `not installed`, `not built`).
- The preview never reads the registry: the Lighthouse and Post Processing
  modules are on, as the design draws the sidebar, and the Motion Recorder
  module is on only in the `-uipreview-recorder` screens.

## Post Processing

The filters are `Driver/PoseFilter.h`, which says what each one stands on and
what it was measured against; `Overlay/PostProcessing.h` is the player's
choice of them. "One Euro" smooths a device's position and rotation, and the
velocity that goes out with them: the runtime and the game carry the pose
forward by it, so its noise is on the screen as much as the pose's. The turn
rate goes out as it came. "Jumps" does three things to a device the player
picked, all to its position as its own driver made it, in one of two ways:
"Soften" keeps the pose near the device, and "Hide" lets a jump out so that
it is not seen (`protocol::ReleaseSoften`, `ReleaseHide`). The pose ring,
the recordings and the calibration get the pose as it came.

The filters work in the space the device's driver reports its poses in. A
lighthouse device can take another base station for its own from one pose to
the next: its space is then another one, meters away, and the device is where
it was in the room. The filter's state goes over to the new space with it
(`driverfilter::FollowSpace`, `posefilter::ChangeSpace`), so the smoothed pose
and what is held carry on from where they were. When SteamVR places a base
station again, the space moves under a device that stays where it was in it,
and the state stays as it is. Which of the two a change is, the device's own
two poses say: it is the one the device moved less in, by what its velocities
do not account for. Without this, on a recorded session a tracker was shown
0.56 to 1.5 m from its place for 1 to 12 ms, four times in 107 minutes.

- A correction the driver makes with no new pose time is held, 2 cm of it at
  the most.
- A step that is a tracker's or controller's own is held, 8 cm of it with
  "Soften" and all of it with "Hide": one of up to
  15 cm that its velocities do not account for, made while its driver's space
  stayed where it was and at least two devices of its own tracking system
  within 1.25 m were steady (`ServerTrackedDeviceProvider::SteppedAlone`). It
  counts on a repeated pose time over 2 cm and on a new one over 8 mm,
  whatever the tracking result at its two ends: SteamVR's lighthouse driver
  reports a device that lost its base stations for a moment as "calibrating
  in progress", and corrections as large come in normal tracking. With
  "Hide", several such steps one after another are held to 15 cm in all;
  "Soften" gives the larger hold once, and again a fifth of a second later at
  the earliest. A peer is steady
  when its reported velocities account for its own way to within 1.5 cm, so
  the devices of a player who moves are steady, and one that steps itself or
  loses tracking is not. A peer that does so in the next 25 ms takes the
  larger hold back, over about 10 ms ("Soften") or 30 ms ("Hide"). Peers that could not be asked do
  neither.
- A step on a new pose time that the velocities reported at its two ends do
  not account for is held, up to 4 cm. This acts
  only on a stream whose velocities have accounted for its movement
  (`posefilter::TrustedVelocities`), on poses at most 27 ms apart, and across
  limited tracking only for a step that is the device's own (above).
  A jump that goes against what is held takes it back on any stream, even
  where nothing new would be held (velocities that are not trusted, limited
  tracking at one end, poses that arrived far apart, a step of more than
  8 cm). A held jump counts against the stream's velocities and can take
  them under the trusted share, and tracking can be limited when the driver
  undoes the jump: in both cases the pose would otherwise stay on the far
  side of the device by what is still held.

What is held goes out with time whatever the stream does next. With "Soften"
a correction goes out over a tenth of a second, a jump on a new pose time
over 25 ms, and the part of an own step over 2 cm over 45 ms. With "Hide" it
goes out so that it is not seen (`posefilter::ReleaseFloorSpeed`). A few
millimeters go out within a tenth of a second. More goes out at a speed that comes in over a tenth of a
second and grows with how much is held and with the device's own reported
speed: a device at rest gives 8 cm back in a little over a second, a hand
that moves at a meter a second in about a fifth of one. Replayed on a recorded
session of 85 minutes with eight devices, one-pose steps over 1 cm fall from
207 to 93 and steps over 2 cm from 126 to 54 against the release over a tenth
of a second with an 8 cm hold; a device is then more than 2 cm from where its
driver has it for 53 s of the session where it was 13 s, 1.4 s at the longest.

"Hide" also watches a device's first poses after a silence
(`ServerTrackedDeviceProvider::HideTrackingReturn`), which the rules above let
out: a step over 15 cm is never held, and the filter starts again after a
quarter of a second without a pose. One recorded controller came back after
660 ms 1.4 m from its place, was 1.9 m from there 74 microseconds later on the
same pose time, and went on stepping for 91 ms before it was back. After 0.1
to 2 s without a valid pose the device is watched for a tenth of a second, and
for as long after that as its tracking is limited. A pose with normal tracking
that is then more than 15 cm from the pose before it, beyond what the reported
speed covers, keeps the position where it was shown. It stays until no such
step has come for a tenth of a second, half a second at the most, and then
goes to the filter's pose over 0.15 to 0.45 s, longer for a longer way. A
return after more than 2 s is followed as it comes: the place from before says
nothing of where the device is, and 13 recorded returns after 4 to 18 s were
right from their first pose. The orientation is not held: on the recorded
returns the one a device came back with was the one it kept. A device that
comes back in another driver space is not held either. Replayed on four
recorded sessions (356 minutes, eight devices) this holds 18 returns, and the
largest step between two poses of the three devices with wrong positions goes
from 1.87 m to 17 cm, from 1.23 m to 37 cm and from 72 cm to 14 cm.

A pose time that stands for 50 ms while poses keep coming is no clock, and
the stream is read by its capture time from then on, which ends the first two
rules for it. A lighthouse device whose data is late does that for a moment
(recorded for 105 to 127 ms, on five devices of eight within an hour), so the
stream gets its pose time back once that has moved for a tenth of a second
(`posefilter::PoseTimeProofSeconds`).

## The Motion Recorder

Everything of it is gated on `Modules::On(CalCtx.modules.motionRecorder)`:
without the module the overlay makes no recorder thread, opens no file and
shows only the greyed-out page link. With it, nothing is recorded until the
player presses "Start recording" on the page and reads the warning; the
choice is not a setting, so no recording runs when Nova Calibrator starts.

- `Overlay/PoseRecorder.h` is one more consumer of the pose stream hub, on
  its own thread: a slow disk delays neither the hub nor the window, and
  samples it cannot fetch in time are a gap record. There is one recording,
  `%LOCALAPPDATA%\NovaCalibrator\recordings\NovaCalibrator-recording.novapose`.
  A stop closes it with a pause record and the next start goes on in it; a new
  recording replaces it when its first sample is written. Nothing published
  while the recorder is off reaches the file. The file names no hardware: a
  device has a label made up for the recording in place of its serial number.
- The player picks one of two modes beside the start button, "Automatic"
  unless they pick the other. "Full" writes every sample. "Automatic" writes
  nothing until something is marked: the last 30 seconds wait in the
  recorder's memory, a mark writes them as the start of a clip, and the clip
  ends 10 seconds after its last mark (`PoseRecordingLimits::clips`). "Save
  the last 30 seconds" on the page is the player's own mark. In both modes a
  mark is a record at its moment, which the playback shows on its timeline.
- `Overlay/RecordingTriggers.h` decides what is marked, from what Nova
  Calibrator's monitors already count (a universe jump, a move of the
  lighthouse frame, a device that slid or came out of a loss somewhere else,
  continuous calibration stopped or aligned again) and from SteamVR's poses (a
  device that had tracking for two seconds and lost it). `MotionRecorder.cpp`
  shows it those numbers once a tick while a recording runs; nothing in the
  calibration code calls the recorder.
- The samples stay as the driver made them. `MotionRecorder.cpp` gives the
  recorder the calibration in use once a second and each device's own frame
  correction on every tick, and the recorder writes a record when one changes
  and at each start (`docs/recording-format.md`, kinds 8 and 13). The playback
  applies both, so a device is shown where the calibration puts it, also
  after SteamVR placed a base station again.
- `Overlay/RecordingPlayback.h` reads the file once on its own thread to find
  its stretches, losses and record positions, then reads only the span around
  the moment shown. The file is untrusted input (fuzz target `recording`).
  A device is shown where it was at its pose time, between two poses of
  normal tracking at most 35 ms apart whose reported motion agrees. A ring
  marks a device whose driver reports a position without normal tracking;
  its trail goes on. No pose is made up across a recorded gap or a change of
  the tracking state.
- `Overlay/SceneView.h` draws the devices as a 3D picture into a texture of
  its own: SteamVR's render model for each device at its position and
  orientation, a plain shape where SteamVR has no model, and a floor grid. The
  page turns its camera by a drag and moves it by the wheel. A model's name
  comes from the recording, so only a plain name is given to SteamVR.
- `Overlay/MotionRecorder.h` is the module's side of the overlay,
  `Overlay/UiMotionRecorder.cpp` its page, its two dialogs and the sign in the
  sidebar while a recording runs. Every sentence is in
  `Overlay/MotionRecorderText.h`.
- At the size cap (1, 5 or 20 GB, picked on the page) the recorder drops the
  oldest part of the file and goes on (`PoseRecordingLimits::keepNewest`;
  `docs/recording-format.md`, "The size cap"). A drive with less than 4 GB
  free ends the recording.
- The mode and the size cap are saved settings (`motion_recorder_full` and
  `motion_recorder_cap` in the settings record). Whether a recording runs is
  never saved.
- A new recording is a compact one (format version 2 of
  `docs/recording-format.md`: position to a micrometer, rotation to a
  microradian, a Quest headset's numbers bit for bit; about 0.17 GB an hour
  for nine devices). With `"motion_recorder_raw": true` in the settings
  record it keeps every sample as the driver sent it (format version 1, about
  2.5 GB an hour). No screen has a control for it. A recording that goes on
  after a stop stays in the format it began in, and
  `tools/novapose-convert.cpp` writes a recording again in the other one.
- "Compare tracking" on the page is apart from the recording: it captures up
  to 30 seconds of each device's pose as it reaches the driver, as the driver
  sends it on and as SteamVR gives it to applications, in one
  `Tracking-stages-*.novatrace` in the recording folder
  (`Overlay/TrackingTrace.h`, [the format and its reader](tracking-trace.md)).
  The folder keeps the five newest; a capture that fails leaves no file.

## Adding a module

1. A `ModuleStatus` field in `questcal::Modules` (`Overlay/Modules.h`),
   `NotBuilt` until it ships.
2. Read its registry value in `ReadInstalledModules`.
3. Gate what it owns on `Modules::On(CalCtx.modules.<name>)`; a page gets a
   `Page` value (`Overlay/UiInternal.h`) and a `ui::NavRow` in `BuildSidebar`
   (`Overlay/UserInterface.cpp`) with its not-installed tooltip, translated in
   every table.
4. A question and a switch in `Install.ps1`, a line in the install readme,
   a line in the `[modules]` diagnostics section, and a row above.
