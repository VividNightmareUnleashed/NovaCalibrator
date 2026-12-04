================================================================================
Nova Calibrator - Installation
================================================================================

CAUTION: Close Steam completely before you install or remove Nova Calibrator.
Steam locks the driver files. If you close only SteamVR, the installation can
fail.

NOTE: If SteamVR has not started on this PC before, start SteamVR one time.
Then close Steam. The installer gets the SteamVR folder from the OpenVR
runtime. The OpenVR runtime has this data only after SteamVR starts one time.

You can install Nova Calibrator in two ways: with the installer script, or
manually without scripts. The installer script is the easier procedure.


--------------------------------------------------------------------------------
OPTION 1: Install with the script (recommended)
--------------------------------------------------------------------------------

1.  Close Steam.
2.  Make sure that the Steam icon is not in the system tray.
3.  Extract all the files in this zip file to a folder, for example
    Downloads\Nova Calibrator.
4.  Do not move files out of the extracted folder.

    NOTE: "Install Nova Calibrator.cmd" starts Install.ps1. Install.ps1
    reads the "app" and "driver" folders next to it.

5.  Double-click "Install Nova Calibrator.cmd".

    NOTE: Windows can hide the end of a file name. Then the name of the file
    is "Install Nova Calibrator".

    NOTE: Windows can show a warning because the file came from the
    internet. If Windows shows "Windows protected your PC", click
    "More info". Then click "Run anyway". If Windows shows "Open File -
    Security Warning", click "Run".

6.  When Windows asks for administrator permission, click "Yes".
7.  When the installer shows "Install the Lighthouse module? [Y/N]", type Y
    or N.

    NOTE: The Lighthouse module adds a page that shows each base station and
    the Lighthouse devices that can see it. Later versions add more base
    station tools. To add or remove the module later, do this procedure
    again.

8.  When the installer shows "Install the Post Processing module? [Y/N]",
    type Y or N.

    NOTE: The Post Processing module adds a page with filters for your
    trackers. The filters decrease shake and soften jumps. To add or remove
    the module later, do this procedure again.

9.  When the installer shows "Install the Motion Recorder module? [Y/N]",
    press Y only if you need this module.

    NOTE: If you do not press Y in 10 seconds, the answer is N. If you press
    a different key, the answer is N immediately. The Motion Recorder module
    is for development and for playtests. It records how your headset,
    controllers and trackers move. A recording shows how your body moves. Do
    not install it if you are not sure that you need it. The installer shows
    this question each time that it starts. It does not use the answer from
    an earlier installation. To add or remove the module later, do this
    procedure again.

10. If the installer shows "Uninstall it and continue? [Y/N]", type Y.

    NOTE: The installer shows this question if OpenVR-SpaceCalibrator is
    installed. If two calibrators operate together, they apply the
    calibration two times.

11. Start SteamVR.

Nova Calibrator starts with SteamVR and shows in the SteamVR dashboard.

The name of Nova Calibrator was QuestCalibrator before version 1.2.0. If
QuestCalibrator is installed, Install.ps1 removes it first. Nova Calibrator
keeps your calibration and settings. It copies them the first time that it
starts.

To remove Nova Calibrator:

1.  Close Steam.
2.  Make sure that the Steam icon is not in the system tray.
3.  Double-click "Uninstall Nova Calibrator.cmd" in the extracted folder.
4.  When Windows asks for administrator permission, click "Yes".

NOTE: You can also remove "Nova Calibrator" in Windows "Settings" > "Apps".


--------------------------------------------------------------------------------
OPTION 2: Install manually (no scripts)
--------------------------------------------------------------------------------

For this procedure, you must know the SteamVR folder. The default SteamVR
folder is:

    C:\Program Files (x86)\Steam\steamapps\common\SteamVR

If Steam is on a different drive, the SteamVR folder is usually:

    <drive>\SteamLibrary\steamapps\common\SteamVR

If you use a custom Steam library folder, the SteamVR folder is:

    <that folder>\steamapps\common\SteamVR

CAUTION: Do not start NovaCalibrator.exe from the Downloads folder. The app
records its folder in SteamVR. If you move or delete that folder, SteamVR
cannot start the app.

1.  Close Steam.
2.  Make sure that the Steam icon is not in the system tray.
3.  Make a permanent folder for the app, for example
    C:\Program Files\NovaCalibrator.
4.  Copy the contents of the "app" folder in this package to the new folder.

    NOTE: The "app" folder contains NovaCalibrator.exe, openvr_api.dll,
    manifest.vrmanifest and icon.png.

5.  In the SteamVR folder, delete these folders if they are there:

        drivers\01spacecalibrator
        drivers\000spacecalibrator
        drivers\01questcalibrator

    NOTE: These folders contain the drivers of OpenVR-SpaceCalibrator and
    QuestCalibrator. QuestCalibrator is the earlier name of Nova Calibrator.
    If two calibrators operate together, they apply the calibration two
    times. Nova Calibrator keeps your QuestCalibrator calibration and
    settings.

6.  Copy the "driver\01novacalibrator" folder in this package to the
    "drivers" folder in the SteamVR folder.
7.  Make sure that these files are in the SteamVR folder:

        <SteamVR>\drivers\01novacalibrator\driver.vrdrivermanifest
        <SteamVR>\drivers\01novacalibrator\bin\win64\driver_01novacalibrator.dll
        <SteamVR>\drivers\01novacalibrator\resources\...

8.  Open a Command Prompt in the app folder from step 3.
9.  Type this command:

        NovaCalibrator.exe -installmanifest

    NOTE: This command registers Nova Calibrator with SteamVR. Then SteamVR
    starts Nova Calibrator automatically and shows it in the dashboard.
    A message box shows the result. The result is the registered manifest
    path or the cause of the failure. Nova Calibrator is a windowed app.
    Thus, the Command Prompt does not wait for it, and text in the Command
    Prompt is not reliable. The message box shows the correct result.

    If you do not do steps 8 and 9, the driver operates. But you must start
    NovaCalibrator.exe manually each time that you use SteamVR.

10. Optional: To add the Lighthouse module, do these steps:

    a.  Open a Command Prompt as administrator.
    b.  Type this command:

            reg add HKLM\Software\NovaCalibrator\Modules /v Lighthouse /t REG_DWORD /d 1 /f

11. Optional: To add the Post Processing module, do these steps:

    a.  Open a Command Prompt as administrator.
    b.  Type this command:

            reg add HKLM\Software\NovaCalibrator\Modules /v PostProcessing /t REG_DWORD /d 1 /f

12. Optional: To add the Motion Recorder module, do these steps:

    a.  Open a Command Prompt as administrator.
    b.  Type this command:

            reg add HKLM\Software\NovaCalibrator\Modules /v MotionRecorder /t REG_DWORD /d 1 /f

    NOTE: The Motion Recorder module is for development and for playtests.
    It records how your headset, controllers and trackers move. A recording
    shows how your body moves. Do not add it if you are not sure that you
    need it.

13. Start SteamVR.

To remove a manual installation:

CAUTION: Do steps 3 and 4 before you delete files. The command in step 4
finds the SteamVR registration through the manifest file next to
NovaCalibrator.exe.

1.  Close Steam.
2.  Make sure that the Steam icon is not in the system tray.
3.  Open a Command Prompt in the app folder.
4.  Type this command:

        NovaCalibrator.exe -removemanifest

5.  Delete the <SteamVR>\drivers\01novacalibrator folder.
6.  Delete the app folder.
7.  If you added a module, do these steps:

    a.  Open a Command Prompt as administrator.
    b.  Type this command:

            reg delete HKLM\Software\NovaCalibrator /f


--------------------------------------------------------------------------------
Notes
--------------------------------------------------------------------------------

- NovaCalibrator.exe does not have a code signature. Thus, Windows
  SmartScreen can show a warning for it. This is normal. To start the app,
  click "More info". Then click "Run anyway".
- "Install Nova Calibrator.cmd" and "Uninstall Nova Calibrator.cmd" start
  the scripts with Windows PowerShell. Windows has a policy that can prevent
  scripts. The two files tell Windows PowerShell to ignore this policy for
  that one start. They do not change the policy of your PC.
- If the installer shows "running scripts is disabled on this system", an
  administrator of the PC set the policy and the installer script cannot
  start. Use OPTION 2.
- Nova Calibrator needs the SteamVR option for multiple drivers. The app sets
  this option to on each time that it starts. Thus, the two installation
  procedures give the same result. The installer script also sets the option
  before the first start. Removal does not set the option to off, because
  other OpenVR tools also need it.
================================================================================
