# Nova Calibrator install packages

`build-package.ps1` builds the **zip package**: `Install.ps1` and
`Uninstall.ps1`, the `Install Nova Calibrator.cmd` and `Uninstall Nova Calibrator.cmd`
that start them, and the build outputs. It is the only distribution; the earlier
NSIS installer was dropped, since unsigned NSIS stubs trip Defender's Wacatac
heuristic.

There is also a **test channel**: `build-test-package.ps1` stages the same
package into `test-out\` (never `out\`), named
`NovaCalibrator-TEST-<version>-<commit>-src<source hash>-<timestamp>.zip`, so
several test builds of unpushed or uncommitted trees can coexist, none of them
can clobber (or be mistaken for) a GitHub Release artifact, and the zip's name
records exactly which tracked, non-ignored source state it was built from. Every
test package performs a full rebuild and includes `BUILD-INFO.txt` with the
complete source-state SHA-256, commit, timestamp, and built-binary hashes.
Install and uninstall work identically to the release package; only the
packaging differs.

A player starts `Install Nova Calibrator.cmd`, not the script. Windows refuses a script that is
started directly when the PC's execution policy is `Restricted`, which is the
default, and the **Run with PowerShell** menu entry no longer sets the policy
aside. The launcher passes `-ExecutionPolicy Bypass` for that one start, as the
scripts do when they start again with administrator permission. Only a policy
set by Group Policy still stops it; the manual procedure in
`README-INSTALL.txt` is for that PC. The launchers have their own names because
Windows can hide file extensions, and a launcher called `Install.cmd` would then
show beside `Install.ps1` as a second file called "Install".

`Install.ps1` still removes installations made by the old NSIS installer before
upgrading, including a registered custom location whose final directory is
Nova Calibrator.

`build-package.ps1` reads the version from the built `NovaCalibrator.exe`'s
version resource, which comes from `common/Version.h`, the single source of
truth.

## Testing the installer

`test-filesystem-policy.ps1`, `test-update-helper.ps1` and
`test-conflict-removal.ps1` test the filesystem policy, the update helper
embedded in `Overlay/Updater.cpp` and the installer's conflict removal. None of
them installs anything; run them in Windows PowerShell, which the installer and
the updater use (the filesystem policy test creates a symbolic link, so it needs
an elevated shell). `tools/fake-openvr-runtime/test-install.ps1` installs,
upgrades and uninstalls a package for real against a fake OpenVR runtime, so it
runs only on a disposable machine. The validation workflow runs all four on every
push, the last on the push's own package, upgrading from the newest published
release; the release workflow runs the install test again on each draft.

## Calling the app from a script

`NovaCalibrator.exe` is a **GUI-subsystem binary**. Two consequences:

- PowerShell's `&` does not wait for it and `$LASTEXITCODE` is meaningless.
  Use `Start-Process -Wait -PassThru` and read `.ExitCode`.
- Pass `-noui` alongside `-installmanifest` / `-removemanifest` /
  `-activatemultipledrivers` / `-openvrpath`. Without it the app reports its
  result in a message box (which is what a manual installer needs) and a
  scripted install would block on it.

Always set the working directory to the install folder as well. The app resolves
`manifest.vrmanifest` next to its own executable, but the installer scripts keep
to that convention.

**Steam must be fully closed** before install or uninstall: `steam.exe` itself
locks OpenVR driver DLLs, not just the VR processes.

The scripts here are tracked; `out\` and `test-out\` are gitignored. Official
packages are built by the release workflow, or locally by `release.ps1`, and
published as draft releases (see `docs/releasing.md`). `sign-package.ps1` signs
a package with the release key, which installed copies check before they
update, and `virustotal-scan.ps1` scans it on VirusTotal for the release notes.
