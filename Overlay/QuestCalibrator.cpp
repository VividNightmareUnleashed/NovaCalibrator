#include "stdafx.h"
#include "Calibration.h"
#include "Configuration.h"
#include "Diagnostics.h"
#include "Localization.h"
#include "MotionRecorder.h"
#include "Updater.h"
#include "UiKit.h"
#include "UserInterface.h"
#include "ImGuiVRInput.h"

#include <imgui/imgui.h>
#include <imgui/backends/imgui_impl_glfw.h>
#include <imgui/backends/imgui_impl_opengl3.h>
#include <GL/gl3w.h>
#include <GLFW/glfw3.h>
#define GLFW_EXPOSE_NATIVE_WIN32
#include <GLFW/glfw3native.h>
// glfw3native.h #undefs APIENTRY expecting windows.h to redefine it, but
// windows.h is already include-guarded via stdafx.h; wWinMain needs it back.
#ifndef APIENTRY
#define APIENTRY __stdcall
#endif
#include <dwmapi.h>
#pragma comment(lib, "dwmapi.lib")
#include <windowsx.h>
#include <wincodec.h>
#pragma comment(lib, "windowscodecs.lib")
// WIN32_LEAN_AND_MEAN keeps shellapi.h out of windows.h; CommandLineToArgvW
// needs it (shell32.lib is already linked by the project).
#include <shellapi.h>
#include <tlhelp32.h>
#include <openvr.h>
#include <cstdint>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <initializer_list>
#include <map>
#include <memory>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#pragma comment(linker,"\"/manifestdependency:type='win32' \
name='Microsoft.Windows.Common-Controls' version='6.0.0.0' \
processorArchitecture='*' publicKeyToken='6595b64144ccf1df' language='*'\"")

#define OPENVR_APPLICATION_KEY "burrow.QuestCalibrator"

extern "C" __declspec(dllexport) DWORD NvOptimusEnablement = 0x00000001;
extern "C" __declspec(dllexport) DWORD AmdPowerXpressRequestHighPerformance = 0x00000001;

void GLFWErrorCallback(int error, const char* description)
{
	fprintf(stderr, "GLFW Error %d: %s\n", error, description);
}

static std::string Narrow(const std::wstring &wide);

// The window RequestApplicationExit closes, while one exists (OverlayWindow).
static GLFWwindow *glfwWindow = nullptr;
static bool dashboardOwnsInput = false;
static vr::VROverlayHandle_t overlayMainHandle = 0, overlayThumbnailHandle = 0;
// Set when the app closes its own window (to run the update installer), so the
// exit does not count as the player closing it.
static bool applicationExitRequested = false;

void RequestApplicationExit()
{
	applicationExitRequested = true;
	if (glfwWindow)
		glfwSetWindowShouldClose(glfwWindow, GLFW_TRUE);
}

// SteamVR's server process, held until exit so that a SteamVR that ends
// without the quit event (a crash, or vrserver ended in Task Manager) is seen:
// the OpenVR calls can then only fail, and the dashboard overlay is gone for
// good. Null in a preview, or when it was not found.
static HANDLE steamVrServer = nullptr;

// After VR_Init, so the server is running. There is one vrserver.exe; were
// there a stale one beside it, the newest is the one VR_Init reached.
static void WatchSteamVrServer()
{
	HANDLE snapshot = CreateToolhelp32Snapshot(TH32CS_SNAPPROCESS, 0);
	if (snapshot == INVALID_HANDLE_VALUE)
	{
		AppendSessionLog("could not list processes to find SteamVR's server; a SteamVR crash will not be seen");
		return;
	}
	PROCESSENTRY32W entry{};
	entry.dwSize = sizeof entry;
	ULONGLONG newestStart = 0;
	DWORD serverId = 0;
	for (BOOL more = Process32FirstW(snapshot, &entry); more; more = Process32NextW(snapshot, &entry))
	{
		if (_wcsicmp(entry.szExeFile, L"vrserver.exe") != 0)
			continue;
		HANDLE process = OpenProcess(SYNCHRONIZE | PROCESS_QUERY_LIMITED_INFORMATION, FALSE, entry.th32ProcessID);
		if (!process)
			continue;
		FILETIME created{}, exited{}, kernel{}, user{};
		const ULONGLONG start = GetProcessTimes(process, &created, &exited, &kernel, &user)
			? (static_cast<ULONGLONG>(created.dwHighDateTime) << 32) | created.dwLowDateTime : 0;
		if (!steamVrServer || start > newestStart)
		{
			if (steamVrServer)
				CloseHandle(steamVrServer);
			steamVrServer = process;
			newestStart = start;
			serverId = entry.th32ProcessID;
		}
		else
			CloseHandle(process);
	}
	CloseHandle(snapshot);
	AppendSessionLog(steamVrServer
		? "watching SteamVR's server process " + std::to_string(serverId)
		: std::string("could not open SteamVR's server process; a SteamVR crash will not be seen"));
}

static bool SteamVrServerEnded()
{
	return steamVrServer && WaitForSingleObject(steamVrServer, 0) == WAIT_OBJECT_0;
}

// The runtime a diagnostics file may still ask, or null once SteamVR is gone.
static vr::IVRSystem *LiveSystem()
{
	return SteamVrServerEnded() ? nullptr : vr::VRSystem();
}

// The calibration layer's toast sink. The handle is read at call time; a zero
// handle (no overlay) means log only.
static void ShowVRToast(const char *message)
{
	if (overlayMainHandle && vr::VRNotifications())
	{
		vr::VRNotificationId notifId = 0;
		vr::VRNotifications()->CreateNotification(
			overlayMainHandle, 0, vr::EVRNotificationType_Transient,
			questcal::i18n::Tr(std::string(message)).c_str(),
			vr::EVRNotificationStyle_Application, nullptr, &notifId);
	}
}

// Directory containing NovaCalibrator.exe, in UTF-8 as the OpenVR APIs expect.
// Everything loaded or registered by path sits next to the executable, never
// the working directory: installers, shortcuts and SteamVR auto-launch start
// us elsewhere, and a wrong manifest path fails silently.
static std::string appDir;

// False is fatal: there is no usable fallback directory.
static bool ResolveAppDir()
{
	std::vector<wchar_t> wide(MAX_PATH);
	for (;;)
	{
		DWORD len = GetModuleFileNameW(nullptr, wide.data(), static_cast<DWORD>(wide.size()));
		if (len == 0)
			return false;
		if (len < wide.size())
			break;
		// A result the size of the buffer means truncation; retry larger.
		if (wide.size() >= 32768)
			return false;   // longer than any addressable NT path
		wide.resize(wide.size() * 2);
	}

	wchar_t *lastSlash = wcsrchr(wide.data(), L'\\');
	if (!lastSlash)
		return false;
	*lastSlash = L'\0';

	appDir = Narrow(wide.data());
	return !appDir.empty();
}

static std::string AppFile(const char *name)
{
	return appDir + "\\" + name;
}

// What the command line asks for, read without acting on it: wWinMain runs
// it, and every path, a command's or the overlay's, returns its exit code.
struct LaunchOptions
{
	enum class Command { Overlay, OpenVrPath, InstallManifest, RemoveManifest, ActivateMultipleDrivers };
	Command command = Command::Overlay;

	// Release builds are a GUI binary with no console, so the CLI commands
	// report through a message box, unless -noui is passed: the installer does,
	// so a scripted install never blocks on a modal window and reads the exit
	// code.
	bool noUi = false;

	// -frames N: render exactly N frames and return. With -uipreview (no
	// SteamVR needed) this is a UI smoke test: a crash leaves a non-zero exit
	// code.
	int frameLimit = 0;

	// -shot PATH: write the last frame's 1200x800 overlay texture to PATH as a
	// PNG, then return as -frames does (thirty frames by default, enough for
	// the tab thumb and hover fades to settle). A picture it cannot write fails
	// the run.
	std::wstring shotPath;

	// -lang CODE: show the overlay in this language for the session, whatever
	// the saved setting says, so a preview can be shot in each language.
	// -i18n-missing PATH: on exit, write the English strings the current
	// language had no translation for, one per line; a translator's checklist.
	std::string langOverride;
	std::wstring missingPath;

	// -uipreview and its variants: the overlay on fake state, without SteamVR.
	bool preview = false;
	bool previewMany = false;
	PreviewScenario previewScenario = PreviewScenario::Healthy;

	// Why the command line is refused, reported as a command's failure.
	std::string error;
};

static LaunchOptions ParseCommandLine(LPWSTR lpCmdLine);
static int RunCommand(const LaunchOptions &options);
static int CliFinish(const LaunchOptions &options, const std::string &message, bool isError);

static void CliReport(bool noUi, const char *message, bool isError)
{
	if (isError)
		fprintf(stderr, "%s\n", message);
	else
		printf("%s\n", message);

	if (noUi)
		return;

	MessageBoxA(nullptr, message, "Nova Calibrator",
		MB_OK | (isError ? MB_ICONERROR : MB_ICONINFORMATION));
}

struct ManifestInstallResult
{
	bool success = false;
	bool changed = false;
	std::string message;
};

// One rollback-safe registration path for the installer and for startup
// self-repair. OpenVR rejects duplicate application keys, so replacement must
// temporarily remove the old manifest; every failure after that restores it.
//
// Auto-launch is the user's setting once registered: only the installer
// (`forceAutoLaunch`) and a first-ever registration turn it on, and a moved
// install carries the previous choice across.
static ManifestInstallResult EnsureManifestRegistration(bool forceAutoLaunch)
{
	ManifestInstallResult result;
	const std::string manifestPath = AppFile("manifest.vrmanifest");
	std::error_code fileError;
	if (!std::filesystem::is_regular_file(std::filesystem::u8path(manifestPath), fileError))
	{
		result.message = "Nova Calibrator's application manifest is missing. The existing SteamVR registration was left unchanged.\n\n" + manifestPath;
		return result;
	}

	std::string oldManifest;
	bool oldAutoLaunch = false;
	if (vr::VRApplications()->IsApplicationInstalled(OPENVR_APPLICATION_KEY))
	{
		oldAutoLaunch = vr::VRApplications()->GetApplicationAutoLaunch(
			OPENVR_APPLICATION_KEY);
		char oldDirectory[MAX_PATH] = {};
		auto error = vr::VRApplicationError_None;
		vr::VRApplications()->GetApplicationPropertyString(OPENVR_APPLICATION_KEY,
			vr::VRApplicationProperty_WorkingDirectory_String, oldDirectory,
			MAX_PATH, &error);
		if (error != vr::VRApplicationError_None)
		{
			result.message = "Couldn't find the previously registered Nova Calibrator manifest. The old registration was left unchanged.\n\n" +
				std::string(vr::VRApplications()->GetApplicationsErrorNameFromEnum(error));
			return result;
		}
		oldManifest = std::string(oldDirectory) + "\\manifest.vrmanifest";
	}

	const bool replacing = !oldManifest.empty() &&
		_stricmp(oldManifest.c_str(), manifestPath.c_str()) != 0;
	const bool adding = replacing || oldManifest.empty();
	auto restoreOld = [&]()
	{
		if (oldManifest.empty())
			return true;
		auto error = vr::VRApplications()->AddApplicationManifest(oldManifest.c_str());
		return error == vr::VRApplicationError_None &&
			vr::VRApplications()->SetApplicationAutoLaunch(
				OPENVR_APPLICATION_KEY, oldAutoLaunch) == vr::VRApplicationError_None;
	};
	auto failed = [&](const std::string &message, bool restore)
	{
		result.message = message;
		if (restore)
			result.message += restoreOld()
				? "\n\nThe previous registration was restored."
				: "\n\nSteamVR also refused to restore the previous registration.";
		return result;
	};

	if (replacing)
	{
		auto error = vr::VRApplications()->RemoveApplicationManifest(oldManifest.c_str());
		if (error != vr::VRApplicationError_None)
			return failed("Couldn't remove the previously registered Nova Calibrator manifest. The old registration was left unchanged.\n\n" + oldManifest + "\n\n" +
				vr::VRApplications()->GetApplicationsErrorNameFromEnum(error), false);
	}

	if (adding)
	{
		auto error = vr::VRApplications()->AddApplicationManifest(manifestPath.c_str());
		if (error != vr::VRApplicationError_None)
			return failed("Couldn't register Nova Calibrator with SteamVR.\n\n" +
				manifestPath + "\n\n" +
				vr::VRApplications()->GetApplicationsErrorNameFromEnum(error), replacing);
	}

	// A freshly added manifest gets its auto-launch set explicitly: on for a
	// first registration, the carried-over choice for a moved install. An
	// existing registration is only touched when the installer asks.
	const bool wantAutoLaunch = forceAutoLaunch || oldManifest.empty() || oldAutoLaunch;
	const bool settingAutoLaunch = adding || (forceAutoLaunch && !oldAutoLaunch);
	if (settingAutoLaunch)
	{
		auto error = vr::VRApplications()->SetApplicationAutoLaunch(
			OPENVR_APPLICATION_KEY, wantAutoLaunch);
		if (error != vr::VRApplicationError_None)
		{
			if (adding)
				vr::VRApplications()->RemoveApplicationManifest(manifestPath.c_str());
			return failed("SteamVR couldn't set Nova Calibrator to start automatically.\n\n" +
				std::string(vr::VRApplications()->GetApplicationsErrorNameFromEnum(error)),
				replacing);
		}
	}

	result.success = true;
	result.changed = adding || (settingAutoLaunch && wantAutoLaunch != oldAutoLaunch);
	result.message = "Nova Calibrator registered with SteamVR.\n\n" + manifestPath;
	return result;
}

// A font file in Windows' Fonts folder, read whole once and kept for the
// life of the process (the font atlas reads it); empty when it is missing.
static const std::vector<char> &WindowsFontFile(const wchar_t *name)
{
	static std::map<std::wstring, std::vector<char>> files;
	if (const auto found = files.find(name); found != files.end())
		return found->second;
	std::vector<char> &data = files[name];
	wchar_t windows[MAX_PATH] = {};
	const UINT len = GetWindowsDirectoryW(windows, MAX_PATH);
	if (len == 0 || len >= MAX_PATH)
		return data;
	std::error_code ec;
	const std::filesystem::path path = std::filesystem::path(windows) / L"Fonts" / name;
	const auto size = std::filesystem::file_size(path, ec);
	if (ec || size == 0 || size > 64u * 1024u * 1024u)
		return data;
	std::ifstream in(path, std::ios::binary);
	data.resize(static_cast<size_t>(size));
	if (!in.read(data.data(), static_cast<std::streamsize>(size)))
		data.clear();
	return data;
}

// The face's ascent-to-descent span over its em, from its hhea and head
// tables: the measure ImGui sizes a font by. Zero when the data holds no such
// face, so a missing face is never handed to the font atlas.
static float FontFaceSpan(const std::vector<char> &data, int face)
{
	const auto u16 = [&](size_t at) -> int {
		return at + 2 <= data.size()
			? (static_cast<unsigned char>(data[at]) << 8) | static_cast<unsigned char>(data[at + 1]) : -1;
	};
	const auto u32 = [&](size_t at) -> long long {
		const int hi = u16(at), lo = u16(at + 2);
		return hi < 0 || lo < 0 ? -1 : (static_cast<long long>(hi) << 16) | lo;
	};
	long long offset = 0;
	if (u32(0) == 0x74746366)   // "ttcf": a collection
	{
		if (face < 0 || face >= u32(8))
			return 0.0f;
		offset = u32(12 + 4 * static_cast<size_t>(face));
	}
	else if (face != 0)
		return 0.0f;
	if (offset < 0)
		return 0.0f;
	const int tables = u16(static_cast<size_t>(offset) + 4);
	int unitsPerEm = 0, ascent = 0, descent = 0;
	bool head = false, hhea = false;
	for (int i = 0; i < tables; ++i)
	{
		const size_t record = static_cast<size_t>(offset) + 12 + 16 * static_cast<size_t>(i);
		const long long tag = u32(record), at = u32(record + 8);
		if (tag < 0 || at < 0)
			return 0.0f;
		if (tag == 0x68656164)   // "head"
		{
			unitsPerEm = u16(static_cast<size_t>(at) + 18);
			head = unitsPerEm > 0;
		}
		else if (tag == 0x68686561)   // "hhea"
		{
			ascent = static_cast<int16_t>(u16(static_cast<size_t>(at) + 4));
			descent = static_cast<int16_t>(u16(static_cast<size_t>(at) + 6));
			hhea = u16(static_cast<size_t>(at) + 6) >= 0;
		}
	}
	return head && hhea && ascent > descent ? static_cast<float>(ascent - descent) / static_cast<float>(unitsPerEm) : 0.0f;
}

// One face of a font file Windows has.
struct WindowsFace
{
	const std::vector<char> *data = nullptr;
	int index = 0;
	float span = 0.0f;
};

// The first of these faces (file, index in the collection) Windows has.
static WindowsFace FindWindowsFace(std::initializer_list<std::pair<const wchar_t *, int>> candidates)
{
	for (const auto &[name, index] : candidates)
	{
		const std::vector<char> &data = WindowsFontFile(name);
		if (const float span = FontFaceSpan(data, index); span > 0.0f)
			return { &data, index, span };
	}
	return {};
}

// Japanese is drawn from a font Windows already has rather than a bundled
// one: Yu Gothic ships with Windows 10 and 11, Meiryo and MS Gothic before it.
// Each is its family's UI face, whose kana are spaced like the letters beside
// them, at the weight nearest the Inter one it backs.
static const WindowsFace &JapaneseFace(ui::Weight weight)
{
	static const WindowsFace regular =
		FindWindowsFace({ { L"YuGothM.ttc", 1 }, { L"YuGothR.ttc", 1 }, { L"meiryo.ttc", 2 }, { L"msgothic.ttc", 1 } });
	static const WindowsFace semibold = FindWindowsFace({ { L"YuGothB.ttc", 2 }, { L"meiryob.ttc", 2 } });
	static const WindowsFace bold = FindWindowsFace({ { L"YuGothB.ttc", 1 }, { L"meiryob.ttc", 2 } });
	const WindowsFace &face = weight == ui::Weight::Bold ? bold : weight == ui::Weight::SemiBold ? semibold : regular;
	return face.data ? face : regular;
}

// An embedded resource's bytes, valid for the life of the process.
static std::pair<void *, int> EmbeddedBytes(const char *name)
{
	HRSRC resource = FindResourceA(nullptr, name, MAKEINTRESOURCEA(10));   // RT_RCDATA
	if (!resource)
		return { nullptr, 0 };
	void *bytes = LockResource(LoadResource(nullptr, resource));
	return { bytes, bytes ? static_cast<int>(SizeofResource(nullptr, resource)) : 0 };
}

// One Inter weight (Fonts.rc) with the Japanese font merged in as its
// fallback, so Japanese text (the UI's, or a tracker renamed in Japanese)
// draws. ImGui 1.92 bakes glyphs on first use and at any size, so one font
// serves every size and the merge costs nothing until a Japanese glyph is
// drawn. size only sets the font's default (LegacySize).
static ImFont *AddInterFont(ImGuiIO &io, const char *resource, float size, ui::Weight weight)
{
	const auto [data, bytes] = EmbeddedBytes(resource);
	ImFont *font = nullptr;
	if (data)
	{
		ImFontConfig config;
		config.FontDataOwnedByAtlas = false;   // read-only resource memory
		font = io.Fonts->AddFontFromMemoryTTF(data, bytes, size, &config);
	}
	if (!font)
		return io.Fonts->AddFontDefault();
	const WindowsFace &japanese = JapaneseFace(weight);
	const bool merged = japanese.data != nullptr;
	if (merged)
	{
		ImFontConfig config;
		config.MergeMode = true;
		config.FontDataOwnedByAtlas = false;   // shared by every weight
		config.FontNo = static_cast<ImU32>(japanese.index);
		// ImGui sizes each face by its ascent-to-descent span, and Yu Gothic's
		// is taller than Inter's: this sets both to the same em instead.
		config.ExtraSizeScale = japanese.span / ui::GlyphSize(1.0f);
		io.Fonts->AddFontFromMemoryTTF(const_cast<char *>(japanese.data->data()),
			static_cast<int>(japanese.data->size()), size, &config);
	}
	questcal::i18n::SetFontAvailable(questcal::i18n::Language::Japanese, merged);
	return font;
}

// The design's monospace face, for measurements and ids: Cascadia Mono, which
// Windows 11 has, or Consolas before it. Sized to Inter's em like the Japanese
// fallback; null when Windows has neither, and Inter sets that text.
static ImFont *AddMonoFont(ImGuiIO &io, float size)
{
	const WindowsFace face = FindWindowsFace({ { L"CascadiaMono.ttf", 0 }, { L"consola.ttf", 0 } });
	if (!face.data)
		return nullptr;
	ImFontConfig config;
	config.FontDataOwnedByAtlas = false;   // the cached file
	config.ExtraSizeScale = face.span / ui::GlyphSize(1.0f);
	return io.Fonts->AddFontFromMemoryTTF(const_cast<char *>(face.data->data()), static_cast<int>(face.data->size()),
		size, &config);
}

// The overlay texture's size: what SteamVR shows, what the UI lays out for and
// what -shot writes.
static constexpr int OverlayWidth = 1200;
static constexpr int OverlayHeight = 800;

// GLFW, the window, ImGui and the overlay texture each undo their own start
// when destroyed, so every exit releases exactly what was made. wWinMain holds
// them and decides when each goes.

// GLFW itself, for the process's one window.
struct GlfwLibrary
{
	const bool initialized = glfwInit() == GLFW_TRUE;

	GlfwLibrary() = default;
	GlfwLibrary(const GlfwLibrary &) = delete;
	GlfwLibrary &operator=(const GlfwLibrary &) = delete;
	~GlfwLibrary()
	{
		if (initialized)
			glfwTerminate();
	}
};

// The window's own title bar (BuildTitleBar draws it). The whole window is
// client area, so Windows keeps the frame's shadow, rounded corners and
// snapping without drawing a caption; this procedure, ahead of GLFW's, says
// where the bar is and runs its two buttons. Windows' hit codes for them keep
// the bar working while a sheet's modal popup holds ImGui's input.
static WNDPROC glfwWindowProc = nullptr;
static TitleBarState titleBar;
static bool trackingTitleBarLeave = false;

static TitleBarButton TitleBarButtonAt(WPARAM hit)
{
	return hit == HTMINBUTTON ? TitleBarButton::Minimize
		: hit == HTCLOSE ? TitleBarButton::Close : TitleBarButton::None;
}

static LRESULT CALLBACK TitleBarWindowProc(HWND hwnd, UINT message, WPARAM wParam, LPARAM lParam)
{
	switch (message)
	{
	case WM_NCCALCSIZE:
		if (wParam)
			return 0;
		break;
	case WM_NCACTIVATE:
		// -1: activation must not paint Windows' caption over the bar.
		return DefWindowProcW(hwnd, message, wParam, -1);
	case WM_NCHITTEST: {
		POINT p = { GET_X_LPARAM(lParam), GET_Y_LPARAM(lParam) };
		ScreenToClient(hwnd, &p);
		RECT client;
		GetClientRect(hwnd, &client);
		if (p.y >= TitleBarHeight)
			return HTCLIENT;
		if (p.x >= client.right - TitleBarButtonWidth)
			return HTCLOSE;
		if (p.x >= client.right - 2 * TitleBarButtonWidth)
			return HTMINBUTTON;
		return HTCAPTION;
	}
	case WM_NCMOUSEMOVE:
		if (!trackingTitleBarLeave)
		{
			TRACKMOUSEEVENT track = { sizeof track, TME_LEAVE | TME_NONCLIENT, hwnd, 0 };
			trackingTitleBarLeave = TrackMouseEvent(&track) != FALSE;
		}
		titleBar.hovered = TitleBarButtonAt(wParam);
		// Windows would draw its own button over the bar.
		if (titleBar.hovered != TitleBarButton::None)
			return 0;
		break;
	case WM_NCMOUSELEAVE:
		trackingTitleBarLeave = false;
		titleBar.hovered = titleBar.pressed = TitleBarButton::None;
		break;
	case WM_NCLBUTTONDOWN:
	case WM_NCLBUTTONDBLCLK:
		titleBar.pressed = TitleBarButtonAt(wParam);
		if (titleBar.pressed != TitleBarButton::None)
			return 0;
		break;
	case WM_NCLBUTTONUP: {
		const TitleBarButton released = TitleBarButtonAt(wParam);
		const bool clicked = released != TitleBarButton::None && released == titleBar.pressed;
		titleBar.pressed = TitleBarButton::None;
		if (clicked)
		{
			titleBar.hovered = TitleBarButton::None;
			PostMessageW(hwnd, WM_SYSCOMMAND, released == TitleBarButton::Close ? SC_CLOSE : SC_MINIMIZE, 0);
		}
		if (released != TitleBarButton::None)
			return 0;
		break;
	}
	}
	return CallWindowProcW(glfwWindowProc, hwnd, message, wParam, lParam);
}

// The overlay's window, and the OpenGL context StartContext makes current.
// Its client area is the title bar over the overlay's screen.
class OverlayWindow
{
public:
	OverlayWindow(int width, int height)
	{
		glfwWindowHint(GLFW_CONTEXT_VERSION_MAJOR, 3);
		glfwWindowHint(GLFW_CONTEXT_VERSION_MINOR, 2);
		glfwWindowHint(GLFW_OPENGL_PROFILE, GLFW_OPENGL_CORE_PROFILE);
		glfwWindowHint(GLFW_RESIZABLE, false);

		window = glfwCreateWindow(width, height, "Nova Calibrator", NULL, NULL);
		if (!window)
			throw std::runtime_error("Couldn't create the window.");
		glfwWindow = window;

		// GLFW sized the window for Windows' frame; without it the window is
		// exactly its client area.
		HWND hwnd = glfwGetWin32Window(window);
		glfwWindowProc = reinterpret_cast<WNDPROC>(
			SetWindowLongPtrW(hwnd, GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(TitleBarWindowProc)));
		SetWindowPos(hwnd, nullptr, 0, 0, width, height, SWP_NOMOVE | SWP_NOZORDER | SWP_NOACTIVATE | SWP_FRAMECHANGED);
	}
	OverlayWindow(const OverlayWindow &) = delete;
	OverlayWindow &operator=(const OverlayWindow &) = delete;
	~OverlayWindow()
	{
		glfwWindow = nullptr;
		SetWindowLongPtrW(glfwGetWin32Window(window), GWLP_WNDPROC, reinterpret_cast<LONG_PTR>(glfwWindowProc));
		glfwDestroyWindow(window);
	}

	// False when OpenGL couldn't be loaded; the window stays open.
	bool StartContext()
	{
		glfwMakeContextCurrent(window);
		glfwSwapInterval(1);
		if (gl3wInit() != 0)
			return false;

		// Dark frame and system menu on Windows 10 20H1+ (attribute 20 =
		// DWMWA_USE_IMMERSIVE_DARK_MODE).
		BOOL darkTitlebar = TRUE;
		DwmSetWindowAttribute(glfwGetWin32Window(window), 20, &darkTitlebar, sizeof darkTitlebar);
		// Without Windows' frame the window needs asking for what the frame
		// gave it: rounded corners on Windows 11 (attribute 33 =
		// DWMWA_WINDOW_CORNER_PREFERENCE, 2 = DWMWCP_ROUND) and the shadow,
		// which DWM draws for a frame that reaches into the client area.
		const int roundCorners = 2;
		DwmSetWindowAttribute(glfwGetWin32Window(window), 33, &roundCorners, sizeof roundCorners);
		const MARGINS shadowFrame = { 0, 0, 1, 0 };
		DwmExtendFrameIntoClientArea(glfwGetWin32Window(window), &shadowFrame);

		if (!g_uiPreviewMode)
			glfwIconifyWindow(window);
		else
			glfwShowWindow(window);
		return true;
	}

	GLFWwindow *Handle() const { return window; }

private:
	GLFWwindow *window = nullptr;
};

// ImGui on the overlay's window: its context, fonts and theme, and the GLFW
// and OpenGL backends, shut down in reverse by the destructor.
class ImGuiSession
{
public:
	explicit ImGuiSession(GLFWwindow *window)
	{
		ImGuiIO &io = ImGui::GetIO();
		io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
		io.ConfigFlags |= ImGuiConfigFlags_NavEnableGamepad;
		io.IniFilename = nullptr;
		ui::SetFont(ui::Weight::Regular, AddInterFont(io, "FONT_INTER_REGULAR", 17.0f, ui::Weight::Regular));
		ui::SetFont(ui::Weight::Medium, AddInterFont(io, "FONT_INTER_MEDIUM", 17.0f, ui::Weight::Medium));
		ui::SetFont(ui::Weight::SemiBold, AddInterFont(io, "FONT_INTER_SEMIBOLD", 17.0f, ui::Weight::SemiBold));
		ui::SetFont(ui::Weight::Bold, AddInterFont(io, "FONT_INTER_BOLD", 17.0f, ui::Weight::Bold));
		ui::SetFont(ui::Weight::Mono, AddMonoFont(io, 17.0f));
		// What ImGui's own widgets draw with when nothing pushes a size.
		io.FontDefault = ui::FontOf(ui::Weight::Regular);

		ImGui_ImplGlfw_InitForOpenGL(window, true);
		glfwBackendStarted = true;
		// The UI's coordinates start below the title bar. The backend keeps
		// the window as the mouse's from here on, so it never falls back to
		// the raw, unshifted cursor position; leaving the screen for the bar
		// or the desktop clears the position instead.
		ImGui_ImplGlfw_CursorEnterCallback(window, GLFW_TRUE);
		ImGui::GetIO().AddMousePosEvent(-FLT_MAX, -FLT_MAX);
		glfwSetCursorPosCallback(window, [](GLFWwindow *w, double x, double y) {
			ImGui_ImplGlfw_CursorPosCallback(w, x, y - TitleBarHeight);
		});
		glfwSetCursorEnterCallback(window, [](GLFWwindow *w, int entered) {
			if (entered)
				ImGui_ImplGlfw_CursorEnterCallback(w, entered);
			else
				ImGui::GetIO().AddMousePosEvent(-FLT_MAX, -FLT_MAX);
		});
		glfwSetWindowFocusCallback(window, [](GLFWwindow *, int focused) {
			imgui_vr::DesktopFocusEvent(focused != 0, dashboardOwnsInput);
		});
		openGLBackendStarted = ImGui_ImplOpenGL3_Init("#version 330");
		if (openGLBackendStarted)
			ApplyTheme();
	}
	ImGuiSession(const ImGuiSession &) = delete;
	ImGuiSession &operator=(const ImGuiSession &) = delete;
	~ImGuiSession()
	{
		if (openGLBackendStarted)
			ImGui_ImplOpenGL3_Shutdown();
		if (glfwBackendStarted)
			ImGui_ImplGlfw_Shutdown();
	}

	// False when the OpenGL backend could not start.
	bool Started() const { return openGLBackendStarted; }

private:
	// A member, so it is destroyed last, and even when the constructor's body
	// throws.
	struct Context
	{
		Context() { ImGui::CreateContext(); }
		~Context() { ImGui::DestroyContext(); }
	} context;
	bool glfwBackendStarted = false;
	bool openGLBackendStarted = false;
};

// The texture the UI renders into, which SteamVR shows as the overlay and
// -shot reads back, and the framebuffer object that draws into it.
class OverlayFramebuffer
{
public:
	OverlayFramebuffer(int w, int h) : width(w), height(h)
	{
		glGenTextures(1, &texture);
		glBindTexture(GL_TEXTURE_2D, texture);
		glTexImage2D(GL_TEXTURE_2D, 0, GL_RGBA8, width, height, 0, GL_RGBA, GL_UNSIGNED_BYTE, 0);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MAG_FILTER, GL_NEAREST);
		glTexParameteri(GL_TEXTURE_2D, GL_TEXTURE_MIN_FILTER, GL_NEAREST);

		glGenFramebuffers(1, &fbo);
		glBindFramebuffer(GL_FRAMEBUFFER, fbo);
		glFramebufferTexture(GL_FRAMEBUFFER, GL_COLOR_ATTACHMENT0, texture, 0);

		GLenum drawBuffers[1] = { GL_COLOR_ATTACHMENT0 };
		glDrawBuffers(1, drawBuffers);

		complete = glCheckFramebufferStatus(GL_FRAMEBUFFER) == GL_FRAMEBUFFER_COMPLETE;
	}
	OverlayFramebuffer(const OverlayFramebuffer &) = delete;
	OverlayFramebuffer &operator=(const OverlayFramebuffer &) = delete;
	~OverlayFramebuffer()
	{
		if (fbo)
			glDeleteFramebuffers(1, &fbo);
		if (texture)
			glDeleteTextures(1, &texture);
	}

	bool Complete() const { return complete; }
	GLuint Fbo() const { return fbo; }
	GLuint Texture() const { return texture; }
	int Width() const { return width; }
	int Height() const { return height; }

private:
	int width, height;
	GLuint texture = 0, fbo = 0;
	bool complete = false;
};

// Opens the window and starts OpenGL, ImGui and the overlay texture, in that
// order, into the caller's slots. A step that fails throws with the earlier
// ones still in their slots, so the caller releases them at its usual point.
static void StartGraphics(std::optional<OverlayWindow> &window,
	std::optional<ImGuiSession> &imgui, std::optional<OverlayFramebuffer> &framebuffer)
{
	window.emplace(OverlayWidth, OverlayHeight + TitleBarHeight);
	if (!window->StartContext())
		throw std::runtime_error("Couldn't start OpenGL. Update your graphics driver.");
	imgui.emplace(window->Handle());
	if (!imgui->Started())
		throw std::runtime_error("Couldn't start the user interface (ImGui OpenGL backend).");
	framebuffer.emplace(OverlayWidth, OverlayHeight);
	if (!framebuffer->Complete())
		throw std::runtime_error("OpenGL framebuffer incomplete");
}

void TryCreateVROverlay()
{
	if (overlayMainHandle || !vr::VROverlay())
		return;

	vr::VROverlayError error = vr::VROverlay()->CreateDashboardOverlay(
		"burrow.QuestCalibrator", "Nova Calibrator",
		&overlayMainHandle, &overlayThumbnailHandle
	);

	if (error == vr::VROverlayError_KeyInUse)
	{
		throw std::runtime_error("Nova Calibrator is already running.");
	}
	else if (error != vr::VROverlayError_None)
	{
		throw std::runtime_error("SteamVR refused Nova Calibrator's overlay (" +
			std::string(vr::VROverlay()->GetOverlayErrorNameFromEnum(error)) +
			").\n\nRestart SteamVR and try again.");
	}

	vr::VROverlay()->SetOverlayWidthInMeters(overlayMainHandle, 3.0f);
	vr::VROverlay()->SetOverlayInputMethod(overlayMainHandle, vr::VROverlayInputMethod_Mouse);
	vr::VROverlay()->SetOverlayFlag(overlayMainHandle, vr::VROverlayFlags_SendVRDiscreteScrollEvents, true);
	vr::VROverlay()->SetOverlayFlag(overlayMainHandle, vr::VROverlayFlags_NoBackside, true);

	vr::VROverlay()->SetOverlayFromFile(overlayThumbnailHandle, AppFile("icon.png").c_str());
}

void ActivateMultipleDrivers()
{
	vr::EVRSettingsError vrSettingsError;
	bool enabled = vr::VRSettings()->GetBool(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool, &vrSettingsError);

	if (vrSettingsError != vr::VRSettingsError_None)
	{
		std::string err = "Couldn't read SteamVR's \"" + std::string(vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool) +
			"\" setting (" + vr::VRSettings()->GetSettingsErrorNameFromEnum(vrSettingsError) +
			").\n\nRestart SteamVR and try again.";

		throw std::runtime_error(err);
	}

	if (!enabled)
	{
		vr::VRSettings()->SetBool(vr::k_pch_SteamVR_Section, vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool, true, &vrSettingsError);
		if (vrSettingsError != vr::VRSettingsError_None)
		{
			std::string err = "Couldn't turn on SteamVR's \"" + std::string(vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool) +
				"\" setting (" + vr::VRSettings()->GetSettingsErrorNameFromEnum(vrSettingsError) +
				").\n\nNova Calibrator needs it to see both tracking systems. "
				"Set it to true in steamvr.vrsettings, then restart SteamVR.";

			throw std::runtime_error(err);
		}

		AppendSessionLog("turned on SteamVR's \"" +
			std::string(vr::k_pch_SteamVR_ActivateMultipleDrivers_Bool) + "\" setting");
	}
}

void InitVR(bool &initialized)
{
	auto initError = vr::VRInitError_None;
	vr::VR_Init(&initError, vr::VRApplication_Overlay);
	if (initError != vr::VRInitError_None)
	{
		auto error = vr::VR_GetVRInitErrorAsEnglishDescription(initError);
		throw std::runtime_error("SteamVR couldn't start: " + std::string(error) +
			".\n\nMake sure SteamVR is installed and your headset is connected, then start Nova Calibrator again.");
	}
	// Publish successful OpenVR ownership immediately. Interface validation and
	// settings setup below can still throw; the caller must then shut this
	// session down even though InitVR itself did not return normally.
	initialized = true;

	if (!vr::VR_IsInterfaceVersionValid(vr::IVRSystem_Version) ||
		!vr::VR_IsInterfaceVersionValid(vr::IVRSettings_Version) ||
		!vr::VR_IsInterfaceVersionValid(vr::IVROverlay_Version))
	{
		throw std::runtime_error("Your SteamVR is too old for this version of Nova Calibrator.\n\n"
			"Update SteamVR, then start Nova Calibrator again.");
	}

	ActivateMultipleDrivers();
}

// Writes the overlay texture to -shot's path as a PNG (via WIC). Read from the
// FBO so it is the full 1200x800 whatever the window size. Alpha is dropped;
// the compositor ignores it too.
static bool SavePreviewShot(const OverlayFramebuffer &framebuffer, const std::wstring &path,
	std::string &error)
{
	const UINT w = static_cast<UINT>(framebuffer.Width()), h = static_cast<UINT>(framebuffer.Height());
	const UINT stride = w * 4;
	std::vector<uint8_t> pixels(static_cast<size_t>(stride) * h);
	glBindFramebuffer(GL_READ_FRAMEBUFFER, framebuffer.Fbo());
	glPixelStorei(GL_PACK_ALIGNMENT, 1);
	glReadPixels(0, 0, static_cast<GLsizei>(w), static_cast<GLsizei>(h), GL_BGRA, GL_UNSIGNED_BYTE, pixels.data());
	glBindFramebuffer(GL_READ_FRAMEBUFFER, 0);
	// GL hands rows bottom-up; PNG wants them top-down. The alpha the
	// blending left behind is overwritten while the rows are swapped.
	std::vector<uint8_t> row(stride);
	for (UINT y = 0; y < h / 2; ++y)
	{
		uint8_t *a = pixels.data() + static_cast<size_t>(y) * stride;
		uint8_t *b = pixels.data() + static_cast<size_t>(h - 1 - y) * stride;
		memcpy(row.data(), a, stride);
		memcpy(a, b, stride);
		memcpy(b, row.data(), stride);
	}
	for (size_t i = 3; i < pixels.size(); i += 4)
		pixels[i] = 0xFF;

	struct Com
	{
		HRESULT hr;
		Com() : hr(CoInitializeEx(nullptr, COINIT_APARTMENTTHREADED)) {}
		~Com() { if (SUCCEEDED(hr)) CoUninitialize(); }
	} com;
	IWICImagingFactory *factory = nullptr;
	IWICStream *stream = nullptr;
	IWICBitmapEncoder *encoder = nullptr;
	IWICBitmapFrameEncode *frame = nullptr;
	HRESULT hr = CoCreateInstance(CLSID_WICImagingFactory, nullptr, CLSCTX_INPROC_SERVER,
		IID_PPV_ARGS(&factory));
	if (SUCCEEDED(hr)) hr = factory->CreateStream(&stream);
	if (SUCCEEDED(hr)) hr = stream->InitializeFromFilename(path.c_str(), GENERIC_WRITE);
	if (SUCCEEDED(hr)) hr = factory->CreateEncoder(GUID_ContainerFormatPng, nullptr, &encoder);
	if (SUCCEEDED(hr)) hr = encoder->Initialize(stream, WICBitmapEncoderNoCache);
	if (SUCCEEDED(hr)) hr = encoder->CreateNewFrame(&frame, nullptr);
	if (SUCCEEDED(hr)) hr = frame->Initialize(nullptr);
	if (SUCCEEDED(hr)) hr = frame->SetSize(w, h);
	// The encoder may answer with a format of its own choosing, and the
	// buffer would then be read at the wrong width; only an exact match
	// goes on.
	WICPixelFormatGUID format = GUID_WICPixelFormat32bppBGRA;
	if (SUCCEEDED(hr)) hr = frame->SetPixelFormat(&format);
	if (SUCCEEDED(hr) && !IsEqualGUID(format, GUID_WICPixelFormat32bppBGRA)) hr = WINCODEC_ERR_UNSUPPORTEDPIXELFORMAT;
	if (SUCCEEDED(hr)) hr = frame->WritePixels(h, stride, static_cast<UINT>(pixels.size()), pixels.data());
	if (SUCCEEDED(hr)) hr = frame->Commit();
	if (SUCCEEDED(hr)) hr = encoder->Commit();
	if (frame) frame->Release();
	if (encoder) encoder->Release();
	if (stream) stream->Release();
	if (factory) factory->Release();
	if (FAILED(hr))
	{
		char buf[128];
		snprintf(buf, sizeof buf, "Couldn't write the screenshot (HRESULT 0x%08lX): ", static_cast<unsigned long>(hr));
		error = buf + Narrow(path);
		return false;
	}
	return true;
}

// False when -shot could not write its picture.
bool RunLoop(const LaunchOptions &options, const OverlayFramebuffer &framebuffer)
{
	const GLuint fboHandle = framebuffer.Fbo(), fboTextureHandle = framebuffer.Texture();
	const int fboTextureWidth = framebuffer.Width(), fboTextureHeight = framebuffer.Height();
	int framesRendered = 0;
	while (!glfwWindowShouldClose(glfwWindow))
	{
		// Before the frame's first OpenVR call. SteamVR does not come back to
		// this connection; a SteamVR started again launches its own Nova
		// Calibrator, which this instance would keep out.
		if (SteamVrServerEnded())
		{
			AppendSessionLog("SteamVR's server process ended without the quit event");
			questcal::motionrecorder::Close(true);
			SaveDiagnosticsAtExit(DiagnosticsTrigger::SteamVrCrash, nullptr);
			return true;
		}

		TryCreateVROverlay();

		double time = glfwGetTime();
		CalibrationTick(time);

		bool dashboardVisible = false;
		auto &io = ImGui::GetIO();
		io.SetAppAcceptingEvents(true);
		int width, height;
		glfwGetFramebufferSize(glfwWindow, &width, &height);

		if (overlayMainHandle && vr::VROverlay())
		{
			dashboardVisible = vr::VROverlay()->IsActiveDashboardOverlay(overlayMainHandle);
			if (dashboardVisible != dashboardOwnsInput)
				imgui_vr::ChangeInputSource(dashboardVisible,
					glfwGetWindowAttrib(glfwWindow, GLFW_FOCUSED) != 0);
			dashboardOwnsInput = dashboardVisible;

			// Closing the VR keyboard takes two frames to settle: io.WantTextInput
			// is read here before ImGui::NewFrame, so it lags the widget state by
			// a frame, and clearing the active widget alone would reopen it.
			enum class KeyboardPhase
			{
				Closed,
				Open,
				CommitText,         // Done pressed; let ImGui consume the queued edit
				AwaitInputRelease,  // widget cleared; wait for io.WantTextInput to catch up
			};
			static KeyboardPhase keyboardPhase = KeyboardPhase::Closed;
			static ImGuiID keyboardWidget = 0;

			switch (keyboardPhase)
			{
			case KeyboardPhase::CommitText:
				if (imgui_vr::HasPendingInput())
					break;
				if (ImGui::GetActiveID() == keyboardWidget)
					ImGui::ClearActiveID();
				keyboardPhase = KeyboardPhase::AwaitInputRelease;
				break;
			case KeyboardPhase::AwaitInputRelease:
				keyboardPhase = KeyboardPhase::Closed;
				break;
			case KeyboardPhase::Open:
				// The user might dismiss the keyboard without hitting Done; let
				// it open again in that case.
				if (!io.WantTextInput)
					keyboardPhase = KeyboardPhase::Closed;
				break;
			case KeyboardPhase::Closed:
				if (dashboardVisible && io.WantTextInput)
				{
					const char *text = imgui_vr::ActiveText();
					uint32_t unFlags = 0; // EKeyboardFlags

					vr::EVROverlayError error = vr::VROverlay()->ShowKeyboardForOverlay(
						overlayMainHandle, vr::k_EGamepadTextInputModeNormal, vr::k_EGamepadTextInputLineModeSingleLine,
						unFlags, "Nova Calibrator Overlay", 0x400, text, 0
					);
					if (error == vr::VROverlayError_None)
					{
						keyboardPhase = KeyboardPhase::Open;
						keyboardWidget = ImGui::GetActiveID();
					}
				}
				break;
			}

			vr::VREvent_t vrEvent;
			while (vr::VROverlay()->PollNextOverlayEvent(overlayMainHandle, &vrEvent, sizeof(vrEvent)))
			{
				switch (vrEvent.eventType) {
				case vr::VREvent_MouseMove:
					io.AddMousePosEvent(vrEvent.data.mouse.x, vrEvent.data.mouse.y);
					break;
				case vr::VREvent_MouseButtonDown:
					io.AddMouseButtonEvent(vrEvent.data.mouse.button == vr::VRMouseButton_Left ? 0 : 1, true);
					break;
				case vr::VREvent_MouseButtonUp:
					io.AddMouseButtonEvent(vrEvent.data.mouse.button == vr::VRMouseButton_Left ? 0 : 1, false);
					break;
				case vr::VREvent_ScrollDiscrete:
					io.AddMouseWheelEvent(vrEvent.data.scroll.xdelta * 360.0f * 8.0f,
						vrEvent.data.scroll.ydelta * 360.0f * 8.0f);
					break;
				case vr::VREvent_KeyboardDone: {
					char buf[0x400] = {};
					vr::VROverlay()->GetKeyboardText(buf, sizeof buf);
					buf[sizeof buf - 1] = 0;
					// Empty text is a valid edit. A late Done must not replace
					// a different widget's contents or clear its focus.
					bool replaced = keyboardPhase == KeyboardPhase::Open &&
						imgui_vr::ReplaceActiveText(buf, keyboardWidget);
					keyboardPhase = replaced
						? KeyboardPhase::CommitText
						: KeyboardPhase::AwaitInputRelease;
					break;
				}
				case vr::VREvent_Quit:
					// Tells SteamVR that Nova Calibrator is quitting, which gives
					// it longer before SteamVR ends it, then keeps the session's
					// diagnostics: players quit without saving them.
					if (vr::VRSystem())
						vr::VRSystem()->AcknowledgeQuit_Exiting();
					// Before the diagnostics, so that they name the recording.
					questcal::motionrecorder::Close(true);
					SaveDiagnosticsAtExit(DiagnosticsTrigger::SteamVrQuit, vr::VRSystem());
					return true;
				}
			}
		}

		// The upstream backend still owns desktop input, timing and cursors.
		// Suppress its events while the dashboard owns input, including when
		// the desktop window is focused or minimized.
		io.SetAppAcceptingEvents(!dashboardVisible);
		ImGui_ImplOpenGL3_NewFrame();
		ImGui_ImplGlfw_NewFrame();
		io.SetAppAcceptingEvents(true);
		// A counted run (-frames, -shot) draws the screen untouched: the desktop
		// pointer over the hidden window would otherwise hover controls and
		// raise tooltips in some captures and not others.
		if (options.frameLimit > 0)
			io.AddMousePosEvent(-FLT_MAX, -FLT_MAX);
		io.DisplaySize = ImVec2((float) fboTextureWidth, (float) fboTextureHeight);
		io.DisplayFramebufferScale = ImVec2(1.0f, 1.0f);
		questcal::i18n::BeginFrame();
		ImGui::NewFrame();

		BuildMainWindow(dashboardVisible);
		titleBar.focused = glfwGetWindowAttrib(glfwWindow, GLFW_FOCUSED) != 0;
		BuildTitleBar(titleBar);

		ImGui::Render();

		glBindFramebuffer(GL_FRAMEBUFFER, fboHandle);
		glViewport(0, 0, fboTextureWidth, fboTextureHeight);
		glClearColor(0, 0, 0, 1);
		glClear(GL_COLOR_BUFFER_BIT);

		ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

		glBindFramebuffer(GL_FRAMEBUFFER, 0);

		// The window draws the same frame again with the title bar above it.
		if (width && height)
		{
			ImDrawData desktop = *ImGui::GetDrawData();
			desktop.DisplayPos = ImVec2(0.0f, -static_cast<float>(TitleBarHeight));
			desktop.DisplaySize = ImVec2(static_cast<float>(width), static_cast<float>(height));
			desktop.FramebufferScale = ImVec2(1.0f, 1.0f);
			glViewport(0, 0, width, height);
			glClear(GL_COLOR_BUFFER_BIT);
			ImGui_ImplOpenGL3_RenderDrawData(&desktop);
			glfwSwapBuffers(glfwWindow);
		}

		if (dashboardVisible)
		{
			vr::Texture_t vrTex;
			vrTex.eType = vr::TextureType_OpenGL;
			vrTex.eColorSpace = vr::ColorSpace_Auto;

			vrTex.handle = (void *)(uintptr_t) fboTextureHandle;

			vr::HmdVector2_t mouseScale = { (float) fboTextureWidth, (float) fboTextureHeight };

			vr::VROverlay()->SetOverlayTexture(overlayMainHandle, &vrTex);
			vr::VROverlay()->SetOverlayMouseScale(overlayMainHandle, &mouseScale);
		}

		const double dashboardInterval = 1.0 / 90.0; // fps
		double waitEventsTimeout = CalCtx.wantedUpdateInterval;

		if (dashboardVisible && waitEventsTimeout > dashboardInterval)
			waitEventsTimeout = dashboardInterval;

		// Rendering and vsync already consumed part of this frame's budget.
		waitEventsTimeout -= glfwGetTime() - time;

		// A zero interval (calibration collection) must not busy-spin: sample
		// ingestion happens on the PoseStreamHub thread and CalibrationTick
		// self-gates to 50 Hz, so nothing needs more than a short wait — and
		// the iconified window skips the vsync throttle that would otherwise
		// pace this loop.
		if (waitEventsTimeout < 0.005)
			waitEventsTimeout = 0.005;

		if (options.frameLimit > 0 && ++framesRendered >= options.frameLimit)
		{
			std::string error;
			if (!options.shotPath.empty() && !SavePreviewShot(framebuffer, options.shotPath, error))
			{
				CliReport(options.noUi, error.c_str(), true);
				return false;
			}
			return true;
		}

		// An animated visible window is already paced by SwapBuffers (vsync).
		// A second timer wait can miss the next refresh and make 60 fps assets
		// visibly stutter. Hidden/minimized windows still need the idle wait.
		const bool displayPaced = CalCtx.wantedUpdateInterval <= 1.0 / 60.0 && width && height &&
			glfwGetWindowAttrib(glfwWindow, GLFW_VISIBLE) && !glfwGetWindowAttrib(glfwWindow, GLFW_ICONIFIED);
		io.SetAppAcceptingEvents(!dashboardVisible);
		if (displayPaced)
			glfwPollEvents();
		else
			glfwWaitEventsTimeout(waitEventsTimeout);
	}
	// The title bar's close button or Alt+F4. A preview has no session to keep.
	if (!g_uiPreviewMode && !applicationExitRequested)
		SaveDiagnosticsAtExit(DiagnosticsTrigger::WindowClosed, LiveSystem());
	return true;
}

// Two instances would each open a pose-ring reader and silently split the
// driver's pose stream between them. The dashboard overlay key catches a
// duplicate only once SteamVR is up; this answers before anything is opened or
// rotated. Local\ is the session scope that shares the ring; the handle is
// held until exit.
static HANDLE g_singleInstanceMutex = nullptr;

static bool ClaimSingleInstance()
{
	g_singleInstanceMutex = CreateMutexW(nullptr, FALSE,
		L"Local\\QuestCalibrator.SingleInstance");
	if (!g_singleInstanceMutex)
		return true;   // cannot prove a duplicate; never lock the user out on it
	if (GetLastError() == ERROR_ALREADY_EXISTS)
	{
		CloseHandle(g_singleInstanceMutex);
		g_singleInstanceMutex = nullptr;
		return false;
	}
	return true;
}

int APIENTRY wWinMain(_In_ HINSTANCE /*hInstance*/, _In_opt_ HINSTANCE /*hPrevInstance*/,
	_In_ LPWSTR lpCmdLine, _In_ int /*nCmdShow*/)
{
	// Resolve first: the CLI commands below register and load files by path.
	bool appDirResolved = ResolveAppDir();
	const LaunchOptions options = ParseCommandLine(lpCmdLine);
	if (!appDirResolved)
		return CliFinish(options, "Nova Calibrator couldn't find its own install folder.", true);
	if (!options.error.empty())
		return CliFinish(options, options.error, true);
	if (options.command != LaunchOptions::Command::Overlay)
		return RunCommand(options);
	g_uiPreviewMode = options.preview;
	g_uiPreviewMany = options.previewMany;
	g_uiPreviewScenario = options.previewScenario;

	// After the CLI commands, so registering a manifest still works while the
	// overlay runs, and before the session log, so a duplicate launch cannot
	// rotate a live session's log away.
	if (!g_uiPreviewMode && !ClaimSingleInstance())
	{
		MessageBox(nullptr, L"Nova Calibrator is already running.",
			L"Nova Calibrator", MB_ICONINFORMATION | MB_OK);
		return -1;
	}

	// Before the try block so even InitVR/window-creation failures land in the
	// log; skipped for UI preview so a dev preview never rotates a real
	// session's log away.
	if (!g_uiPreviewMode)
	{
		InitSessionLog();
		questcal::update::AppUpdater.SetLogSink([](const std::string &message) {
			AppendSessionLog("updater: " + message);
		});
	}

	GlfwLibrary glfwLibrary;
	if (!glfwLibrary.initialized)
	{
		MessageBox(nullptr,
			L"Nova Calibrator couldn't create its window.\n\n"
			L"Update your graphics driver and start it again.",
			L"Nova Calibrator", MB_OK | MB_ICONERROR);
		return -1;
	}

	glfwSetErrorCallback(GLFWErrorCallback);
	bool vrInitialized = false;
	bool calibratorInitialized = false;
	auto shutdownRuntime = [&](bool cleanExit)
	{
		// Clear ownership before calling out so a cleanup exception cannot make
		// the catch path invoke the same shutdown operation twice.
		if (calibratorInitialized)
		{
			calibratorInitialized = false;
			ShutdownCalibrator(cleanExit);
		}
		if (vrInitialized)
		{
			vrInitialized = false;
			vr::VR_Shutdown();
		}
	};
	// Filled by StartGraphics. The UI and its texture go in shutdownGraphics,
	// the window after any error dialog, and whatever is left when this
	// function returns, in reverse order.
	std::optional<OverlayWindow> window;
	std::optional<ImGuiSession> imgui;
	std::optional<OverlayFramebuffer> framebuffer;
	auto shutdownGraphics = [&]()
	{
		if (window)
			glfwMakeContextCurrent(window->Handle());
		framebuffer.reset();
		imgui.reset();
	};

	// Record what went wrong rather than acting on it inside the catch, so the
	// shutdown pair below exists exactly once for every path.
	std::string fatal;
	bool shotWritten = true;
	try {
		if (!g_uiPreviewMode)
		{
			InitVR(vrInitialized);
			WatchSteamVrServer();
			ManifestInstallResult registration = EnsureManifestRegistration(false);
			if (!registration.success)
				AppendSessionLog("SteamVR manifest self-repair failed: " + registration.message);
			else if (registration.changed)
				AppendSessionLog("SteamVR application manifest/auto-launch registration repaired");
			// Claim the dashboard overlay key before InitCalibrator opens the pose
			// ring (see g_singleInstanceMutex).
			TryCreateVROverlay();
		}
		StartGraphics(window, imgui, framebuffer);
		if (g_uiPreviewMode)
		{
			SetupPreviewState();
		}
		else
		{
			SetToastSink(ShowVRToast);
			InitCalibrator();
			calibratorInitialized = true;
			LoadProfile(CalCtx);
			CalCtx.modules = questcal::ReadInstalledModules();
			questcal::update::AppUpdater.SetEnabled(CalCtx.automaticUpdates);
		}
		// The override changes only the language drawn, never the saved one.
		questcal::i18n::SetLanguage(questcal::i18n::LanguageFromCode(
			options.langOverride.empty() ? CalCtx.language : options.langOverride));
		shotWritten = RunLoop(options, *framebuffer);
	}
	catch (const std::exception &e)
	{
		fatal = e.what();
	}
	catch (...)
	{
		fatal = "Nova Calibrator stopped because of an unknown fatal error.";
	}

	questcal::update::AppUpdater.Shutdown();
	if (!options.missingPath.empty())
		questcal::i18n::WriteMissing(options.missingPath);

	// The error goes into the session log first, so the file holds it.
	bool fatalLogged = false;
	if (!fatal.empty() && calibratorInitialized)
	{
		AppendSessionLog(fatal);
		fatalLogged = true;
		SaveDiagnosticsAtExit(DiagnosticsTrigger::FatalError, LiveSystem());
	}

	// One shutdown pair for every path, before the modal dialog below can block:
	// ShutdownCalibrator flushes debounced profile/settings writes. The
	// ownership flags and the emptied graphics slots make the retry after a
	// throw finish only what is left.
	try
	{
		shutdownRuntime(fatal.empty());
		shutdownGraphics();
	}
	catch (...)
	{
		shutdownRuntime(false);
		shutdownGraphics();
		if (fatal.empty())
			fatal = "Nova Calibrator hit a fatal error while shutting down.";
	}

	if (!fatal.empty())
	{
		if (!fatalLogged)
			AppendSessionLog(fatal);
		wchar_t message[1024];
		swprintf(message, 1024, L"%hs", fatal.c_str());
		MessageBox(nullptr, message, L"Nova Calibrator", MB_OK | MB_ICONERROR);
	}

	// glfwLibrary terminates GLFW after this, on return.
	window.reset();
	// A -shot run that could not write its picture fails as a command does.
	return !fatal.empty() ? -1 : shotWritten ? 0 : -2;
}


// Shared end of the CLI commands: report, shut OpenVR down, and return a code
// the installer can act on.
static int CliFinish(const LaunchOptions &options, const std::string &message, bool isError)
{
	CliReport(options.noUi, message.c_str(), isError);
	vr::VR_Shutdown();
	return isError ? -2 : 0;
}

static std::string InitErrorMessage(vr::EVRInitError vrErr)
{
	return std::string("Couldn't start OpenVR: ")
		+ vr::VR_GetVRInitErrorAsEnglishDescription(vrErr)
		+ "\n\nSteamVR must be installed. If it has never been run on this PC,"
		" start SteamVR once and try again.";
}

// The CLI commands need an initialised OpenVR session. The preview flags must
// not call this: they run without SteamVR.
static bool InitVRUtility(std::string &error)
{
	auto vrErr = vr::VRInitError_None;
	vr::VR_Init(&vrErr, vr::VRApplication_Utility);
	if (vrErr == vr::VRInitError_None)
		return true;
	error = InitErrorMessage(vrErr);
	return false;
}

static std::string Narrow(const std::wstring &wide)
{
	if (wide.empty())
		return std::string();
	int bytes = WideCharToMultiByte(CP_UTF8, 0, wide.c_str(),
		static_cast<int>(wide.size()), nullptr, 0, nullptr, nullptr);
	if (bytes <= 0)
		return std::string();
	std::string out(static_cast<size_t>(bytes), '\0');
	WideCharToMultiByte(CP_UTF8, 0, wide.c_str(), static_cast<int>(wide.size()),
		&out[0], bytes, nullptr, nullptr);
	return out;
}

static LaunchOptions ParseCommandLine(LPWSTR lpCmdLine)
{
	// CommandLineToArgvW applies program-name rules to the first token, so
	// prepend a placeholder for it.
	std::wstring full = L"NovaCalibrator.exe ";
	full += lpCmdLine ? lpCmdLine : L"";
	std::vector<std::wstring> args;
	int argc = 0;
	if (LPWSTR *argv = CommandLineToArgvW(full.c_str(), &argc))
	{
		for (int i = 1; i < argc; ++i)
			args.push_back(argv[i]);
		LocalFree(argv);
	}

	LaunchOptions options;
	std::wstring cmd, unrecognised;
	for (size_t i = 0; i < args.size(); ++i)
	{
		const std::wstring &arg = args[i];
		if (arg == L"-noui")
			options.noUi = true;
		else if (arg == L"-frames" && i + 1 < args.size() &&
			_wtoi(args[i + 1].c_str()) > 0)
			options.frameLimit = _wtoi(args[++i].c_str());
		else if (arg == L"-shot" && i + 1 < args.size())
			options.shotPath = args[++i];
		else if (arg == L"-lang" && i + 1 < args.size())
			options.langOverride = Narrow(args[++i]);
		else if (arg == L"-i18n-missing" && i + 1 < args.size())
			options.missingPath = args[++i];
		else if (cmd.empty())
			cmd = arg;
		else if (unrecognised.empty())
			unrecognised = arg;
	}

	if (!options.shotPath.empty() && options.frameLimit == 0)
		options.frameLimit = 30;

	using Command = LaunchOptions::Command;
	if (!unrecognised.empty())
		options.error = "Unrecognized command-line argument: " + Narrow(unrecognised);
	else if (cmd == L"-uipreview")
	{
		options.preview = true;
	}
	else if (cmd == L"-uipreview-many")
	{
		options.preview = true;
		options.previewMany = true;
	}
	else if (cmd == L"-uipreview-guide" || cmd == L"-uipreview-guide-wait" || cmd == L"-uipreview-result")
	{
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = cmd == L"-uipreview-guide" ? PreviewScenario::Guide
			: cmd == L"-uipreview-guide-wait" ? PreviewScenario::GuideWait : PreviewScenario::Result;
	}
	else if (cmd == L"-uipreview-frozen" || cmd == L"-uipreview-trackeroff" ||
		cmd == L"-uipreview-failed" || cmd == L"-uipreview-empty")
	{
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = cmd == L"-uipreview-frozen" ? PreviewScenario::Frozen
			: cmd == L"-uipreview-trackeroff" ? PreviewScenario::TrackerOff
			: cmd == L"-uipreview-failed" ? PreviewScenario::Failed : PreviewScenario::Empty;
	}
	else if (cmd == L"-uipreview-lighthouse")
	{
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = PreviewScenario::Lighthouse;
	}
	else if (cmd == L"-uipreview-recorder" || cmd == L"-uipreview-recorder-live" ||
		cmd == L"-uipreview-recorder-live-full" || cmd == L"-uipreview-recorder-empty" ||
		cmd == L"-uipreview-recorder-warning" || cmd == L"-uipreview-recorder-delete")
	{
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = cmd == L"-uipreview-recorder" ? PreviewScenario::Recorder
			: cmd == L"-uipreview-recorder-live" ? PreviewScenario::RecorderLive
			: cmd == L"-uipreview-recorder-live-full" ? PreviewScenario::RecorderLiveFull
			: cmd == L"-uipreview-recorder-empty" ? PreviewScenario::RecorderEmpty
			: cmd == L"-uipreview-recorder-warning" ? PreviewScenario::RecorderWarning : PreviewScenario::RecorderDelete;
	}
	else if (cmd == L"-uipreview-settings" || cmd == L"-uipreview-settings-more" || cmd == L"-uipreview-editor" ||
		cmd == L"-uipreview-credits" || cmd == L"-uipreview-quality")
	{
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = cmd == L"-uipreview-settings" ? PreviewScenario::Settings
			: cmd == L"-uipreview-quality" ? PreviewScenario::TrackingQuality
			: cmd == L"-uipreview-settings-more" ? PreviewScenario::SettingsMore
			: cmd == L"-uipreview-editor" ? PreviewScenario::Editor : PreviewScenario::Credits;
	}
	else if (cmd == L"-uipreview-move" || cmd == L"-uipreview-pair" || cmd == L"-uipreview-chaperone" ||
		cmd == L"-uipreview-anchors" || cmd == L"-uipreview-activity" || cmd == L"-uipreview-clear" ||
		cmd == L"-uipreview-chapwarn" || cmd == L"-uipreview-notices")
	{
		// The calibration sheet's measuring stage, and the sheets, dialogs
		// and home notices of the redesign.
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = cmd == L"-uipreview-move" ? PreviewScenario::Move
			: cmd == L"-uipreview-pair" ? PreviewScenario::Pair
			: cmd == L"-uipreview-chaperone" ? PreviewScenario::Chaperone
			: cmd == L"-uipreview-anchors" ? PreviewScenario::Anchors
			: cmd == L"-uipreview-activity" ? PreviewScenario::Activity
			: cmd == L"-uipreview-clear" ? PreviewScenario::ClearCalibration
			: cmd == L"-uipreview-chapwarn" ? PreviewScenario::ChaperoneWarning
			: PreviewScenario::Notices;
	}
	else if (cmd == L"-uipreview-setup-welcome" || cmd == L"-uipreview-setup-headset" ||
		cmd == L"-uipreview-setup-trackers" || cmd == L"-uipreview-setup-updates" || cmd == L"-uipreview-setup-calibrate")
	{
		// The first-launch setup, one page each.
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = cmd == L"-uipreview-setup-welcome" ? PreviewScenario::SetupWelcome
			: cmd == L"-uipreview-setup-headset" ? PreviewScenario::SetupHeadset
			: cmd == L"-uipreview-setup-trackers" ? PreviewScenario::SetupTrackers
			: cmd == L"-uipreview-setup-updates" ? PreviewScenario::SetupUpdates : PreviewScenario::SetupCalibrate;
	}
	else if (cmd == L"-uipreview-postprocessing" || cmd == L"-uipreview-postprocessing-off" ||
		cmd == L"-uipreview-postprocessing-classic" || cmd == L"-uipreview-postprocessing-jumps" ||
		cmd == L"-uipreview-postprocessing-devices" || cmd == L"-uipreview-postprocessing-paused" ||
		cmd == L"-uipreview-postprocessing-addon" || cmd == L"-uipreview-postprocessing-classic-off")
	{
		// The Post Processing page, one state each.
		options.preview = true;
		options.previewMany = true;
		options.previewScenario = cmd == L"-uipreview-postprocessing" ? PreviewScenario::PostProcessing
			: cmd == L"-uipreview-postprocessing-off" ? PreviewScenario::PostProcessingOff
			: cmd == L"-uipreview-postprocessing-classic" ? PreviewScenario::PostProcessingClassic
			: cmd == L"-uipreview-postprocessing-jumps" ? PreviewScenario::PostProcessingJumps
			: cmd == L"-uipreview-postprocessing-devices" ? PreviewScenario::PostProcessingDevices
			: cmd == L"-uipreview-postprocessing-paused" ? PreviewScenario::PostProcessingPaused
			: cmd == L"-uipreview-postprocessing-classic-off" ? PreviewScenario::PostProcessingClassicOff
			: PreviewScenario::PostProcessingAddOn;
	}
	else if (cmd == L"-openvrpath")
		options.command = Command::OpenVrPath;
	else if (cmd == L"-installmanifest")
		options.command = Command::InstallManifest;
	else if (cmd == L"-removemanifest")
		options.command = Command::RemoveManifest;
	else if (cmd == L"-activatemultipledrivers")
		options.command = Command::ActivateMultipleDrivers;
	else if (!cmd.empty())
	{
		// Never fall through to a GUI launch: a scripted install
		// (Start-Process -Wait) could not tell its exit code 0 from success.
		options.error = "Unrecognized command-line argument: " + Narrow(cmd);
	}
	return options;
}

// Runs the CLI command the options name, which all need OpenVR, and returns
// its exit code.
static int RunCommand(const LaunchOptions &options)
{
	std::string vrError;
	if (!InitVRUtility(vrError))
		return CliFinish(options, vrError, true);

	using Command = LaunchOptions::Command;
	switch (options.command)
	{
	case Command::OpenVrPath:
	{
		char stackRuntimePath[MAX_PATH] = { 0 };
		uint32_t requiredBytes = 0;
		bool pathRead = vr::VR_GetRuntimePath(stackRuntimePath,
			static_cast<uint32_t>(sizeof stackRuntimePath), &requiredBytes);
		char *runtimePath = stackRuntimePath;
		size_t runtimePathCapacity = sizeof stackRuntimePath;
		std::vector<char> extendedRuntimePath;
		constexpr uint32_t MaxRuntimePathBytes = 1024 * 1024;
		if (!pathRead && requiredBytes > sizeof stackRuntimePath &&
			requiredBytes <= MaxRuntimePathBytes)
		{
			extendedRuntimePath.resize(requiredBytes, '\0');
			uint32_t retryRequiredBytes = 0;
			pathRead = vr::VR_GetRuntimePath(extendedRuntimePath.data(),
				requiredBytes, &retryRequiredBytes);
			requiredBytes = retryRequiredBytes;
			runtimePath = extendedRuntimePath.data();
			runtimePathCapacity = extendedRuntimePath.size();
		}

		if (!pathRead || requiredBytes == 0 ||
			requiredBytes > runtimePathCapacity ||
			!std::memchr(runtimePath, '\0', runtimePathCapacity) ||
			runtimePath[0] == '\0')
		{
			return CliFinish(options, "Couldn't read the OpenVR runtime path.", true);
		}

		// Machine-readable, so no trailing newline: callers capture this on
		// stdout and use it directly as a path.
		printf("%s", runtimePath);
		if (!options.noUi)
			MessageBoxA(nullptr, runtimePath, "Nova Calibrator", MB_OK | MB_ICONINFORMATION);
		vr::VR_Shutdown();
		return 0;
	}
	case Command::InstallManifest:
	{
		ManifestInstallResult install = EnsureManifestRegistration(true);
		return CliFinish(options, install.message, !install.success);
	}
	case Command::RemoveManifest:
	{
		std::string manifestPath = AppFile("manifest.vrmanifest");
		if (vr::VRApplications()->IsApplicationInstalled(OPENVR_APPLICATION_KEY))
		{
			auto vrAppErr = vr::VRApplications()->RemoveApplicationManifest(
				manifestPath.c_str());
			if (vrAppErr != vr::VRApplicationError_None)
			{
				return CliFinish(options, "Couldn't unregister Nova Calibrator from SteamVR.\n\n" +
					manifestPath + "\n\n" +
					vr::VRApplications()->GetApplicationsErrorNameFromEnum(vrAppErr), true);
			}
		}

		return CliFinish(options, "Nova Calibrator deregistered from SteamVR.", false);
	}
	case Command::ActivateMultipleDrivers:
	{
		try
		{
			ActivateMultipleDrivers();
		}
		catch (std::runtime_error &e)
		{
			return CliFinish(options, std::string("Couldn't turn on SteamVR's multiple-drivers setting.\n\n") + e.what(), true);
		}
		return CliFinish(options, "SteamVR multiple-driver support enabled.", false);
	}
	case Command::Overlay:
		break;
	}
	// The overlay is no command: wWinMain starts it rather than calling this.
	vr::VR_Shutdown();
	return 0;
}
