#pragma once
// PlayerManager - Central management of all connected controllers
#include "DeviceManager.h"
#include "ViGEmManager.h"
#include "BLECommands.h"
#include "ConfigManager.h"
#include "JoyConDecoder.h"
#include "Logger.h"
#include "BluetoothLog.h"
#include <vector>
#include <memory>
#include <thread>
#include <atomic>
#include <mutex>
#include <condition_variable>
#include <string>
#include <algorithm>
#include <chrono>
#include <unordered_map>
#include <Windows.h>

// Vibration callback context passed to ViGEm as UserData
struct VibrationContext {
    GattCharacteristic vibrationChar{ nullptr };
    GattCharacteristic vibrationCharLeft{ nullptr };   // for dual joycon
    GattCharacteristic vibrationCharRight{ nullptr };  // for dual joycon
    VibrationReportKind reportKind = VibrationReportKind::DualMotor;
    bool isDual = false;
    std::atomic<uint8_t> largeMotor{ 0 };
    std::atomic<uint8_t> smallMotor{ 0 };
    std::atomic<bool> workerRunning{ false };
    std::thread workerThread;
    std::mutex workerMutex;
    std::condition_variable workerCV;
    uint8_t sequenceCounter = 0;  // report sequence (lower 4 bits used by HD rumble slots)
    int outputLinkCount = 0;
    inline static std::atomic<int> connectedOutputLinkCount{ 0 };
    static constexpr int BASE_REFRESH_INTERVAL_MS = 36;
};

struct InputCallbackGate {
    std::mutex mutex;
    bool active = true;
};

inline void SendVibrationFrame(VibrationContext& ctx, uint8_t largeMotor, uint8_t smallMotor) {
    uint8_t sequence = ctx.sequenceCounter++;
    if (ctx.isDual) {
        if (ctx.vibrationCharLeft)
            SendVibrationReport(ctx.vibrationCharLeft, VibrationReportKind::SingleMotor,
                largeMotor, smallMotor, sequence);
        if (ctx.vibrationCharRight)
            SendVibrationReport(ctx.vibrationCharRight, VibrationReportKind::SingleMotor,
                largeMotor, smallMotor, sequence);
    } else if (ctx.vibrationChar) {
        SendVibrationReport(ctx.vibrationChar, ctx.reportKind, largeMotor, smallMotor, sequence);
    }
}

inline bool StartVibrationWorker(VibrationContext& ctx) {
    int outputLinkCount = ctx.isDual
        ? static_cast<int>(static_cast<bool>(ctx.vibrationCharLeft)) +
            static_cast<int>(static_cast<bool>(ctx.vibrationCharRight))
        : static_cast<int>(static_cast<bool>(ctx.vibrationChar));
    if (outputLinkCount == 0) return false;
    if (ctx.workerRunning.exchange(true, std::memory_order_acq_rel)) return true;

    ctx.outputLinkCount = outputLinkCount;
    VibrationContext::connectedOutputLinkCount.fetch_add(outputLinkCount, std::memory_order_acq_rel);

    try {
        ctx.workerThread = std::thread([&ctx]() {
        bool outputActive = false;
        uint16_t gcAccumulator = 0;

        while (ctx.workerRunning.load(std::memory_order_acquire)) {
            uint8_t largeMotor = ctx.largeMotor.load(std::memory_order_relaxed);
            uint8_t smallMotor = ctx.smallMotor.load(std::memory_order_relaxed);
            bool requestedActive = largeMotor != 0 || smallMotor != 0;

            if (requestedActive) {
                if (ctx.reportKind == VibrationReportKind::GameCube && !ctx.isDual) {
                    uint8_t magnitude = (std::max)(largeMotor, static_cast<uint8_t>(smallMotor / 2));
                    gcAccumulator = static_cast<uint16_t>(gcAccumulator + magnitude);
                    bool pulseOn = gcAccumulator >= 255;
                    if (pulseOn) gcAccumulator = static_cast<uint16_t>(gcAccumulator - 255);
                    SendGameCubeVibrationReport(ctx.vibrationChar,
                        pulseOn ? GameCubeRumbleState::On : GameCubeRumbleState::Off,
                        ctx.sequenceCounter++);
                } else {
                    SendVibrationFrame(ctx, largeMotor, smallMotor);
                }
                outputActive = true;

                std::unique_lock<std::mutex> lock(ctx.workerMutex);
                // Each packet carries three subframes. Share the packet rate across BLE links
                // while preserving the original number of vibration samples per second.
                int connectedLinks = (std::max)(1,
                    VibrationContext::connectedOutputLinkCount.load(std::memory_order_acquire));
                ctx.workerCV.wait_for(lock,
                    std::chrono::milliseconds(
                        VibrationContext::BASE_REFRESH_INTERVAL_MS * connectedLinks),
                    [&ctx, largeMotor, smallMotor]() {
                        return !ctx.workerRunning.load(std::memory_order_acquire) ||
                            ctx.largeMotor.load(std::memory_order_relaxed) != largeMotor ||
                            ctx.smallMotor.load(std::memory_order_relaxed) != smallMotor;
                    });
                continue;
            }

            if (outputActive) {
                if (ctx.reportKind == VibrationReportKind::GameCube && !ctx.isDual) {
                    SendGameCubeVibrationReport(ctx.vibrationChar, GameCubeRumbleState::Stop,
                        ctx.sequenceCounter++);
                    gcAccumulator = 0;
                } else {
                    SendVibrationFrame(ctx, 0, 0);
                }
                outputActive = false;
            }

            std::unique_lock<std::mutex> lock(ctx.workerMutex);
            ctx.workerCV.wait(lock, [&ctx]() {
                return !ctx.workerRunning.load(std::memory_order_acquire) ||
                    ctx.largeMotor.load(std::memory_order_relaxed) != 0 ||
                    ctx.smallMotor.load(std::memory_order_relaxed) != 0;
            });
        }

        if (outputActive) {
            if (ctx.reportKind == VibrationReportKind::GameCube && !ctx.isDual) {
                SendGameCubeVibrationReport(ctx.vibrationChar, GameCubeRumbleState::Stop,
                    ctx.sequenceCounter++);
            } else {
                SendVibrationFrame(ctx, 0, 0);
            }
        }
        });
    } catch (...) {
        ctx.workerRunning.store(false, std::memory_order_release);
        VibrationContext::connectedOutputLinkCount.fetch_sub(ctx.outputLinkCount,
            std::memory_order_acq_rel);
        ctx.outputLinkCount = 0;
        APP_LOG_ERROR("Failed to start vibration output worker");
        return false;
    }
    return true;
}

inline void StopVibrationWorker(VibrationContext& ctx) {
    ctx.largeMotor.store(0, std::memory_order_relaxed);
    ctx.smallMotor.store(0, std::memory_order_relaxed);
    bool wasRunning = ctx.workerRunning.exchange(false, std::memory_order_acq_rel);
    ctx.workerCV.notify_one();
    if (ctx.workerThread.joinable()) ctx.workerThread.join();
    if (wasRunning && ctx.outputLinkCount != 0) {
        VibrationContext::connectedOutputLinkCount.fetch_sub(ctx.outputLinkCount,
            std::memory_order_acq_rel);
        ctx.outputLinkCount = 0;
    }
}

inline void HandleVibrationOutput(VibrationContext* ctx, UCHAR LargeMotor, UCHAR SmallMotor) {
    if (!ctx) return;

    auto& vibConfig = ConfigManager::Instance().config.vibrationConfig;
    float scaledLarge = vibConfig.enabled ? LargeMotor * vibConfig.intensity : 0.0f;
    float scaledSmall = vibConfig.enabled ? SmallMotor * vibConfig.intensity : 0.0f;
    uint8_t largeMotor = static_cast<uint8_t>((std::min)(scaledLarge, 255.0f));
    uint8_t smallMotor = static_cast<uint8_t>((std::min)(scaledSmall, 255.0f));
    APP_LOG_DEBUG("Vibration request: large=%u small=%u (scaled=%u/%u)",
        static_cast<unsigned>(LargeMotor), static_cast<unsigned>(SmallMotor),
        static_cast<unsigned>(largeMotor), static_cast<unsigned>(smallMotor));
    ctx->largeMotor.store(largeMotor, std::memory_order_relaxed);
    ctx->smallMotor.store(smallMotor, std::memory_order_relaxed);
    ctx->workerCV.notify_one();
}

// ViGEm DS4 vibration notification callback (runs on ViGEm worker thread)
inline VOID CALLBACK DS4VibrationCallback(
    PVIGEM_CLIENT /*Client*/,
    PVIGEM_TARGET /*Target*/,
    UCHAR LargeMotor,
    UCHAR SmallMotor,
    DS4_LIGHTBAR_COLOR /*LightbarColor*/,
    LPVOID UserData)
{
    HandleVibrationOutput(static_cast<VibrationContext*>(UserData), LargeMotor, SmallMotor);
}

// ViGEm Xbox 360 vibration notification callback (runs on ViGEm worker thread)
inline VOID CALLBACK X360VibrationCallback(
    PVIGEM_CLIENT /*Client*/,
    PVIGEM_TARGET /*Target*/,
    UCHAR LargeMotor,
    UCHAR SmallMotor,
    UCHAR /*LedNumber*/,
    LPVOID UserData)
{
    HandleVibrationOutput(static_cast<VibrationContext*>(UserData), LargeMotor, SmallMotor);
}

enum class SavedDeviceState {
    Connected,
    PartialRightConnected,
    PartialLeftConnected,
    Connecting,
    WaitingReconnect,
    Offline
};

struct PartialDualConnection {
    uint64_t primaryBleAddress = 0;
    ConnectedJoyCon rightJoyCon;
    ConnectedJoyCon leftJoyCon;
    bool hasRight = false;
    bool hasLeft = false;
    GyroSource gyroSource = GyroSource::Right;
    winrt::event_token connectionStatusToken{};
    std::shared_ptr<InputCallbackGate> callbackGate = std::make_shared<InputCallbackGate>();
};

struct PlayerConfig {
    ControllerType controllerType;
    JoyConSide joyconSide = JoyConSide::Left;
    JoyConOrientation joyconOrientation = JoyConOrientation::Upright;
    GyroSource gyroSource = GyroSource::Right;
};

struct SingleJoyConPlayer {
    ConnectedJoyCon joycon;
    PVIGEM_TARGET ds4Controller = nullptr;
    JoyConSide side;
    JoyConOrientation orientation;
    // Per-device settings
    bool swapABXY = false;
    bool isXboxMode = false;
    uint64_t bleAddress = 0;
    // Mouse State
    int mouseMode = 0;
    bool wasChatPressed = false;
    int16_t lastOpticalX = 0;
    int16_t lastOpticalY = 0;
    bool firstOpticalRead = true;
    float scrollAccumulator = 0.0f;
    bool mb4Pressed = false;
    bool mb5Pressed = false;
    bool leftBtnPressed = false;
    bool rightBtnPressed = false;
    bool middleBtnPressed = false;
    // Sub-pixel accumulation for smooth mouse movement (direct mode fallback)
    float accumX = 0.0f;
    float accumY = 0.0f;
    // Vibration context for ViGEm callback
    std::unique_ptr<VibrationContext> vibCtx;
    winrt::event_token inputChangedToken{};
    winrt::event_token connectionStatusToken{};
    std::shared_ptr<InputCallbackGate> inputCallbackGate = std::make_shared<InputCallbackGate>();
    // Interpolation state for high-frequency mouse output
    std::atomic<float> pendingDX{ 0.0f };
    std::atomic<float> pendingDY{ 0.0f };
    std::atomic<bool> newReportReady{ false };
    std::atomic<bool> mouseInterpolActive{ false };
    std::chrono::steady_clock::time_point lastBLETimestamp{};
    std::atomic<float> reportIntervalMs{ 15.0f };
    bool bleTimestampInitialized = false;

    // Move constructor & assignment (std::atomic is non-copyable)
    SingleJoyConPlayer() = default;
    SingleJoyConPlayer(ConnectedJoyCon cj_, PVIGEM_TARGET ds4_, JoyConSide side_, JoyConOrientation orient_)
        : joycon(std::move(cj_)), ds4Controller(ds4_), side(side_), orientation(orient_) {}
    SingleJoyConPlayer(SingleJoyConPlayer&& o) noexcept
        : joycon(std::move(o.joycon)), ds4Controller(o.ds4Controller),
          side(o.side), orientation(o.orientation),
          swapABXY(o.swapABXY), isXboxMode(o.isXboxMode), bleAddress(o.bleAddress),
          mouseMode(o.mouseMode), wasChatPressed(o.wasChatPressed),
          lastOpticalX(o.lastOpticalX), lastOpticalY(o.lastOpticalY),
          firstOpticalRead(o.firstOpticalRead), scrollAccumulator(o.scrollAccumulator),
          mb4Pressed(o.mb4Pressed), mb5Pressed(o.mb5Pressed),
          leftBtnPressed(o.leftBtnPressed), rightBtnPressed(o.rightBtnPressed),
          middleBtnPressed(o.middleBtnPressed), accumX(o.accumX), accumY(o.accumY),
          vibCtx(std::move(o.vibCtx)),
          inputChangedToken(o.inputChangedToken), connectionStatusToken(o.connectionStatusToken),
          inputCallbackGate(std::move(o.inputCallbackGate)),
          pendingDX(o.pendingDX.load()), pendingDY(o.pendingDY.load()),
          newReportReady(o.newReportReady.load()), mouseInterpolActive(o.mouseInterpolActive.load()),
          lastBLETimestamp(o.lastBLETimestamp),
          reportIntervalMs(o.reportIntervalMs.load()),
          bleTimestampInitialized(o.bleTimestampInitialized) {}
    SingleJoyConPlayer& operator=(SingleJoyConPlayer&& o) noexcept {
        if (this != &o) {
            joycon = std::move(o.joycon); ds4Controller = o.ds4Controller;
            side = o.side; orientation = o.orientation;
            swapABXY = o.swapABXY; isXboxMode = o.isXboxMode; bleAddress = o.bleAddress;
            mouseMode = o.mouseMode; wasChatPressed = o.wasChatPressed;
            lastOpticalX = o.lastOpticalX; lastOpticalY = o.lastOpticalY;
            firstOpticalRead = o.firstOpticalRead; scrollAccumulator = o.scrollAccumulator;
            mb4Pressed = o.mb4Pressed; mb5Pressed = o.mb5Pressed;
            leftBtnPressed = o.leftBtnPressed; rightBtnPressed = o.rightBtnPressed;
            middleBtnPressed = o.middleBtnPressed; accumX = o.accumX; accumY = o.accumY;
            vibCtx = std::move(o.vibCtx);
            inputChangedToken = o.inputChangedToken;
            connectionStatusToken = o.connectionStatusToken;
            inputCallbackGate = std::move(o.inputCallbackGate);
            pendingDX.store(o.pendingDX.load()); pendingDY.store(o.pendingDY.load());
            newReportReady.store(o.newReportReady.load()); mouseInterpolActive.store(o.mouseInterpolActive.load());
            lastBLETimestamp = o.lastBLETimestamp;
            reportIntervalMs.store(o.reportIntervalMs.load());
            bleTimestampInitialized = o.bleTimestampInitialized;
        }
        return *this;
    }
    SingleJoyConPlayer(const SingleJoyConPlayer&) = delete;
    SingleJoyConPlayer& operator=(const SingleJoyConPlayer&) = delete;
};

struct DualJoyConPlayer {
    ConnectedJoyCon leftJoyCon;
    ConnectedJoyCon rightJoyCon;
    GyroSource gyroSource;
    PVIGEM_TARGET ds4Controller = nullptr;
    // Per-device settings
    bool swapABXY = false;
    bool isXboxMode = false;
    uint64_t bleAddress = 0;  // uses right JoyCon's BLE address
    std::atomic<bool> running{ false };
    std::thread updateThread;
    std::atomic<std::shared_ptr<std::vector<uint8_t>>> leftBufferAtomic{ std::make_shared<std::vector<uint8_t>>() };
    std::atomic<std::shared_ptr<std::vector<uint8_t>>> rightBufferAtomic{ std::make_shared<std::vector<uint8_t>>() };
    std::mutex bufferMutex;
    std::condition_variable bufferCV;
    std::unique_ptr<VibrationContext> vibCtx;
    winrt::event_token leftInputChangedToken{};
    winrt::event_token rightInputChangedToken{};
    winrt::event_token leftConnectionStatusToken{};
    winrt::event_token rightConnectionStatusToken{};
    std::shared_ptr<InputCallbackGate> inputCallbackGate = std::make_shared<InputCallbackGate>();
};

struct ProControllerPlayer {
    ConnectedJoyCon controller;
    PVIGEM_TARGET ds4Controller = nullptr;
    ControllerType type = ControllerType::ProController; // can also be NSOGCController
    std::unique_ptr<VibrationContext> vibCtx;
    // Per-device settings
    std::shared_ptr<std::atomic<bool>> swapABXYFlag = std::make_shared<std::atomic<bool>>(false);
    std::shared_ptr<std::atomic<bool>> isXboxModeFlag = std::make_shared<std::atomic<bool>>(false);
    uint64_t bleAddress = 0;
    winrt::event_token inputChangedToken{};
    std::shared_ptr<InputCallbackGate> inputCallbackGate = std::make_shared<InputCallbackGate>();
    winrt::event_token connectionStatusToken{};
};

// Button mapping application
inline void ApplyButtonMapping(DS4_REPORT_EX& report, ButtonMapping mapping) {
    auto& r = report.Report;
    switch (mapping) {
    case ButtonMapping::L3:     r.wButtons |= DS4_BUTTON_THUMB_LEFT; break;
    case ButtonMapping::R3:     r.wButtons |= DS4_BUTTON_THUMB_RIGHT; break;
    case ButtonMapping::L1:     r.wButtons |= DS4_BUTTON_SHOULDER_LEFT; break;
    case ButtonMapping::R1:     r.wButtons |= DS4_BUTTON_SHOULDER_RIGHT; break;
    case ButtonMapping::L2:     r.wButtons |= DS4_BUTTON_TRIGGER_LEFT; r.bTriggerL = 255; break;
    case ButtonMapping::R2:     r.wButtons |= DS4_BUTTON_TRIGGER_RIGHT; r.bTriggerR = 255; break;
    case ButtonMapping::CROSS:  r.wButtons |= DS4_BUTTON_CROSS; break;
    case ButtonMapping::CIRCLE: r.wButtons |= DS4_BUTTON_CIRCLE; break;
    case ButtonMapping::SQUARE: r.wButtons |= DS4_BUTTON_SQUARE; break;
    case ButtonMapping::TRIANGLE: r.wButtons |= DS4_BUTTON_TRIANGLE; break;
    case ButtonMapping::SHARE:  r.wButtons |= DS4_BUTTON_SHARE; break;
    case ButtonMapping::OPTIONS:r.wButtons |= DS4_BUTTON_OPTIONS; break;
    case ButtonMapping::DPAD_UP:    r.wButtons = (r.wButtons & ~0xF) | DS4_BUTTON_DPAD_NORTH; break;
    case ButtonMapping::DPAD_DOWN:  r.wButtons = (r.wButtons & ~0xF) | DS4_BUTTON_DPAD_SOUTH; break;
    case ButtonMapping::DPAD_LEFT:  r.wButtons = (r.wButtons & ~0xF) | DS4_BUTTON_DPAD_WEST; break;
    case ButtonMapping::DPAD_RIGHT: r.wButtons = (r.wButtons & ~0xF) | DS4_BUTTON_DPAD_EAST; break;
    default: break;
    }
}

// Keyboard input helper
inline void SendKeyboardInput(WORD virtualKey, bool keyDown) {
    INPUT input = {};
    input.type = INPUT_KEYBOARD;
    input.ki.wVk = virtualKey;
    input.ki.dwFlags = keyDown ? 0 : KEYEVENTF_KEYUP;
    SendInput(1, &input, sizeof(INPUT));
}

// Xbox 360 (XUSB) button mapping application
inline void ApplyButtonMappingXUSB(XUSB_REPORT& report, ButtonMapping mapping) {
    switch (mapping) {
    case ButtonMapping::L3:     report.wButtons |= XUSB_GAMEPAD_LEFT_THUMB; break;
    case ButtonMapping::R3:     report.wButtons |= XUSB_GAMEPAD_RIGHT_THUMB; break;
    case ButtonMapping::L1:     report.wButtons |= XUSB_GAMEPAD_LEFT_SHOULDER; break;
    case ButtonMapping::R1:     report.wButtons |= XUSB_GAMEPAD_RIGHT_SHOULDER; break;
    case ButtonMapping::L2:     report.bLeftTrigger = 255; break;
    case ButtonMapping::R2:     report.bRightTrigger = 255; break;
    case ButtonMapping::CROSS:  report.wButtons |= XUSB_GAMEPAD_A; break;
    case ButtonMapping::CIRCLE: report.wButtons |= XUSB_GAMEPAD_B; break;
    case ButtonMapping::SQUARE: report.wButtons |= XUSB_GAMEPAD_X; break;
    case ButtonMapping::TRIANGLE: report.wButtons |= XUSB_GAMEPAD_Y; break;
    case ButtonMapping::SHARE:  report.wButtons |= XUSB_GAMEPAD_BACK; break;
    case ButtonMapping::OPTIONS:report.wButtons |= XUSB_GAMEPAD_START; break;
    case ButtonMapping::DPAD_UP:    report.wButtons |= XUSB_GAMEPAD_DPAD_UP; break;
    case ButtonMapping::DPAD_DOWN:  report.wButtons |= XUSB_GAMEPAD_DPAD_DOWN; break;
    case ButtonMapping::DPAD_LEFT:  report.wButtons |= XUSB_GAMEPAD_DPAD_LEFT; break;
    case ButtonMapping::DPAD_RIGHT: report.wButtons |= XUSB_GAMEPAD_DPAD_RIGHT; break;
    default: break;
    }
}

// Optical mouse coordinates are absolute 16-bit values that wrap around.
// Convert two consecutive readings to a signed delta without 0xFFFF jump artifacts.
inline int16_t OpticalMouseDelta(int16_t current, int16_t previous) {
    int32_t delta = static_cast<int32_t>(current) - static_cast<int32_t>(previous);
    if (delta > 32767) delta -= 65536;
    else if (delta < -32768) delta += 65536;
    return static_cast<int16_t>(delta);
}

// GL/GR application for Pro controllers (Xbox 360 mode)
inline void ApplyGLGRMappingsXUSB(XUSB_REPORT& report, const std::vector<uint8_t>& buffer) {
    if (buffer.size() < 9) return;
    auto& config = ConfigManager::Instance().config.proConfig;
    if (config.layouts.empty()) return;

    int layoutIndex = config.activeLayoutIndex;
    if (layoutIndex < 0 || layoutIndex >= static_cast<int>(config.layouts.size())) {
        layoutIndex = 0;
        config.activeLayoutIndex = 0;
    }

    const GLGRLayout& activeLayout = config.layouts[layoutIndex];
    uint64_t state = 0;
    for (int i = 3; i <= 8; ++i) state = (state << 8) | buffer[i];

    constexpr uint64_t BUTTON_GL_MASK = 0x000000000200;
    constexpr uint64_t BUTTON_GR_MASK = 0x000000000100;

    if (state & BUTTON_GL_MASK) ApplyButtonMappingXUSB(report, activeLayout.glMapping);
    if (state & BUTTON_GR_MASK) ApplyButtonMappingXUSB(report, activeLayout.grMapping);
}

// GL/GR application for Pro controllers
inline void ApplyGLGRMappings(DS4_REPORT_EX& report, const std::vector<uint8_t>& buffer) {
    if (buffer.size() < 9) return;
    auto& config = ConfigManager::Instance().config.proConfig;
    if (config.layouts.empty()) return;

    int layoutIndex = config.activeLayoutIndex;
    if (layoutIndex < 0 || layoutIndex >= static_cast<int>(config.layouts.size())) {
        layoutIndex = 0;
        config.activeLayoutIndex = 0;
    }

    const GLGRLayout& activeLayout = config.layouts[layoutIndex];
    uint64_t state = 0;
    for (int i = 3; i <= 8; ++i) state = (state << 8) | buffer[i];

    constexpr uint64_t BUTTON_GL_MASK = 0x000000000200;
    constexpr uint64_t BUTTON_GR_MASK = 0x000000000100;

    if (state & BUTTON_GL_MASK) ApplyButtonMapping(report, activeLayout.glMapping);
    if (state & BUTTON_GR_MASK) ApplyButtonMapping(report, activeLayout.grMapping);
}

// Special button handling statics
static bool g_screenshotButtonPressed = false;
static bool g_cButtonPressed = false;
static bool g_comboPressed = false;
static std::atomic<bool> g_openManagementWindow(false);

inline void HandleSpecialProButtons(const std::vector<uint8_t>& buffer) {
    if (buffer.size() < 9) return;
    uint64_t state = 0;
    for (int i = 3; i <= 8; ++i) state = (state << 8) | buffer[i];

    // Screenshot -> F12
    constexpr uint64_t BUTTON_SCREENSHOT_MASK = 0x000020000000;
    bool screenshotPressed = (state & BUTTON_SCREENSHOT_MASK) != 0;
    if (screenshotPressed && !g_screenshotButtonPressed) SendKeyboardInput(VK_F12, true);
    else if (!screenshotPressed && g_screenshotButtonPressed) SendKeyboardInput(VK_F12, false);
    g_screenshotButtonPressed = screenshotPressed;

    // ZL+ZR+GL+GR combo
    constexpr uint64_t TRIGGER_LT = 0x000000800000;
    constexpr uint64_t TRIGGER_RT = 0x008000000000;
    constexpr uint64_t GL_MASK = 0x000000000200;
    constexpr uint64_t GR_MASK = 0x000000000100;
    bool comboActive = (state & TRIGGER_LT) && (state & TRIGGER_RT) && (state & GL_MASK) && (state & GR_MASK);
    if (comboActive && !g_comboPressed) g_openManagementWindow.store(true);
    g_comboPressed = comboActive;

    // C button -> cycle layout
    constexpr uint64_t BUTTON_C_MASK = 0x000040000000;
    bool cPressed = (state & BUTTON_C_MASK) != 0;
    if (cPressed && !g_cButtonPressed) {
        auto& config = ConfigManager::Instance().config.proConfig;
        if (!config.layouts.empty()) {
            config.activeLayoutIndex = (config.activeLayoutIndex + 1) % config.layouts.size();
            ConfigManager::Instance().Save();
        }
    }
    g_cButtonPressed = cPressed;
}

class PlayerManager {
public:
    static PlayerManager& Instance() {
        static PlayerManager inst;
        return inst;
    }

    std::unique_lock<std::mutex> LockPlayersList() const {
        return std::unique_lock<std::mutex>(playersListMutex);
    }

    int GetPlayerCount() const {
        std::lock_guard<std::mutex> lock(playersListMutex);
        return GetPlayerCountUnlocked();
    }

    // Player data accessors for UI (caller must hold LockPlayersList())
    std::vector<std::unique_ptr<SingleJoyConPlayer>>& GetSinglePlayers() { return singlePlayers; }
    std::vector<std::unique_ptr<DualJoyConPlayer>>& GetDualPlayers() { return dualPlayers; }
    std::vector<ProControllerPlayer>& GetProPlayers() { return proPlayers; }

    void InitializeAutoReconnect() {
        DeviceManager::Instance().ConfigureReconnectListener(
            [this](uint64_t bleAddress) {
                return ShouldAutoReconnectAddress(bleAddress);
            },
            [this](ConnectedJoyCon cj) {
                HandleReconnectedController(std::move(cj));
            },
            [this](uint64_t bleAddress, ConnectionError error) {
                HandleReconnectFailure(bleAddress, std::move(error));
            });
        SyncReconnectListener();
    }

    void SyncReconnectListener() {
        if (shuttingDown.load(std::memory_order_acquire)) {
            DeviceManager::Instance().SetReconnectListenerEnabled(false);
            return;
        }
        bool autoEnabled = false;
        {
            std::lock_guard<std::mutex> cfgLock(ConfigManager::Instance().configMutex);
            autoEnabled = ConfigManager::Instance().config.autoReconnect;
        }
        bool manualActive = HasActiveManualReconnect();
        bool shouldListen = (autoEnabled && HasOfflineSavedDevices()) || manualActive;
        DeviceManager::Instance().SetReconnectListenerEnabled(shouldListen);
    }

    void TickReconnectListener() {
        bool expired = false;
        {
            std::lock_guard<std::mutex> lock(reconnectStateMutex);
            if (manualReconnectTargetAddr != 0 &&
                std::chrono::steady_clock::now() >= manualReconnectDeadline) {
                manualReconnectTargetAddr = 0;
                expired = true;
            }
        }
        if (expired) {
            SyncReconnectListener();
        }
    }

    void ProcessPendingDisconnects() {
        std::vector<uint64_t> addresses;
        {
            std::lock_guard<std::mutex> lock(disconnectQueueMutex);
            if (pendingDisconnects.empty()) return;
            addresses.swap(pendingDisconnects);
        }
        std::sort(addresses.begin(), addresses.end());
        addresses.erase(std::unique(addresses.begin(), addresses.end()), addresses.end());

        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            if (shuttingDown.load(std::memory_order_acquire)) return;
            for (uint64_t addr : addresses) {
                HandleDisconnectedAddressUnlocked(addr);
            }
        }
        SyncReconnectListener();
    }

    void StartManualReconnect(uint64_t primaryBleAddr) {
        auto saved = ConfigManager::Instance().FindSavedDeviceByAddress(primaryBleAddr);
        if (!saved) return;
        {
            std::lock_guard<std::mutex> lock(reconnectStateMutex);
            reconnectCooldownUntil.erase(saved->bleAddress);
            lastReconnectErrors.erase(saved->bleAddress);
            if (saved->secondaryBleAddress != 0) {
                reconnectCooldownUntil.erase(saved->secondaryBleAddress);
                lastReconnectErrors.erase(saved->secondaryBleAddress);
            }
            manualReconnectTargetAddr = saved->bleAddress;
            manualReconnectDeadline = std::chrono::steady_clock::now() + std::chrono::seconds(30);
        }
        SyncReconnectListener();
    }

    void CancelManualReconnect(uint64_t primaryBleAddr) {
        bool cleared = false;
        {
            std::lock_guard<std::mutex> lock(reconnectStateMutex);
            if (manualReconnectTargetAddr == primaryBleAddr) {
                manualReconnectTargetAddr = 0;
                cleared = true;
            }
        }
        if (cleared) SyncReconnectListener();
    }

    void DisconnectPartialDual(uint64_t primaryBleAddr) {
        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            RemovePartialDualUnlocked(primaryBleAddr, std::chrono::seconds(15));
        }
        SyncReconnectListener();
    }

    void ForgetSavedDevice(uint64_t primaryBleAddr) {
        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            RemovePartialDualUnlocked(primaryBleAddr, std::chrono::seconds(0));
            {
                std::lock_guard<std::mutex> lock(reconnectStateMutex);
                if (manualReconnectTargetAddr == primaryBleAddr) {
                    manualReconnectTargetAddr = 0;
                }
            }
            ConfigManager::Instance().RemoveSavedDevice(primaryBleAddr);
        }
        SyncReconnectListener();
    }

    bool IsSavedDeviceConnected(const SavedDevice& dev) const {
        std::lock_guard<std::mutex> lock(playersListMutex);
        return IsSavedDeviceConnectedUnlocked(dev);
    }

    bool IsManualReconnectTarget(uint64_t primaryBleAddr) const {
        if (primaryBleAddr == 0) return false;
        std::lock_guard<std::mutex> lock(reconnectStateMutex);
        return manualReconnectTargetAddr == primaryBleAddr &&
               std::chrono::steady_clock::now() < manualReconnectDeadline;
    }

    SavedDeviceState GetSavedDeviceState(const SavedDevice& dev) const {
        if (IsSavedDeviceConnected(dev)) {
            return SavedDeviceState::Connected;
        }
        bool hasPartialRight = false;
        bool hasPartialLeft = false;
        bool manualActive = false;
        {
            std::lock_guard<std::mutex> lock(reconnectStateMutex);
            auto it = partialDualConnections.find(dev.bleAddress);
            if (it != partialDualConnections.end()) {
                hasPartialRight = it->second.hasRight;
                hasPartialLeft = it->second.hasLeft;
            }
            manualActive = (manualReconnectTargetAddr == dev.bleAddress &&
                            std::chrono::steady_clock::now() < manualReconnectDeadline);
        }
        if (hasPartialRight) return SavedDeviceState::PartialRightConnected;
        if (hasPartialLeft) return SavedDeviceState::PartialLeftConnected;

        auto& dm = DeviceManager::Instance();
        if (dm.IsAddressConnecting(dev.bleAddress) ||
            (dev.secondaryBleAddress != 0 && dm.IsAddressConnecting(dev.secondaryBleAddress))) {
            return SavedDeviceState::Connecting;
        }
        bool autoEnabled = false;
        {
            std::lock_guard<std::mutex> cfgLock(ConfigManager::Instance().configMutex);
            autoEnabled = ConfigManager::Instance().config.autoReconnect;
        }
        if ((autoEnabled && dm.IsReconnectListenerRunning()) || manualActive) {
            return SavedDeviceState::WaitingReconnect;
        }
        return SavedDeviceState::Offline;
    }

    uint64_t GetPendingDualRightAddress() const {
        std::lock_guard<std::mutex> lock(playerOperationsMutex);
        return pendingDualRight.bleAddress;
    }

    // Add a Single JoyCon player from async scan result
    bool AddSingleJoyCon(ConnectedJoyCon cj, JoyConSide side, JoyConOrientation orientation,
                         ConnectionError* error = nullptr, bool saveDevice = true) {
        bool ok = false;
        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            ok = AddSingleJoyConUnlocked(std::move(cj), side, orientation, error, saveDevice);
        }
        if (ok) SyncReconnectListener();
        return ok;
    }

private:
    bool AddSingleJoyConUnlocked(ConnectedJoyCon cj, JoyConSide side, JoyConOrientation orientation,
                                 ConnectionError* error, bool saveDevice) {
        if (error) *error = {};
        if (shuttingDown.load(std::memory_order_acquire))
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer);
        if (IsAddressConnected(cj.bleAddress)) {
            APP_LOG_WARNING("Single Joy-Con address %llu is already active", cj.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer, "Controller already connected");
        }
        ClearPartialEntriesForAddressUnlocked(cj.bleAddress);

        APP_LOG_INFO("Adding single Joy-Con (address: %llu, side: %d, orientation: %d)",
                     cj.bleAddress, static_cast<int>(side), static_cast<int>(orientation));
        if (!cj.inputChar) {
            APP_LOG_ERROR("Single Joy-Con has no input-report characteristic (address: %llu); cannot subscribe",
                          cj.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::UnsupportedController,
                ConnectionErrorStage::RegisterInput);
        }
        if (!cj.writeChar) {
            APP_LOG_WARNING("Single Joy-Con has no write-command characteristic (address: %llu); "
                            "LED and command features will be unavailable",
                            cj.bleAddress);
        }

        auto& vigem = ViGEmManager::Instance();
        DeviceSettings devSettings = ConfigManager::Instance().GetDeviceSettings(cj.bleAddress);
        bool xboxMode = devSettings.useXboxEmulation;

        PVIGEM_TARGET target = xboxMode ? vigem.AllocX360() : vigem.AllocDS4();
        if (!target) {
            APP_LOG_ERROR("Failed to allocate/add ViGEm target for single Joy-Con");
            return ReportConnectionError(error, ConnectionErrorKind::VirtualControllerUnknown,
                ConnectionErrorStage::CreateVirtualController, "ViGEm target allocation failed");
        }
        VIGEM_ERROR vigemError = vigem.AddTarget(target);
        if (!VIGEM_SUCCESS(vigemError)) {
            std::string detail = ViGEmManager::DescribeError(vigemError);
            APP_LOG_ERROR("Failed to add ViGEm target for single Joy-Con: %s", detail.c_str());
            vigem_target_free(target);
            return ReportConnectionError(error,
                ViGEmManager::HasSuggestedSolution(vigemError)
                    ? ConnectionErrorKind::VirtualController
                    : ConnectionErrorKind::VirtualControllerUnknown,
                ConnectionErrorStage::CreateVirtualController, std::move(detail));
        }

        auto newPlayer = std::make_unique<SingleJoyConPlayer>(cj, target, side, orientation);
        auto& player = *newPlayer;
        player.bleAddress = cj.bleAddress;
        player.swapABXY = devSettings.swapABXY;
        player.isXboxMode = xboxMode;
        auto& mouseConfig = ConfigManager::Instance().config.mouseConfig;

        // Keep the callback context heap allocated for the lifetime of the ViGEm target.
        player.vibCtx = std::make_unique<VibrationContext>();
        player.vibCtx->vibrationChar = cj.vibrationChar;
        player.vibCtx->reportKind = VibrationReportKind::SingleMotor;

        try {
            player.inputChangedToken = player.joycon.inputChar.ValueChanged(
                [joyconSide = player.side, joyconOrientation = player.orientation,
                 playerPtr = &player, callbackGate = player.inputCallbackGate, &mouseConfig]
                (GattCharacteristic const&, GattValueChangedEventArgs const& args)
            {
                std::lock_guard<std::mutex> callbackLock(callbackGate->mutex);
                if (!callbackGate->active) return;

            // Boost BLE callback thread priority once for lower input latency
            thread_local bool prioritySet = false;
            if (!prioritySet) {
                SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_HIGHEST);
                prioritySet = true;
            }
            auto reader = DataReader::FromBuffer(args.CharacteristicValue());
            std::vector<uint8_t> buffer(reader.UnconsumedBufferLength());
            reader.ReadBytes(buffer);

            // Mouse mode (Right JoyCon only)
            if (joyconSide == JoyConSide::Right && mouseConfig.chatKeyEnabled) {
                uint32_t btnState = ExtractButtonState(buffer);
                bool chatPressed = (btnState & 0x000040) != 0;

                if (chatPressed && !playerPtr->wasChatPressed) {
                    playerPtr->mouseMode = (playerPtr->mouseMode + 1) % 4;
                    APP_LOG_DEBUG("Single Joy-Con CHAT button pressed; mouse mode changed to %d", playerPtr->mouseMode);
                    uint8_t ledPattern = 0x01;
                    if (playerPtr->mouseMode == 1) ledPattern = 0x02;
                    else if (playerPtr->mouseMode == 2) ledPattern = 0x04;
                    else if (playerPtr->mouseMode == 3) ledPattern = 0x08;
                    SetPlayerLEDsAsync(playerPtr->joycon.writeChar, ledPattern);
                    EmitSoundAsync(playerPtr->joycon.writeChar);
                }
                playerPtr->wasChatPressed = chatPressed;

                if (playerPtr->mouseMode > 0) {
                    playerPtr->mouseInterpolActive.store(true, std::memory_order_relaxed);

                    // Optical mouse movement
                    auto [rawX, rawY] = GetRawOpticalMouse(buffer);
                    if (playerPtr->firstOpticalRead) {
                        playerPtr->lastOpticalX = rawX;
                        playerPtr->lastOpticalY = rawY;
                        playerPtr->firstOpticalRead = false;
                    } else {
                        int16_t dx = OpticalMouseDelta(rawX, playerPtr->lastOpticalX);
                        int16_t dy = OpticalMouseDelta(rawY, playerPtr->lastOpticalY);
                        playerPtr->lastOpticalX = rawX;
                        playerPtr->lastOpticalY = rawY;

                        {
                            float sensitivity = mouseConfig.fastSensitivity;
                            if (playerPtr->mouseMode == 2) sensitivity = mouseConfig.normalSensitivity;
                            else if (playerPtr->mouseMode == 3) sensitivity = mouseConfig.slowSensitivity;

                            float scaledDX = dx * sensitivity;
                            float scaledDY = dy * sensitivity;

                            if (mouseConfig.interpolationEnabled) {
                                // Update BLE report interval estimate (exponential moving average)
                                auto now = std::chrono::steady_clock::now();
                                if (playerPtr->bleTimestampInitialized) {
                                    float dtMs = std::chrono::duration<float, std::milli>(now - playerPtr->lastBLETimestamp).count();
                                    if (dtMs > 1.0f && dtMs < 100.0f) {
                                        float prev = playerPtr->reportIntervalMs.load(std::memory_order_relaxed);
                                        playerPtr->reportIntervalMs.store(prev * 0.7f + dtMs * 0.3f, std::memory_order_relaxed);
                                    }
                                }
                                playerPtr->lastBLETimestamp = now;
                                playerPtr->bleTimestampInitialized = true;

                                // Feed interpolation thread with new delta (replaces any pending)
                                playerPtr->pendingDX.store(scaledDX, std::memory_order_relaxed);
                                playerPtr->pendingDY.store(scaledDY, std::memory_order_relaxed);
                                playerPtr->newReportReady.store(true, std::memory_order_release);
                            } else if (dx != 0 || dy != 0) {
                                // Direct mode (no interpolation): original behavior
                                playerPtr->accumX += scaledDX;
                                playerPtr->accumY += scaledDY;

                                int moveX = static_cast<int>(playerPtr->accumX);
                                int moveY = static_cast<int>(playerPtr->accumY);

                                if (moveX != 0 || moveY != 0) {
                                    playerPtr->accumX -= moveX;
                                    playerPtr->accumY -= moveY;

                                    INPUT input = {};
                                    input.type = INPUT_MOUSE;
                                    input.mi.dx = moveX;
                                    input.mi.dy = moveY;
                                    input.mi.dwFlags = MOUSEEVENTF_MOVE;
                                    SendInput(1, &input, sizeof(INPUT));
                                }
                            }
                        }
                    }

                    // Mouse buttons
                    bool rPressed = (btnState & 0x004000) != 0;
                    bool zrPressed = (btnState & 0x008000) != 0;
                    bool stickPressed = (btnState & 0x000004) != 0;

                    if (rPressed && !playerPtr->leftBtnPressed) {
                        INPUT input = {}; input.type = INPUT_MOUSE; input.mi.dwFlags = MOUSEEVENTF_LEFTDOWN; SendInput(1, &input, sizeof(INPUT));
                    } else if (!rPressed && playerPtr->leftBtnPressed) {
                        INPUT input = {}; input.type = INPUT_MOUSE; input.mi.dwFlags = MOUSEEVENTF_LEFTUP; SendInput(1, &input, sizeof(INPUT));
                    }
                    playerPtr->leftBtnPressed = rPressed;

                    if (zrPressed && !playerPtr->rightBtnPressed) {
                        INPUT input = {}; input.type = INPUT_MOUSE; input.mi.dwFlags = MOUSEEVENTF_RIGHTDOWN; SendInput(1, &input, sizeof(INPUT));
                    } else if (!zrPressed && playerPtr->rightBtnPressed) {
                        INPUT input = {}; input.type = INPUT_MOUSE; input.mi.dwFlags = MOUSEEVENTF_RIGHTUP; SendInput(1, &input, sizeof(INPUT));
                    }
                    playerPtr->rightBtnPressed = zrPressed;

                    if (stickPressed && !playerPtr->middleBtnPressed) {
                        INPUT input = {}; input.type = INPUT_MOUSE; input.mi.dwFlags = MOUSEEVENTF_MIDDLEDOWN; SendInput(1, &input, sizeof(INPUT));
                    } else if (!stickPressed && playerPtr->middleBtnPressed) {
                        INPUT input = {}; input.type = INPUT_MOUSE; input.mi.dwFlags = MOUSEEVENTF_MIDDLEUP; SendInput(1, &input, sizeof(INPUT));
                    }
                    playerPtr->middleBtnPressed = stickPressed;

                    // Scroll with configurable speed
                    auto stickData = DecodeJoystick(buffer, joyconSide, joyconOrientation);
                    const int SCROLL_DEADZONE = 4000;
                    if (abs(stickData.y) > SCROLL_DEADZONE) {
                        float intensity = (abs(stickData.y) - SCROLL_DEADZONE) / (32767.0f - SCROLL_DEADZONE);
                        float speed = intensity * mouseConfig.scrollSpeed;
                        if (stickData.y > 0) playerPtr->scrollAccumulator -= speed;
                        else playerPtr->scrollAccumulator += speed;

                        if (abs(playerPtr->scrollAccumulator) >= 120.0f) {
                            int clicks = static_cast<int>(playerPtr->scrollAccumulator / 120.0f);
                            playerPtr->scrollAccumulator -= (clicks * 120.0f);
                            INPUT input = {};
                            input.type = INPUT_MOUSE;
                            input.mi.mouseData = clicks * 120;
                            input.mi.dwFlags = MOUSEEVENTF_WHEEL;
                            SendInput(1, &input, sizeof(INPUT));
                        }
                    } else {
                        playerPtr->scrollAccumulator = 0.0f;
                    }

                    // Side buttons
                    const int BUTTON_THRESHOLD = 28000;
                    if (stickData.x < -BUTTON_THRESHOLD) {
                        if (!playerPtr->mb4Pressed) {
                            INPUT input = {}; input.type = INPUT_MOUSE; input.mi.mouseData = XBUTTON1; input.mi.dwFlags = MOUSEEVENTF_XDOWN; SendInput(1, &input, sizeof(INPUT));
                            INPUT input2 = {}; input2.type = INPUT_MOUSE; input2.mi.mouseData = XBUTTON1; input2.mi.dwFlags = MOUSEEVENTF_XUP; SendInput(1, &input2, sizeof(INPUT));
                            playerPtr->mb4Pressed = true;
                        }
                    } else { playerPtr->mb4Pressed = false; }

                    if (stickData.x > BUTTON_THRESHOLD) {
                        if (!playerPtr->mb5Pressed) {
                            INPUT input = {}; input.type = INPUT_MOUSE; input.mi.mouseData = XBUTTON2; input.mi.dwFlags = MOUSEEVENTF_XDOWN; SendInput(1, &input, sizeof(INPUT));
                            INPUT input2 = {}; input2.type = INPUT_MOUSE; input2.mi.mouseData = XBUTTON2; input2.mi.dwFlags = MOUSEEVENTF_XUP; SendInput(1, &input2, sizeof(INPUT));
                            playerPtr->mb5Pressed = true;
                        }
                    } else { playerPtr->mb5Pressed = false; }

                    // Suppress inputs in DS4 report when mouse mode active
                    buffer[4] &= ~0x40;
                    buffer[4] &= ~0x80;
                    buffer[5] &= ~0x04;
                    if (buffer.size() >= 16) {
                        buffer[13] = 0x00;
                        buffer[14] = 0x08;
                        buffer[15] = 0x80;
                    }
                } else {
                    playerPtr->mouseInterpolActive.store(false, std::memory_order_relaxed);
                    playerPtr->firstOpticalRead = true;
                    playerPtr->accumX = 0.0f;
                    playerPtr->accumY = 0.0f;
                    playerPtr->pendingDX.store(0.0f, std::memory_order_relaxed);
                    playerPtr->pendingDY.store(0.0f, std::memory_order_relaxed);
                    playerPtr->newReportReady.store(false, std::memory_order_relaxed);
                    playerPtr->bleTimestampInitialized = false;
                }
            }

            if (playerPtr->isXboxMode) {
                XUSB_REPORT xreport = GenerateXUSBReport(buffer, joyconSide, joyconOrientation);
                if (playerPtr->swapABXY) ApplyABXYSwapXUSB(xreport);
                vigem_target_x360_update(ViGEmManager::Instance().GetClient(), playerPtr->ds4Controller, xreport);
            } else {
                DS4_REPORT_EX report = GenerateDS4Report(buffer, joyconSide, joyconOrientation);
                ApplyGyroSensitivity(report, ConfigManager::Instance().config.gyroSensitivity);
                if (playerPtr->swapABXY) ApplyABXYSwap(report);
                vigem_target_ds4_update_ex(ViGEmManager::Instance().GetClient(), playerPtr->ds4Controller, report);
            }
            });
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Single Joy-Con input callback registration threw (address: %llu): %s",
                          cj.bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
            if (xboxMode)
                vigem_target_x360_unregister_notification(target);
            else
                vigem_target_ds4_unregister_notification(target);
            vigem.RemoveTarget(target);
            return ReportConnectionError(error, ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::RegisterInput, BluetoothLog::DescribeHResultError(e));
        } catch (...) {
            APP_LOG_ERROR("Single Joy-Con input callback registration threw an unknown exception (address: %llu)",
                          cj.bleAddress);
            if (xboxMode)
                vigem_target_x360_unregister_notification(target);
            else
                vigem_target_ds4_unregister_notification(target);
            vigem.RemoveTarget(target);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::RegisterInput);
        }

        GattCommunicationStatus status = GattCommunicationStatus::Success;
        std::string subscribeDetail;
        try {
            status = player.joycon.inputChar.WriteClientCharacteristicConfigurationDescriptorAsync(
                GattClientCharacteristicConfigurationDescriptorValue::Notify).get();
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Single Joy-Con input notification subscription threw (address: %llu): %s",
                          cj.bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
            status = GattCommunicationStatus::Unreachable;
            subscribeDetail = BluetoothLog::DescribeHResultError(e);
        } catch (...) {
            APP_LOG_ERROR("Single Joy-Con input notification subscription threw an unknown exception (address: %llu)",
                          cj.bleAddress);
            status = GattCommunicationStatus::Unreachable;
        }

        if (status == GattCommunicationStatus::Success) {
            APP_LOG_INFO("Single Joy-Con input notification subscription succeeded (address: %llu)",
                         cj.bleAddress);
        } else {
            APP_LOG_ERROR("Single Joy-Con input notification subscription failed (address: %llu): %s",
                          cj.bleAddress, BluetoothLog::DescribeGattStatus(status).c_str());
            DisableInputCallback(player.joycon.inputChar,
                                 player.inputChangedToken,
                                 player.inputCallbackGate);
            if (xboxMode)
                vigem_target_x360_unregister_notification(target);
            else
                vigem_target_ds4_unregister_notification(target);
            vigem.RemoveTarget(target);
            return ReportConnectionError(error,
                status == GattCommunicationStatus::AccessDenied
                    ? ConnectionErrorKind::GattAccessDenied
                    : ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::SubscribeNotifications,
                subscribeDetail.empty() ? BluetoothLog::DescribeGattStatus(status)
                                        : std::move(subscribeDetail));
        }

        StartVibrationWorker(*player.vibCtx);
        if (xboxMode) {
            vigem_target_x360_register_notification(
                vigem.GetClient(), target, X360VibrationCallback, player.vibCtx.get());
        } else {
            vigem_target_ds4_register_notification(
                vigem.GetClient(), target, DS4VibrationCallback, player.vibCtx.get());
        }

        if (player.joycon.writeChar) {
            SendCustomCommands(player.joycon.writeChar, 0x37, true);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            SetPlayerLEDs(player.joycon.writeChar, static_cast<uint8_t>(1 << GetPlayerCount()));
            EmitSound(player.joycon.writeChar);
        }

        player.connectionStatusToken = RegisterDisconnectHandler(
            player.joycon.device, cj.bleAddress, player.inputCallbackGate);

        {
            try {
                std::lock_guard<std::mutex> playersLock(playersListMutex);
                singlePlayers.push_back(std::move(newPlayer));
            } catch (...) {
                UnregisterDisconnectHandler(player.joycon.device, player.connectionStatusToken);
                DisableInputCallback(player.joycon.inputChar,
                                     player.inputChangedToken,
                                     player.inputCallbackGate);
                if (xboxMode)
                    vigem_target_x360_unregister_notification(target);
                else
                    vigem_target_ds4_unregister_notification(target);
                StopVibrationWorker(*player.vibCtx);
                vigem.RemoveTarget(target);
                APP_LOG_ERROR("Failed to store single Joy-Con player (address: %llu)", cj.bleAddress);
                return ReportConnectionError(error, ConnectionErrorKind::Internal,
                    ConnectionErrorStage::StorePlayer);
            }
        }

        // Start mouse interpolation thread (shared across all single joycons)
        StartMouseInterpolThread();

        if (saveDevice) {
            ConfigManager::Instance().UpsertSavedDevice({
                cj.bleAddress, 0, ControllerType::SingleJoyCon, side, orientation, GyroSource::Right
            });
        }
        ClearAddressReconnectState(cj.bleAddress);

        APP_LOG_INFO("Single Joy-Con add completed (success: %d, total players: %d)",
                     (status == GattCommunicationStatus::Success) ? 1 : 0, GetPlayerCount());
        return true;
    }

public:
    // Clear pending dual JoyCon state (release BLE references)
    void ClearPendingDual() {
        std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
        CloseConnectedJoyCon(pendingDualRight);
        pendingDualGyro = GyroSource::Right;
    }

    // Add Dual JoyCon player (needs two separate scans)
    bool AddDualJoyConFirstStep(ConnectedJoyCon rightJoyCon, GyroSource gyroSource,
                               ConnectionError* error = nullptr) {
        std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
        if (error) *error = {};
        if (shuttingDown.load(std::memory_order_acquire))
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer);

        APP_LOG_INFO("Dual Joy-Con first step: right Joy-Con paired (address: %llu, gyro: %d)",
                     rightJoyCon.bleAddress, static_cast<int>(gyroSource));
        if (!rightJoyCon.inputChar) {
            APP_LOG_ERROR("Right Joy-Con has no input-report characteristic (address: %llu); cannot subscribe",
                          rightJoyCon.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::UnsupportedController,
                ConnectionErrorStage::RegisterInput);
        }
        if (!rightJoyCon.writeChar) {
            APP_LOG_WARNING("Right Joy-Con has no write-command characteristic (address: %llu); "
                            "LED and command features will be unavailable",
                            rightJoyCon.bleAddress);
        }

        pendingDualRight = rightJoyCon;
        pendingDualGyro = gyroSource;
        if (rightJoyCon.writeChar) {
            SendCustomCommands(rightJoyCon.writeChar, 0x37, true);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            SetPlayerLEDs(rightJoyCon.writeChar, 0x01);
            EmitSound(rightJoyCon.writeChar);
        }
        return true;
    }

    bool AddDualJoyConSecondStep(ConnectedJoyCon leftJoyCon, ConnectionError* error = nullptr) {
        bool ok = false;
        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            if (error) *error = {};
            if (shuttingDown.load(std::memory_order_acquire)) {
                return ReportConnectionError(error, ConnectionErrorKind::Internal,
                    ConnectionErrorStage::StorePlayer);
            }
            if (leftJoyCon.bleAddress == pendingDualRight.bleAddress) {
                APP_LOG_WARNING("Dual Joy-Con second step matched the same address %llu as right Joy-Con", leftJoyCon.bleAddress);
                CloseConnectedJoyCon(pendingDualRight);
                ClearPendingDualUnlocked();
                return ReportConnectionError(error, ConnectionErrorKind::DeviceUnavailable,
                    ConnectionErrorStage::OpenDevice, "Left Joy-Con matched right Joy-Con address");
            }
            ok = CompleteDualJoyConUnlocked(pendingDualRight, std::move(leftJoyCon),
                                            pendingDualGyro, true, true, error);
            if (!ok) {
                CloseConnectedJoyCon(pendingDualRight);
            }
            ClearPendingDualUnlocked();
        }
        if (ok) SyncReconnectListener();
        return ok;
    }

private:
    bool CompleteDualJoyConUnlocked(ConnectedJoyCon rightJoyCon,
                                    ConnectedJoyCon leftJoyCon,
                                    GyroSource gyroSource,
                                    bool initLeftJoyCon,
                                    bool saveDevice,
                                    ConnectionError* error) {
        if (error) *error = {};
        if (shuttingDown.load(std::memory_order_acquire))
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer);

        APP_LOG_INFO("Dual Joy-Con pairing: right=%llu left=%llu",
                     rightJoyCon.bleAddress, leftJoyCon.bleAddress);
        if (leftJoyCon.bleAddress == rightJoyCon.bleAddress) {
            APP_LOG_ERROR("Dual Joy-Con left and right addresses are identical (%llu)", rightJoyCon.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::DeviceUnavailable,
                ConnectionErrorStage::OpenDevice, "Duplicate Joy-Con address");
        }
        if (!leftJoyCon.inputChar) {
            APP_LOG_ERROR("Left Joy-Con has no input-report characteristic (address: %llu); cannot subscribe",
                          leftJoyCon.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::UnsupportedController,
                ConnectionErrorStage::RegisterInput);
        }
        if (!rightJoyCon.inputChar) {
            APP_LOG_ERROR("Right Joy-Con has no input-report characteristic (address: %llu); cannot subscribe",
                          rightJoyCon.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::UnsupportedController,
                ConnectionErrorStage::RegisterInput);
        }
        if (IsAddressConnected(rightJoyCon.bleAddress) || IsAddressConnected(leftJoyCon.bleAddress)) {
            APP_LOG_WARNING("Dual Joy-Con address already active (right=%llu, left=%llu)",
                            rightJoyCon.bleAddress, leftJoyCon.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer, "Controller already connected");
        }
        ClearPartialEntriesForAddressUnlocked(rightJoyCon.bleAddress);
        ClearPartialEntriesForAddressUnlocked(leftJoyCon.bleAddress);

        if (initLeftJoyCon && leftJoyCon.writeChar) {
            SendCustomCommands(leftJoyCon.writeChar, 0x37, true);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            SetPlayerLEDs(leftJoyCon.writeChar, 0x08);
            EmitSound(leftJoyCon.writeChar);
        }

        auto& vigem = ViGEmManager::Instance();
        DeviceSettings devSettings = ConfigManager::Instance().GetDeviceSettings(rightJoyCon.bleAddress);
        bool xboxMode = devSettings.useXboxEmulation;

        PVIGEM_TARGET target = xboxMode ? vigem.AllocX360() : vigem.AllocDS4();
        if (!target) {
            APP_LOG_ERROR("Failed to allocate/add ViGEm target for dual Joy-Con");
            return ReportConnectionError(error, ConnectionErrorKind::VirtualControllerUnknown,
                ConnectionErrorStage::CreateVirtualController, "ViGEm target allocation failed");
        }
        VIGEM_ERROR vigemError = vigem.AddTarget(target);
        if (!VIGEM_SUCCESS(vigemError)) {
            std::string detail = ViGEmManager::DescribeError(vigemError);
            APP_LOG_ERROR("Failed to add ViGEm target for dual Joy-Con: %s", detail.c_str());
            vigem_target_free(target);
            return ReportConnectionError(error,
                ViGEmManager::HasSuggestedSolution(vigemError)
                    ? ConnectionErrorKind::VirtualController
                    : ConnectionErrorKind::VirtualControllerUnknown,
                ConnectionErrorStage::CreateVirtualController, std::move(detail));
        }

        auto dp = std::make_unique<DualJoyConPlayer>();
        dp->leftJoyCon = leftJoyCon;
        dp->rightJoyCon = rightJoyCon;
        dp->gyroSource = gyroSource;
        dp->ds4Controller = target;
        dp->bleAddress = rightJoyCon.bleAddress;
        dp->swapABXY = devSettings.swapABXY;
        dp->isXboxMode = xboxMode;
        dp->running.store(true);

        // Keep the callback context stable while both controller objects are active.
        dp->vibCtx = std::make_unique<VibrationContext>();
        dp->vibCtx->isDual = true;
        dp->vibCtx->reportKind = VibrationReportKind::SingleMotor;
        dp->vibCtx->vibrationCharLeft = leftJoyCon.vibrationChar;
        dp->vibCtx->vibrationCharRight = rightJoyCon.vibrationChar;

        try {
            dp->leftInputChangedToken = dp->leftJoyCon.inputChar.ValueChanged(
                [ptr = dp.get(), callbackGate = dp->inputCallbackGate]
                (GattCharacteristic const&, GattValueChangedEventArgs const& args) {
                std::lock_guard<std::mutex> callbackLock(callbackGate->mutex);
                if (!callbackGate->active) return;
                auto reader = DataReader::FromBuffer(args.CharacteristicValue());
                auto buf = std::make_shared<std::vector<uint8_t>>(reader.UnconsumedBufferLength());
                reader.ReadBytes(*buf);
                ptr->leftBufferAtomic.store(buf, std::memory_order_release);
                ptr->bufferCV.notify_one();
            });
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Dual Joy-Con left input callback registration threw: %s",
                          BluetoothLog::DescribeHResultError(e).c_str());
            CleanupUnpublishedDual(*dp);
            return ReportConnectionError(error, ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::RegisterInput, BluetoothLog::DescribeHResultError(e));
        } catch (...) {
            APP_LOG_ERROR("Dual Joy-Con left input callback registration threw an unknown exception");
            CleanupUnpublishedDual(*dp);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::RegisterInput);
        }

        GattCommunicationStatus leftSubscribeStatus = GattCommunicationStatus::Success;
        std::string leftSubscribeDetail;
        try {
            leftSubscribeStatus = dp->leftJoyCon.inputChar.WriteClientCharacteristicConfigurationDescriptorAsync(
                GattClientCharacteristicConfigurationDescriptorValue::Notify).get();
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Dual Joy-Con left notification subscription threw (address: %llu): %s",
                          leftJoyCon.bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
            leftSubscribeStatus = GattCommunicationStatus::Unreachable;
            leftSubscribeDetail = BluetoothLog::DescribeHResultError(e);
        } catch (...) {
            APP_LOG_ERROR("Dual Joy-Con left notification subscription threw an unknown exception (address: %llu)",
                          leftJoyCon.bleAddress);
            leftSubscribeStatus = GattCommunicationStatus::Unreachable;
        }

        if (leftSubscribeStatus == GattCommunicationStatus::Success) {
            APP_LOG_INFO("Dual Joy-Con left input notification subscription succeeded (address: %llu)",
                         leftJoyCon.bleAddress);
        } else {
            APP_LOG_ERROR("Dual Joy-Con left input notification subscription failed (address: %llu): %s",
                          leftJoyCon.bleAddress,
                          BluetoothLog::DescribeGattStatus(leftSubscribeStatus).c_str());
            CleanupUnpublishedDual(*dp);
            return ReportConnectionError(error,
                leftSubscribeStatus == GattCommunicationStatus::AccessDenied
                    ? ConnectionErrorKind::GattAccessDenied
                    : ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::SubscribeNotifications,
                leftSubscribeDetail.empty() ? BluetoothLog::DescribeGattStatus(leftSubscribeStatus)
                                            : std::move(leftSubscribeDetail));
        }

        try {
            dp->rightInputChangedToken = dp->rightJoyCon.inputChar.ValueChanged(
                [ptr = dp.get(), callbackGate = dp->inputCallbackGate]
                (GattCharacteristic const&, GattValueChangedEventArgs const& args) {
                std::lock_guard<std::mutex> callbackLock(callbackGate->mutex);
                if (!callbackGate->active) return;
                auto reader = DataReader::FromBuffer(args.CharacteristicValue());
                auto buf = std::make_shared<std::vector<uint8_t>>(reader.UnconsumedBufferLength());
                reader.ReadBytes(*buf);
                ptr->rightBufferAtomic.store(buf, std::memory_order_release);
                ptr->bufferCV.notify_one();
            });
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Dual Joy-Con right input callback registration threw: %s",
                          BluetoothLog::DescribeHResultError(e).c_str());
            CleanupUnpublishedDual(*dp);
            return ReportConnectionError(error, ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::RegisterInput, BluetoothLog::DescribeHResultError(e));
        } catch (...) {
            APP_LOG_ERROR("Dual Joy-Con right input callback registration threw an unknown exception");
            CleanupUnpublishedDual(*dp);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::RegisterInput);
        }

        GattCommunicationStatus rightSubscribeStatus = GattCommunicationStatus::Success;
        std::string rightSubscribeDetail;
        try {
            rightSubscribeStatus = dp->rightJoyCon.inputChar.WriteClientCharacteristicConfigurationDescriptorAsync(
                GattClientCharacteristicConfigurationDescriptorValue::Notify).get();
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Dual Joy-Con right notification subscription threw (address: %llu): %s",
                          rightJoyCon.bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
            rightSubscribeStatus = GattCommunicationStatus::Unreachable;
            rightSubscribeDetail = BluetoothLog::DescribeHResultError(e);
        } catch (...) {
            APP_LOG_ERROR("Dual Joy-Con right notification subscription threw an unknown exception (address: %llu)",
                          rightJoyCon.bleAddress);
            rightSubscribeStatus = GattCommunicationStatus::Unreachable;
        }

        if (rightSubscribeStatus == GattCommunicationStatus::Success) {
            APP_LOG_INFO("Dual Joy-Con right input notification subscription succeeded (address: %llu)",
                         rightJoyCon.bleAddress);
        } else {
            APP_LOG_ERROR("Dual Joy-Con right input notification subscription failed (address: %llu): %s",
                          rightJoyCon.bleAddress,
                          BluetoothLog::DescribeGattStatus(rightSubscribeStatus).c_str());
            CleanupUnpublishedDual(*dp);
            return ReportConnectionError(error,
                rightSubscribeStatus == GattCommunicationStatus::AccessDenied
                    ? ConnectionErrorKind::GattAccessDenied
                    : ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::SubscribeNotifications,
                rightSubscribeDetail.empty() ? BluetoothLog::DescribeGattStatus(rightSubscribeStatus)
                                             : std::move(rightSubscribeDetail));
        }

        try {
            dp->updateThread = std::thread([ptr = dp.get()]() {
                // Elevate merge thread priority for responsive dual JoyCon input
                SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL);
                std::shared_ptr<std::vector<uint8_t>> prevLeft, prevRight;
                while (ptr->running.load(std::memory_order_acquire)) {
                    {
                        std::unique_lock<std::mutex> lock(ptr->bufferMutex);
                        ptr->bufferCV.wait_for(lock, std::chrono::milliseconds(2));
                    }
                    auto leftBuf = ptr->leftBufferAtomic.load(std::memory_order_acquire);
                    auto rightBuf = ptr->rightBufferAtomic.load(std::memory_order_acquire);
                    if (leftBuf->empty() || rightBuf->empty()) continue;
                    // Submit update if either side has new data (don't wait for both)
                    if (leftBuf == prevLeft && rightBuf == prevRight) continue;
                    prevLeft = leftBuf;
                    prevRight = rightBuf;
                    if (ptr->isXboxMode) {
                        XUSB_REPORT xreport = GenerateDualJoyConXUSBReport(*leftBuf, *rightBuf);
                        if (ptr->swapABXY) ApplyABXYSwapXUSB(xreport);
                        vigem_target_x360_update(ViGEmManager::Instance().GetClient(), ptr->ds4Controller, xreport);
                    } else {
                        DS4_REPORT_EX report = GenerateDualJoyConDS4Report(*leftBuf, *rightBuf, ptr->gyroSource);
                        ApplyGyroSensitivity(report, ConfigManager::Instance().config.gyroSensitivity);
                        if (ptr->swapABXY) ApplyABXYSwap(report);
                        vigem_target_ds4_update_ex(ViGEmManager::Instance().GetClient(), ptr->ds4Controller, report);
                    }
                }
            });
        } catch (...) {
            APP_LOG_ERROR("Failed to start dual Joy-Con update thread");
            CleanupUnpublishedDual(*dp);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StartWorker);
        }

        StartVibrationWorker(*dp->vibCtx);
        if (xboxMode) {
            vigem_target_x360_register_notification(
                vigem.GetClient(), target, X360VibrationCallback, dp->vibCtx.get());
        } else {
            vigem_target_ds4_register_notification(
                vigem.GetClient(), target, DS4VibrationCallback, dp->vibCtx.get());
        }

        dp->leftConnectionStatusToken = RegisterDisconnectHandler(
            dp->leftJoyCon.device, dp->leftJoyCon.bleAddress, dp->inputCallbackGate);
        dp->rightConnectionStatusToken = RegisterDisconnectHandler(
            dp->rightJoyCon.device, dp->rightJoyCon.bleAddress, dp->inputCallbackGate);

        try {
            std::lock_guard<std::mutex> playersLock(playersListMutex);
            dualPlayers.push_back(std::move(dp));
        } catch (...) {
            UnregisterDisconnectHandler(dp->leftJoyCon.device, dp->leftConnectionStatusToken);
            UnregisterDisconnectHandler(dp->rightJoyCon.device, dp->rightConnectionStatusToken);
            CleanupUnpublishedDual(*dp);
            APP_LOG_ERROR("Failed to store dual Joy-Con player");
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer);
        }

        if (saveDevice) {
            ConfigManager::Instance().UpsertSavedDevice({
                rightJoyCon.bleAddress, leftJoyCon.bleAddress, ControllerType::DualJoyCon,
                JoyConSide::Right, JoyConOrientation::Upright, gyroSource
            });
        }
        ClearAddressReconnectState(rightJoyCon.bleAddress);
        ClearAddressReconnectState(leftJoyCon.bleAddress);
        APP_LOG_INFO("Dual Joy-Con add completed (total players: %d)", GetPlayerCount());
        return true;
    }

public:
    // Add Pro Controller or NSO GC
    bool AddProOrGC(ConnectedJoyCon controller, ControllerType type,
                    ConnectionError* error = nullptr, bool saveDevice = true) {
        bool ok = false;
        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            ok = AddProOrGCUnlocked(std::move(controller), type, error, saveDevice);
        }
        if (ok) SyncReconnectListener();
        return ok;
    }

private:
    bool AddProOrGCUnlocked(ConnectedJoyCon controller, ControllerType type,
                            ConnectionError* error, bool saveDevice) {
        if (error) *error = {};
        if (shuttingDown.load(std::memory_order_acquire))
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer);
        if (IsAddressConnected(controller.bleAddress)) {
            APP_LOG_WARNING("Pro/NSO-GC address %llu is already active", controller.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer, "Controller already connected");
        }
        ClearPartialEntriesForAddressUnlocked(controller.bleAddress);

        APP_LOG_INFO("Adding Pro/NSO-GC controller (address: %llu, type: %d)",
                     controller.bleAddress, static_cast<int>(type));
        if (!controller.inputChar) {
            APP_LOG_ERROR("Pro/NSO-GC controller has no input-report characteristic (address: %llu); cannot subscribe",
                          controller.bleAddress);
            return ReportConnectionError(error, ConnectionErrorKind::UnsupportedController,
                ConnectionErrorStage::RegisterInput);
        }
        if (!controller.writeChar) {
            APP_LOG_WARNING("Pro/NSO-GC controller has no write-command characteristic (address: %llu); "
                            "LED and command features will be unavailable",
                            controller.bleAddress);
        }

        auto& vigem = ViGEmManager::Instance();
        DeviceSettings devSettings = ConfigManager::Instance().GetDeviceSettings(controller.bleAddress);
        bool xboxMode = devSettings.useXboxEmulation;

        PVIGEM_TARGET target = xboxMode ? vigem.AllocX360() : vigem.AllocDS4();
        if (!target) {
            APP_LOG_ERROR("Failed to allocate/add ViGEm target for Pro/NSO-GC controller");
            return ReportConnectionError(error, ConnectionErrorKind::VirtualControllerUnknown,
                ConnectionErrorStage::CreateVirtualController, "ViGEm target allocation failed");
        }
        VIGEM_ERROR vigemError = vigem.AddTarget(target);
        if (!VIGEM_SUCCESS(vigemError)) {
            std::string detail = ViGEmManager::DescribeError(vigemError);
            APP_LOG_ERROR("Failed to add ViGEm target for Pro/NSO-GC controller: %s", detail.c_str());
            vigem_target_free(target);
            return ReportConnectionError(error,
                ViGEmManager::HasSuggestedSolution(vigemError)
                    ? ConnectionErrorKind::VirtualController
                    : ConnectionErrorKind::VirtualControllerUnknown,
                ConnectionErrorStage::CreateVirtualController, std::move(detail));
        }

        if (type == ControllerType::ProController) {
            ConfigManager::Instance().EnsureDefaults();
            ConfigManager::Instance().Save();
        }

        // Create shared flags so BLE callback lambda can access them safely
        auto swapFlag = std::make_shared<std::atomic<bool>>(devSettings.swapABXY);
        auto xboxModeFlag = std::make_shared<std::atomic<bool>>(xboxMode);
        auto inputCallbackGate = std::make_shared<InputCallbackGate>();
        winrt::event_token inputChangedToken{};

        try {
        if (type == ControllerType::ProController) {
            if (xboxMode) {
                inputChangedToken = controller.inputChar.ValueChanged([target, swapFlag, inputCallbackGate](GattCharacteristic const&, GattValueChangedEventArgs const& args) mutable {
                    std::lock_guard<std::mutex> callbackLock(inputCallbackGate->mutex);
                    if (!inputCallbackGate->active) return;
                    thread_local bool prioritySet = false;
                    if (!prioritySet) { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL); prioritySet = true; }
                    auto reader = DataReader::FromBuffer(args.CharacteristicValue());
                    std::vector<uint8_t> buffer(reader.UnconsumedBufferLength());
                    reader.ReadBytes(buffer);
                    XUSB_REPORT xreport = GenerateProControllerXUSBReport(buffer);
                    ApplyGLGRMappingsXUSB(xreport, buffer);
                    if (swapFlag->load(std::memory_order_relaxed)) ApplyABXYSwapXUSB(xreport);
                    HandleSpecialProButtons(buffer);
                    vigem_target_x360_update(ViGEmManager::Instance().GetClient(), target, xreport);
                });
            } else {
                inputChangedToken = controller.inputChar.ValueChanged([target, swapFlag, inputCallbackGate](GattCharacteristic const&, GattValueChangedEventArgs const& args) mutable {
                    std::lock_guard<std::mutex> callbackLock(inputCallbackGate->mutex);
                    if (!inputCallbackGate->active) return;
                    thread_local bool prioritySet = false;
                    if (!prioritySet) { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL); prioritySet = true; }
                    auto reader = DataReader::FromBuffer(args.CharacteristicValue());
                    std::vector<uint8_t> buffer(reader.UnconsumedBufferLength());
                    reader.ReadBytes(buffer);
                    DS4_REPORT_EX report = GenerateProControllerReport(buffer);
                    ApplyGyroSensitivity(report, ConfigManager::Instance().config.gyroSensitivity);
                    ApplyGLGRMappings(report, buffer);
                    if (swapFlag->load(std::memory_order_relaxed)) ApplyABXYSwap(report);
                    HandleSpecialProButtons(buffer);
                    vigem_target_ds4_update_ex(ViGEmManager::Instance().GetClient(), target, report);
                });
            }
        } else {
            if (xboxMode) {
                inputChangedToken = controller.inputChar.ValueChanged([target, swapFlag, inputCallbackGate](GattCharacteristic const&, GattValueChangedEventArgs const& args) mutable {
                    std::lock_guard<std::mutex> callbackLock(inputCallbackGate->mutex);
                    if (!inputCallbackGate->active) return;
                    thread_local bool prioritySet = false;
                    if (!prioritySet) { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL); prioritySet = true; }
                    auto reader = DataReader::FromBuffer(args.CharacteristicValue());
                    std::vector<uint8_t> buffer(reader.UnconsumedBufferLength());
                    reader.ReadBytes(buffer);
                    XUSB_REPORT xreport = GenerateNSOGCXUSBReport(buffer);
                    if (swapFlag->load(std::memory_order_relaxed)) ApplyABXYSwapXUSB(xreport);
                    vigem_target_x360_update(ViGEmManager::Instance().GetClient(), target, xreport);
                });
            } else {
                inputChangedToken = controller.inputChar.ValueChanged([target, swapFlag, inputCallbackGate](GattCharacteristic const&, GattValueChangedEventArgs const& args) mutable {
                    std::lock_guard<std::mutex> callbackLock(inputCallbackGate->mutex);
                    if (!inputCallbackGate->active) return;
                    thread_local bool prioritySet = false;
                    if (!prioritySet) { SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_ABOVE_NORMAL); prioritySet = true; }
                    auto reader = DataReader::FromBuffer(args.CharacteristicValue());
                    std::vector<uint8_t> buffer(reader.UnconsumedBufferLength());
                    reader.ReadBytes(buffer);
                    DS4_REPORT_EX report = GenerateNSOGCReport(buffer);
                    ApplyGyroSensitivity(report, ConfigManager::Instance().config.gyroSensitivity);
                    if (swapFlag->load(std::memory_order_relaxed)) ApplyABXYSwap(report);
                    vigem_target_ds4_update_ex(ViGEmManager::Instance().GetClient(), target, report);
                });
            }
        }
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Pro/NSO-GC input callback registration threw (address: %llu): %s",
                          controller.bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
            vigem.RemoveTarget(target);
            return ReportConnectionError(error, ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::RegisterInput, BluetoothLog::DescribeHResultError(e));
        } catch (...) {
            APP_LOG_ERROR("Pro/NSO-GC input callback registration threw an unknown exception (address: %llu)",
                          controller.bleAddress);
            vigem.RemoveTarget(target);
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::RegisterInput);
        }

        GattCommunicationStatus proStatus = GattCommunicationStatus::Success;
        std::string proSubscribeDetail;
        try {
            proStatus = controller.inputChar.WriteClientCharacteristicConfigurationDescriptorAsync(
                GattClientCharacteristicConfigurationDescriptorValue::Notify).get();
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Pro/NSO-GC notification subscription threw (address: %llu): %s",
                          controller.bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
            proStatus = GattCommunicationStatus::Unreachable;
            proSubscribeDetail = BluetoothLog::DescribeHResultError(e);
        } catch (...) {
            APP_LOG_ERROR("Pro/NSO-GC notification subscription threw an unknown exception (address: %llu)",
                          controller.bleAddress);
            proStatus = GattCommunicationStatus::Unreachable;
        }

        if (proStatus == GattCommunicationStatus::Success) {
            APP_LOG_INFO("Pro/NSO-GC input notification subscription succeeded (address: %llu)",
                         controller.bleAddress);
        } else {
            APP_LOG_ERROR("Pro/NSO-GC input notification subscription failed (address: %llu): %s",
                          controller.bleAddress,
                          BluetoothLog::DescribeGattStatus(proStatus).c_str());
            DisableInputCallback(controller.inputChar, inputChangedToken, inputCallbackGate);
            vigem.RemoveTarget(target);
            return ReportConnectionError(error,
                proStatus == GattCommunicationStatus::AccessDenied
                    ? ConnectionErrorKind::GattAccessDenied
                    : ConnectionErrorKind::NotificationSubscription,
                ConnectionErrorStage::SubscribeNotifications,
                proSubscribeDetail.empty() ? BluetoothLog::DescribeGattStatus(proStatus)
                                           : std::move(proSubscribeDetail));
        }

        if (controller.writeChar) {
            uint8_t featureFlags = (type == ControllerType::ProController) ? 0x2F : 0x27;
            SendCustomCommands(controller.writeChar, featureFlags, false);
            std::this_thread::sleep_for(std::chrono::milliseconds(200));
            SetPlayerLEDs(controller.writeChar, static_cast<uint8_t>(1 << (GetPlayerCount())));
            EmitSound(controller.writeChar);
        }

        winrt::event_token connToken = RegisterDisconnectHandler(
            controller.device, controller.bleAddress, inputCallbackGate);
        try {
            std::lock_guard<std::mutex> playersLock(playersListMutex);
            proPlayers.push_back({ controller, target, type, nullptr, swapFlag, xboxModeFlag, controller.bleAddress, inputChangedToken, inputCallbackGate, connToken });
        } catch (...) {
            UnregisterDisconnectHandler(controller.device, connToken);
            DisableInputCallback(controller.inputChar, inputChangedToken, inputCallbackGate);
            vigem.RemoveTarget(target);
            APP_LOG_ERROR("Failed to store Pro/NSO-GC controller player");
            return ReportConnectionError(error, ConnectionErrorKind::Internal,
                ConnectionErrorStage::StorePlayer);
        }

        // Register vibration callback for pro/GC controller
        VibrationContext* vibCtxPtr = nullptr;
        {
            std::lock_guard<std::mutex> playersLock(playersListMutex);
            auto& pp = proPlayers.back();
            pp.vibCtx = std::make_unique<VibrationContext>();
            pp.vibCtx->vibrationChar = controller.vibrationChar;
            pp.vibCtx->reportKind = (type == ControllerType::ProController)
                ? VibrationReportKind::DualMotor
                : VibrationReportKind::GameCube;
            vibCtxPtr = pp.vibCtx.get();
        }
        StartVibrationWorker(*vibCtxPtr);
        if (xboxMode) {
            vigem_target_x360_register_notification(
                vigem.GetClient(), target, X360VibrationCallback, vibCtxPtr);
        } else {
            vigem_target_ds4_register_notification(
                vigem.GetClient(), target, DS4VibrationCallback, vibCtxPtr);
        }

        if (saveDevice) {
            ConfigManager::Instance().UpsertSavedDevice({
                controller.bleAddress, 0, type, JoyConSide::Left, JoyConOrientation::Upright, GyroSource::Right
            });
        }
        ClearAddressReconnectState(controller.bleAddress);

        APP_LOG_INFO("Pro/NSO-GC add completed (total players: %d)", GetPlayerCount());
        return true;
    }

public:
    // Remove player by index across all types
    void RemovePlayerByGlobalIndex(int globalIdx) {
        std::vector<uint64_t> removedAddresses;
        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            APP_LOG_INFO("Removing player at global index %d", globalIdx);
            int idx = globalIdx;
            std::unique_ptr<SingleJoyConPlayer> removedSingle;
            std::unique_ptr<DualJoyConPlayer> removedDual;
            std::optional<ProControllerPlayer> removedPro;

            {
                std::lock_guard<std::mutex> playersLock(playersListMutex);
                if (idx >= 0 && idx < (int)singlePlayers.size()) {
                    removedSingle = std::move(singlePlayers[idx]);
                    singlePlayers.erase(singlePlayers.begin() + idx);
                } else {
                    idx -= (int)singlePlayers.size();
                    if (idx >= 0 && idx < (int)dualPlayers.size()) {
                        removedDual = std::move(dualPlayers[idx]);
                        dualPlayers.erase(dualPlayers.begin() + idx);
                    } else {
                        idx -= (int)dualPlayers.size();
                        if (idx >= 0 && idx < (int)proPlayers.size()) {
                            removedPro = std::move(proPlayers[idx]);
                            proPlayers.erase(proPlayers.begin() + idx);
                        }
                    }
                }
            }

            if (removedSingle) {
                if (removedSingle->bleAddress != 0) removedAddresses.push_back(removedSingle->bleAddress);
                TeardownSinglePlayer(*removedSingle);
            } else if (removedDual) {
                if (removedDual->rightJoyCon.bleAddress != 0) removedAddresses.push_back(removedDual->rightJoyCon.bleAddress);
                if (removedDual->leftJoyCon.bleAddress != 0) removedAddresses.push_back(removedDual->leftJoyCon.bleAddress);
                TeardownDualPlayer(*removedDual, true, true);
            } else if (removedPro) {
                if (removedPro->bleAddress != 0) removedAddresses.push_back(removedPro->bleAddress);
                TeardownProPlayer(*removedPro);
            }

            if (!removedAddresses.empty()) {
                std::lock_guard<std::mutex> recLock(reconnectStateMutex);
                auto until = std::chrono::steady_clock::now() + std::chrono::seconds(15);
                for (uint64_t addr : removedAddresses) {
                    reconnectCooldownUntil[addr] = until;
                    lastReconnectErrors.erase(addr);
                }
            }
        }
        if (!removedAddresses.empty()) {
            SyncReconnectListener();
        }
    }

    void Shutdown() {
        if (shuttingDown.exchange(true, std::memory_order_acq_rel)) return;
        std::lock_guard<std::mutex> operationLock(playerOperationsMutex);

        APP_LOG_INFO("PlayerManager shutdown: disconnecting %d player(s)", GetPlayerCount());
        // Stop mouse interpolation thread
        mouseInterpolRunning.store(false);
        if (mouseInterpolThread.joinable()) mouseInterpolThread.join();

        std::vector<std::unique_ptr<DualJoyConPlayer>> localDual;
        std::vector<std::unique_ptr<SingleJoyConPlayer>> localSingle;
        std::vector<ProControllerPlayer> localPro;
        {
            std::lock_guard<std::mutex> playersLock(playersListMutex);
            localDual.swap(dualPlayers);
            localSingle.swap(singlePlayers);
            localPro.swap(proPlayers);
        }

        std::unordered_map<uint64_t, PartialDualConnection> localPartial;
        {
            std::lock_guard<std::mutex> recLock(reconnectStateMutex);
            localPartial.swap(partialDualConnections);
            manualReconnectTargetAddr = 0;
        }

        CloseConnectedJoyCon(pendingDualRight);
        pendingDualGyro = GyroSource::Right;

        for (auto& [addr, partial] : localPartial) {
            TeardownPartialDual(partial);
        }
        for (auto& dp : localDual) {
            TeardownDualPlayer(*dp, true, true);
        }
        for (auto& sp : localSingle) {
            TeardownSinglePlayer(*sp);
        }
        for (auto& pp : localPro) {
            TeardownProPlayer(pp);
        }
    }

    ~PlayerManager() { Shutdown(); }

private:
    PlayerManager() = default;
    std::vector<std::unique_ptr<SingleJoyConPlayer>> singlePlayers;
    std::vector<std::unique_ptr<DualJoyConPlayer>> dualPlayers;
    std::vector<ProControllerPlayer> proPlayers;

    // Mouse interpolation thread
    std::thread mouseInterpolThread;
    std::atomic<bool> mouseInterpolRunning{ false };
    mutable std::mutex playersListMutex;
    mutable std::mutex playerOperationsMutex;
    std::atomic<bool> shuttingDown{ false };

    mutable std::mutex reconnectStateMutex;
    std::unordered_map<uint64_t, PartialDualConnection> partialDualConnections;
    std::unordered_map<uint64_t, std::chrono::steady_clock::time_point> reconnectCooldownUntil;
    std::unordered_map<uint64_t, ConnectionError> lastReconnectErrors;
    uint64_t manualReconnectTargetAddr = 0;
    std::chrono::steady_clock::time_point manualReconnectDeadline{};

    std::mutex disconnectQueueMutex;
    std::vector<uint64_t> pendingDisconnects;

    static void UnregisterInputCallback(const GattCharacteristic& inputChar,
                                        winrt::event_token token) {
        if (!inputChar || token.value == 0) return;
        try {
            inputChar.ValueChanged(token);
        } catch (const winrt::hresult_error& e) {
            APP_LOG_WARNING("Failed to unregister BLE input callback: %s",
                            BluetoothLog::DescribeHResultError(e).c_str());
        } catch (...) {
            APP_LOG_WARNING("Failed to unregister BLE input callback: unknown exception");
        }
    }

    static void DisableInputCallback(const GattCharacteristic& inputChar,
                                     winrt::event_token token,
                                     const std::shared_ptr<InputCallbackGate>& callbackGate) {
        if (callbackGate) {
            std::lock_guard<std::mutex> callbackLock(callbackGate->mutex);
            callbackGate->active = false;
        }
        UnregisterInputCallback(inputChar, token);
    }

    int GetPlayerCountUnlocked() const {
        return static_cast<int>(singlePlayers.size() + dualPlayers.size() + proPlayers.size());
    }

    void ClearPendingDualUnlocked() {
        pendingDualRight = ConnectedJoyCon{};
        pendingDualGyro = GyroSource::Right;
    }

    winrt::event_token RegisterDisconnectHandler(BluetoothLEDevice const& device,
                                                 uint64_t bleAddress,
                                                 const std::shared_ptr<InputCallbackGate>& gate) {
        if (!device || bleAddress == 0) return {};
        try {
            return device.ConnectionStatusChanged(
                [this, bleAddress, gate](BluetoothLEDevice const& sender, IInspectable const&) {
                    try {
                        if (sender.ConnectionStatus() != BluetoothConnectionStatus::Disconnected)
                            return;
                    } catch (...) {
                        return;
                    }
                    if (gate) {
                        std::lock_guard<std::mutex> gateLock(gate->mutex);
                        if (!gate->active) return;
                    }
                    if (shuttingDown.load(std::memory_order_acquire)) return;
                    APP_LOG_INFO("BLE device %llu reported Disconnected; queuing cleanup", bleAddress);
                    {
                        std::lock_guard<std::mutex> qLock(disconnectQueueMutex);
                        pendingDisconnects.push_back(bleAddress);
                    }
                });
        } catch (const winrt::hresult_error& e) {
            APP_LOG_WARNING("Failed to register ConnectionStatusChanged for %llu: %s",
                            bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
            return {};
        } catch (...) {
            return {};
        }
    }

    static void UnregisterDisconnectHandler(BluetoothLEDevice const& device,
                                            winrt::event_token& token) {
        if (device && token.value != 0) {
            try {
                device.ConnectionStatusChanged(token);
            } catch (...) {}
        }
        token = {};
    }

    static void TeardownSinglePlayer(SingleJoyConPlayer& sp) {
        UnregisterDisconnectHandler(sp.joycon.device, sp.connectionStatusToken);
        DisableInputCallback(sp.joycon.inputChar, sp.inputChangedToken, sp.inputCallbackGate);
        if (sp.isXboxMode)
            vigem_target_x360_unregister_notification(sp.ds4Controller);
        else
            vigem_target_ds4_unregister_notification(sp.ds4Controller);
        if (sp.vibCtx) StopVibrationWorker(*sp.vibCtx);
        ViGEmManager::Instance().RemoveTarget(sp.ds4Controller);
        CloseConnectedJoyCon(sp.joycon);
    }

    static void TeardownDualPlayer(DualJoyConPlayer& dp, bool closeLeft, bool closeRight) {
        dp.running.store(false, std::memory_order_release);
        dp.bufferCV.notify_one();
        if (dp.updateThread.joinable()) dp.updateThread.join();
        UnregisterDisconnectHandler(dp.leftJoyCon.device, dp.leftConnectionStatusToken);
        UnregisterDisconnectHandler(dp.rightJoyCon.device, dp.rightConnectionStatusToken);
        DisableInputCallback(dp.leftJoyCon.inputChar, dp.leftInputChangedToken, dp.inputCallbackGate);
        UnregisterInputCallback(dp.rightJoyCon.inputChar, dp.rightInputChangedToken);
        if (dp.isXboxMode)
            vigem_target_x360_unregister_notification(dp.ds4Controller);
        else
            vigem_target_ds4_unregister_notification(dp.ds4Controller);
        if (dp.vibCtx) StopVibrationWorker(*dp.vibCtx);
        ViGEmManager::Instance().RemoveTarget(dp.ds4Controller);
        if (closeLeft) CloseConnectedJoyCon(dp.leftJoyCon);
        if (closeRight) CloseConnectedJoyCon(dp.rightJoyCon);
    }

    static void TeardownProPlayer(ProControllerPlayer& pp) {
        UnregisterDisconnectHandler(pp.controller.device, pp.connectionStatusToken);
        DisableInputCallback(pp.controller.inputChar, pp.inputChangedToken, pp.inputCallbackGate);
        if (pp.isXboxModeFlag && pp.isXboxModeFlag->load(std::memory_order_relaxed))
            vigem_target_x360_unregister_notification(pp.ds4Controller);
        else
            vigem_target_ds4_unregister_notification(pp.ds4Controller);
        if (pp.vibCtx) StopVibrationWorker(*pp.vibCtx);
        ViGEmManager::Instance().RemoveTarget(pp.ds4Controller);
        CloseConnectedJoyCon(pp.controller);
    }

    static void TeardownPartialDual(PartialDualConnection& partial) {
        if (partial.callbackGate) {
            std::lock_guard<std::mutex> gateLock(partial.callbackGate->mutex);
            partial.callbackGate->active = false;
        }
        if (partial.hasRight) {
            UnregisterDisconnectHandler(partial.rightJoyCon.device, partial.connectionStatusToken);
            CloseConnectedJoyCon(partial.rightJoyCon);
        }
        if (partial.hasLeft) {
            UnregisterDisconnectHandler(partial.leftJoyCon.device, partial.connectionStatusToken);
            CloseConnectedJoyCon(partial.leftJoyCon);
        }
        partial.hasRight = false;
        partial.hasLeft = false;
    }

    bool IsAddressConnectedUnlocked(uint64_t addr) const {
        if (addr == 0) return false;
        for (const auto& sp : singlePlayers) {
            if (sp->bleAddress == addr) return true;
        }
        for (const auto& dp : dualPlayers) {
            if (dp->rightJoyCon.bleAddress == addr || dp->leftJoyCon.bleAddress == addr) return true;
        }
        for (const auto& pp : proPlayers) {
            if (pp.bleAddress == addr) return true;
        }
        return false;
    }

    bool IsAddressConnected(uint64_t addr) const {
        std::lock_guard<std::mutex> lock(playersListMutex);
        return IsAddressConnectedUnlocked(addr);
    }

    bool IsSavedDeviceConnectedUnlocked(const SavedDevice& dev) const {
        if (dev.controllerType == ControllerType::DualJoyCon) {
            return IsAddressConnectedUnlocked(dev.bleAddress) ||
                   (dev.secondaryBleAddress != 0 && IsAddressConnectedUnlocked(dev.secondaryBleAddress));
        }
        return IsAddressConnectedUnlocked(dev.bleAddress);
    }

    bool HasOfflineSavedDevices() const {
        auto savedDevices = ConfigManager::Instance().GetSavedDevicesCopy();
        if (savedDevices.empty()) return false;
        for (const auto& dev : savedDevices) {
            if (!IsSavedDeviceConnected(dev)) return true;
            if (dev.controllerType == ControllerType::DualJoyCon) {
                std::lock_guard<std::mutex> recLock(reconnectStateMutex);
                if (partialDualConnections.count(dev.bleAddress) > 0) return true;
            }
        }
        return false;
    }

    bool HasActiveManualReconnect() const {
        std::lock_guard<std::mutex> lock(reconnectStateMutex);
        return manualReconnectTargetAddr != 0 &&
               std::chrono::steady_clock::now() < manualReconnectDeadline;
    }

    void ClearAddressReconnectState(uint64_t addr) {
        if (addr == 0) return;
        std::lock_guard<std::mutex> lock(reconnectStateMutex);
        reconnectCooldownUntil.erase(addr);
        lastReconnectErrors.erase(addr);
    }

    void ClearPartialEntriesForAddressUnlocked(uint64_t addr) {
        if (addr == 0) return;
        std::vector<PartialDualConnection> toTeardown;
        {
            std::lock_guard<std::mutex> lock(reconnectStateMutex);
            for (auto it = partialDualConnections.begin(); it != partialDualConnections.end(); ) {
                auto& p = it->second;
                if (p.primaryBleAddress == addr ||
                    (p.hasRight && p.rightJoyCon.bleAddress == addr) ||
                    (p.hasLeft && p.leftJoyCon.bleAddress == addr)) {
                    toTeardown.push_back(std::move(p));
                    it = partialDualConnections.erase(it);
                } else {
                    ++it;
                }
            }
        }
        for (auto& p : toTeardown) {
            TeardownPartialDual(p);
        }
    }

    void RemovePartialDualUnlocked(uint64_t primaryBleAddr, std::chrono::seconds cooldown) {
        PartialDualConnection removed;
        bool found = false;
        {
            std::lock_guard<std::mutex> lock(reconnectStateMutex);
            auto it = partialDualConnections.find(primaryBleAddr);
            if (it != partialDualConnections.end()) {
                removed = std::move(it->second);
                partialDualConnections.erase(it);
                found = true;
            }
            if (found && cooldown.count() > 0) {
                auto until = std::chrono::steady_clock::now() + cooldown;
                if (removed.hasRight && removed.rightJoyCon.bleAddress != 0)
                    reconnectCooldownUntil[removed.rightJoyCon.bleAddress] = until;
                if (removed.hasLeft && removed.leftJoyCon.bleAddress != 0)
                    reconnectCooldownUntil[removed.leftJoyCon.bleAddress] = until;
            }
        }
        if (found) {
            TeardownPartialDual(removed);
        }
    }

    bool ShouldAutoReconnectAddress(uint64_t addr) const {
        if (addr == 0 || shuttingDown.load(std::memory_order_acquire)) return false;
        auto savedOpt = ConfigManager::Instance().FindSavedDeviceByAddress(addr);
        if (!savedOpt) return false;

        bool autoEnabled = false;
        {
            std::lock_guard<std::mutex> cfgLock(ConfigManager::Instance().configMutex);
            autoEnabled = ConfigManager::Instance().config.autoReconnect;
        }

        auto now = std::chrono::steady_clock::now();
        {
            std::lock_guard<std::mutex> recLock(reconnectStateMutex);
            bool manualActive = (manualReconnectTargetAddr == savedOpt->bleAddress &&
                                 now < manualReconnectDeadline);
            if (!autoEnabled && !manualActive) return false;

            auto cdIt = reconnectCooldownUntil.find(addr);
            if (cdIt != reconnectCooldownUntil.end() && now < cdIt->second) {
                return false;
            }

            if (savedOpt->controllerType == ControllerType::DualJoyCon) {
                auto partIt = partialDualConnections.find(savedOpt->bleAddress);
                if (partIt != partialDualConnections.end()) {
                    if (addr == savedOpt->bleAddress && partIt->second.hasRight) return false;
                    if (addr == savedOpt->secondaryBleAddress && partIt->second.hasLeft) return false;
                }
            }
        }

        if (IsAddressConnected(addr)) return false;
        return true;
    }

    void HandleReconnectFailure(uint64_t bleAddr, ConnectionError err) {
        APP_LOG_WARNING("Background reconnect failed for %llu: stage=%d kind=%d detail=%s",
                        bleAddr, static_cast<int>(err.stage), static_cast<int>(err.kind),
                        err.detail.c_str());
        std::lock_guard<std::mutex> lock(reconnectStateMutex);
        reconnectCooldownUntil[bleAddr] =
            std::chrono::steady_clock::now() + std::chrono::seconds(4);
        lastReconnectErrors[bleAddr] = std::move(err);
    }

    void HandleReconnectedController(ConnectedJoyCon cj) {
        if (shuttingDown.load(std::memory_order_acquire) || cj.bleAddress == 0) {
            CloseConnectedJoyCon(cj);
            return;
        }
        auto savedOpt = ConfigManager::Instance().FindSavedDeviceByAddress(cj.bleAddress);
        if (!savedOpt) {
            CloseConnectedJoyCon(cj);
            return;
        }
        const SavedDevice saved = *savedOpt;

        bool completedSavedDevice = false;
        {
            std::lock_guard<std::mutex> operationLock(playerOperationsMutex);
            if (shuttingDown.load(std::memory_order_acquire) || IsAddressConnected(cj.bleAddress)) {
                CloseConnectedJoyCon(cj);
                return;
            }

            ConnectionError err;
            if (saved.controllerType == ControllerType::SingleJoyCon) {
                if (AddSingleJoyConUnlocked(cj, saved.side, saved.orientation, &err, false)) {
                    completedSavedDevice = true;
                } else {
                    CloseConnectedJoyCon(cj);
                    HandleReconnectFailure(cj.bleAddress, std::move(err));
                    return;
                }
            } else if (saved.controllerType == ControllerType::ProController ||
                       saved.controllerType == ControllerType::NSOGCController) {
                if (AddProOrGCUnlocked(cj, saved.controllerType, &err, false)) {
                    completedSavedDevice = true;
                } else {
                    CloseConnectedJoyCon(cj);
                    HandleReconnectFailure(cj.bleAddress, std::move(err));
                    return;
                }
            } else if (saved.controllerType == ControllerType::DualJoyCon) {
                bool isRight = (cj.bleAddress == saved.bleAddress);
                bool isLeft = (cj.bleAddress == saved.secondaryBleAddress);
                if (!isRight && !isLeft) {
                    CloseConnectedJoyCon(cj);
                    return;
                }

                if (cj.writeChar) {
                    SendCustomCommands(cj.writeChar, 0x37, true);
                    std::this_thread::sleep_for(std::chrono::milliseconds(200));
                    SetPlayerLEDs(cj.writeChar, isRight ? 0x01 : 0x08);
                    EmitSound(cj.writeChar);
                }

                PartialDualConnection existing;
                bool hasExisting = false;
                bool duplicateSide = false;
                {
                    std::lock_guard<std::mutex> recLock(reconnectStateMutex);
                    auto it = partialDualConnections.find(saved.bleAddress);
                    if (it != partialDualConnections.end()) {
                        if ((isRight && it->second.hasRight) || (isLeft && it->second.hasLeft)) {
                            duplicateSide = true;
                        } else {
                            existing = std::move(it->second);
                            partialDualConnections.erase(it);
                            hasExisting = true;
                        }
                    }
                }

                if (duplicateSide) {
                    CloseConnectedJoyCon(cj);
                    return;
                }

                if (!hasExisting) {
                    PartialDualConnection partial;
                    partial.primaryBleAddress = saved.bleAddress;
                    partial.gyroSource = saved.gyroSource;
                    if (isRight) {
                        partial.rightJoyCon = std::move(cj);
                        partial.hasRight = true;
                        partial.connectionStatusToken = RegisterDisconnectHandler(
                            partial.rightJoyCon.device, partial.rightJoyCon.bleAddress, partial.callbackGate);
                    } else {
                        partial.leftJoyCon = std::move(cj);
                        partial.hasLeft = true;
                        partial.connectionStatusToken = RegisterDisconnectHandler(
                            partial.leftJoyCon.device, partial.leftJoyCon.bleAddress, partial.callbackGate);
                    }
                    uint64_t stagedAddr = isRight ? partial.rightJoyCon.bleAddress : partial.leftJoyCon.bleAddress;
                    {
                        std::lock_guard<std::mutex> recLock(reconnectStateMutex);
                        partialDualConnections[saved.bleAddress] = std::move(partial);
                        reconnectCooldownUntil.erase(stagedAddr);
                        lastReconnectErrors.erase(stagedAddr);
                    }
                    APP_LOG_INFO("Staged %s Joy-Con (%llu) for Dual Joy-Con pair %llu",
                                 isRight ? "right" : "left", stagedAddr, saved.bleAddress);
                } else {
                    if (existing.callbackGate) {
                        std::lock_guard<std::mutex> gateLock(existing.callbackGate->mutex);
                        existing.callbackGate->active = false;
                    }
                    if (existing.hasRight) {
                        UnregisterDisconnectHandler(existing.rightJoyCon.device, existing.connectionStatusToken);
                    }
                    if (existing.hasLeft) {
                        UnregisterDisconnectHandler(existing.leftJoyCon.device, existing.connectionStatusToken);
                    }

                    ConnectedJoyCon rightCJ = isRight ? std::move(cj) : std::move(existing.rightJoyCon);
                    ConnectedJoyCon leftCJ = isLeft ? std::move(cj) : std::move(existing.leftJoyCon);
                    if (CompleteDualJoyConUnlocked(rightCJ, leftCJ, saved.gyroSource, false, false, &err)) {
                        completedSavedDevice = true;
                    } else {
                        CloseConnectedJoyCon(rightCJ);
                        CloseConnectedJoyCon(leftCJ);
                        HandleReconnectFailure(saved.bleAddress, std::move(err));
                        return;
                    }
                }
            }

            if (completedSavedDevice) {
                std::lock_guard<std::mutex> recLock(reconnectStateMutex);
                if (manualReconnectTargetAddr == saved.bleAddress) {
                    manualReconnectTargetAddr = 0;
                }
            }
        }
        SyncReconnectListener();
    }

    void HandleDisconnectedAddressUnlocked(uint64_t addr) {
        if (addr == 0) return;

        // 1. Check partial dual connections
        PartialDualConnection partialToClose;
        bool matchedPartial = false;
        {
            std::lock_guard<std::mutex> recLock(reconnectStateMutex);
            for (auto it = partialDualConnections.begin(); it != partialDualConnections.end(); ++it) {
                auto& p = it->second;
                if ((p.hasRight && p.rightJoyCon.bleAddress == addr) ||
                    (p.hasLeft && p.leftJoyCon.bleAddress == addr)) {
                    partialToClose = std::move(p);
                    partialDualConnections.erase(it);
                    matchedPartial = true;
                    break;
                }
            }
        }
        if (matchedPartial) {
            TeardownPartialDual(partialToClose);
            std::lock_guard<std::mutex> recLock(reconnectStateMutex);
            reconnectCooldownUntil[addr] = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            return;
        }

        // 2. Check active players
        std::unique_ptr<SingleJoyConPlayer> droppedSingle;
        std::unique_ptr<DualJoyConPlayer> droppedDual;
        std::optional<ProControllerPlayer> droppedPro;
        {
            std::lock_guard<std::mutex> playersLock(playersListMutex);
            for (auto it = singlePlayers.begin(); it != singlePlayers.end(); ++it) {
                if ((*it)->bleAddress == addr) {
                    droppedSingle = std::move(*it);
                    singlePlayers.erase(it);
                    break;
                }
            }
            if (!droppedSingle) {
                for (auto it = dualPlayers.begin(); it != dualPlayers.end(); ++it) {
                    if ((*it)->rightJoyCon.bleAddress == addr || (*it)->leftJoyCon.bleAddress == addr) {
                        droppedDual = std::move(*it);
                        dualPlayers.erase(it);
                        break;
                    }
                }
            }
            if (!droppedSingle && !droppedDual) {
                for (auto it = proPlayers.begin(); it != proPlayers.end(); ++it) {
                    if (it->bleAddress == addr) {
                        droppedPro = std::move(*it);
                        proPlayers.erase(it);
                        break;
                    }
                }
            }
        }

        if (droppedSingle) {
            TeardownSinglePlayer(*droppedSingle);
            std::lock_guard<std::mutex> recLock(reconnectStateMutex);
            reconnectCooldownUntil[addr] = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            return;
        }

        if (droppedPro) {
            TeardownProPlayer(*droppedPro);
            std::lock_guard<std::mutex> recLock(reconnectStateMutex);
            reconnectCooldownUntil[addr] = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            return;
        }

        if (droppedDual) {
            bool leftDropped = (droppedDual->leftJoyCon.bleAddress == addr);
            ConnectedJoyCon survivor = leftDropped ? droppedDual->rightJoyCon : droppedDual->leftJoyCon;
            ConnectedJoyCon dropped = leftDropped ? droppedDual->leftJoyCon : droppedDual->rightJoyCon;
            uint64_t primaryAddr = droppedDual->bleAddress;
            GyroSource gyro = droppedDual->gyroSource;

            TeardownDualPlayer(*droppedDual, false, false);
            CloseConnectedJoyCon(dropped);

            bool survivorConnected = false;
            if (survivor.device) {
                try {
                    survivorConnected = (survivor.device.ConnectionStatus() == BluetoothConnectionStatus::Connected);
                } catch (...) {
                    survivorConnected = false;
                }
            }

            auto savedOpt = ConfigManager::Instance().FindSavedDeviceByAddress(primaryAddr);
            if (survivorConnected && savedOpt && savedOpt->controllerType == ControllerType::DualJoyCon) {
                PartialDualConnection partial;
                partial.primaryBleAddress = savedOpt->bleAddress;
                partial.gyroSource = gyro;
                if (leftDropped) {
                    partial.rightJoyCon = std::move(survivor);
                    partial.hasRight = true;
                    partial.connectionStatusToken = RegisterDisconnectHandler(
                        partial.rightJoyCon.device, partial.rightJoyCon.bleAddress, partial.callbackGate);
                } else {
                    partial.leftJoyCon = std::move(survivor);
                    partial.hasLeft = true;
                    partial.connectionStatusToken = RegisterDisconnectHandler(
                        partial.leftJoyCon.device, partial.leftJoyCon.bleAddress, partial.callbackGate);
                }
                std::lock_guard<std::mutex> recLock(reconnectStateMutex);
                partialDualConnections[savedOpt->bleAddress] = std::move(partial);
                reconnectCooldownUntil[addr] = std::chrono::steady_clock::now() + std::chrono::seconds(2);
                APP_LOG_INFO("Dual Joy-Con half %llu disconnected; kept surviving half staged under %llu",
                             addr, savedOpt->bleAddress);
            } else {
                CloseConnectedJoyCon(survivor);
                std::lock_guard<std::mutex> recLock(reconnectStateMutex);
                reconnectCooldownUntil[addr] = std::chrono::steady_clock::now() + std::chrono::seconds(2);
            }
        }
    }

    static void CleanupUnpublishedDual(DualJoyConPlayer& player) {
        player.running.store(false, std::memory_order_release);
        player.bufferCV.notify_one();
        if (player.updateThread.joinable()) player.updateThread.join();
        DisableInputCallback(player.leftJoyCon.inputChar,
                             player.leftInputChangedToken,
                             player.inputCallbackGate);
        UnregisterInputCallback(player.rightJoyCon.inputChar,
                                player.rightInputChangedToken);
        if (player.isXboxMode)
            vigem_target_x360_unregister_notification(player.ds4Controller);
        else
            vigem_target_ds4_unregister_notification(player.ds4Controller);
        StopVibrationWorker(*player.vibCtx);
        ViGEmManager::Instance().RemoveTarget(player.ds4Controller);
    }

    void StartMouseInterpolThread() {
        if (mouseInterpolRunning.load()) return; // already running
        mouseInterpolRunning.store(true);
        mouseInterpolThread = std::thread([this]() {
            SetThreadPriority(GetCurrentThread(), THREAD_PRIORITY_TIME_CRITICAL);
            auto& mouseConfig = ConfigManager::Instance().config.mouseConfig;

            // Per-player interpolation state (indexed same as singlePlayers)
            struct InterpState {
                float remainX = 0.0f, remainY = 0.0f;
                float accumX = 0.0f, accumY = 0.0f;
                int ticksLeft = 0;
                float perTickX = 0.0f, perTickY = 0.0f;
                std::chrono::steady_clock::time_point lastActivity{};
            };
            std::vector<InterpState> states;

            while (mouseInterpolRunning.load(std::memory_order_relaxed)) {
                int rateHz = mouseConfig.interpolationRateHz;
                if (rateHz < 100) rateHz = 100;
                if (rateHz > 500) rateHz = 500;
                float tickMs = 1000.0f / rateHz;

                std::lock_guard<std::mutex> playersLock(playersListMutex);

                // Ensure states vector matches player count
                if (states.size() < singlePlayers.size()) {
                    states.resize(singlePlayers.size());
                }

                auto now = std::chrono::steady_clock::now();

                for (size_t i = 0; i < singlePlayers.size(); ++i) {
                    auto& player = *singlePlayers[i];
                    auto& st = states[i];

                    if (!player.mouseInterpolActive.load(std::memory_order_relaxed))
                        continue;

                    // Check for new BLE report
                    if (player.newReportReady.exchange(false, std::memory_order_acquire)) {
                        float dx = player.pendingDX.exchange(0.0f, std::memory_order_relaxed);
                        float dy = player.pendingDY.exchange(0.0f, std::memory_order_relaxed);

                        // Replace old remainder — new report cancels any unfinished old movement
                        // This prevents inertia when the user stops suddenly
                        st.remainX = dx;
                        st.remainY = dy;

                        if (dx == 0.0f && dy == 0.0f) {
                            // Zero movement: immediately stop all interpolation
                            st.ticksLeft = 0;
                            st.perTickX = 0.0f;
                            st.perTickY = 0.0f;
                            st.remainX = 0.0f;
                            st.remainY = 0.0f;
                        } else {
                            // Calculate how many ticks to spread this over
                            float interval = player.reportIntervalMs.load(std::memory_order_relaxed);
                            if (interval < 5.0f) interval = 5.0f;
                            if (interval > 50.0f) interval = 50.0f;
                            int ticks = (std::max)(1, static_cast<int>(interval / tickMs));

                            st.perTickX = st.remainX / ticks;
                            st.perTickY = st.remainY / ticks;
                            st.ticksLeft = ticks;
                        }
                        st.lastActivity = now;
                    }

                    // Emit one interpolation tick
                    if (st.ticksLeft > 0) {
                        st.accumX += st.perTickX;
                        st.accumY += st.perTickY;
                        st.remainX -= st.perTickX;
                        st.remainY -= st.perTickY;
                        st.ticksLeft--;

                        int moveX = static_cast<int>(st.accumX);
                        int moveY = static_cast<int>(st.accumY);
                        if (moveX != 0 || moveY != 0) {
                            st.accumX -= moveX;
                            st.accumY -= moveY;
                            INPUT input = {};
                            input.type = INPUT_MOUSE;
                            input.mi.dx = moveX;
                            input.mi.dy = moveY;
                            input.mi.dwFlags = MOUSEEVENTF_MOVE;
                            SendInput(1, &input, sizeof(INPUT));
                        }

                        // When done distributing, clear any floating point dust
                        if (st.ticksLeft == 0) {
                            // Send any final remainder
                            st.accumX += st.remainX;
                            st.accumY += st.remainY;
                            int finalX = static_cast<int>(st.accumX);
                            int finalY = static_cast<int>(st.accumY);
                            if (finalX != 0 || finalY != 0) {
                                st.accumX -= finalX;
                                st.accumY -= finalY;
                                INPUT input = {};
                                input.type = INPUT_MOUSE;
                                input.mi.dx = finalX;
                                input.mi.dy = finalY;
                                input.mi.dwFlags = MOUSEEVENTF_MOVE;
                                SendInput(1, &input, sizeof(INPUT));
                            }
                            st.remainX = 0.0f;
                            st.remainY = 0.0f;
                        }
                    } else {
                        // Decay any residual accumulation after inactivity (>50ms)
                        auto elapsed = std::chrono::duration_cast<std::chrono::milliseconds>(now - st.lastActivity).count();
                        if (elapsed > 50) {
                            st.accumX = 0.0f;
                            st.accumY = 0.0f;
                            st.remainX = 0.0f;
                            st.remainY = 0.0f;
                        }
                    }
                }

                // Sleep for one tick interval
                std::this_thread::sleep_for(std::chrono::microseconds(static_cast<int>(tickMs * 1000)));
            }
        });
    }

    // Pending dual JoyCon state
    ConnectedJoyCon pendingDualRight;
    GyroSource pendingDualGyro = GyroSource::Right;
};
