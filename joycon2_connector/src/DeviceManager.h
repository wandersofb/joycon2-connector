#pragma once
// DeviceManager - Async BLE scanning replacing blocking WaitForJoyCon
#include <winrt/Windows.Foundation.h>
#include <winrt/Windows.Foundation.Collections.h>
#include <winrt/Windows.Storage.Streams.h>
#include <winrt/Windows.Devices.Bluetooth.h>
#include <winrt/Windows.Devices.Bluetooth.Advertisement.h>
#include <winrt/Windows.Devices.Bluetooth.GenericAttributeProfile.h>
#include <winrt/Windows.Devices.Enumeration.h>
#include <algorithm>
#include <chrono>
#include <condition_variable>
#include <deque>
#include <memory>
#include <unordered_set>
#include <vector>
#include <mutex>
#include <atomic>
#include <functional>
#include <thread>
#include "Logger.h"
#include "BluetoothLog.h"
#include "ConnectionError.h"

using namespace winrt;
using namespace Windows::Devices::Bluetooth;
using namespace Windows::Devices::Bluetooth::Advertisement;
using namespace Windows::Devices::Bluetooth::GenericAttributeProfile;
using namespace Windows::Storage::Streams;
using namespace Windows::Foundation;

constexpr uint16_t JOYCON_MANUFACTURER_ID = 1363;
inline const std::vector<uint8_t> JOYCON_MANUFACTURER_PREFIX = { 0x01, 0x00, 0x03, 0x7E };
inline const wchar_t* INPUT_REPORT_UUID_STR = L"ab7de9be-89fe-49ad-828f-118f09df7fd2";
inline const wchar_t* WRITE_COMMAND_UUID_STR = L"649d4ac9-8eb7-4e6c-af44-1ea54fe5f005";
inline const wchar_t* VIBRATION_JOYCON_LEFT_UUID_STR = L"289326cb-a471-485d-a8f4-240c14f18241";
inline const wchar_t* VIBRATION_JOYCON_RIGHT_UUID_STR = L"fa19b0fb-cd1f-46a7-84a1-bbb09e00c149";
inline const wchar_t* VIBRATION_PRO_UUID_STR = L"cc483f51-9258-427d-a939-630c31f72b05";
inline const wchar_t* VIBRATION_GC_UUID_STR = L"3f8fb670-ab25-45bf-b540-38c72834d064";

struct ConnectedJoyCon {
    BluetoothLEDevice device = nullptr;
    GattCharacteristic inputChar = nullptr;
    GattCharacteristic writeChar = nullptr;
    GattCharacteristic vibrationChar = nullptr;
    uint64_t bleAddress = 0;
};

inline void CloseConnectedJoyCon(ConnectedJoyCon& cj) {
    cj.inputChar = nullptr;
    cj.writeChar = nullptr;
    cj.vibrationChar = nullptr;
    if (cj.device) {
        try {
            cj.device.Close();
        } catch (...) {}
        cj.device = nullptr;
    }
    cj.bleAddress = 0;
}

enum class ScanState { Idle, Scanning, Found, Error, Timeout };

struct ScanResult {
    ConnectedJoyCon controller;
    ScanState state = ScanState::Idle;
    ConnectionError error;
};

inline const char* ScanStateName(ScanState state) {
    switch (state) {
    case ScanState::Idle:     return "Idle";
    case ScanState::Scanning: return "Scanning";
    case ScanState::Found:    return "Found";
    case ScanState::Error:    return "Error";
    case ScanState::Timeout:  return "Timeout";
    default:                  return "Unknown";
    }
}

class DeviceManager {
public:
    static DeviceManager& Instance() {
        static DeviceManager inst;
        return inst;
    }

    using ScanCallback = std::function<void(ScanResult)>;
    using ReconnectFilterFn = std::function<bool(uint64_t)>;
    using ReconnectSuccessFn = std::function<void(ConnectedJoyCon)>;
    using ReconnectFailureFn = std::function<void(uint64_t, ConnectionError)>;

    ScanState GetScanState() const { return state.load(); }

    void ConfigureReconnectListener(ReconnectFilterFn filter,
                                    ReconnectSuccessFn onSuccess,
                                    ReconnectFailureFn onFailure) {
        std::lock_guard<std::mutex> lock(reconnectState->callbackMutex);
        reconnectState->filter = std::move(filter);
        reconnectState->onSuccess = std::move(onSuccess);
        reconnectState->onFailure = std::move(onFailure);
    }

    void SetReconnectListenerEnabled(bool enabled) {
        if (reconnectState->shutdown.load(std::memory_order_acquire)) return;
        reconnectState->enabled.store(enabled, std::memory_order_release);
        if (enabled) {
            EnsureReconnectWorkerStarted();
            if (!reconnectState->paused.load(std::memory_order_acquire)) {
                StartReconnectWatcher();
            }
        } else {
            StopReconnectWatcher();
            ClearReconnectQueue();
        }
    }

    bool IsReconnectListenerRunning() const {
        return reconnectState->watcherRunning.load(std::memory_order_acquire);
    }

    bool IsAddressConnecting(uint64_t bleAddress) const {
        if (bleAddress == 0) return false;
        std::lock_guard<std::mutex> lock(reconnectState->queueMutex);
        return reconnectState->queuedOrConnecting.count(bleAddress) > 0;
    }

    void ShutdownReconnectListener() {
        reconnectState->shutdown.store(true, std::memory_order_release);
        reconnectState->enabled.store(false, std::memory_order_release);
        StopReconnectWatcher(true);
        ClearReconnectQueue();
        reconnectState->queueCV.notify_all();
        if (reconnectWorkerThread.joinable()) {
            if (!reconnectState->connectInFlight.load(std::memory_order_acquire)) {
                reconnectWorkerThread.join();
            } else {
                reconnectWorkerThread.detach();
            }
        }
    }

    bool StartScan(ScanCallback callback, uint64_t excludeAddress = 0) {
        if (state.load() == ScanState::Scanning) {
            APP_LOG_WARNING("StartScan ignored: a BLE scan is already in progress");
            return false;
        }
        
        APP_LOG_INFO("Starting BLE scan for Nintendo Switch 2 controller "
                     "(timeout: 30 s, manufacturer ID: 0x%04X, required prefix: %s)",
                     JOYCON_MANUFACTURER_ID,
                     BluetoothLog::BytesToHex(JOYCON_MANUFACTURER_PREFIX.data(),
                                              JOYCON_MANUFACTURER_PREFIX.size()).c_str());
        PauseReconnectListener();
        state.store(ScanState::Scanning);
        // Run scanning in background thread so UI stays responsive
        // Wait for previous thread to finish if it's still joinable
        if (scanThread.joinable()) {
            // Previous scan should have been detached by StopScan or completed naturally
            // If still joinable, try to join with a brief wait via detach
            scanThread.detach();
        }
        try {
            scanThread = std::thread([this, callback = std::move(callback), excludeAddress]() {
                bool apartmentInitialized = false;
                try {
                    winrt::init_apartment(winrt::apartment_type::multi_threaded);
                    apartmentInitialized = true;
                    RunScan(callback, excludeAddress);
                } catch (const winrt::hresult_error& e) {
                    APP_LOG_ERROR("BLE scan thread failed: %s",
                                  BluetoothLog::DescribeHResultError(e).c_str());
                    state.store(ScanState::Error);
                    Notify(callback, { {}, ScanState::Error,
                        { ConnectionErrorKind::Internal, ConnectionErrorStage::ScanWatcher,
                          BluetoothLog::DescribeHResultError(e) } });
                } catch (...) {
                    APP_LOG_ERROR("BLE scan thread failed with an unknown exception");
                    state.store(ScanState::Error);
                    Notify(callback, { {}, ScanState::Error,
                        { ConnectionErrorKind::Internal, ConnectionErrorStage::ScanWatcher, {} } });
                }
                if (apartmentInitialized) winrt::uninit_apartment();
            });
        } catch (...) {
            state.store(ScanState::Error);
            ResumeReconnectListener();
            return false;
        }
        return true;
    }

    void StopScan() {
        APP_LOG_DEBUG("Stopping BLE scan");
        cancelScan.store(true);
        state.store(ScanState::Idle);
        // Detach the scan thread instead of joining on the UI thread
        // to avoid blocking when WinRT async calls are in progress
        if (scanThread.joinable()) scanThread.detach();
        ResumeReconnectListener();
    }

    ~DeviceManager() {
        StopScan();
        ShutdownReconnectListener();
    }

private:
    DeviceManager() = default;

    static void Notify(const ScanCallback& callback, ScanResult result) {
        if (!callback) return;
        try {
            callback(std::move(result));
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("BLE scan completion callback failed: %s",
                          BluetoothLog::DescribeHResultError(e).c_str());
        } catch (...) {
            APP_LOG_ERROR("BLE scan completion callback failed with an unknown exception");
        }
    }

    static ConnectionErrorKind ClassifyWatcherError(BluetoothError error) {
        switch (error) {
        case BluetoothError::RadioNotAvailable:
        case BluetoothError::DisabledByUser:
        case BluetoothError::ResourceInUse:
            return ConnectionErrorKind::BluetoothAdapterUnavailable;
        case BluetoothError::DisabledByPolicy:
        case BluetoothError::ConsentRequired:
            return ConnectionErrorKind::BluetoothAccessDenied;
        default:
            return ConnectionErrorKind::ScanFailed;
        }
    }

    static ConnectionErrorKind ClassifyScanStartHResult(int32_t code) {
        if (IsAccessDeniedHResult(code)) return ConnectionErrorKind::BluetoothAccessDenied;
        switch (static_cast<uint32_t>(code)) {
        case 0x80070015u: // ERROR_NOT_READY
        case 0x8007048Fu: // ERROR_DEVICE_NOT_CONNECTED
        case 0x80070490u: // ERROR_NOT_FOUND
        case 0x800710DFu: // ERROR_DEVICE_NOT_AVAILABLE
            return ConnectionErrorKind::BluetoothAdapterUnavailable;
        default:
            return ConnectionErrorKind::ScanFailed;
        }
    }

    static bool CompleteGattConnection(BluetoothLEDevice device,
                                       ConnectedJoyCon& outController,
                                       ConnectionError& outError,
                                       const std::atomic<bool>& cancelFlag,
                                       bool logStatusChanges) {
        outController = {};
        outError = {};
        if (!device) {
            outError = { ConnectionErrorKind::DeviceUnavailable, ConnectionErrorStage::OpenDevice, {} };
            return false;
        }

        outController.device = device;
        outController.bleAddress = device.BluetoothAddress();

        auto handshakeStarted = std::chrono::steady_clock::now();
        if (logStatusChanges) {
            device.ConnectionStatusChanged([bleAddress = outController.bleAddress, handshakeStarted](BluetoothLEDevice const& sender, IInspectable const&) {
                auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                    std::chrono::steady_clock::now() - handshakeStarted).count();
                APP_LOG_INFO("BLE device %llu connection status changed after %lld ms: %s",
                             bleAddress, elapsedMs, BluetoothLog::ConnectionStatusName(sender.ConnectionStatus()));
            });
        }

        if (cancelFlag.load(std::memory_order_acquire)) {
            CloseConnectedJoyCon(outController);
            return false;
        }

        APP_LOG_DEBUG("Discovering GATT services for address %llu (first GATT operation; Windows may initiate or validate the BLE link)",
                      outController.bleAddress);
        GattDeviceServicesResult servicesResult = nullptr;
        auto discoveryStarted = std::chrono::steady_clock::now();
        try {
            servicesResult = device.GetGattServicesAsync().get();
        } catch (const winrt::hresult_error& e) {
            auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - discoveryStarted).count();
            APP_LOG_ERROR("GetGattServicesAsync threw for address %llu after %lld ms "
                          "(connection_status: %s): %s",
                          outController.bleAddress, elapsedMs,
                          BluetoothLog::ConnectionStatusName(device.ConnectionStatus()),
                          BluetoothLog::DescribeHResultError(e).c_str());
            outError = {
                IsAccessDeniedHResult(e.code().value)
                    ? ConnectionErrorKind::GattAccessDenied
                    : ConnectionErrorKind::GattUnreachable,
                ConnectionErrorStage::DiscoverServices,
                BluetoothLog::DescribeHResultError(e)
            };
            CloseConnectedJoyCon(outController);
            return false;
        } catch (...) {
            auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - discoveryStarted).count();
            APP_LOG_ERROR("GetGattServicesAsync threw an unknown exception for address %llu after %lld ms "
                          "(connection_status: %s)",
                          outController.bleAddress, elapsedMs,
                          BluetoothLog::ConnectionStatusName(device.ConnectionStatus()));
            outError = { ConnectionErrorKind::Internal, ConnectionErrorStage::DiscoverServices, {} };
            CloseConnectedJoyCon(outController);
            return false;
        }

        if (cancelFlag.load(std::memory_order_acquire)) {
            CloseConnectedJoyCon(outController);
            return false;
        }
        if (servicesResult.Status() != GattCommunicationStatus::Success) {
            auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                std::chrono::steady_clock::now() - discoveryStarted).count();
            APP_LOG_ERROR("GATT service discovery failed for address %llu after %lld ms "
                          "(connection_status: %s): %s",
                          outController.bleAddress, elapsedMs,
                          BluetoothLog::ConnectionStatusName(device.ConnectionStatus()),
                          BluetoothLog::DescribeGattStatus(servicesResult.Status(),
                                                           servicesResult.ProtocolError()).c_str());
            if (servicesResult.Status() == GattCommunicationStatus::Unreachable) {
                APP_LOG_WARNING("Connection diagnosis: a matching Joy-Con advertisement was received, but the GATT handshake "
                                "did not complete. WinRT does not expose whether the controller's sync button is held; "
                                "Unreachable is consistent with the controller not being in pairing mode, but can also mean "
                                "power/range loss, controller cooldown, or a transient Bluetooth link/driver failure");
            }
            ConnectionErrorKind kind = ConnectionErrorKind::GattProtocolError;
            if (servicesResult.Status() == GattCommunicationStatus::Unreachable)
                kind = ConnectionErrorKind::GattUnreachable;
            else if (servicesResult.Status() == GattCommunicationStatus::AccessDenied)
                kind = ConnectionErrorKind::GattAccessDenied;
            outError = { kind, ConnectionErrorStage::DiscoverServices,
                BluetoothLog::DescribeGattStatus(servicesResult.Status(),
                                                 servicesResult.ProtocolError()) };
            CloseConnectedJoyCon(outController);
            return false;
        }
        auto discoveryElapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
            std::chrono::steady_clock::now() - discoveryStarted).count();
        APP_LOG_DEBUG("GATT service discovery succeeded for address %llu in %lld ms (%u service(s))",
                      outController.bleAddress, discoveryElapsedMs, servicesResult.Services().Size());

        ConnectionError characteristicError;
        for (auto service : servicesResult.Services()) {
            if (cancelFlag.load(std::memory_order_acquire)) {
                CloseConnectedJoyCon(outController);
                return false;
            }

            APP_LOG_DEBUG("Reading characteristics of GATT service %s",
                          BluetoothLog::GuidToString(service.Uuid()).c_str());

            GattCharacteristicsResult charsResult = nullptr;
            try {
                charsResult = service.GetCharacteristicsAsync().get();
            } catch (const winrt::hresult_error& e) {
                APP_LOG_WARNING("GetCharacteristicsAsync threw for service %s: %s",
                                BluetoothLog::GuidToString(service.Uuid()).c_str(),
                                BluetoothLog::DescribeHResultError(e).c_str());
                characteristicError = {
                    IsAccessDeniedHResult(e.code().value)
                        ? ConnectionErrorKind::GattAccessDenied
                        : ConnectionErrorKind::GattProtocolError,
                    ConnectionErrorStage::DiscoverCharacteristics,
                    BluetoothLog::DescribeHResultError(e)
                };
                continue;
            } catch (...) {
                APP_LOG_WARNING("GetCharacteristicsAsync threw an unknown exception for service %s",
                                BluetoothLog::GuidToString(service.Uuid()).c_str());
                characteristicError = { ConnectionErrorKind::Internal,
                    ConnectionErrorStage::DiscoverCharacteristics, {} };
                continue;
            }

            if (cancelFlag.load(std::memory_order_acquire)) {
                CloseConnectedJoyCon(outController);
                return false;
            }
            if (charsResult.Status() != GattCommunicationStatus::Success) {
                APP_LOG_WARNING("GetCharacteristicsAsync failed for service %s: %s",
                                BluetoothLog::GuidToString(service.Uuid()).c_str(),
                                BluetoothLog::DescribeGattStatus(charsResult.Status(),
                                                                 charsResult.ProtocolError()).c_str());
                ConnectionErrorKind kind = ConnectionErrorKind::GattProtocolError;
                if (charsResult.Status() == GattCommunicationStatus::Unreachable)
                    kind = ConnectionErrorKind::GattUnreachable;
                else if (charsResult.Status() == GattCommunicationStatus::AccessDenied)
                    kind = ConnectionErrorKind::GattAccessDenied;
                characteristicError = { kind, ConnectionErrorStage::DiscoverCharacteristics,
                    BluetoothLog::DescribeGattStatus(charsResult.Status(), charsResult.ProtocolError()) };
                continue;
            }

            for (auto characteristic : charsResult.Characteristics()) {
                auto uuid = characteristic.Uuid();
                APP_LOG_DEBUG("GATT characteristic discovered: %s",
                              BluetoothLog::GuidToString(uuid).c_str());
                if (uuid == guid(INPUT_REPORT_UUID_STR))
                    outController.inputChar = characteristic;
                else if (uuid == guid(WRITE_COMMAND_UUID_STR))
                    outController.writeChar = characteristic;
                else if (uuid == guid(VIBRATION_JOYCON_LEFT_UUID_STR) ||
                         uuid == guid(VIBRATION_JOYCON_RIGHT_UUID_STR) ||
                         uuid == guid(VIBRATION_PRO_UUID_STR) ||
                         uuid == guid(VIBRATION_GC_UUID_STR))
                    outController.vibrationChar = characteristic;
            }
        }

        if (!outController.inputChar) {
            APP_LOG_ERROR("Required input-report characteristic %S was not found for address %llu",
                          INPUT_REPORT_UUID_STR, outController.bleAddress);
            if (!characteristicError) {
                characteristicError = { ConnectionErrorKind::UnsupportedController,
                    ConnectionErrorStage::DiscoverCharacteristics,
                    winrt::to_string(winrt::hstring(INPUT_REPORT_UUID_STR)) };
            }
            outError = std::move(characteristicError);
            CloseConnectedJoyCon(outController);
            return false;
        }
        if (!outController.writeChar) {
            APP_LOG_WARNING("Write-command characteristic %S was not found for address %llu; "
                            "LED and command features will be unavailable",
                            WRITE_COMMAND_UUID_STR, outController.bleAddress);
        }
        if (!outController.vibrationChar) {
            APP_LOG_WARNING("Vibration output characteristic was not found for address %llu; "
                            "runtime vibration will be unavailable",
                            outController.bleAddress);
        }

        // Request shortest connection interval (7.5ms) for minimal input lag
        // ThroughputOptimized has the lowest min interval among presets: 7.5ms-15ms
        try {
            auto connectionParams = BluetoothLEPreferredConnectionParameters::ThroughputOptimized();
            auto request = outController.device.RequestPreferredConnectionParameters(connectionParams);
            APP_LOG_DEBUG("Preferred connection-parameters request for address %llu: %s",
                          outController.bleAddress,
                          BluetoothLog::DescribeConnectionParametersRequestStatus(request.Status()).c_str());
        } catch (const winrt::hresult_error& e) {
            APP_LOG_DEBUG("RequestPreferredConnectionParameters failed for address %llu: %s",
                          outController.bleAddress, BluetoothLog::DescribeHResultError(e).c_str());
        } catch (...) {
            APP_LOG_DEBUG("RequestPreferredConnectionParameters failed for address %llu with an unknown exception",
                          outController.bleAddress);
        }

        if (cancelFlag.load(std::memory_order_acquire)) {
            CloseConnectedJoyCon(outController);
            return false;
        }

        return true;
    }

    void RunScan(const ScanCallback& callback, uint64_t excludeAddress) {
        struct ResumeGuard {
            DeviceManager* self;
            ~ResumeGuard() { self->ResumeReconnectListener(); }
        } resumeGuard{ this };

        cancelScan.store(false);
        ConnectedJoyCon cj{};
        BluetoothLEDevice device = nullptr;
        std::atomic<bool> candidateClaimed{ false };
        std::atomic<bool> deviceReady{ false };
        std::atomic<bool> watcherFailed{ false };
        std::atomic<BluetoothError> watcherError{ BluetoothError::Success };
        std::atomic<uint32_t> advertisementsReceived{ 0 };
        std::atomic<uint32_t> nintendoAdvertisementsReceived{ 0 };
        std::atomic<uint32_t> matchingAdvertisementsReceived{ 0 };
        auto scanStarted = std::chrono::steady_clock::now();

        BluetoothLEAdvertisementWatcher watcher;
        std::mutex mtx;
        std::condition_variable cv;
        std::mutex candidateErrorMutex;
        ConnectionError lastCandidateError;

        watcher.Received([&](auto const&, auto const& args) {
            try {
                if (candidateClaimed.load(std::memory_order_acquire)) return;
                if (cancelScan.load()) return;

                advertisementsReceived.fetch_add(1, std::memory_order_relaxed);
                uint64_t address = args.BluetoothAddress();
                if (excludeAddress != 0 && address == excludeAddress) return;
                auto advertisementType = args.AdvertisementType();
                APP_LOG_DEBUG("BLE advertisement received (address: %llu, RSSI: %d dBm, type: %s (%d), connectable: %s)",
                              address, args.RawSignalStrengthInDBm(),
                              BluetoothLog::AdvertisementTypeName(advertisementType),
                              static_cast<int>(advertisementType),
                              BluetoothLog::AdvertisementConnectabilityName(advertisementType));

                auto mfg = args.Advertisement().ManufacturerData();
                for (uint32_t i = 0; i < mfg.Size(); i++) {
                    auto section = mfg.GetAt(i);
                    if (section.CompanyId() != JOYCON_MANUFACTURER_ID) continue;

                    nintendoAdvertisementsReceived.fetch_add(1, std::memory_order_relaxed);

                    auto reader = DataReader::FromBuffer(section.Data());
                    std::vector<uint8_t> data(reader.UnconsumedBufferLength());
                    reader.ReadBytes(data);
                    std::string manufacturerData = BluetoothLog::BytesToHex(data.data(), data.size());
                    if (data.size() >= JOYCON_MANUFACTURER_PREFIX.size() &&
                        std::equal(JOYCON_MANUFACTURER_PREFIX.begin(), JOYCON_MANUFACTURER_PREFIX.end(), data.begin())) {
                        matchingAdvertisementsReceived.fetch_add(1, std::memory_order_relaxed);

                        bool expected = false;
                        if (!candidateClaimed.compare_exchange_strong(expected, true, std::memory_order_acq_rel))
                            return;
                        cv.notify_one();

                        auto scanElapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - scanStarted).count();
                        std::string localName = winrt::to_string(args.Advertisement().LocalName());
                        APP_LOG_INFO("Matching Joy-Con advertisement found (address: %llu, RSSI: %d dBm, "
                                     "type: %s (%d), connectable: %s, local_name: \"%s\", "
                                     "manufacturer_data: %s, scan_elapsed: %lld ms)",
                                     address, args.RawSignalStrengthInDBm(),
                                     BluetoothLog::AdvertisementTypeName(advertisementType),
                                     static_cast<int>(advertisementType),
                                     BluetoothLog::AdvertisementConnectabilityName(advertisementType),
                                     localName.c_str(), manufacturerData.c_str(), scanElapsedMs);

                        BluetoothLEDevice dev = nullptr;
                        auto createStarted = std::chrono::steady_clock::now();
                        try {
                            dev = BluetoothLEDevice::FromBluetoothAddressAsync(address).get();
                        } catch (const winrt::hresult_error& e) {
                            auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - createStarted).count();
                            APP_LOG_ERROR("Failed to create BluetoothLEDevice for address %llu after %lld ms: %s",
                                          address, elapsedMs, BluetoothLog::DescribeHResultError(e).c_str());
                            {
                                std::lock_guard<std::mutex> lock(candidateErrorMutex);
                                lastCandidateError = {
                                    IsAccessDeniedHResult(e.code().value)
                                        ? ConnectionErrorKind::BluetoothAccessDenied
                                        : ConnectionErrorKind::DeviceUnavailable,
                                    ConnectionErrorStage::OpenDevice,
                                    BluetoothLog::DescribeHResultError(e)
                                };
                            }
                            candidateClaimed.store(false, std::memory_order_release);
                            cv.notify_one();
                            return;
                        } catch (...) {
                            auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - createStarted).count();
                            APP_LOG_ERROR("Failed to create BluetoothLEDevice for address %llu after %lld ms: unknown exception",
                                          address, elapsedMs);
                            {
                                std::lock_guard<std::mutex> lock(candidateErrorMutex);
                                lastCandidateError = { ConnectionErrorKind::DeviceUnavailable,
                                    ConnectionErrorStage::OpenDevice, {} };
                            }
                            candidateClaimed.store(false, std::memory_order_release);
                            cv.notify_one();
                            return;
                        }

                        if (!dev) {
                            auto elapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                                std::chrono::steady_clock::now() - createStarted).count();
                            APP_LOG_WARNING("BluetoothLEDevice::FromBluetoothAddressAsync returned null for address %llu "
                                            "after %lld ms (device was not available in the Windows Bluetooth cache)",
                                            address, elapsedMs);
                            {
                                std::lock_guard<std::mutex> lock(candidateErrorMutex);
                                lastCandidateError = { ConnectionErrorKind::DeviceUnavailable,
                                    ConnectionErrorStage::OpenDevice, {} };
                            }
                            candidateClaimed.store(false, std::memory_order_release);
                            cv.notify_one();
                            return;
                        }

                        auto createElapsedMs = std::chrono::duration_cast<std::chrono::milliseconds>(
                            std::chrono::steady_clock::now() - createStarted).count();
                        std::string deviceName = winrt::to_string(dev.Name());
                        const char* windowsPairingState = "unknown";
                        try {
                            windowsPairingState = dev.DeviceInformation().Pairing().IsPaired()
                                ? "paired" : "not paired";
                        } catch (const winrt::hresult_error& e) {
                            APP_LOG_DEBUG("Could not read Windows pairing state for address %llu: %s",
                                          address, BluetoothLog::DescribeHResultError(e).c_str());
                        } catch (...) {
                            APP_LOG_DEBUG("Could not read Windows pairing state for address %llu: unknown exception",
                                          address);
                        }

                        APP_LOG_INFO("BluetoothLEDevice created (address: %llu, name: \"%s\", address_type: %s, "
                                     "cached_connection_status: %s, Windows_pairing_state: %s, elapsed: %lld ms)",
                                     address, deviceName.c_str(),
                                     BluetoothLog::AddressTypeName(dev.BluetoothAddressType()),
                                     BluetoothLog::ConnectionStatusName(dev.ConnectionStatus()),
                                     windowsPairingState, createElapsedMs);

                        {
                            std::lock_guard<std::mutex> lock(mtx);
                            device = dev;
                        }
                        deviceReady.store(true, std::memory_order_release);
                        cv.notify_one();
                        return;
                    }

                    APP_LOG_DEBUG("Nintendo manufacturer advertisement did not match Joy-Con prefix "
                                  "(address: %llu, manufacturer_data: %s)",
                                  address, manufacturerData.c_str());
                }
            } catch (const winrt::hresult_error& e) {
                APP_LOG_ERROR("BLE advertisement callback failed: %s",
                              BluetoothLog::DescribeHResultError(e).c_str());
                candidateClaimed.store(false, std::memory_order_release);
                cv.notify_one();
            } catch (...) {
                APP_LOG_ERROR("BLE advertisement callback failed with an unknown exception");
                candidateClaimed.store(false, std::memory_order_release);
                cv.notify_one();
            }
        });

        watcher.Stopped([&](auto const&, auto const& args) {
            BluetoothError error = args.Error();
            if (error == BluetoothError::Success) {
                APP_LOG_DEBUG("BLE advertisement watcher stopped normally");
            } else {
                APP_LOG_WARNING("BLE advertisement watcher stopped: %s",
                                BluetoothLog::DescribeBluetoothError(error).c_str());
                watcherError.store(error, std::memory_order_release);
                watcherFailed.store(true, std::memory_order_release);
                cv.notify_one();
            }
        });

        watcher.ScanningMode(BluetoothLEScanningMode::Active);
        try {
            watcher.Start();
            APP_LOG_DEBUG("BLE advertisement watcher started (Active scanning)");
        } catch (const winrt::hresult_error& e) {
            APP_LOG_ERROR("Failed to start BLE advertisement watcher: %s",
                          BluetoothLog::DescribeHResultError(e).c_str());
            state.store(ScanState::Error);
            Notify(callback, { {}, ScanState::Error,
                { ClassifyScanStartHResult(e.code().value),
                  ConnectionErrorStage::StartScan,
                  BluetoothLog::DescribeHResultError(e) } });
            return;
        } catch (...) {
            APP_LOG_ERROR("Failed to start BLE advertisement watcher: unknown exception");
            state.store(ScanState::Error);
            Notify(callback, { {}, ScanState::Error,
                { ConnectionErrorKind::ScanFailed, ConnectionErrorStage::StartScan, {} } });
            return;
        }

        bool scanTimedOut = false;
        {
            std::unique_lock<std::mutex> lock(mtx);
            auto scanDeadline = scanStarted + std::chrono::seconds(30);
            while (!deviceReady.load(std::memory_order_acquire)) {
                if (candidateClaimed.load(std::memory_order_acquire)) {
                    // FromBluetoothAddressAsync cannot be cancelled. Keep this context alive
                    // until the in-flight callback completes instead of timing out underneath it.
                    cv.wait(lock, [&]() {
                        return deviceReady.load(std::memory_order_acquire) ||
                               !candidateClaimed.load(std::memory_order_acquire);
                    });
                    continue;
                }

                if (cancelScan.load() || watcherFailed.load(std::memory_order_acquire)) {
                    break;
                }

                if (!cv.wait_until(lock, scanDeadline, [&]() {
                    return deviceReady.load(std::memory_order_acquire) ||
                           candidateClaimed.load(std::memory_order_acquire) ||
                           cancelScan.load() ||
                           watcherFailed.load(std::memory_order_acquire);
                })) {
                    scanTimedOut = true;
                    break;
                }
            }
        }

        if (scanTimedOut) {
            watcher.Stop();
            APP_LOG_WARNING("BLE scan timed out after 30 seconds (advertisements_received: %u, "
                            "Nintendo_manufacturer_sections: %u, matching_Joy-Con_advertisements: %u)",
                            advertisementsReceived.load(std::memory_order_relaxed),
                            nintendoAdvertisementsReceived.load(std::memory_order_relaxed),
                            matchingAdvertisementsReceived.load(std::memory_order_relaxed));
            APP_LOG_WARNING("No GATT connection was attempted. The controller may be powered off, out of range, "
                            "not advertising the expected controller payload, or the Bluetooth radio/driver may not be receiving advertisements");
            state.store(ScanState::Timeout);
            ConnectionError timeoutError = { ConnectionErrorKind::ScanTimeout,
                ConnectionErrorStage::ScanWatcher, {} };
            {
                std::lock_guard<std::mutex> lock(candidateErrorMutex);
                if (lastCandidateError) timeoutError = lastCandidateError;
            }
            Notify(callback, { {}, ScanState::Timeout, std::move(timeoutError) });
            return;
        }

        if (watcherFailed.load(std::memory_order_acquire)) {
            watcher.Stop();
            APP_LOG_ERROR("BLE scan aborted: advertisement watcher stopped with an error");
            state.store(ScanState::Error);
            BluetoothError error = watcherError.load(std::memory_order_acquire);
            Notify(callback, { {}, ScanState::Error,
                { ClassifyWatcherError(error), ConnectionErrorStage::ScanWatcher,
                  BluetoothLog::DescribeBluetoothError(error) } });
            return;
        }

        watcher.Stop();

        if (cancelScan.load()) {
            APP_LOG_DEBUG("Scan cancelled before device handshake completed");
            state.store(ScanState::Idle);
            return;
        }

        ConnectionError gattError;
        if (!CompleteGattConnection(device, cj, gattError, cancelScan, true)) {
            if (cancelScan.load()) {
                state.store(ScanState::Idle);
                return;
            }
            state.store(ScanState::Error);
            Notify(callback, { {}, ScanState::Error, std::move(gattError) });
            return;
        }

        state.store(ScanState::Found);
        APP_LOG_INFO("BLE scan succeeded (address: %llu, input characteristic: found, write characteristic: %s, vibration characteristic: %s)",
                      cj.bleAddress,
                      cj.writeChar ? "found" : "missing",
                      cj.vibrationChar ? "found" : "missing");
        Notify(callback, { cj, ScanState::Found, {} });
    }

    struct ReconnectSharedState {
        std::mutex callbackMutex;
        ReconnectFilterFn filter;
        ReconnectSuccessFn onSuccess;
        ReconnectFailureFn onFailure;

        std::mutex queueMutex;
        std::condition_variable queueCV;
        std::deque<uint64_t> queue;
        std::unordered_set<uint64_t> queuedOrConnecting;

        std::atomic<bool> shutdown{ false };
        std::atomic<bool> paused{ false };
        std::atomic<bool> enabled{ false };
        std::atomic<bool> connectInFlight{ false };
        std::atomic<bool> watcherRunning{ false };

        std::mutex watcherRetryMutex;
        std::chrono::steady_clock::time_point nextWatcherRetry{};
    };

    void PauseReconnectListener() {
        reconnectState->paused.store(true, std::memory_order_release);
        StopReconnectWatcher();
        ClearReconnectQueue();
    }

    void ResumeReconnectListener() {
        reconnectState->paused.store(false, std::memory_order_release);
        if (reconnectState->enabled.load(std::memory_order_acquire) &&
            !reconnectState->shutdown.load(std::memory_order_acquire)) {
            StartReconnectWatcher();
        }
    }

    void ClearReconnectQueue() {
        std::lock_guard<std::mutex> lock(reconnectState->queueMutex);
        while (!reconnectState->queue.empty()) {
            uint64_t addr = reconnectState->queue.front();
            reconnectState->queue.pop_front();
            reconnectState->queuedOrConnecting.erase(addr);
        }
    }

    void StartReconnectWatcher() {
        if (reconnectState->shutdown.load(std::memory_order_acquire) ||
            reconnectState->paused.load(std::memory_order_acquire) ||
            !reconnectState->enabled.load(std::memory_order_acquire)) {
            return;
        }
        if (reconnectState->watcherRunning.load(std::memory_order_acquire)) return;

        {
            std::lock_guard<std::mutex> retryLock(reconnectState->watcherRetryMutex);
            if (std::chrono::steady_clock::now() < reconnectState->nextWatcherRetry) return;
        }

        std::lock_guard<std::mutex> watcherLock(watcherMutex);
        if (reconnectState->watcherRunning.load(std::memory_order_acquire) ||
            reconnectState->shutdown.load(std::memory_order_acquire) ||
            reconnectState->paused.load(std::memory_order_acquire) ||
            !reconnectState->enabled.load(std::memory_order_acquire)) {
            return;
        }

        if (!reconnectWatcher) {
            reconnectWatcher = BluetoothLEAdvertisementWatcher();
            reconnectWatcher.ScanningMode(BluetoothLEScanningMode::Active);
            std::shared_ptr<ReconnectSharedState> stateRef = reconnectState;
            reconnectReceivedToken = reconnectWatcher.Received(
                [stateRef](auto const&, auto const& args) {
                    try {
                        if (stateRef->shutdown.load(std::memory_order_acquire) ||
                            stateRef->paused.load(std::memory_order_acquire) ||
                            !stateRef->enabled.load(std::memory_order_acquire)) {
                            return;
                        }

                        uint64_t address = args.BluetoothAddress();
                        ReconnectFilterFn filter;
                        {
                            std::lock_guard<std::mutex> cbLock(stateRef->callbackMutex);
                            filter = stateRef->filter;
                        }
                        if (!filter || !filter(address)) return;

                        auto advType = args.AdvertisementType();
                        bool connectable =
                            advType == BluetoothLEAdvertisementType::ConnectableUndirected ||
                            advType == BluetoothLEAdvertisementType::ConnectableDirected ||
                            advType == BluetoothLEAdvertisementType::Extended;
                        bool hasNintendoData = false;
                        if (!connectable) {
                            auto mfg = args.Advertisement().ManufacturerData();
                            for (uint32_t i = 0; i < mfg.Size(); ++i) {
                                if (mfg.GetAt(i).CompanyId() == JOYCON_MANUFACTURER_ID) {
                                    hasNintendoData = true;
                                    break;
                                }
                            }
                        }
                        if (!connectable && !hasNintendoData) return;

                        {
                            std::lock_guard<std::mutex> qLock(stateRef->queueMutex);
                            if (stateRef->queuedOrConnecting.insert(address).second) {
                                stateRef->queue.push_back(address);
                                stateRef->queueCV.notify_one();
                            }
                        }
                    } catch (const winrt::hresult_error& e) {
                        APP_LOG_DEBUG("Reconnect advertisement callback failed: %s",
                                      BluetoothLog::DescribeHResultError(e).c_str());
                    } catch (...) {}
                });

            reconnectStoppedToken = reconnectWatcher.Stopped(
                [stateRef](auto const&, auto const& args) {
                    stateRef->watcherRunning.store(false, std::memory_order_release);
                    if (args.Error() != BluetoothError::Success) {
                        APP_LOG_WARNING("Reconnect BLE watcher stopped: %s",
                                        BluetoothLog::DescribeBluetoothError(args.Error()).c_str());
                        std::lock_guard<std::mutex> retryLock(stateRef->watcherRetryMutex);
                        stateRef->nextWatcherRetry =
                            std::chrono::steady_clock::now() + std::chrono::seconds(5);
                    }
                });
        }

        try {
            reconnectWatcher.Start();
            reconnectState->watcherRunning.store(true, std::memory_order_release);
            APP_LOG_DEBUG("Background BLE reconnect listener started");
        } catch (const winrt::hresult_error& e) {
            reconnectState->watcherRunning.store(false, std::memory_order_release);
            APP_LOG_WARNING("Failed to start background BLE reconnect listener: %s",
                            BluetoothLog::DescribeHResultError(e).c_str());
            std::lock_guard<std::mutex> retryLock(reconnectState->watcherRetryMutex);
            reconnectState->nextWatcherRetry =
                std::chrono::steady_clock::now() + std::chrono::seconds(5);
        } catch (...) {
            reconnectState->watcherRunning.store(false, std::memory_order_release);
            std::lock_guard<std::mutex> retryLock(reconnectState->watcherRetryMutex);
            reconnectState->nextWatcherRetry =
                std::chrono::steady_clock::now() + std::chrono::seconds(5);
        }
    }

    void StopReconnectWatcher(bool revokeTokens = false) {
        std::lock_guard<std::mutex> watcherLock(watcherMutex);
        if (!reconnectWatcher) return;
        try {
            if (reconnectState->watcherRunning.load(std::memory_order_acquire)) {
                reconnectWatcher.Stop();
            }
        } catch (...) {}
        reconnectState->watcherRunning.store(false, std::memory_order_release);

        if (revokeTokens) {
            try {
                if (reconnectReceivedToken.value != 0) {
                    reconnectWatcher.Received(reconnectReceivedToken);
                    reconnectReceivedToken = {};
                }
            } catch (...) {}
            try {
                if (reconnectStoppedToken.value != 0) {
                    reconnectWatcher.Stopped(reconnectStoppedToken);
                    reconnectStoppedToken = {};
                }
            } catch (...) {}
            reconnectWatcher = nullptr;
        }
    }

    void EnsureReconnectWorkerStarted() {
        std::lock_guard<std::mutex> lock(workerInitMutex);
        if (reconnectWorkerStarted || reconnectState->shutdown.load(std::memory_order_acquire)) return;
        reconnectWorkerStarted = true;
        std::shared_ptr<ReconnectSharedState> stateRef = reconnectState;
        try {
            reconnectWorkerThread = std::thread([stateRef]() {
                bool apartmentInitialized = false;
                try {
                    winrt::init_apartment(winrt::apartment_type::multi_threaded);
                    apartmentInitialized = true;
                } catch (const winrt::hresult_error& e) {
                    APP_LOG_ERROR("Reconnect worker init_apartment failed: %s",
                                  BluetoothLog::DescribeHResultError(e).c_str());
                    return;
                } catch (...) {
                    return;
                }

                while (!stateRef->shutdown.load(std::memory_order_acquire)) {
                    uint64_t address = 0;
                    {
                        std::unique_lock<std::mutex> qLock(stateRef->queueMutex);
                        stateRef->queueCV.wait(qLock, [&stateRef]() {
                            return !stateRef->queue.empty() ||
                                   stateRef->shutdown.load(std::memory_order_acquire);
                        });
                        if (stateRef->shutdown.load(std::memory_order_acquire)) break;
                        address = stateRef->queue.front();
                        stateRef->queue.pop_front();
                    }

                    auto finishAddress = [&stateRef, address]() {
                        std::lock_guard<std::mutex> qLock(stateRef->queueMutex);
                        stateRef->queuedOrConnecting.erase(address);
                    };

                    if (stateRef->shutdown.load(std::memory_order_acquire) ||
                        stateRef->paused.load(std::memory_order_acquire) ||
                        !stateRef->enabled.load(std::memory_order_acquire)) {
                        finishAddress();
                        continue;
                    }

                    ReconnectFilterFn filter;
                    ReconnectSuccessFn onSuccess;
                    ReconnectFailureFn onFailure;
                    {
                        std::lock_guard<std::mutex> cbLock(stateRef->callbackMutex);
                        filter = stateRef->filter;
                        onSuccess = stateRef->onSuccess;
                        onFailure = stateRef->onFailure;
                    }

                    if (!filter || !filter(address)) {
                        finishAddress();
                        continue;
                    }

                    APP_LOG_INFO("Attempting background reconnect to saved controller %llu", address);
                    stateRef->connectInFlight.store(true, std::memory_order_release);
                    BluetoothLEDevice dev = nullptr;
                    ConnectionError connError;
                    ConnectedJoyCon cj{};
                    bool connected = false;
                    try {
                        dev = BluetoothLEDevice::FromBluetoothAddressAsync(address).get();
                        if (!dev) {
                            connError = { ConnectionErrorKind::DeviceUnavailable,
                                          ConnectionErrorStage::OpenDevice, {} };
                        } else {
                            std::atomic<bool> noCancel{ false };
                            connected = CompleteGattConnection(dev, cj, connError, noCancel, false);
                        }
                    } catch (const winrt::hresult_error& e) {
                        connError = {
                            IsAccessDeniedHResult(e.code().value)
                                ? ConnectionErrorKind::BluetoothAccessDenied
                                : ConnectionErrorKind::DeviceUnavailable,
                            ConnectionErrorStage::OpenDevice,
                            BluetoothLog::DescribeHResultError(e)
                        };
                    } catch (...) {
                        connError = { ConnectionErrorKind::DeviceUnavailable,
                                      ConnectionErrorStage::OpenDevice, {} };
                    }
                    stateRef->connectInFlight.store(false, std::memory_order_release);

                    if (stateRef->shutdown.load(std::memory_order_acquire) ||
                        stateRef->paused.load(std::memory_order_acquire) ||
                        !stateRef->enabled.load(std::memory_order_acquire)) {
                        if (connected) CloseConnectedJoyCon(cj);
                        finishAddress();
                        continue;
                    }

                    if (connected) {
                        if (onSuccess) onSuccess(std::move(cj));
                    } else {
                        if (onFailure) onFailure(address, std::move(connError));
                    }
                    finishAddress();
                }

                if (apartmentInitialized) winrt::uninit_apartment();
            });
        } catch (...) {
            reconnectWorkerStarted = false;
        }
    }

    std::atomic<ScanState> state{ ScanState::Idle };
    std::atomic<bool> cancelScan{ false };
    std::thread scanThread;

    std::shared_ptr<ReconnectSharedState> reconnectState = std::make_shared<ReconnectSharedState>();
    std::mutex watcherMutex;
    BluetoothLEAdvertisementWatcher reconnectWatcher{ nullptr };
    winrt::event_token reconnectReceivedToken{};
    winrt::event_token reconnectStoppedToken{};
    std::mutex workerInitMutex;
    bool reconnectWorkerStarted = false;
    std::thread reconnectWorkerThread;
};
