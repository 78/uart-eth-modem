// Copyright 2025 Terrence
// SPDX-License-Identifier: Apache-2.0

#pragma once

#include <atomic>
#include <expected>
#include <functional>
#include <memory>
#include <mutex>
#include <string>

#include "driver/gpio.h"
#include "driver/uart.h"
#include "uart_uhci.h"
#include "uart_eth_tx_pool.h"
#include "esp_err.h"
#include "esp_event.h"
#include "esp_netif.h"
#include "freertos/FreeRTOS.h"
#include "freertos/event_groups.h"
#include "freertos/queue.h"
#include "freertos/task.h"
#include "iot_eth.h"
#include "iot_eth_netif_glue.h"
#include "iot_eth_types.h"

/**
* @brief UART Ethernet Modem driver for 4G modules (EC801E, NT26K, etc.)
*
* This class encapsulates the UART-based Ethernet communication with 4G modules,
* providing a simple interface for network connectivity. It handles:
* - UART communication with frame protocol
* - AT command processing
* - Network state management
* - Integration with ESP-IDF's iot_eth and esp_netif
*
* MRDY/SRDY Protocol:
*   - MRDY (Master Busy): AP -> Modem, low = busy/working, high = idle/can sleep
*   - SRDY (Slave Busy): Modem -> AP, low = busy/has data, high = idle/can sleep
*   - After sending a frame, wait for receiver's 50us high pulse as ACK
*   - Idle timeout triggers PendingIdle state, then Idle when both are high
*
*/
class UartEthModem {
public:
    // Working state machine for low-power management
    enum class WorkingState {
        Idle,           // Both sides idle, DMA stopped
        PendingActive,  // Master wants to send, waiting for slave to wake up (SRDY low)
        Active,         // Active communication, DMA running
        PendingIdle,    // Master idle, waiting for slave to idle (SRDY high)
    };

    // MRDY signal levels
    enum class MrdyLevel {
        Low,
        High,
    };

    // Event types for the main task queue
    enum class EventType : uint8_t {
        None = 0,
        TxRequest,
        SrdyLow,
        SrdyHigh,
        RxData,
        Stop,
    };

    // Event structure for the unified event queue
    struct Event {
        EventType type;
        UartUhci::RxBuffer* rx_buffer;  // For RxData events
    };

    // Network event enumeration (aligned with NetworkModemEvent)
    enum class UartEthModemEvent {
        Connecting,              // Network is connecting/searching (LinkUp, Searching)
        Connected,               // Network connected successfully (Ready, got IP address)
        Disconnected,            // Network disconnected (LinkDown)
        ModemReset,              // ECRDY received after init: module restarted unexpectedly
        InFlightMode,            // Flight mode initialized (modem/SIM info available, no network)
        RfTestReady,             // RF lab test mode initialized
        ErrorNoSim,              // No SIM card detected
        ErrorRegistrationDenied, // Network registration denied (CEREG=3)
        ErrorInitFailed,         // Modem initialization failed (general error)
        ErrorNoCarrier,          // No carrier signal
        RequestingPdpContext,    // Driver is about to configure PDP; clients may
                                 // synchronously inject APN via SetPdpContext().
        RegistrationLost,        // CEREG=0/4: not registered and not searching/unknown
        PlmnSearchFallback,      // App-managed search unavailable; modem default restored
    };

    // Cell information from CEREG
    struct CellInfo {
        int stat = 0;
        std::string tac;
        std::string ci;
        int act = 0;
    };
    using CellInfoResult = std::expected<CellInfo, esp_err_t>;

    enum class DataPathDiagnosticStatus {
        Healthy,
        RegistrationUnavailable,
        NeedsReinitialization,
        ControlUnavailable,
    };

    struct DataPathDiagnosticResult {
        DataPathDiagnosticStatus status = DataPathDiagnosticStatus::ControlUnavailable;
        int cereg_mode = -1;
        int cereg_stat = -1;
        int netdev_state = -1;
        std::string detail;
    };

    enum class StartMode {
        kNormal,
        kFlight,
        kRfTest,
    };

    // Configuration
    struct Config {
        uart_port_t uart_num = UART_NUM_1;
        int baud_rate = 3000000;
        gpio_num_t tx_pin = GPIO_NUM_NC;
        gpio_num_t rx_pin = GPIO_NUM_NC;
        gpio_num_t mrdy_pin = GPIO_NUM_NC;   // Master Ready (DTR, low=busy)
        gpio_num_t srdy_pin = GPIO_NUM_NC;   // Slave Ready (RI, low=busy)
        size_t rx_buffer_count = 4;          // Number of DMA RX buffers
        size_t rx_buffer_size = 1600;        // Size of each DMA RX buffer
        size_t tx_queue_depth = 32;         // Pending frames; pool adds two slots
        bool use_psram = false;             // TX pool + reassembly; no heap fallback
    };

    // Callback types
    // detail carries a human-readable reason for the event (mainly for error
    // events like ErrorInitFailed), so the upper layer can surface the concrete
    // failure cause instead of only a generic message. May be empty.
    using UartEthModemEventCallback =
            std::function<void(UartEthModemEvent event, const std::string& detail)>;

    explicit UartEthModem(const Config& config);
    ~UartEthModem();

    // Non-copyable
    UartEthModem(const UartEthModem&) = delete;
    UartEthModem& operator=(const UartEthModem&) = delete;

    /**
    * @brief Start the modem
    *
    * This will:
    * 1. Initialize UART and GPIO
    * 2. Create TX/RX tasks
    * 3. Run initialization sequence (AT commands)
    * 4. Establish handshake with modem
    * 5. Install iot_eth driver and create netif
    *
    * @param mode Start mode for the initialization sequence. Defaults to normal mode.
    * Startup is asynchronous. A missing/unready SIM reports ErrorNoSim and
    * leaves IsAtReady() true, IsInitialized() false, and GetNetif() null.
    * After switching SIM, Stop/Start (or a board reboot) reruns network setup.
    * @return ESP_OK on success
    */
    esp_err_t Start(StartMode mode = StartMode::kNormal);

    /**
    * @brief Stop the modem
    *
    * Cancels work and waits for background cleanup (default 5000 ms).
    * Timeout includes worker joins, activation/AT locks and netif cleanup.
    * On timeout retain the object; use Stop(0) to poll, or Stop(ms) to retry.
    * Start is rejected until IsStopped(). Serialize Start/destruction with
    * other lifecycle calls; never destroy after a failed Stop. The destructor
    * fails fast if its final Stop fails, rather than freeing live workers.
    *
    * @return ESP_OK once cleanup completes; ESP_ERR_TIMEOUT if still stopping;
    * ESP_ERR_INVALID_STATE when called from one of this driver's worker tasks.
    */
    esp_err_t Stop(uint32_t timeout_ms = 5000);
    bool IsStopping() const {
        return stop_flag_.load() && !(xEventGroupGetBits(event_group_) & kEventShutdownComplete);
    }
    bool IsStopped() const {
        return xEventGroupGetBits(event_group_) & kEventShutdownComplete;
    }

    /**
     * @brief Prevent new cellular data-plane activation before graceful shutdown
     *
     * This keeps the AT control plane available for commands such as CFUN=0,
     * while waiting for any in-flight ECNETDEVCTL activation to leave its
     * critical section within timeout_ms. On timeout the barrier stays set.
     * Stop() cancels work directly and joins this activity in background cleanup.
     */
    esp_err_t PrepareForShutdown(uint32_t timeout_ms = 3000);

    /**
    * @brief Exit RF lab test mode
    *
    * This restores normal SIM-card mode, reboots the module so the setting
    * takes effect, then returns the module to CFUN=0.
    *
    * @return ESP_OK on success
    */
    esp_err_t ExitRfTestMode();

    /**
    * @brief Send AT command synchronously (thread-safe)
    *
    * @param cmd AT command string (without trailing \r)
    * @param response Output response string
    * @param timeout_ms Timeout in milliseconds
    * @return ESP_OK on success, ESP_ERR_TIMEOUT on timeout
    */
    esp_err_t SendAt(const std::string& cmd, std::string& response, uint32_t timeout_ms = 1000);

    /**
     * @brief Check if network is initialized
     *
     * @return true if initialized, false otherwise
     */
    bool IsInitialized() const { return initialized_.load() && !stop_flag_.load(); }
    // AT availability is independent of SIM/network initialization. Missing SIM
    // keeps this true until Stop; use SendAt for slot queries and SIM switching.
    bool IsAtReady() const {
        return (xEventGroupGetBits(event_group_) & kEventAtReady) && !stop_flag_.load();
    }

    /**
     * @brief Set callback for network event changes
     * 
     * Reports startup failures and network changes, including ErrorNoSim while
     * only the AT channel is available. Install before Start and enqueue any
     * follow-up AT/lifecycle work to the owning task rather than blocking here.
     */
    void SetNetworkEventCallback(UartEthModemEventCallback callback);

    /**
     * @brief Enable or disable debug logging
     *
     * When debug is enabled, detailed debug information (previously ESP_LOGD)
     * will be displayed using ESP_LOGI.
     *
     * @param enabled true to enable debug logging, false to disable
     */
    void SetDebug(bool enabled);

    /**
     * @brief Configure the Active -> PendingIdle inactivity timeout.
     *
     * Use a larger value (default 500 ms) during active voice/HTTP transfers to
     * avoid repeated MRDY/SRDY wakeup handshakes, and a shorter value (e.g.
     * 60 ms) in low-power standby so brief AT/URC bursts release UHCI DMA and
     * light sleep promptly. Clamped to [20, 5000] ms.
     */
    void SetIdleTimeoutMs(uint32_t timeout_ms);
    uint32_t GetIdleTimeoutMs() const { return static_cast<uint32_t>(idle_timeout_ms_.load()); }

    // Snapshots require no AT traffic. Counters persist across Stop/Start.
    WorkingState GetWorkingState() const { return working_state_.load(); }
    uint32_t GetIdleRetryCount() const { return idle_retries_.load(); }
    uint32_t GetIdleStallCount() const { return idle_stalls_.load(); }
    bool IsIdleStalled() const {
        return idle_stalled_.load() && working_state_.load() == WorkingState::PendingIdle &&
               !waiting_for_at_response_.load() && !stop_flag_.load();
    }

    // Modem information getters
    std::string GetImei();
    std::string GetImsi();
    std::string GetIccid();
    std::string GetCarrierName();
    std::string GetModuleRevision();
    int GetSignalStrength();  // CSQ value (0-31, 99=unknown)
    /**
     * @brief Query a fresh, complete CEREG cell record.
     *
     * This never falls back to the previously cached cell. It succeeds only
     * when this AT+CEREG? response contains stat, TAC, cell ID and access
     * technology.
     */
    [[nodiscard]] CellInfoResult QueryCellInfo();
    /**
     * @brief Actively verify the AT control plane, CEREG configuration and
     *        cellular Ethernet data-device state.
     *
     * This is intended for a user-triggered retry path where passive URCs may
     * have been lost. It does not change modem configuration by itself.
     */
    DataPathDiagnosticResult DiagnoseDataPath();
    /**
     * @brief Restart cellular registration with AT+CFUN=0 / AT+CFUN=1.
     *
     * Intended for an application-owned, low-frequency OOS retry timer. The
     * modem keeps its default PLMN search policy between retries.
     */
    esp_err_t RestartRegistration();

    // Legacy application-managed PLMN search API. New integrations should
    // keep the modem's default search policy and call RestartRegistration().
    esp_err_t RequestPlmnSearch();
    bool IsApplicationManagedPlmnSearchEnabled() const { return false; }
    /**
     * @brief Set APN and PDP type for network registration.
     *
     * Call this either before Start(), or synchronously from the
     * RequestingPdpContext event callback (the driver fires that event right
     * before configuring PDP context, giving clients a chance to inject the
     * APN). Asynchronous callbacks dispatched to another task are too late to
     * influence the current init sequence; in that case use the pre-Start path.
     *
     * If APN is empty, PDP context configuration is skipped and the modem
     * default is used. Not thread-safe.
     */
    void SetPdpContext(const std::string& apn, const std::string& pdp_type = "IP") {
        apn_ = apn;
        pdp_type_ = pdp_type;
    }

    /**
    * @brief Get the network interface
    *
    * Use this for network operations after network is ready.
    *
    * @return esp_netif_t pointer, or nullptr if not initialized
    */
    esp_netif_t* GetNetif() const { return eth_netif_; }

    /**
     * @brief Get network event name for logging
     */
    static const char* GetNetworkEventName(UartEthModemEvent event);

private:
    // Frame type
    enum class FrameType : uint8_t {
        kEthernet = 0,
        kAtCommand = 1
    };

    // Frame header structure (4 bytes, compatible with original protocol)
    // Layout:
    //   Byte 0: payload_length[7:0]
    //   Byte 1: seq_no[7:4], payload_length[11:8]
    //   Byte 2: reserved[7:4], type[3:2], continue[1], flow_control[0]
    //   Byte 3: checksum
    struct FrameHeader {
        uint8_t raw[4];

        uint16_t GetPayloadLength() const {
            return raw[0] | ((raw[1] & 0x0F) << 8);
        }
        void SetPayloadLength(uint16_t len) {
            raw[0] = len & 0xFF;
            raw[1] = (raw[1] & 0xF0) | ((len >> 8) & 0x0F);
        }

        uint8_t GetSequence() const { return (raw[1] >> 4) & 0x0F; }
        void SetSequence(uint8_t seq) {
            raw[1] = (raw[1] & 0x0F) | ((seq & 0x0F) << 4);
        }

        // Flow control: 0 = XON (permit to send), 1 = XOFF (shall not send)
        bool GetFlowControl() const { return raw[2] & 0x01; }
        void SetFlowControl(bool xoff) {
            raw[2] = (raw[2] & 0xFE) | (xoff ? 1 : 0);
        }

        bool GetContinue() const { return (raw[2] >> 1) & 0x01; }
        void SetContinue(bool cont) {
            raw[2] = (raw[2] & 0xFD) | ((cont ? 1 : 0) << 1);
        }

        FrameType GetType() const {
            return static_cast<FrameType>((raw[2] >> 2) & 0x03);
        }
        void SetType(FrameType type) {
            raw[2] = (raw[2] & 0xF3) | ((static_cast<uint8_t>(type) & 0x03) << 2);
        }

        uint8_t GetChecksum() const { return raw[3]; }
        void SetChecksum(uint8_t sum) { raw[3] = sum; }

        uint8_t CalculateChecksum() const {
            uint32_t sum = raw[0] + raw[1] + raw[2];
            return static_cast<uint8_t>((sum >> 8) ^ sum ^ 0x03);
        }

        bool ValidateChecksum() const {
            return GetChecksum() == CalculateChecksum();
        }
        void UpdateChecksum() { SetChecksum(CalculateChecksum()); }
    } __attribute__((packed));

    static_assert(sizeof(FrameHeader) == 4, "FrameHeader must be 4 bytes");

    static constexpr size_t kMaxFrameSize = UartEthTxPool::kFrameSize;
    using TxFrame = UartEthTxPool::Slot;
    struct TxPoolDeleter {
        void operator()(UartEthTxPool* pool) const noexcept;
    };
    using TxPoolPtr = std::unique_ptr<UartEthTxPool, TxPoolDeleter>;
    static_assert(sizeof(TxPoolPtr) == sizeof(UartEthTxPool*),
                  "TX pool ownership must not add internal SRAM overhead");

    // Initialization and cleanup
    esp_err_t InitUart();
    esp_err_t InitGpio();
    esp_err_t InitIotEth();
    void DeinitUart();
    void DeinitGpio();
    void DeinitIotEth();

    // Task implementation (single task with UHCI DMA)
    void MainTaskRun();
    void InitTaskRun();
    void TxTaskRun();  // Dedicated TX task for non-blocking transmit

    // Event handling
    void HandleEvent(const Event& event);
    void HandleSrdyLow();
    void HandleSrdyHigh();
    void HandleRxData(UartUhci::RxBuffer* buffer);
    void HandleIdleTimeout();
    void ResetIdleHandshake() {
        idle_attempt_ = 0;
        idle_stalled_.store(false);
    }

    // Working state machine
    void EnterPendingActiveState();  // Master initiates wakeup, wait for slave
    void EnterActiveState();
    void EnterPendingIdleState();
    void EnterIdleState();
    TickType_t CalculateNextTimeout();

    // UHCI DMA callbacks (called from ISR context, must be in IRAM)
    static bool IRAM_ATTR UhciRxCallbackStatic(const UartUhci::RxEventData& data, void* user_data);

    // Frame processing
    // Caller holds at_mutex_: AT and handshake share one completion waiter.
    esp_err_t SendFrame(const uint8_t* data, size_t length, FrameType type);
    esp_err_t EnqueueTxFrame(const uint8_t* buf, size_t len);
    esp_err_t InitTxPool();
    void DeinitTxPool();
    esp_err_t QueueTxFrame(const uint8_t* data, size_t length, FrameType type,
                          bool synchronous, TxFrame** queued_frame);
    void CompleteTxFrame(TxFrame* frame, esp_err_t result);
    void ProcessReceivedFrame(uint8_t* data, size_t size);
    void HandleEthFrame(uint8_t* data, size_t length);
    void HandleAtResponse(const char* data, size_t length);
    
    // Start next DMA receive
    void StartDmaReceive();

    // AT command helpers
    esp_err_t SendAtWithRetry(const std::string& cmd, std::string& response, uint32_t timeout_ms, int max_retries);
    void ParseAtResponse(const std::string& response);

    // Initialization sequence
    esp_err_t RunFlightModeInitSequence();
    esp_err_t RunNormalModeInitSequence();
    esp_err_t RunRfTestModeInitSequence();
    // ESP_ERR_NOT_FOUND means SIM absent/not ready, not an AT transport failure.
    esp_err_t CheckSimCard();
    bool WaitForRegistration(uint32_t timeout_ms);
    void QueryModemInfo();
    esp_err_t AtDetect();
    esp_err_t ConfigurePdp();
    esp_err_t ActivateDataNetwork();
    void SetDataLinkUp(bool up);

    // GPIO control (low level = busy)
    void SetMrdy(MrdyLevel level);
    bool IsSrdyLow();
    void SendAckPulse();
    void ConfigureSrdyInterrupt(bool for_wakeup);
    static void IRAM_ATTR SrdyIsrHandler(void* arg);

    // State management
    // detail is an optional human-readable reason forwarded to the event
    // callback (mainly for error events). Empty for normal state changes.
    void SetNetworkEvent(UartEthModemEvent event, const std::string& detail = "");

    // Resource cleanup
    void CleanupResources(bool cleanup_iot_eth = true);
    void RequestStop();

    // IP event handler
    static void IpEventHandler(void* arg, esp_event_base_t event_base,
                               int32_t event_id, void* event_data);

    // Configuration
    Config config_;
    int detect_baud_rate_ = 0;

    // Network event (atomic for thread safety)
    std::atomic<UartEthModemEvent> network_event_{UartEthModemEvent::Disconnected};

    // Synchronization primitives
    QueueHandle_t event_queue_ = nullptr;
    // Timed so a task queued behind another AT command can observe Stop()
    // instead of holding modem destruction hostage indefinitely.
    std::timed_mutex at_mutex_;
    // Serializes ECNETDEVCTL activation against graceful modem shutdown.
    std::timed_mutex data_activation_mutex_;
    EventGroupHandle_t event_group_ = nullptr;

    // UHCI DMA
    UartUhci uart_uhci_;
    
    // Frame reassembly buffer for incomplete frames
    // 用于不完整帧的重组缓冲区
    uint8_t* reassembly_buffer_ = nullptr;
    size_t reassembly_size_ = 0;
    size_t reassembly_expected_ = 0;  // Expected total frame size (header + payload)

    // Task handles
    TaskHandle_t main_task_ = nullptr;
    TaskHandle_t init_task_ = nullptr;
    TaskHandle_t tx_task_ = nullptr;

    // TX queue for non-blocking transmit from LWIP
    QueueHandle_t tx_queue_ = nullptr;
    TxPoolPtr tx_pool_;
    std::mutex tx_mutex_;
    SemaphoreHandle_t tx_done_ = nullptr;

    // State flags (atomic for thread safety)
    // Group byte-sized flags to avoid padding growth from instance configuration.
    std::atomic<bool> initialized_{false};
    std::atomic<bool> mrdy_is_low_{false};
    std::atomic<bool> stop_flag_{false};
    std::atomic<bool> handshake_done_{false};
    std::atomic<bool> initializing_{false};
    std::atomic<bool> data_link_up_{false};
    // Tracks data-plane readiness separately from cellular registration.
    // CEREG may briefly report searching while the retained IP path remains
    // usable, so registration URCs alone must not demote a connected netif.
    std::atomic<bool> ip_ready_{false};
    std::atomic<bool> data_activation_blocked_{false};
    std::atomic<uint8_t> seq_no_{0};
    std::atomic<bool> debug_enabled_{false};
    StartMode start_mode_{StartMode::kNormal};

    // Working state machine
    std::atomic<WorkingState> working_state_{WorkingState::Idle};
    // Main task owns handshake timing. TX and RX share the activity timestamp.
    std::atomic<uint32_t> last_activity_time_us_{0};
    int64_t pending_idle_since_us_ = 0;
    unsigned idle_attempt_ = 0;
    std::atomic<uint32_t> idle_retries_{0}, idle_stalls_{0};
    std::atomic<bool> idle_stalled_{false};
    static constexpr int64_t kIdleTimeoutMs = 500;
    static constexpr int64_t kMinIdleTimeoutMs = 20;
    static constexpr int64_t kMaxIdleTimeoutMs = 5000;
    std::atomic<int64_t> idle_timeout_ms_{kIdleTimeoutMs};
    static constexpr int64_t kAckTimeoutMs = 100;
    static constexpr int64_t kAckPulseUs = 50;

    // Modem information (cached)
    std::string imei_;
    std::string iccid_;
    std::string imsi_;
    std::string carrier_name_;
    std::string module_revision_;
    std::string pdp_type_="IP";  // Default PDP type
    std::string apn_;
    int signal_strength_ = 99;
    CellInfo cell_info_;
    uint8_t mac_addr_[6] = {0};

    // AT response handling
    std::string at_command_response_;
    std::atomic<bool> waiting_for_at_response_{false};

    // Callback
    UartEthModemEventCallback network_event_callback_;

    // iot_eth related
    iot_eth_driver_t driver_{};
    iot_eth_handle_t eth_handle_ = nullptr;
    iot_eth_mediator_t* mediator_ = nullptr;
    iot_eth_netif_glue_handle_t glue_ = nullptr;
    esp_netif_t* eth_netif_ = nullptr;
    esp_event_handler_instance_t ip_event_handler_instance_ = nullptr;
    esp_event_handler_instance_t lost_ip_event_handler_instance_ = nullptr;

    // Event bits
    static constexpr uint32_t kEventStart = (1 << 0);
    static constexpr uint32_t kEventHandshakeDone = (1 << 1);
    static constexpr uint32_t kEventStop = (1 << 2);
    static constexpr uint32_t kEventNetworkReady = (1 << 3);
    static constexpr uint32_t kEventAtResponse = (1 << 4);
    static constexpr uint32_t kEventInitDone = (1 << 5);
    static constexpr uint32_t kEventNetworkEventChanged = (1 << 6);
    static constexpr uint32_t kEventSrdyHigh = (1 << 7);
    static constexpr uint32_t kEventActiveState = (1 << 11);  // Set when entered active state with DMA ready
    static constexpr uint32_t kEventRegistrationReady = (1 << 13);
    static constexpr uint32_t kEventDataActivationBlocked = (1 << 14);

    static constexpr uint32_t kEventShutdownComplete = (1 << 15);
    static constexpr uint32_t kEventStopPublished = (1 << 16);
    static constexpr uint32_t kEventAtReady = (1 << 17);

    static constexpr uint32_t kEventMainTaskDone = (1 << 8);
    static constexpr uint32_t kEventInitTaskDone = (1 << 10);
    static constexpr uint32_t kEventTxTaskDone = (1 << 12);

    // Timing constants
    static constexpr uint32_t kHandshakeTimeoutMs = 5000;
    static constexpr uint32_t kModemSleepTimeoutS = 3;

    // SRDY interrupt configuration constants
    static constexpr bool kSrdyInterruptForWakeup = true;   // Low level trigger for light sleep wakeup
    static constexpr bool kSrdyInterruptForAck = false;    // Edge detection for SRDY high (ACK)

    // Handshake magic bytes
    static constexpr uint8_t kHandshakeRequest[] = {
            0x53, 0x50, 0x49, 0x43, 0x02, 0x04, 0x0C, 0x00, 0x00, 0x00, 0x00, 0x00};
    static constexpr uint8_t kHandshakeAck[] = {0x53, 0x50, 0x49, 0x43, 0x01,
                                                                                            0x80};

    static constexpr const char* kTag = "UartEthModem";
};
