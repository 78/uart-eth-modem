"""Exercise production idle transitions with fake time, SRDY and DMA."""
from pathlib import Path
import tempfile
import subprocess

root = Path(__file__).resolve().parents[1]
src = (root / 'src/uart_eth_modem_transport.cc').read_text()
header = (root / 'include/uart_eth_modem.h').read_text()

code = r"""
#include <atomic>
#include <cassert>
#include <cstdint>
#define ESP_LOGI(...)
#define ESP_LOGW(...)
#define ESP_LOGD(...)
#define ESP_OK 0
using esp_err_t = int;
using TickType_t = uint32_t;
constexpr TickType_t portMAX_DELAY = 0xffffffffu;
constexpr TickType_t pdMS_TO_TICKS(int64_t ms) { return static_cast<TickType_t>(ms); }
int64_t now;
int64_t esp_timer_get_time() { return now; }
bool active_bit;
void xEventGroupClearBits(int, int) { active_bit = false; }
void xEventGroupSetBits(int, int) { active_bit = true; }
struct UartEthModem {
    enum class WorkingState { Idle, PendingActive, Active, PendingIdle };
    enum class MrdyLevel { Low, High };
    struct {
        bool rx = true;
        bool IsReceiving() { return rx; }
        int StartReceive() { rx = true; return 0; }
        void StopReceive() { rx = false; }
    } uart_uhci_;
    int event_group_ = 0, kEventActiveState = 1;
    bool kSrdyInterruptForAck = false, kSrdyInterruptForWakeup = true, low = true;
    MrdyLevel mrdy = MrdyLevel::Low;
    void SetMrdy(MrdyLevel level) { mrdy = level; }
    bool IsSrdyLow() { return low; }
    void ConfigureSrdyInterrupt(bool) {}
    std::atomic<bool> debug_enabled_{false}, waiting_for_at_response_{false};
    WorkingState GetWorkingState() const { return working_state_.load(); }
    TickType_t CalculateNextTimeout();
    void HandleIdleTimeout();
    void EnterActiveState();
    void EnterPendingIdleState();
    void EnterIdleState();
    void HandleSrdyHigh();
"""
code += header[header.index('    std::atomic<WorkingState>'):header.index('    // Modem information (cached)')]
code += '};\n'
for sig in [
    'TickType_t UartEthModem::CalculateNextTimeout()',
    'void UartEthModem::HandleIdleTimeout()',
    'void UartEthModem::EnterActiveState()',
    'void UartEthModem::EnterPendingIdleState()',
    'void UartEthModem::EnterIdleState()',
    'void UartEthModem::HandleSrdyHigh()',
]:
    i = src.index(sig)
    code += src[i:src.index('\n}', i) + 2] + '\n'

code += r"""
int main() {
    using S = UartEthModem::WorkingState;
    UartEthModem m;

    // 1. 32-bit microsecond wraparound in Active -> PendingIdle clears kEventActiveState.
    now = 0xffffffffLL - 100;
    m.EnterActiveState();
    assert(m.GetWorkingState() == S::Active && active_bit);
    now += 499999;
    m.HandleIdleTimeout();
    assert(m.GetWorkingState() == S::Active);
    ++now;
    m.HandleIdleTimeout();
    assert(m.GetWorkingState() == S::PendingIdle && !active_bit && m.mrdy == UartEthModem::MrdyLevel::High);

    // 2. Stale queued SRDY-high event must not disable RX while SRDY is actually low.
    m.low = true;
    m.HandleSrdyHigh();
    assert(m.GetWorkingState() == S::PendingIdle && m.uart_uhci_.rx);

    // 3. PendingIdle keeps RX running while SRDY stays low, then enters Idle when SRDY rises.
    now += 10000000;
    m.HandleIdleTimeout();
    assert(m.GetWorkingState() == S::PendingIdle && m.uart_uhci_.rx);
    m.low = false;
    m.HandleIdleTimeout();
    assert(m.GetWorkingState() == S::Idle && !m.uart_uhci_.rx && !active_bit);

    // 4. Cross-core TX timestamp slightly ahead of MainTask's now must not underflow.
    now = 1000000;
    m.low = true;
    m.EnterActiveState();
    m.last_activity_time_us_.store(static_cast<uint32_t>(now + 50));
    assert(m.CalculateNextTimeout() == pdMS_TO_TICKS(500));
    m.HandleIdleTimeout();
    assert(m.GetWorkingState() == S::Active && active_bit);

    // 5. In-flight AT command blocks Active -> PendingIdle.
    now += 600000;
    m.waiting_for_at_response_ = true;
    m.HandleIdleTimeout();
    assert(m.GetWorkingState() == S::Active);
    m.waiting_for_at_response_ = false;
    m.HandleIdleTimeout();
    assert(m.GetWorkingState() == S::PendingIdle);

    // 6. Genuine SRDY-high event transitions PendingIdle -> Idle.
    m.low = false;
    m.HandleSrdyHigh();
    assert(m.GetWorkingState() == S::Idle && !m.uart_uhci_.rx);
}
"""

with tempfile.TemporaryDirectory() as tmp:
    binary = Path(tmp) / 'idle'
    subprocess.run(
        ['c++', '-std=c++20', '-fsanitize=address,undefined', '-x', 'c++', '-', '-o', binary],
        input=code,
        text=True,
        check=True,
    )
    subprocess.run([binary], check=True, timeout=5)
