"""Exercise production idle transitions with fake time, SRDY and DMA."""
from pathlib import Path
import tempfile
import subprocess

root = Path(__file__).resolve().parents[1]
src = (root/'src/uart_eth_modem_transport.cc').read_text()
header = (root/'include/uart_eth_modem.h').read_text()
code = r"""
#include <atomic>
#include <cassert>
#include <initializer_list>
#include <cstdint>
#define ESP_LOGI(...)
#define ESP_LOGW(...)
#define ESP_LOGD(...)
#define ESP_OK 0
using esp_err_t = int;
int64_t now;
int64_t esp_timer_get_time() {return now;}
bool active_bit;
void xEventGroupClearBits(int,int) {active_bit=false;}
void xEventGroupSetBits(int,int) {active_bit=true;}
struct UartEthModem {
    enum class WorkingState {Idle, PendingActive, Active, PendingIdle};
    enum class MrdyLevel {Low,High};
    struct {bool rx=true; bool IsReceiving(){return rx;}
        int StartReceive(){rx=true;return 0;} void StopReceive(){rx=false;}
    } uart_uhci_;
    int event_group_=0, kEventActiveState=1;
    bool kSrdyInterruptForAck=false,kSrdyInterruptForWakeup=true,low=true;
    MrdyLevel mrdy=MrdyLevel::Low;
    void SetMrdy(MrdyLevel level){mrdy=level;}
    bool IsSrdyLow(){return low;}
    void ConfigureSrdyInterrupt(bool){}
    std::atomic<bool> debug_enabled_{false},waiting_for_at_response_{false},stop_flag_{false};
    void HandleIdleTimeout();
    void EnterActiveState();
    void EnterPendingIdleState();
    void EnterIdleState();
    void HandleSrdyHigh();
"""
code += header[header.index('    std::atomic<WorkingState>'):header.index('    // Modem information (cached)')]
for marker in ['    void ResetIdleHandshake()', '    bool IsIdleStalled()']:
    i = header.index(marker)
    code += header[i:header.index('\n    }',i)+6]+'\n'
code += '};\n'
for name in ['HandleIdleTimeout','EnterActiveState','EnterPendingIdleState','EnterIdleState','HandleSrdyHigh']:
    i = src.index('void UartEthModem::'+name+'()')
    code += src[i:src.index('\n}',i)+2]+'\n'
code += r"""
int main(){
    using S=UartEthModem::WorkingState;
    UartEthModem m;
    now=0xffffffffLL-100;
    m.EnterActiveState();
    now+=500000;
    m.HandleIdleTimeout();
    assert(m.working_state_==S::PendingIdle && !active_bit);
    m.HandleSrdyHigh(); // queued high edge is stale
    assert(m.uart_uhci_.rx);
    for(auto delay:{2000000,8000000}){
        now+=delay-1;
        m.HandleIdleTimeout();
        assert(m.working_state_==S::PendingIdle);
        ++now;
        m.waiting_for_at_response_=true;
        m.HandleIdleTimeout();
        m.waiting_for_at_response_=false;
        assert(m.working_state_==S::PendingIdle);
        m.HandleIdleTimeout();
        assert(m.working_state_==S::Active && active_bit && m.uart_uhci_.rx);
        now+=500000;
        m.HandleIdleTimeout();
        assert(m.working_state_==S::PendingIdle && !active_bit);
    }
    now+=30000000;
    m.stop_flag_=true;
    m.HandleIdleTimeout();
    assert(m.idle_stalls_==0);
    m.stop_flag_=false;
    for(int i=0;i<100;++i) m.HandleIdleTimeout();
    assert(m.IsIdleStalled() && m.idle_stalls_==1 && m.idle_retries_==2 && m.uart_uhci_.rx);
    m.low=false;
    m.HandleIdleTimeout();
    assert(!m.IsIdleStalled() && m.working_state_==S::Idle && !m.uart_uhci_.rx);
    m.EnterActiveState();
    now+=500000;
    m.HandleIdleTimeout();
    m.HandleSrdyHigh();
    assert(m.working_state_==S::Idle && m.idle_attempt_==0);
}
"""
with tempfile.TemporaryDirectory() as tmp:
    binary=Path(tmp)/'idle'
    subprocess.run(['c++','-std=c++20','-fsanitize=address,undefined','-x','c++','-','-o',binary],
                   input=code,text=True,check=True)
    subprocess.run([binary],check=True,timeout=5)
