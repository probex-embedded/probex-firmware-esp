"""Host checks of real C6 runtime functions with ESP time, events and radio stubbed."""
from pathlib import Path
import shutil
import subprocess
import tempfile
import unittest

ROOT = Path(__file__).resolve().parents[1]


def function(file, name):
    """Copy one complete project function; compile the body, not a Python model."""
    source = (ROOT / file).read_text()
    marker = source.index(" " + name + "(")
    return source[source.rindex("\n", 0, marker) + 1:source.index("\n}", marker) + 2]


class C6Runtime(unittest.TestCase):
    def test_clock_reconnect_and_recovery(self):
        self.assertIsNotNone(shutil.which("cc"))
        c = r"""
#include <assert.h>
#include <stdint.h>
#include <stdbool.h>
#include <stdio.h>
#define IRAM_ATTR
#define CONFIG_ESP_DEFAULT_CPU_FREQ_MHZ 160
static int64_t us;
static int64_t esp_timer_get_time(void) { return us; }
enum { RESET_PHASE_RECOVERY=7 };
static struct { unsigned phase; } s_reset;
static bool tunnel_reset_owned(void) { return s_reset.phase != 0; }
enum { ESP_OK, ESP_ERR_INVALID_STATE };
typedef int esp_err_t;
static int s_retry_timer; static uint32_t s_retry_delay_s=1, timeout_us;
static bool timer_active, s_provisioning, s_connected;
static bool esp_timer_is_active(int t) { (void)t; return timer_active; }
static int esp_timer_start_once(int t, unsigned v) { (void)t; if(timer_active) return ESP_ERR_INVALID_STATE; timer_active=true; timeout_us=v; return ESP_OK; }
static int esp_timer_stop(int t) { (void)t; timer_active=false; return ESP_OK; }
#define ESP_ERROR_CHECK(x) assert((x)==ESP_OK)
#define ESP_LOGI(...)
#define ESP_LOGE(...)
#define ESP_LOGW(...)
enum { PROBEX_WIFI_RETRY, NETWORK_PROV_EVENT, WIFI_EVENT, IP_EVENT, NETWORK_PROV_START, NETWORK_PROV_WIFI_CRED_RECV, NETWORK_PROV_WIFI_CRED_FAIL,
       NETWORK_PROV_WIFI_CRED_SUCCESS, NETWORK_PROV_END, NETWORK_PROV_WIFI_STA_AUTH_ERROR, WIFI_EVENT_STA_START, WIFI_EVENT_STA_DISCONNECTED, IP_EVENT_STA_GOT_IP };
typedef int esp_event_base_t;
typedef struct {char ssid[32];} wifi_sta_config_t;
typedef struct {int ip_info;} ip_event_got_ip_t;
typedef int network_prov_wifi_sta_fail_reason_t;
#define IPSTR "%s"
#define IP2STR(p) "127.0.0.1"
static char s_ip_str[16];
static void (*s_on_ip_change)(bool, const char *);
static unsigned connect_calls; static int connect_result;
static int esp_wifi_connect(void) { ++connect_calls; return connect_result; }
static void network_prov_mgr_deinit(void) {}
static void network_prov_mgr_reset_wifi_sm_state_on_failure(void) {}
"""
        c += function("main/esp_pal.c", "probex_esp_cycles64_now")
        c += "\n" + function("components/probex_core/src/protocol/tunnel_reset.c", "tunnel_reset_needs_poll")
        c += "\n" + function("main/wifi_prov.c", "schedule_retry")
        c += "\n" + function("main/wifi_prov.c", "wifi_event_handler")
        c += r"""
int main(void) {
    /* Start just before the original 32-bit rollover, then cross several. */
    const uint64_t increments[] = {2, 1000, 30000000ULL, 90000000ULL};
    us=26843545;
    for (unsigned i=0;i<4;++i) {
        uint64_t a=probex_esp_cycles64_now(); us+=increments[i];
        assert(probex_esp_cycles64_now()-a == increments[i]*160);
    }
    assert(!tunnel_reset_needs_poll());
    s_reset.phase=1; assert(tunnel_reset_needs_poll());
    s_reset.phase=RESET_PHASE_RECOVERY; assert(tunnel_reset_owned() && !tunnel_reset_needs_poll());

    const unsigned delay[] = {1,2,4,8,16,30};
    for(unsigned i=0;i<20;++i) {
        wifi_event_handler(0,WIFI_EVENT,WIFI_EVENT_STA_DISCONNECTED,0);
        assert(timer_active && timeout_us == 1000000U * delay[i<5?i:5]);
        wifi_event_handler(0,WIFI_EVENT,WIFI_EVENT_STA_DISCONNECTED,0);
        assert(timeout_us == 1000000U * delay[i<5?i:5]);
        timer_active=false;
        wifi_event_handler(0,PROBEX_WIFI_RETRY,0,0);
        assert(connect_calls==i+1);
    }
    ip_event_got_ip_t ip={0};
    wifi_event_handler(0,IP_EVENT,IP_EVENT_STA_GOT_IP,&ip);
    wifi_event_handler(0,PROBEX_WIFI_RETRY,0,0); assert(connect_calls==20);
    wifi_event_handler(0,WIFI_EVENT,WIFI_EVENT_STA_DISCONNECTED,0); assert(timeout_us==1000000);
    timer_active=false; connect_result=1;
    wifi_event_handler(0,PROBEX_WIFI_RETRY,0,0); assert(timer_active && timeout_us==2000000);
    timer_active=false; s_provisioning=true;
    wifi_event_handler(0,WIFI_EVENT,WIFI_EVENT_STA_DISCONNECTED,0); assert(!timer_active);
    wifi_event_handler(0,NETWORK_PROV_EVENT,NETWORK_PROV_END,0); assert(timer_active);
}
"""
        with tempfile.TemporaryDirectory() as tmp:
            exe = Path(tmp) / "runtime"
            subprocess.run(["cc", "-std=c11", "-O2", "-Werror=implicit-function-declaration",
                            "-x", "c", "-", "-o", str(exe)], input=c, text=True, check=True)
            subprocess.run([str(exe)], check=True)


if __name__ == "__main__":
    unittest.main()
