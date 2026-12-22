#include "altay/mil1553b.h"
#include "altay/rm_scheduler.h"

#include <cmath>
#include <cstdio>
#include <cstdlib>

#define CHECK(cond, msg) do { \
    if (!(cond)) { \
        std::fprintf(stderr, "[FAIL] %s (line %d)\n", (msg), __LINE__); \
        std::exit(1); \
    } \
} while (0)

struct FakeClock {
    uint64_t now_us = 0u;
    uint32_t wdg_kicks = 0u;
    uint32_t exec_step_us = 10u;
};

static uint64_t fake_time_us(void* ctx) {
    return static_cast<FakeClock*>(ctx)->now_us;
}

static void fake_wdg_kick(void* ctx) {
    static_cast<FakeClock*>(ctx)->wdg_kicks++;
}

static void fast_task(uint32_t tick, void* arg) {
    (void)tick;
    auto* clk = static_cast<FakeClock*>(arg);
    clk->now_us += clk->exec_step_us;
}

static void test_rtos_rm_priority_and_overrun() {
    FakeClock clk{};
    altay_hal_ops_t hal{};
    hal.get_time_us = fake_time_us;
    hal.watchdog_kick = fake_wdg_kick;
    hal.ctx = &clk;

    altay_rtos_t rtos{};
    CHECK(altay_rtos_init(&rtos, &hal) == ALTAY_OK, "RTOS init");

    /* Register out of order -> must sort by ascending period (Rate-Monotonic) */
    CHECK(altay_rtos_register_task(&rtos, "T_100HZ", fast_task, &clk, 10u, 0u, 200u, false) == ALTAY_OK, "reg 100Hz");
    CHECK(altay_rtos_register_task(&rtos, "T_1KHZ",  fast_task, &clk, 1u,  0u, 150u, true) == ALTAY_OK, "reg 1kHz");
    CHECK(altay_rtos_register_task(&rtos, "T_200HZ", fast_task, &clk, 5u,  1u, 100u, true) == ALTAY_OK, "reg 200Hz");

    CHECK(rtos.tasks[0].period_ticks == 1u && rtos.tasks[0].priority == 0u, "RM highest priority is 1kHz");
    CHECK(rtos.tasks[1].period_ticks == 5u && rtos.tasks[1].priority == 1u, "RM second priority is 200Hz");
    CHECK(rtos.tasks[2].period_ticks == 10u && rtos.tasks[2].priority == 2u, "RM lowest priority is 100Hz");

    const float util = altay_rtos_planned_utilization(&rtos);
    CHECK(util > 0.18f && util < 0.20f, "Liu-Layland utilization sum matches 19%");

    /* Step 100 ticks within budget */
    for (int i = 0; i < 100; ++i) {
        CHECK(altay_rtos_step_tick(&rtos) == ALTAY_OK, "tick within budget");
    }
    CHECK(rtos.tasks[0].run_count == 100u, "1kHz ran 100 times");
    CHECK(rtos.tasks[1].run_count == 20u,  "200Hz ran 20 times");
    CHECK(rtos.tasks[2].run_count == 10u,  "100Hz ran 10 times");
    CHECK(clk.wdg_kicks == 100u, "Watchdog kicked on all healthy ticks");

    /* Force critical deadline overrun -> watchdog must NOT be kicked */
    clk.exec_step_us = 220u; /* > 150 us budget for critical 1kHz task */
    CHECK(altay_rtos_step_tick(&rtos) == ALTAY_ERR_OVERRUN, "Critical overrun detected");
    CHECK(clk.wdg_kicks == 100u, "Watchdog withheld on critical overrun");
    CHECK(rtos.tasks[0].overrun_count == 1u, "Overrun counter incremented");
    std::printf("[PASS] VV_01a: Rate-Monotonic RTOS Scheduler, WCET & Watchdog Gating\n");
}

static void test_mil1553b_encoding_parity_and_failover() {
    mil1553_cmd_t cmd{ALTAY_RT_AKKOR_APS, MIL1553_DIR_TX, ALTAY_SA_APS_THREAT, 4u};
    mil1553_word_t cw = mil1553_encode_cmd(&cmd);
    CHECK(mil1553_verify_word(cw), "Command word odd parity valid");

    mil1553_cmd_t decoded{};
    CHECK(mil1553_decode_cmd(cw, &decoded) == ALTAY_OK, "Decode command word");
    CHECK(decoded.rt_addr == ALTAY_RT_AKKOR_APS && decoded.subaddr == ALTAY_SA_APS_THREAT && decoded.word_count == 4u,
          "Command fields preserved");

    /* Corrupt single parity bit -> must fail */
    cw.parity ^= 1u;
    CHECK(mil1553_decode_cmd(cw, &decoded) == ALTAY_ERR_PARITY, "Parity error rejected");

    mil1553_bus_t bus{};
    CHECK(mil1553_init(&bus) == ALTAY_OK, "1553B init");
    CHECK(mil1553_register_rt(&bus, ALTAY_RT_FCS_PRIMARY) == ALTAY_OK, "Reg RT1");
    CHECK(mil1553_register_rt(&bus, ALTAY_RT_AKKOR_APS) == ALTAY_OK, "Reg RT2");

    uint16_t tx[3] = {0x0001u, 0x1234u, 0xABCDu};
    CHECK(mil1553_rt_load_tx(&bus, ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, tx, 3u) == ALTAY_OK, "Load RT2 TX");
    CHECK(mil1553_rt_to_rt(&bus, ALTAY_RT_AKKOR_APS, ALTAY_SA_APS_THREAT, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_APS_THREAT, 3u) == ALTAY_OK,
          "RT2 -> RT1 transfer");

    uint16_t rx[3] = {0u, 0u, 0u};
    uint8_t rx_n = 0u;
    CHECK(mil1553_rt_read_rx(&bus, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_APS_THREAT, rx, 3u, &rx_n) == ALTAY_OK, "Read RT1 RX");
    CHECK(rx_n == 3u && rx[1] == 0x1234u && rx[2] == 0xABCDu, "RT->RT payload integrity");

    /* Inject parity fault on next BC->RT */
    bus.inject_parity_error_once = true;
    mil1553_status_word_t st{};
    CHECK(mil1553_bc_to_rt(&bus, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_FCS_STATUS, tx, 3u, &st) == ALTAY_ERR_PARITY,
          "Parity fault caught on BC->RT");
    CHECK(st.message_error, "RT set Message Error bit in Status Word");

    /* Inject Bus A physical damage -> automatic failover to Bus B */
    CHECK(bus.active_bus == MIL1553_BUS_A, "Initially on Bus A");
    CHECK(mil1553_set_bus_fault(&bus, MIL1553_BUS_A, true) == ALTAY_OK, "Fault Bus A");
    CHECK(mil1553_bc_to_rt(&bus, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_FCS_STATUS, tx, 3u, &st) == ALTAY_OK,
          "Auto failover to Bus B succeeded");
    CHECK(bus.active_bus == MIL1553_BUS_B && bus.bus_failover_count == 1u, "Switched to Bus B");

    /* Fault both buses -> must return ALTAY_ERR_BUS_FAULT */
    CHECK(mil1553_set_bus_fault(&bus, MIL1553_BUS_B, true) == ALTAY_OK, "Fault Bus B");
    CHECK(mil1553_bc_to_rt(&bus, ALTAY_RT_FCS_PRIMARY, ALTAY_SA_FCS_STATUS, tx, 3u, &st) == ALTAY_ERR_BUS_FAULT,
          "Dual bus fault reported");

    std::printf("[PASS] VV_01b: Dual-Redundant MIL-STD-1553B Words, Parity, RT->RT & Bus A/B Failover\n");
}

int main() {
    test_rtos_rm_priority_and_overrun();
    test_mil1553b_encoding_parity_and_failover();
    return 0;
}
