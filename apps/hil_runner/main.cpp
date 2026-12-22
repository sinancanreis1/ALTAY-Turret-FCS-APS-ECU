#include "hil/tank_plant.hpp"

#include <chrono>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>

#ifdef _WIN32
#include <winsock2.h>
#include <ws2tcpip.h>
using socket_t = SOCKET;
static constexpr socket_t kInvalidSocket = INVALID_SOCKET;
static void close_socket(socket_t s) { closesocket(s); }
#else
#include <arpa/inet.h>
#include <fcntl.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
using socket_t = int;
static constexpr socket_t kInvalidSocket = -1;
static void close_socket(socket_t s) { close(s); }
#endif

namespace {

void set_nonblocking(socket_t s) {
#ifdef _WIN32
    u_long mode = 1;
    ioctlsocket(s, FIONBIO, &mode);
#else
    int flags = fcntl(s, F_GETFL, 0);
    fcntl(s, F_SETFL, flags | O_NONBLOCK);
#endif
}

void handle_udp_cmd(altay::hil::AltayTankHilPlant& plant, const std::string& msg) {
    std::istringstream iss(msg);
    std::string cmd;
    iss >> cmd;
    auto& op = plant.command();

    if (cmd == "MASTER_ARM") { int v = 0; iss >> v; op.master_arm = (v != 0); }
    else if (cmd == "STAB") { int v = 1; iss >> v; op.stab_enabled = (v != 0); }
    else if (cmd == "AUTO_TRACK") { int v = 1; iss >> v; op.auto_track = (v != 0); }
    else if (cmd == "HATCHES") { int v = 1; iss >> v; op.hatches_closed = (v != 0); }
    else if (cmd == "INFANTRY") { int v = 0; iss >> v; op.friendly_infantry_near = (v != 0); }
    else if (cmd == "ESTOP") { int v = 0; iss >> v; op.e_stop = (v != 0); }
    else if (cmd == "BUS_A_FAULT") { int v = 0; iss >> v; op.bus_a_fault = (v != 0); }
    else if (cmd == "LOCKSTEP_FAULT") { int v = 0; iss >> v; op.inject_lockstep_fault = (v != 0); }
    else if (cmd == "CLEAR_FAULT") { plant.clear_lockstep_fault(); }
    else if (cmd == "FIRE") { plant.trigger_single_shot(); }
    else if (cmd == "AMMO") {
        int a = 0;
        iss >> a;
        if (a >= 0 && a <= 2) { op.ammo_type = static_cast<altay_ammo_type_t>(a); }
    }
    else if (cmd == "SPEED") { float v = 35.0f; iss >> v; op.tank_speed_kph = altay_clamp_f(v, 0.0f, 65.0f); }
    else if (cmd == "ROUGH") { float v = 0.75f; iss >> v; op.terrain_roughness = altay_clamp_f(v, 0.0f, 1.5f); }
    else if (cmd == "WIND") { float v = 6.0f; iss >> v; op.crosswind_mps = altay_clamp_f(v, -25.0f, 25.0f); }
    else if (cmd == "CITV_HANDOVER") {
        int en = 0;
        float az = -45.0f;
        iss >> en >> az;
        op.commander_handover = (en != 0);
        op.commander_citv_az_deg = az;
    }
    else if (cmd == "CMD_OVERRIDE") {
        int en = 0;
        float az = 90.0f;
        iss >> en >> az;
        op.commander_override = (en != 0);
        op.commander_citv_az_deg = az;
    }
    else if (cmd == "SPAWN_ATGM") {
        float az = 55.0f;
        iss >> az;
        plant.spawn_threat("ATGM-Kornet", az, 210.0f, 280.0f, 0.4f);
    }
    else if (cmd == "SPAWN_RPG") {
        float az = -110.0f;
        iss >> az;
        plant.spawn_threat("RPG-7V", az, 120.0f, 210.0f, 0.2f);
    }
    else if (cmd == "SPAWN_MISS") {
        float az = 30.0f;
        iss >> az;
        plant.spawn_threat("RPG-NearMiss", az, 140.0f, 230.0f, 12.0f);
    }
    else if (cmd == "RELOAD_APS") { plant.reload_aps(); }
    else if (cmd == "APS_MODE") {
        int m = 2;
        iss >> m;
        if (m >= 0 && m <= 2) { op.aps_mode = static_cast<altay_aps_mode_t>(m); }
    }
    else if (cmd == "RESET") { plant.reset(); }
}

int run_benchmark() {
    altay::hil::AltayTankHilPlant plant;
    plant.command().master_arm = true;
    plant.command().tank_speed_kph = 45.0f;
    plant.command().terrain_roughness = 0.85f;

    const auto t0 = std::chrono::steady_clock::now();
    constexpr int kTotalTicks = 10000; /* 10 seconds @ 1000 Hz */
    for (int i = 0; i < kTotalTicks; ++i) {
        if (i == 3000) { plant.trigger_single_shot(); }
        if (i == 4500) { plant.spawn_threat("ATGM-Kornet", 62.0f, 190.0f, 275.0f, 0.3f); }
        if (i == 6000) { plant.command().bus_a_fault = true; }
        if (i == 7500) { plant.spawn_threat("RPG-NearMiss", -40.0f, 130.0f, 220.0f, 14.0f); }
        plant.step_1ms();
    }
    const auto t1 = std::chrono::steady_clock::now();
    const double wall_ms = std::chrono::duration<double, std::milli>(t1 - t0).count();

    const auto& ecu = plant.ecu();
    std::cout << "=== ALTAY Turret Mission ECU — 10s (10,000 ticks @ 1kHz) HIL Benchmark ===\n";
    std::cout << std::fixed << std::setprecision(3);
    std::cout << "Wall Time (10k ticks) : " << wall_ms << " ms (" << (wall_ms * 100.0 / 1000.0) << " us/tick avg)\n";
    std::cout << "RTOS Planned Util     : " << (altay_rtos_planned_utilization(&ecu.rtos) * 100.0f) << " %\n";
    std::cout << "RTOS Frame WCET       : " << ecu.rtos.frame_wcet_us << " us (overruns: " << ecu.rtos.frame_overrun_count << ")\n";
    std::cout << "Stabilization RMS Err : " << ecu.stab_out.rms_err_mrad << " mrad\n";
    std::cout << "120mm Shots / Hits    : " << plant.total_shots() << " / " << (plant.last_shot_hit() ? 1 : 0) << "\n";
    std::cout << "AKKOR Intercepts/Hits : " << plant.total_intercepts() << " / " << plant.total_tank_hits()
              << " (reaction: " << ecu.aps.last_reaction_ms << " ms)\n";
    std::cout << "MIL-STD-1553B Tx/FO   : " << ecu.bus.total_transactions
              << " tx, " << ecu.bus.bus_failover_count << " failovers, active=Bus "
              << ((ecu.bus.active_bus == MIL1553_BUS_A) ? "A" : "B") << "\n";
    return 0;
}

} // namespace

int main(int argc, char** argv) {
    bool live_mode = false;
    uint16_t telem_port = 47600u;
    uint16_t cmd_port = 47601u;

    for (int i = 1; i < argc; ++i) {
        std::string arg(argv[i]);
        if (arg == "--live") {
            live_mode = true;
        } else if (arg == "--benchmark") {
            return run_benchmark();
        }
    }

    if (!live_mode) {
        return run_benchmark();
    }

#ifdef _WIN32
    WSADATA wsa{};
    if (WSAStartup(MAKEWORD(2, 2), &wsa) != 0) {
        std::cerr << "WSAStartup failed\n";
        return 1;
    }
#endif

    socket_t sock = socket(AF_INET, SOCK_DGRAM, IPPROTO_UDP);
    if (sock == kInvalidSocket) {
        std::cerr << "Failed to create UDP socket\n";
        return 1;
    }
    set_nonblocking(sock);

    sockaddr_in bind_addr{};
    bind_addr.sin_family = AF_INET;
    bind_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    bind_addr.sin_port = htons(cmd_port);
    if (bind(sock, reinterpret_cast<sockaddr*>(&bind_addr), sizeof(bind_addr)) != 0) {
        std::cerr << "Failed to bind command UDP port " << cmd_port << "\n";
        close_socket(sock);
        return 1;
    }

    sockaddr_in dest_addr{};
    dest_addr.sin_family = AF_INET;
    dest_addr.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
    dest_addr.sin_port = htons(telem_port);

    altay::hil::AltayTankHilPlant plant;
    std::cout << "[ALTAY-HIL] Live 1kHz ECU + 6-DOF Tank Simulator running (Telem UDP:"
              << telem_port << ", Cmd UDP:" << cmd_port << ")\n" << std::flush;

    char rx_buf[512];
    auto next_frame = std::chrono::steady_clock::now();
    constexpr auto kUiStep = std::chrono::milliseconds(20); /* 50 Hz UDP publish, 20 x 1ms ECU ticks per frame */

    for (;;) {
        /* Drain incoming operator commands */
        for (;;) {
            sockaddr_in src{};
            socklen_t srclen = sizeof(src);
            const int n = static_cast<int>(recvfrom(sock, rx_buf, sizeof(rx_buf) - 1u, 0, reinterpret_cast<sockaddr*>(&src), &srclen));
            if (n <= 0) {
                break;
            }
            rx_buf[n] = '\0';
            std::string cmd_str(rx_buf);
            if (cmd_str == "QUIT") {
                close_socket(sock);
#ifdef _WIN32
                WSACleanup();
#endif
                return 0;
            }
            handle_udp_cmd(plant, cmd_str);
        }

        /* Step 20 deterministic 1 ms real-time ECU ticks */
        for (int k = 0; k < 20; ++k) {
            plant.step_1ms();
        }

        const std::string payload = plant.to_json();
        (void)sendto(
            sock,
            payload.c_str(),
            static_cast<int>(payload.size()),
            0,
            reinterpret_cast<const sockaddr*>(&dest_addr),
            sizeof(dest_addr));

        next_frame += kUiStep;
        std::this_thread::sleep_until(next_frame);
    }
}
