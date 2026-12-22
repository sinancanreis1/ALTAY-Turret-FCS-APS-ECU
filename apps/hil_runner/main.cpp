#include "hil/tank_plant.hpp"

#include <array>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <iomanip>
#include <iostream>
#include <sstream>
#include <string>
#include <thread>
#include <vector>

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

/* ---------------- Minimal RFC 6234 SHA-256 + RFC 2104 HMAC-SHA256 ---------------- */
constexpr uint32_t kSha256K[64] = {
    0x428a2f98u,0x71374491u,0xb5c0fbcfu,0xe9b5dba5u,0x3956c25bu,0x59f111f1u,0x923f82a4u,0xab1c5ed5u,
    0xd807aa98u,0x12835b01u,0x243185beu,0x550c7dc3u,0x72be5d74u,0x80deb1feu,0x9bdc06a7u,0xc19bf174u,
    0xe49b69c1u,0xefbe4786u,0x0fc19dc6u,0x240ca1ccu,0x2de92c6fu,0x4a7484aau,0x5cb0a9dcu,0x76f988dau,
    0x983e5152u,0xa831c66du,0xb00327c8u,0xbf597fc7u,0xc6e00bf3u,0xd5a79147u,0x06ca6351u,0x14292967u,
    0x27b70a85u,0x2e1b2138u,0x4d2c6dfcu,0x53380d13u,0x650a7354u,0x766a0abbu,0x81c2c92eu,0x92722c85u,
    0xa2bfe8a1u,0xa81a664bu,0xc24b8b70u,0xc76c51a3u,0xd192e819u,0xd6990624u,0xf40e3585u,0x106aa070u,
    0x19a4c116u,0x1e376c08u,0x2748774cu,0x34b0bcb5u,0x391c0cb3u,0x4ed8aa4au,0x5b9cca4fu,0x682e6ff3u,
    0x748f82eeu,0x78a5636fu,0x84c87814u,0x8cc70208u,0x90befffau,0xa4506cebu,0xbef9a3f7u,0xc67178f2u
};

inline uint32_t rotr32(uint32_t x, uint32_t n) { return (x >> n) | (x << (32u - n)); }

std::array<uint8_t, 32> sha256(const uint8_t* data, size_t len) {
    uint32_t h[8] = {
        0x6a09e667u, 0xbb67ae85u, 0x3c6ef372u, 0xa54ff53au,
        0x510e527fu, 0x9b05688cu, 0x1f83d9abu, 0x5be0cd19u
    };
    const uint64_t bit_len = static_cast<uint64_t>(len) * 8u;
    std::vector<uint8_t> msg(data, data + len);
    msg.push_back(0x80u);
    while ((msg.size() % 64u) != 56u) {
        msg.push_back(0x00u);
    }
    for (int i = 7; i >= 0; --i) {
        msg.push_back(static_cast<uint8_t>((bit_len >> (i * 8)) & 0xFFu));
    }

    for (size_t off = 0u; off < msg.size(); off += 64u) {
        uint32_t w[64];
        for (size_t i = 0u; i < 16u; ++i) {
            w[i] = (static_cast<uint32_t>(msg[off + (i * 4u)]) << 24u) |
                   (static_cast<uint32_t>(msg[off + (i * 4u) + 1u]) << 16u) |
                   (static_cast<uint32_t>(msg[off + (i * 4u) + 2u]) << 8u) |
                   static_cast<uint32_t>(msg[off + (i * 4u) + 3u]);
        }
        for (size_t i = 16u; i < 64u; ++i) {
            const uint32_t s0 = rotr32(w[i - 15u], 7u) ^ rotr32(w[i - 15u], 18u) ^ (w[i - 15u] >> 3u);
            const uint32_t s1 = rotr32(w[i - 2u], 17u) ^ rotr32(w[i - 2u], 19u) ^ (w[i - 2u] >> 10u);
            w[i] = w[i - 16u] + s0 + w[i - 7u] + s1;
        }
        uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4], f = h[5], g = h[6], hh = h[7];
        for (size_t i = 0u; i < 64u; ++i) {
            const uint32_t s1 = rotr32(e, 6u) ^ rotr32(e, 11u) ^ rotr32(e, 25u);
            const uint32_t ch = (e & f) ^ ((~e) & g);
            const uint32_t t1 = hh + s1 + ch + kSha256K[i] + w[i];
            const uint32_t s0 = rotr32(a, 2u) ^ rotr32(a, 13u) ^ rotr32(a, 22u);
            const uint32_t maj = (a & b) ^ (a & c) ^ (b & c);
            const uint32_t t2 = s0 + maj;
            hh = g; g = f; f = e; e = d + t1;
            d = c; c = b; b = a; a = t1 + t2;
        }
        h[0] += a; h[1] += b; h[2] += c; h[3] += d;
        h[4] += e; h[5] += f; h[6] += g; h[7] += hh;
    }

    std::array<uint8_t, 32> digest{};
    for (size_t i = 0u; i < 8u; ++i) {
        digest[(i * 4u)]      = static_cast<uint8_t>((h[i] >> 24u) & 0xFFu);
        digest[(i * 4u) + 1u] = static_cast<uint8_t>((h[i] >> 16u) & 0xFFu);
        digest[(i * 4u) + 2u] = static_cast<uint8_t>((h[i] >> 8u) & 0xFFu);
        digest[(i * 4u) + 3u] = static_cast<uint8_t>(h[i] & 0xFFu);
    }
    return digest;
}

std::string hmac_sha256_tag16(const std::string& key, const std::string& message) {
    uint8_t k_block[64];
    (void)std::memset(k_block, 0, sizeof(k_block));
    if (key.size() > 64u) {
        const auto hk = sha256(reinterpret_cast<const uint8_t*>(key.data()), key.size());
        (void)std::memcpy(k_block, hk.data(), 32u);
    } else {
        (void)std::memcpy(k_block, key.data(), key.size());
    }

    std::vector<uint8_t> inner(64u + message.size());
    std::vector<uint8_t> outer(64u + 32u);
    for (size_t i = 0u; i < 64u; ++i) {
        inner[i] = static_cast<uint8_t>(k_block[i] ^ 0x36u);
        outer[i] = static_cast<uint8_t>(k_block[i] ^ 0x5cu);
    }
    (void)std::memcpy(inner.data() + 64u, message.data(), message.size());
    const auto inner_hash = sha256(inner.data(), inner.size());
    (void)std::memcpy(outer.data() + 64u, inner_hash.data(), 32u);
    const auto mac = sha256(outer.data(), outer.size());

    std::ostringstream hex;
    hex << std::hex << std::setfill('0');
    for (size_t i = 0u; i < 8u; ++i) { /* 64-bit tag = 16 hex chars */
        hex << std::setw(2) << static_cast<unsigned int>(mac[i]);
    }
    return hex.str();
}

bool constant_time_eq(const std::string& a, const std::string& b) {
    if (a.size() != b.size()) {
        return false;
    }
    unsigned char diff = 0u;
    for (size_t i = 0u; i < a.size(); ++i) {
        diff |= static_cast<unsigned char>(a[i] ^ b[i]);
    }
    return (diff == 0u);
}

bool verify_and_unwrap_cmd(
    const std::string& raw,
    const std::string& session_key,
    uint64_t& last_seq,
    std::string& out_cmd) {
    if (session_key.empty()) {
        out_cmd = raw;
        return true;
    }
    /* Format: "AUTH <seq> <16-hex-hmac> <CMD...>" */
    std::istringstream iss(raw);
    std::string prefix;
    uint64_t seq = 0u;
    std::string rx_tag;
    if (!(iss >> prefix >> seq >> rx_tag) || (prefix != "AUTH")) {
        return false;
    }
    std::string body;
    std::getline(iss, body);
    if (!body.empty() && body[0] == ' ') {
        body.erase(0u, 1u);
    }
    if (body.empty() || (seq <= last_seq)) {
        return false; /* Anti-replay rejection */
    }
    const std::string expected = hmac_sha256_tag16(session_key, std::to_string(seq) + ":" + body);
    if (!constant_time_eq(rx_tag, expected)) {
        return false; /* Forged or tampered packet */
    }
    last_seq = seq;
    out_cmd = body;
    return true;
}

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
              << " (reaction: " << ecu.aps.last_reaction_ms << " ms, spoof_rej: " << ecu.aps.spoof_rejections << ")\n";
    std::cout << "MIL-STD-1553B Tx/FO   : " << ecu.bus.total_transactions
              << " tx, " << ecu.bus.bus_failover_count << " failovers, active=Bus "
              << ((ecu.bus.active_bus == MIL1553_BUS_A) ? "A" : "B")
              << " (auth_fail: " << ecu.sec_bus_auth_failures << ")\n";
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

    const char* env_key = std::getenv("ALTAY_HIL_SESSION_KEY");
    const std::string session_key = (env_key != nullptr) ? std::string(env_key) : std::string();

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
              << telem_port << ", Cmd UDP:" << cmd_port
              << ", HMAC-SHA256 Auth: " << (session_key.empty() ? "OPEN" : "ENFORCED") << ")\n" << std::flush;

    char rx_buf[512];
    uint64_t last_cmd_seq = 0u;
    uint32_t rejected_udp_cmds = 0u;
    auto next_frame = std::chrono::steady_clock::now();
    constexpr auto kUiStep = std::chrono::milliseconds(20); /* 50 Hz UDP publish */

    for (;;) {
        for (;;) {
            sockaddr_in src{};
            socklen_t srclen = sizeof(src);
            const int n = static_cast<int>(recvfrom(sock, rx_buf, sizeof(rx_buf) - 1u, 0, reinterpret_cast<sockaddr*>(&src), &srclen));
            if (n <= 0) {
                break;
            }
            rx_buf[n] = '\0';
            std::string verified_cmd;
            if (!verify_and_unwrap_cmd(std::string(rx_buf), session_key, last_cmd_seq, verified_cmd)) {
                rejected_udp_cmds++;
                std::cerr << "[SEC-ALERT] Rejected unauthorized/replayed UDP command #" << rejected_udp_cmds << "\n";
                continue;
            }
            if (verified_cmd == "QUIT") {
                close_socket(sock);
#ifdef _WIN32
                WSACleanup();
#endif
                return 0;
            }
            handle_udp_cmd(plant, verified_cmd);
        }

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
