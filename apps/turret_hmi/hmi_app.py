#!/usr/bin/env python3
"""
ALTAY Main Battle Tank Turret Mission ECU — Qt 6 / QML Tactical HMI & HIL Console
Connects over UDP (47600/47601) to the 1 kHz C11 Firmware + C++20 6-DOF HIL Runner.
"""

from __future__ import annotations

import hashlib
import hmac
import json
import os
import secrets
import socket
import subprocess
import sys
from pathlib import Path

from PySide6.QtCore import Property, QObject, QTimer, QUrl, Signal, Slot
from PySide6.QtGui import QGuiApplication
from PySide6.QtQml import QQmlApplicationEngine

ROOT_DIR = Path(__file__).resolve().parents[2]
HIL_EXE = ROOT_DIR / "build" / ("altay_hil_runner.exe" if os.name == "nt" else "altay_hil_runner")
QML_MAIN = Path(__file__).resolve().parent / "qml" / "MainTurretHmi.qml"

TELEM_PORT = 47600
CMD_PORT = 47601


class AltayBridge(QObject):
    telemetryChanged = Signal()
    sightModeChanged = Signal()

    def __init__(self, session_key: str = "", parent: QObject | None = None) -> None:
        super().__init__(parent)
        self._session_key = session_key
        self._cmd_seq = 0
        self._sight_mode = 0  # 0=FLIR-GREEN, 1=THERMAL-WHOT, 2=DAY-AMBER
        self._err_history: list[float] = [0.0] * 120
        self._data: dict = {
            "sim_time_s": 0.0,
            "hull": {"speed_kph": 35.0, "roughness": 0.75, "yaw_deg": 0.0, "pitch_deg": 0.0, "roll_deg": 0.0},
            "turret": {
                "rel_az_deg": 0.0, "rel_el_deg": 0.0, "inertial_az_deg": 0.0, "inertial_el_deg": 0.0,
                "cmd_az_deg": 0.0, "cmd_el_deg": 0.0, "err_az_mrad": 0.0, "err_el_mrad": 0.0,
                "err_total_mrad": 0.0, "rms_err_mrad": 0.0, "coincidence_ok": False,
                "deck_clamped": False, "stab_enabled": True,
            },
            "target": {"range_m": 1800.0, "az_deg": 0.0, "el_deg": 0.0, "cross_vel_mps": 0.0, "radial_vel_mps": 0.0, "valid": False, "coasting": False},
            "ballistics": {"ammo_type": 0, "valid": False, "superelev_mrad": 0.0, "lead_az_mrad": 0.0, "wind_az_mrad": 0.0, "total_az_mrad": 0.0, "muzzle_vel_mps": 1720.0, "tof_s": 0.0, "impact_vel_mps": 0.0},
            "safety": {"fire_state": 0, "hk_mode": 0, "inhibit_mask": 1, "lockstep_ok": True, "ch_a": False, "ch_b": False, "shots_fired": 0, "shot_flash": 0.0, "master_arm": False, "hatches_closed": True, "infantry_near": False, "e_stop": False},
            "aps": {"mode": 2, "ammo_left": 2, "ammo_right": 2, "auto_slew_active": False, "slew_az_deg": 0.0, "blast_inhibit": False, "intercepts": 0, "smokes": 0, "tank_hits": 0, "last_reaction_ms": 0, "flash": 0.0, "flash_az_deg": 0.0, "tracks": []},
            "bus1553": {"active_bus": "A", "bus_a_fault": False, "bus_b_fault": False, "tx_total": 0, "failovers": 0, "errors": 0},
            "rtos": {"ticks": 0, "frame_last_us": 0, "frame_wcet_us": 0, "overruns": 0, "cpu_load_pct": 0.0, "planned_util_pct": 33.8, "cbit_ok": True},
            "events": [],
        }

        self._rx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self._rx_sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self._rx_sock.bind(("127.0.0.1", TELEM_PORT))
        self._rx_sock.setblocking(False)

        self._tx_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

        self._timer = QTimer(self)
        self._timer.setInterval(20)
        self._timer.timeout.connect(self._poll_udp)
        self._timer.start()

    def _poll_udp(self) -> None:
        latest: bytes | None = None
        while True:
            try:
                pkt, _ = self._rx_sock.recvfrom(65535)
                latest = pkt
            except BlockingIOError:
                break
            except OSError:
                break
        if latest is None:
            return
        try:
            parsed = json.loads(latest.decode("utf-8"))
        except (UnicodeDecodeError, json.JSONDecodeError):
            return

        self._data = parsed
        err = float(parsed.get("turret", {}).get("err_total_mrad", 0.0))
        self._err_history.append(min(err, 4.0))
        if len(self._err_history) > 120:
            self._err_history.pop(0)
        self.telemetryChanged.emit()

    @Property("QVariantMap", notify=telemetryChanged)
    def data(self) -> dict:
        return self._data

    @Property("QVariantList", notify=telemetryChanged)
    def errHistory(self) -> list[float]:
        return self._err_history

    @Property(int, notify=sightModeChanged)
    def sightMode(self) -> int:
        return self._sight_mode

    @Slot()
    def cycleSightMode(self) -> None:
        self._sight_mode = (self._sight_mode + 1) % 3
        self.sightModeChanged.emit()

    @Slot(str)
    def sendCmd(self, cmd: str) -> None:
        try:
            payload = cmd
            if self._session_key:
                self._cmd_seq += 1
                msg = f"{self._cmd_seq}:{cmd}".encode("utf-8")
                tag = hmac.new(self._session_key.encode("utf-8"), msg, hashlib.sha256).hexdigest()[:16]
                payload = f"AUTH {self._cmd_seq} {tag} {cmd}"
            self._tx_sock.sendto(payload.encode("utf-8"), ("127.0.0.1", CMD_PORT))
        except OSError:
            pass

    def shutdown(self) -> None:
        self.sendCmd("QUIT")
        self._timer.stop()
        try:
            self._rx_sock.close()
            self._tx_sock.close()
        except OSError:
            pass


def main() -> int:
    os.environ.setdefault("QSG_RHI_BACKEND", "software")
    os.environ.setdefault("QT_QUICK_CONTROLS_STYLE", "Basic")

    session_key = secrets.token_hex(32)
    child_env = os.environ.copy()
    child_env["ALTAY_HIL_SESSION_KEY"] = session_key

    hil_proc: subprocess.Popen | None = None
    if HIL_EXE.exists():
        hil_proc = subprocess.Popen(
            [str(HIL_EXE), "--live"],
            cwd=str(ROOT_DIR),
            env=child_env,
            stdout=subprocess.DEVNULL,
            stderr=subprocess.DEVNULL,
        )

    app = QGuiApplication(sys.argv)
    app.setApplicationName("ALTAY Turret Mission ECU — VOLKAN-II FCS + AKKOR APS")

    bridge = AltayBridge(session_key=session_key)
    engine = QQmlApplicationEngine()
    engine.rootContext().setContextProperty("bridge", bridge)
    engine.load(QUrl.fromLocalFile(str(QML_MAIN)))

    if not engine.rootObjects():
        bridge.shutdown()
        if hil_proc is not None:
            hil_proc.terminate()
        return 1

    rc = app.exec()
    bridge.shutdown()
    if hil_proc is not None:
        try:
            hil_proc.wait(timeout=1.5)
        except subprocess.TimeoutExpired:
            hil_proc.terminate()
    return rc


if __name__ == "__main__":
    raise SystemExit(main())
