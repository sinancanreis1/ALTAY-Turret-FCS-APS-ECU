import QtQuick
import QtQuick.Controls.Basic
import QtQuick.Layouts

ApplicationWindow {
    id: win
    width: 1440
    height: 860
    minimumWidth: 1200
    minimumHeight: 740
    visible: true
    title: "ALTAY AMT — VOLKAN-II Atis Kontrol & AKKOR APS Gomulu HIL Konsolu"
    color: "#090D10"

    readonly property var d: bridge.data
    readonly property var hull: d.hull || ({})
    readonly property var turret: d.turret || ({})
    readonly property var target: d.target || ({})
    readonly property var bal: d.ballistics || ({})
    readonly property var saf: d.safety || ({})
    readonly property var aps: d.aps || ({})
    readonly property var bus: d.bus1553 || ({})
    readonly property var rtos: d.rtos || ({})
    readonly property var events: d.events || []

    readonly property color accentPrimary: bridge.sightMode === 0 ? "#2BFF88" : (bridge.sightMode === 1 ? "#E8F6FF" : "#FFB020")
    readonly property color bgSight: bridge.sightMode === 0 ? "#06150D" : (bridge.sightMode === 1 ? "#11161A" : "#141007")
    readonly property color panelBg: "#0F151A"
    readonly property color borderCol: "#1E2D38"
    readonly property color warnCol: "#FFB020"
    readonly property color critCol: "#FF3B3B"
    readonly property color cyanCol: "#28D7FF"

    function fireStateText(s) {
        var names = ["SAFE", "ARMED", "READY TO FIRE", "FIRING 120mm", "RECOIL LOCK", "LOCKSTEP FAULT"];
        return names[s] || "UNKNOWN";
    }
    function fireStateColor(s) {
        if (s === 2) return "#2BFF88";
        if (s === 3) return "#FF7A00";
        if (s === 5) return "#FF3B3B";
        if (s === 1 || s === 4) return "#FFB020";
        return "#6E8594";
    }
    function hkModeText(m) {
        var names = ["GUNNER MANUAL", "GUNNER TRACK", "CITV HANDOVER", "CMD OVERRIDE", "AKKOR AUTO-SLEW"];
        return names[m] || "MANUAL";
    }
    function ammoText(a) {
        var names = ["APFSDS-T (1720 m/s)", "HEAT-MP (1140 m/s)", "HE-FRAG (950 m/s)"];
        return names[a] || "APFSDS-T";
    }

    Connections {
        target: bridge
        function onTelemetryChanged() {
            sightCanvas.requestPaint();
            errScope.requestPaint();
            apsRadar.requestPaint();
        }
        function onSightModeChanged() {
            sightCanvas.requestPaint();
            apsRadar.requestPaint();
        }
    }

    component TacBtn: Button {
        property color activeCol: "#2BFF88"
        property bool latched: false
        implicitHeight: 30
        font.family: "Consolas"
        font.pixelSize: 11
        font.bold: true
        background: Rectangle {
            radius: 3
            color: parent.latched ? Qt.rgba(parent.activeCol.r, parent.activeCol.g, parent.activeCol.b, 0.25)
                                  : (parent.hovered ? "#1A2630" : "#121A20")
            border.color: parent.latched ? parent.activeCol : "#283947"
            border.width: parent.latched ? 1.5 : 1
        }
        contentItem: Text {
            text: parent.text
            font: parent.font
            color: parent.latched ? parent.activeCol : "#C9D9E4"
            horizontalAlignment: Text.AlignHCenter
            verticalAlignment: Text.AlignVCenter
        }
    }

    ColumnLayout {
        anchors.fill: parent
        anchors.margins: 8
        spacing: 8

        /* ======================= TOP TACTICAL HEADER ======================= */
        Rectangle {
            Layout.fillWidth: true
            Layout.preferredHeight: 46
            color: panelBg
            border.color: borderCol
            radius: 4

            RowLayout {
                anchors.fill: parent
                anchors.leftMargin: 12
                anchors.rightMargin: 12
                spacing: 12

                Text {
                    text: "ALTAY AMT // VOLKAN-II FCS + AKKOR APS ECU"
                    font.family: "Consolas"
                    font.pixelSize: 15
                    font.bold: true
                    color: "#E8F4FA"
                }

                Rectangle {
                    radius: 3
                    color: Qt.rgba(fireStateColor(saf.fire_state).r, fireStateColor(saf.fire_state).g, fireStateColor(saf.fire_state).b, 0.2)
                    border.color: fireStateColor(saf.fire_state)
                    implicitWidth: 132; implicitHeight: 28
                    Text {
                        anchors.centerIn: parent
                        text: fireStateText(saf.fire_state)
                        font.family: "Consolas"; font.pixelSize: 11; font.bold: true
                        color: fireStateColor(saf.fire_state)
                    }
                }

                Rectangle {
                    radius: 3
                    color: (saf.hk_mode === 4) ? "#3B1515" : "#12212B"
                    border.color: (saf.hk_mode === 4) ? critCol : cyanCol
                    implicitWidth: 146; implicitHeight: 28
                    Text {
                        anchors.centerIn: parent
                        text: hkModeText(saf.hk_mode)
                        font.family: "Consolas"; font.pixelSize: 11; font.bold: true
                        color: (saf.hk_mode === 4) ? critCol : cyanCol
                    }
                }

                Rectangle {
                    radius: 3
                    color: bus.bus_a_fault ? "#2E2208" : "#0D2419"
                    border.color: bus.bus_a_fault ? warnCol : "#2BFF88"
                    implicitWidth: 154; implicitHeight: 28
                    Text {
                        anchors.centerIn: parent
                        text: "1553B BUS " + (bus.active_bus || "A") + " | FO:" + (bus.failovers || 0)
                        font.family: "Consolas"; font.pixelSize: 11; font.bold: true
                        color: bus.bus_a_fault ? warnCol : "#2BFF88"
                    }
                }

                Item { Layout.fillWidth: true }

                Text {
                    text: "1kHz RTOS WCET: " + (rtos.frame_wcet_us || 0) + "us | OVR: " + (rtos.overruns || 0)
                          + " | CBIT: " + (rtos.cbit_ok ? "OK" : "FAULT")
                    font.family: "Consolas"; font.pixelSize: 11
                    color: rtos.cbit_ok ? "#8FB3C7" : critCol
                }

                TacBtn {
                    text: bridge.sightMode === 0 ? "OPTIC: NVG" : (bridge.sightMode === 1 ? "OPTIC: FLIR" : "OPTIC: DAY")
                    activeCol: accentPrimary
                    latched: true
                    implicitWidth: 100
                    onClicked: bridge.cycleSightMode()
                }
            }
        }

        /* ======================= MAIN 3-COLUMN WORKSPACE ======================= */
        RowLayout {
            Layout.fillWidth: true
            Layout.fillHeight: true
            spacing: 8

            /* -------- LEFT COLUMN: VOLKAN-II GUNNER SIGHT + 1kHz SCOPE -------- */
            ColumnLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.preferredWidth: 520
                spacing: 8

                Rectangle {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    color: bgSight
                    border.color: turret.coincidence_ok ? accentPrimary : borderCol
                    border.width: turret.coincidence_ok ? 2 : 1
                    radius: 4

                    Canvas {
                        id: sightCanvas
                        anchors.fill: parent
                        anchors.margins: 4

                        onPaint: {
                            var ctx = getContext("2d");
                            var w = width, h = height;
                            ctx.clearRect(0, 0, w, h);

                            // Muzzle flash overlay
                            if ((saf.shot_flash || 0) > 0.01) {
                                ctx.fillStyle = "rgba(255, 190, 60, " + Math.min(0.45, saf.shot_flash) + ")";
                                ctx.fillRect(0, 0, w, h);
                            }

                            var cx = w * 0.5, cy = h * 0.5;
                            var pxPerDeg = 18.0;

                            // Artificial terrain horizon pitched & rolled by 6-DOF hull motion
                            var pitchDeg = hull.pitch_deg || 0;
                            var rollRad = (hull.roll_deg || 0) * Math.PI / 180.0;
                            ctx.save();
                            ctx.translate(cx, cy);
                            ctx.rotate(-rollRad);
                            ctx.strokeStyle = "rgba(43,255,136,0.22)";
                            ctx.lineWidth = 1;
                            var horY = pitchDeg * pxPerDeg;
                            ctx.beginPath();
                            ctx.moveTo(-w, horY);
                            ctx.lineTo(w, horY);
                            ctx.stroke();
                            // Ground grid lines
                            ctx.fillStyle = "rgba(25, 60, 42, 0.14)";
                            ctx.fillRect(-w, horY, 2 * w, h);
                            ctx.restore();

                            // Enemy armored target projection relative to current gun inertial LOS
                            var dAzDeg = (target.az_deg || 0) - (turret.inertial_az_deg || 0);
                            while (dAzDeg > 180) dAzDeg -= 360;
                            while (dAzDeg < -180) dAzDeg += 360;
                            var dElDeg = (target.el_deg || 0) - (turret.inertial_el_deg || 0);

                            var tx = cx + dAzDeg * pxPerDeg;
                            var ty = cy - dElDeg * pxPerDeg;

                            // Draw thermal target silhouette (enemy MBT)
                            ctx.save();
                            ctx.strokeStyle = "#FF5A36";
                            ctx.fillStyle = "rgba(255, 90, 54, 0.28)";
                            ctx.lineWidth = 1.5;
                            ctx.fillRect(tx - 18, ty - 7, 36, 14);
                            ctx.strokeRect(tx - 18, ty - 7, 36, 14);
                            ctx.fillRect(tx - 10, ty - 14, 20, 7);
                            ctx.strokeRect(tx - 10, ty - 14, 20, 7);
                            // Target tracking gate box
                            ctx.strokeStyle = target.valid ? "#28D7FF" : "#FFB020";
                            ctx.strokeRect(tx - 26, ty - 22, 52, 38);
                            ctx.restore();

                            // Ballistic aimpoint (lead + superelevation) marker
                            var leadX = tx + ((bal.total_az_mrad || 0) * 0.0573 * pxPerDeg);
                            var leadY = ty - ((bal.superelev_mrad || 0) * 0.0573 * pxPerDeg);
                            ctx.strokeStyle = "#FFB020";
                            ctx.lineWidth = 1.5;
                            ctx.beginPath();
                            ctx.arc(leadX, leadY, 7, 0, Math.PI * 2);
                            ctx.stroke();

                            // Stabilized 120mm Gun Primary Reticle (center)
                            ctx.strokeStyle = accentPrimary;
                            ctx.lineWidth = 1.6;
                            ctx.beginPath();
                            ctx.moveTo(cx - 85, cy); ctx.lineTo(cx - 16, cy);
                            ctx.moveTo(cx + 16, cy); ctx.lineTo(cx + 85, cy);
                            ctx.moveTo(cx, cy - 65); ctx.lineTo(cx, cy - 16);
                            ctx.moveTo(cx, cy + 16); ctx.lineTo(cx, cy + 65);
                            ctx.stroke();

                            // Mil stadia ticks
                            for (var k = -3; k <= 3; k++) {
                                if (k === 0) continue;
                                ctx.beginPath();
                                ctx.moveTo(cx + k * 20, cy - 5);
                                ctx.lineTo(cx + k * 20, cy + 5);
                                ctx.stroke();
                            }

                            // Coincidence Gate Circle
                            ctx.strokeStyle = turret.coincidence_ok ? "#2BFF88" : "#FF3B3B";
                            ctx.lineWidth = 2;
                            ctx.beginPath();
                            ctx.arc(cx, cy, 13, 0, Math.PI * 2);
                            ctx.stroke();
                        }
                    }

                    /* Sight HUD Overlays */
                    Text {
                        anchors.top: parent.top; anchors.left: parent.left; anchors.margins: 10
                        text: "VOLKAN-II GPS // " + ammoText(bal.ammo_type)
                              + "\nLRF: " + (target.range_m || 0).toFixed(0) + " m  |  TOF: " + (bal.tof_s || 0).toFixed(2) + " s"
                              + "\nSUPERELEV: " + (bal.superelev_mrad || 0).toFixed(2) + " mrad  |  LEAD: " + (bal.lead_az_mrad || 0).toFixed(2) + " mrad"
                        font.family: "Consolas"; font.pixelSize: 11; color: accentPrimary
                    }

                    Text {
                        anchors.top: parent.top; anchors.right: parent.right; anchors.margins: 10
                        horizontalAlignment: Text.AlignRight
                        text: "STAB ERR: " + (turret.err_total_mrad || 0).toFixed(2) + " mrad (RMS " + (turret.rms_err_mrad || 0).toFixed(2) + ")"
                              + "\nCOINCIDENCE GATE: " + (turret.coincidence_ok ? "LOCKED" : "OPEN")
                              + (turret.deck_clamped ? "\n[REAR DECK CLEARANCE ACTIVE]" : "")
                        font.family: "Consolas"; font.pixelSize: 11
                        color: turret.deck_clamped ? critCol : (turret.coincidence_ok ? accentPrimary : warnCol)
                    }

                    Text {
                        anchors.bottom: parent.bottom; anchors.left: parent.left; anchors.margins: 10
                        text: "HULL P/R/Y: " + (hull.pitch_deg || 0).toFixed(1) + "° / " + (hull.roll_deg || 0).toFixed(1) + "° / " + (hull.yaw_deg || 0).toFixed(1) + "°"
                              + "  |  TURRET AZ: " + (turret.inertial_az_deg || 0).toFixed(1) + "°  EL: " + (turret.inertial_el_deg || 0).toFixed(1) + "°"
                        font.family: "Consolas"; font.pixelSize: 11; color: "#A2C2D4"
                    }
                }

                /* 1 kHz Stabilization Error Oscilloscope */
                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 145
                    color: panelBg
                    border.color: borderCol
                    radius: 4

                    Text {
                        anchors.top: parent.top; anchors.left: parent.left; anchors.margins: 8
                        text: "1 kHz STABILIZATION POINTING ERROR (mrad) — Dashed Line: 0.35 mrad Coincidence Gate"
                        font.family: "Consolas"; font.pixelSize: 10; font.bold: true; color: "#8FB3C7"
                    }

                    Canvas {
                        id: errScope
                        anchors.fill: parent
                        anchors.topMargin: 24; anchors.leftMargin: 8; anchors.rightMargin: 8; anchors.bottomMargin: 8
                        onPaint: {
                            var ctx = getContext("2d");
                            var w = width, h = height;
                            ctx.clearRect(0, 0, w, h);

                            // Background grid
                            ctx.strokeStyle = "#18242C";
                            ctx.lineWidth = 1;
                            for (var g = 0; g <= 4; g++) {
                                var gy = h - (g / 4.0) * h;
                                ctx.beginPath(); ctx.moveTo(0, gy); ctx.lineTo(w, gy); ctx.stroke();
                            }

                            // 0.35 mrad gate line (full scale = 2.0 mrad)
                            var gateY = h - (0.35 / 2.0) * h;
                            ctx.strokeStyle = "#FFB020";
                            ctx.setLineDash([4, 4]);
                            ctx.beginPath(); ctx.moveTo(0, gateY); ctx.lineTo(w, gateY); ctx.stroke();
                            ctx.setLineDash([]);

                            var hist = bridge.errHistory;
                            if (!hist || hist.length < 2) return;
                            ctx.strokeStyle = "#2BFF88";
                            ctx.lineWidth = 1.8;
                            ctx.beginPath();
                            for (var i = 0; i < hist.length; i++) {
                                var x = (i / (hist.length - 1)) * w;
                                var v = Math.min(hist[i], 2.0);
                                var y = h - (v / 2.0) * h;
                                if (i === 0) ctx.moveTo(x, y); else ctx.lineTo(x, y);
                            }
                            ctx.stroke();
                        }
                    }
                }
            }

            /* -------- CENTER COLUMN: 360° AKKOR APS RADAR + SAFETY LOCKSTEP -------- */
            ColumnLayout {
                Layout.fillWidth: true
                Layout.fillHeight: true
                Layout.preferredWidth: 420
                spacing: 8

                Rectangle {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    color: "#091015"
                    border.color: aps.auto_slew_active ? critCol : borderCol
                    border.width: aps.auto_slew_active ? 2 : 1
                    radius: 4

                    Text {
                        anchors.top: parent.top; anchors.left: parent.left; anchors.margins: 10
                        text: "AKKOR 360° HARD-KILL APS RADAR\nLEFT LNCH: " + (aps.ammo_left || 0) + "/2  |  RIGHT LNCH: " + (aps.ammo_right || 0) + "/2"
                        font.family: "Consolas"; font.pixelSize: 11; font.bold: true; color: cyanCol
                    }

                    Text {
                        anchors.top: parent.top; anchors.right: parent.right; anchors.margins: 10
                        horizontalAlignment: Text.AlignRight
                        text: "INTERCEPTS: " + (aps.intercepts || 0) + "  |  HITS: " + (aps.tank_hits || 0)
                              + "\nSMOKES: " + (aps.smokes || 0) + "  |  REACT: " + (aps.last_reaction_ms || 0) + " ms"
                        font.family: "Consolas"; font.pixelSize: 11
                        color: (aps.tank_hits > 0) ? critCol : "#2BFF88"
                    }

                    Canvas {
                        id: apsRadar
                        anchors.fill: parent
                        anchors.topMargin: 42; anchors.bottomMargin: 28; anchors.leftMargin: 10; anchors.rightMargin: 10

                        onPaint: {
                            var ctx = getContext("2d");
                            var w = width, h = height;
                            ctx.clearRect(0, 0, w, h);

                            var cx = w * 0.5, cy = h * 0.5;
                            var maxR = Math.min(w, h) * 0.45;
                            var radarMaxM = 220.0;

                            // Concentric range rings (220m, 110m, 34m intercept envelope)
                            ctx.strokeStyle = "#1A3242";
                            ctx.lineWidth = 1;
                            [1.0, 0.5].forEach(function(f) {
                                ctx.beginPath(); ctx.arc(cx, cy, maxR * f, 0, Math.PI * 2); ctx.stroke();
                            });

                            // 34m Hard-Kill Intercept Ring
                            ctx.strokeStyle = aps.blast_inhibit ? "#FFB020" : "#28D7FF";
                            ctx.setLineDash([4, 3]);
                            ctx.beginPath(); ctx.arc(cx, cy, maxR * (34.0 / radarMaxM), 0, Math.PI * 2); ctx.stroke();
                            ctx.setLineDash([]);

                            // Cross axes
                            ctx.strokeStyle = "#152530";
                            ctx.beginPath();
                            ctx.moveTo(cx - maxR, cy); ctx.lineTo(cx + maxR, cy);
                            ctx.moveTo(cx, cy - maxR); ctx.lineTo(cx, cy + maxR);
                            ctx.stroke();

                            // Tank Hull Box (rotated by hull_yaw)
                            ctx.save();
                            ctx.translate(cx, cy);
                            ctx.rotate((hull.yaw_deg || 0) * Math.PI / 180.0);
                            ctx.fillStyle = "#1F3A2B";
                            ctx.strokeStyle = "#2BFF88";
                            ctx.lineWidth = 1.5;
                            ctx.fillRect(-8, -14, 16, 28);
                            ctx.strokeRect(-8, -14, 16, 28);
                            ctx.restore();

                            // Turret + 120mm Barrel Vector (rotated by inertial_az)
                            ctx.save();
                            ctx.translate(cx, cy);
                            var tAz = (turret.inertial_az_deg || 0) * Math.PI / 180.0;
                            ctx.rotate(tAz);
                            ctx.strokeStyle = "#2BFF88";
                            ctx.lineWidth = 3;
                            ctx.beginPath(); ctx.moveTo(0, 0); ctx.lineTo(0, -34); ctx.stroke();
                            ctx.fillStyle = "#2BFF88";
                            ctx.beginPath(); ctx.arc(0, 0, 6, 0, Math.PI * 2); ctx.fill();
                            ctx.restore();

                            // Auto-slew counter-fire sector cue
                            if (aps.auto_slew_active) {
                                var sAz = ((aps.slew_az_deg || 0) - 90.0) * Math.PI / 180.0;
                                ctx.strokeStyle = "#FF3B3B";
                                ctx.lineWidth = 2;
                                ctx.setLineDash([6, 4]);
                                ctx.beginPath();
                                ctx.moveTo(cx, cy);
                                ctx.lineTo(cx + Math.cos(sAz) * maxR, cy + Math.sin(sAz) * maxR);
                                ctx.stroke();
                                ctx.setLineDash([]);
                            }

                            // Hard-Kill Intercept Flash
                            if ((aps.flash || 0) > 0.01) {
                                var fAz = ((aps.flash_az_deg || 0) - 90.0) * Math.PI / 180.0;
                                var fr = maxR * (26.0 / radarMaxM);
                                ctx.fillStyle = "rgba(43, 255, 136, " + Math.min(0.85, aps.flash * 1.4) + ")";
                                ctx.beginPath();
                                ctx.arc(cx + Math.cos(fAz) * fr, cy + Math.sin(fAz) * fr, 12, 0, Math.PI * 2);
                                ctx.fill();
                            }

                            // Active Incoming Radar Tracks
                            var trks = aps.tracks || [];
                            for (var i = 0; i < trks.length; i++) {
                                var tr = trks[i];
                                var rNorm = Math.min(1.0, (tr.range_m || 0) / radarMaxM);
                                var ang = ((tr.az_deg || 0) - 90.0) * Math.PI / 180.0;
                                var px = cx + Math.cos(ang) * (rNorm * maxR);
                                var py = cy + Math.sin(ang) * (rNorm * maxR);

                                ctx.fillStyle = (tr.state === 2) ? "#8FA4B2" : "#FF3B3B";
                                ctx.beginPath(); ctx.arc(px, py, 5, 0, Math.PI * 2); ctx.fill();
                                ctx.fillStyle = "#FFFFFF";
                                ctx.font = "10px Consolas";
                                ctx.fillText("T" + tr.id + " " + (tr.range_m || 0).toFixed(0) + "m", px + 7, py + 3);
                            }
                        }
                    }

                    Text {
                        anchors.bottom: parent.bottom; anchors.horizontalCenter: parent.horizontalCenter; anchors.bottomMargin: 6
                        text: aps.blast_inhibit ? "BLAST-ZONE SAFE INHIBIT ACTIVE (SOFT-KILL ONLY)"
                                                : (aps.auto_slew_active ? "COUNTER-FIRE AUTO-SLEW ACTIVE -> " + (aps.slew_az_deg || 0).toFixed(0) + "°"
                                                                        : "360° RADAR ARMED — HARD-KILL ENVELOPE: 34m")
                        font.family: "Consolas"; font.pixelSize: 10; font.bold: true
                        color: aps.blast_inhibit ? warnCol : (aps.auto_slew_active ? critCol : "#7FA6BA")
                    }
                }

                /* Dual-Channel Lockstep Safety & RTOS Summary Card */
                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 145
                    color: panelBg
                    border.color: saf.lockstep_ok ? borderCol : critCol
                    radius: 4

                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 10
                        spacing: 4

                        Text {
                            text: "DUAL-CHANNEL LOCKSTEP SAFETY & MIL-STD-1553B DIAGNOSTICS"
                            font.family: "Consolas"; font.pixelSize: 10; font.bold: true; color: "#8FB3C7"
                        }
                        Text {
                            text: "CH-A PERMIT: " + (saf.ch_a ? "YES" : "NO ") + "  |  CH-B PERMIT: " + (saf.ch_b ? "YES" : "NO ")
                                  + "  |  LOCKSTEP: " + (saf.lockstep_ok ? "SYNC OK" : "MISMATCH LATCHED")
                            font.family: "Consolas"; font.pixelSize: 11; font.bold: true
                            color: saf.lockstep_ok ? "#2BFF88" : critCol
                        }
                        Text {
                            text: "INHIBIT MASK: 0x" + (saf.inhibit_mask || 0).toString(16).toUpperCase().padStart(4, "0")
                                  + "  |  120mm SHOTS: " + (saf.shots_fired || 0)
                            font.family: "Consolas"; font.pixelSize: 11; color: "#C5D8E3"
                        }
                        Text {
                            text: "1553B TX: " + (bus.tx_total || 0) + "  |  ERRORS: " + (bus.errors || 0)
                                  + "  |  PLANNED RM-UTIL: " + (rtos.planned_util_pct || 0).toFixed(1) + "%"
                            font.family: "Consolas"; font.pixelSize: 11; color: cyanCol
                        }
                        Text {
                            text: "SIM TIME: " + (d.sim_time_s || 0).toFixed(1) + " s  |  RTOS TICKS: " + (rtos.ticks || 0)
                            font.family: "Consolas"; font.pixelSize: 11; color: "#8FA4B2"
                        }
                    }
                }
            }

            /* -------- RIGHT COLUMN: HIL SCENARIO CONTROLS & EVENT LOG -------- */
            ColumnLayout {
                Layout.preferredWidth: 380
                Layout.fillHeight: true
                spacing: 8

                Rectangle {
                    Layout.fillWidth: true
                    Layout.preferredHeight: 430
                    color: panelBg
                    border.color: borderCol
                    radius: 4

                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 10
                        spacing: 7

                        Text { text: "VOLKAN-II FIRE CONTROL & HUNTER-KILLER"; font.family: "Consolas"; font.pixelSize: 10; font.bold: true; color: "#8FB3C7" }

                        GridLayout {
                            columns: 2; Layout.fillWidth: true; columnSpacing: 6; rowSpacing: 6
                            TacBtn {
                                Layout.fillWidth: true; text: saf.master_arm ? "MASTER: ARM" : "MASTER: SAFE"
                                activeCol: critCol; latched: !!saf.master_arm
                                onClicked: bridge.sendCmd("MASTER_ARM " + (saf.master_arm ? "0" : "1"))
                            }
                            TacBtn {
                                Layout.fillWidth: true; text: "FIRE 120mm L/55"
                                activeCol: "#FF7A00"; latched: (saf.fire_state === 2)
                                onClicked: bridge.sendCmd("FIRE")
                            }
                            TacBtn {
                                Layout.fillWidth: true; text: turret.stab_enabled ? "2-AXIS STAB: ON" : "2-AXIS STAB: OFF"
                                activeCol: "#2BFF88"; latched: !!turret.stab_enabled
                                onClicked: bridge.sendCmd("STAB " + (turret.stab_enabled ? "0" : "1"))
                            }
                            TacBtn {
                                Layout.fillWidth: true; text: "CITV HANDOVER (-45°)"
                                activeCol: cyanCol; latched: (saf.hk_mode === 2)
                                onClicked: bridge.sendCmd("CITV_HANDOVER " + (saf.hk_mode === 2 ? "0" : "1") + " -45")
                            }
                        }

                        RowLayout {
                            Layout.fillWidth: true; spacing: 4
                            TacBtn { Layout.fillWidth: true; text: "APFSDS-T"; latched: (bal.ammo_type === 0); onClicked: bridge.sendCmd("AMMO 0") }
                            TacBtn { Layout.fillWidth: true; text: "HEAT-MP"; latched: (bal.ammo_type === 1); onClicked: bridge.sendCmd("AMMO 1") }
                            TacBtn { Layout.fillWidth: true; text: "HE-FRAG"; latched: (bal.ammo_type === 2); onClicked: bridge.sendCmd("AMMO 2") }
                        }

                        Text { text: "AKKOR APS THREAT & INTERLOCK INJECTION"; font.family: "Consolas"; font.pixelSize: 10; font.bold: true; color: "#8FB3C7" }

                        GridLayout {
                            columns: 2; Layout.fillWidth: true; columnSpacing: 6; rowSpacing: 6
                            TacBtn { Layout.fillWidth: true; text: "LAUNCH ATGM (+60°)"; activeCol: critCol; onClicked: bridge.sendCmd("SPAWN_ATGM 60") }
                            TacBtn { Layout.fillWidth: true; text: "LAUNCH RPG (-110°)"; activeCol: warnCol; onClicked: bridge.sendCmd("SPAWN_RPG -110") }
                            TacBtn { Layout.fillWidth: true; text: "NEAR-MISS (12m)"; activeCol: cyanCol; onClicked: bridge.sendCmd("SPAWN_MISS 30") }
                            TacBtn { Layout.fillWidth: true; text: "RELOAD AKKOR (4/4)"; activeCol: "#2BFF88"; onClicked: bridge.sendCmd("RELOAD_APS") }
                            TacBtn {
                                Layout.fillWidth: true; text: saf.infantry_near ? "INFANTRY: NEAR" : "INFANTRY: CLEAR"
                                activeCol: warnCol; latched: !!saf.infantry_near
                                onClicked: bridge.sendCmd("INFANTRY " + (saf.infantry_near ? "0" : "1"))
                            }
                            TacBtn {
                                Layout.fillWidth: true; text: saf.hatches_closed ? "HATCHES: CLOSED" : "HATCHES: OPEN"
                                activeCol: warnCol; latched: !saf.hatches_closed
                                onClicked: bridge.sendCmd("HATCHES " + (saf.hatches_closed ? "0" : "1"))
                            }
                        }

                        Text { text: "FAULT INJECTION (MIL-STD-1553B & LOCKSTEP)"; font.family: "Consolas"; font.pixelSize: 10; font.bold: true; color: "#8FB3C7" }

                        GridLayout {
                            columns: 2; Layout.fillWidth: true; columnSpacing: 6; rowSpacing: 6
                            TacBtn {
                                Layout.fillWidth: true; text: bus.bus_a_fault ? "BUS-A: FAULTED" : "FAULT 1553B BUS-A"
                                activeCol: warnCol; latched: !!bus.bus_a_fault
                                onClicked: bridge.sendCmd("BUS_A_FAULT " + (bus.bus_a_fault ? "0" : "1"))
                            }
                            TacBtn {
                                Layout.fillWidth: true; text: "INJECT LOCKSTEP ERR"
                                activeCol: critCol; latched: !saf.lockstep_ok
                                onClicked: bridge.sendCmd("LOCKSTEP_FAULT 1")
                            }
                            TacBtn { Layout.fillWidth: true; text: "CLEAR FAULT (SAFE)"; activeCol: "#2BFF88"; onClicked: bridge.sendCmd("CLEAR_FAULT") }
                            TacBtn { Layout.fillWidth: true; text: "RESET HIL SIM"; activeCol: cyanCol; onClicked: bridge.sendCmd("RESET") }
                        }

                        RowLayout {
                            Layout.fillWidth: true
                            Text { text: "SPEED: " + (hull.speed_kph || 0).toFixed(0) + " km/h"; font.family: "Consolas"; font.pixelSize: 10; color: "#A9C4D4"; Layout.preferredWidth: 112 }
                            Slider {
                                Layout.fillWidth: true; from: 0; to: 65; value: 35
                                onMoved: bridge.sendCmd("SPEED " + value.toFixed(1))
                            }
                        }
                        RowLayout {
                            Layout.fillWidth: true
                            Text { text: "TERRAIN: " + (hull.roughness || 0).toFixed(2); font.family: "Consolas"; font.pixelSize: 10; color: "#A9C4D4"; Layout.preferredWidth: 112 }
                            Slider {
                                Layout.fillWidth: true; from: 0; to: 1.5; value: 0.75
                                onMoved: bridge.sendCmd("ROUGH " + value.toFixed(2))
                            }
                        }
                    }
                }

                /* Live Mission Event Console */
                Rectangle {
                    Layout.fillWidth: true
                    Layout.fillHeight: true
                    color: panelBg
                    border.color: borderCol
                    radius: 4

                    ColumnLayout {
                        anchors.fill: parent
                        anchors.margins: 8
                        spacing: 4

                        Text {
                            text: "MISSION & SAFETY EVENT LOG"
                            font.family: "Consolas"; font.pixelSize: 10; font.bold: true; color: "#8FB3C7"
                        }

                        ListView {
                            Layout.fillWidth: true
                            Layout.fillHeight: true
                            clip: true
                            model: events
                            delegate: Text {
                                width: ListView.view.width
                                wrapMode: Text.Wrap
                                font.family: "Consolas"
                                font.pixelSize: 10
                                color: modelData.sev === "CRIT" ? "#FF6464" : (modelData.sev === "WARN" ? "#FFB020" : "#8DE0B4")
                                text: "[" + (modelData.t || 0).toFixed(1) + "s] " + modelData.msg
                            }
                        }
                    }
                }
            }
        }
    }
}
