package com.aeris.phoneuav

import android.Manifest
import android.app.Activity
import android.content.pm.PackageManager
import android.graphics.Color
import android.os.Build
import android.os.Bundle
import android.os.SystemClock
import android.view.KeyEvent
import android.view.View
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.TextView
import java.util.Locale
import kotlin.math.abs

/**
 * AERIS Phone-as-UAV flight instrument & cyberattack showcase console.
 *
 * Plain Android Views (no Compose), obsidian avionics layout:
 * - FLAG_KEEP_SCREEN_ON for stage demos.
 * - Live TiltCompareView (RAW Hand dot vs. UAV Perceived ring) + CompassArrowView.
 * - 4-step progress stepper (ARM -> FLY -> ATTACK -> VERDICT).
 * - Collapsible Setup drawer (auto-hides once link is established).
 * - Unified RAW vs. PERCEIVED telemetry ledger + [SIMULATED] GNSS readout.
 */
class MainActivity : Activity() {

    private enum class Mode { BLE, USB_WS }

    private var activeMode = Mode.BLE
    private var armedUi = false
    private var lastArmTapMs = 0L
    private var setupUserToggled = false
    private var neutralPitchDeg = 0f
    private var neutralRollDeg = 0f
    private var hasNeutral = false

    private var lastRawSample: SensorSample? = null
    private var lastDisplay: DisplayFrameData? = null
    private var currentMtu = 23
    private var txCount = 0
    private var rxDisplayCount = 0
    private var helloAckText = "WAIT"

    private lateinit var sensorStreamer: SensorStreamer
    private lateinit var bleTransport: BleGattServerTransport
    private lateinit var usbTransport: UsbWsTransport

    private lateinit var tvConnBadge: TextView
    private lateinit var btnToggleSetup: Button
    private lateinit var panelSetup: LinearLayout
    private lateinit var tvBleIdentity: TextView
    private lateinit var btnModeBle: Button
    private lateinit var btnModeUsb: Button
    private lateinit var etToken: EditText
    private lateinit var btnReconnect: Button
    private lateinit var step1: TextView
    private lateinit var step2: TextView
    private lateinit var step3: TextView
    private lateinit var step4: TextView
    private lateinit var panelGuidance: LinearLayout
    private lateinit var tvAttackBanner: TextView
    private lateinit var tvActBadge: TextView
    private lateinit var tiltCompareView: TiltCompareView
    private lateinit var compassArrow: CompassArrowView
    private lateinit var tvArrowDeg: TextView
    private lateinit var tvInstruction: TextView
    private lateinit var tvMathCaption: TextView
    private lateinit var btnArm: Button
    private lateinit var btnResetAct: Button
    private lateinit var tvRawRot: TextView
    private lateinit var tvPercRot: TextView
    private lateinit var tvRawCmd: TextView
    private lateinit var tvPercCmd: TextView
    private lateinit var tvRawAccel: TextView
    private lateinit var tvPercAccel: TextView
    private lateinit var tvRawGyro: TextView
    private lateinit var tvPercGyro: TextView
    private lateinit var tvSimGnss: TextView
    private lateinit var tvDefenseStatus: TextView
    private lateinit var tvRawMag: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        setContentView(R.layout.activity_main)

        bindViews()

        bleTransport = BleGattServerTransport(
            context = this,
            onStatus = { connected, text, mtu ->
                currentMtu = mtu
                runOnUiThread { updateConnectionUi(connected, text) }
            },
            onIncoming = { frame -> handleIncoming(frame) }
        )

        usbTransport = UsbWsTransport(
            onStatus = { connected, text ->
                runOnUiThread { updateConnectionUi(connected, text) }
            },
            onIncoming = { frame -> handleIncoming(frame) }
        )

        sensorStreamer = SensorStreamer(this) { sample ->
            lastRawSample = sample
            txCount += 1
            if (activeMode == Mode.BLE) {
                bleTransport.sendSensorSample(sample)
            } else {
                usbTransport.sendSensorSample(sample)
            }
            if (txCount % 2 == 0) {
                renderRawUi(sample)
            }
        }

        btnToggleSetup.setOnClickListener {
            setupUserToggled = true
            panelSetup.visibility = if (panelSetup.visibility == View.VISIBLE) View.GONE else View.VISIBLE
        }
        btnModeBle.setOnClickListener { switchMode(Mode.BLE) }
        btnModeUsb.setOnClickListener { switchMode(Mode.USB_WS) }
        btnReconnect.setOnClickListener { startActiveTransport() }
        btnArm.setOnClickListener { toggleArm() }
        btnResetAct.setOnClickListener {
            armedUi = false
            hasNeutral = false
            lastArmTapMs = SystemClock.elapsedRealtime()
            updateArmButton()
            sensorStreamer.triggerButton(Protocol.BTN_RESET_ACT)
        }

        updateModeButtons()
        updateIdentityLine()
        updateStepper(activeStep = 1, attackHighlight = false, danger = false)
        ensurePermissionsAndStart()
    }

    override fun onResume() {
        super.onResume()
        sensorStreamer.start()
        updateIdentityLine()
    }

    override fun onPause() {
        super.onPause()
        sensorStreamer.heldClimb = false
        sensorStreamer.heldDescend = false
        sensorStreamer.stop()
    }

    override fun onDestroy() {
        super.onDestroy()
        bleTransport.stop()
        usbTransport.stop()
    }

    override fun onKeyDown(keyCode: Int, event: KeyEvent?): Boolean {
        if (armedUi && keyCode == KeyEvent.KEYCODE_VOLUME_UP) {
            sensorStreamer.heldClimb = true
            return true
        }
        if (armedUi && keyCode == KeyEvent.KEYCODE_VOLUME_DOWN) {
            sensorStreamer.heldDescend = true
            return true
        }
        return super.onKeyDown(keyCode, event)
    }

    override fun onKeyUp(keyCode: Int, event: KeyEvent?): Boolean {
        if (keyCode == KeyEvent.KEYCODE_VOLUME_UP) {
            sensorStreamer.heldClimb = false
            return true
        }
        if (keyCode == KeyEvent.KEYCODE_VOLUME_DOWN) {
            sensorStreamer.heldDescend = false
            return true
        }
        return super.onKeyUp(keyCode, event)
    }

    private fun bindViews() {
        tvConnBadge = findViewById(R.id.tvConnBadge)
        btnToggleSetup = findViewById(R.id.btnToggleSetup)
        panelSetup = findViewById(R.id.panelSetup)
        tvBleIdentity = findViewById(R.id.tvBleIdentity)
        btnModeBle = findViewById(R.id.btnModeBle)
        btnModeUsb = findViewById(R.id.btnModeUsb)
        etToken = findViewById(R.id.etToken)
        btnReconnect = findViewById(R.id.btnReconnect)
        step1 = findViewById(R.id.step1)
        step2 = findViewById(R.id.step2)
        step3 = findViewById(R.id.step3)
        step4 = findViewById(R.id.step4)
        panelGuidance = findViewById(R.id.panelGuidance)
        tvAttackBanner = findViewById(R.id.tvAttackBanner)
        tvActBadge = findViewById(R.id.tvActBadge)
        tiltCompareView = findViewById(R.id.tiltCompareView)
        compassArrow = findViewById(R.id.compassArrow)
        tvArrowDeg = findViewById(R.id.tvArrowDeg)
        tvInstruction = findViewById(R.id.tvInstruction)
        tvMathCaption = findViewById(R.id.tvMathCaption)
        btnArm = findViewById(R.id.btnArm)
        btnResetAct = findViewById(R.id.btnResetAct)
        tvRawRot = findViewById(R.id.tvRawRot)
        tvPercRot = findViewById(R.id.tvPercRot)
        tvRawCmd = findViewById(R.id.tvRawCmd)
        tvPercCmd = findViewById(R.id.tvPercCmd)
        tvRawAccel = findViewById(R.id.tvRawAccel)
        tvPercAccel = findViewById(R.id.tvPercAccel)
        tvRawGyro = findViewById(R.id.tvRawGyro)
        tvPercGyro = findViewById(R.id.tvPercGyro)
        tvSimGnss = findViewById(R.id.tvSimGnss)
        tvDefenseStatus = findViewById(R.id.tvDefenseStatus)
        tvRawMag = findViewById(R.id.tvRawMag)
    }

    private fun switchMode(newMode: Mode) {
        if (activeMode == newMode) return
        bleTransport.stop()
        usbTransport.stop()
        activeMode = newMode
        helloAckText = "WAIT"
        updateModeButtons()
        if (activeMode == Mode.BLE) {
            ensurePermissionsAndStart()
        } else {
            startActiveTransport()
        }
    }

    private fun updateModeButtons() {
        btnModeBle.setBackgroundResource(if (activeMode == Mode.BLE) R.drawable.btn_arm_bg else R.drawable.btn_neutral_bg)
        btnModeUsb.setBackgroundResource(if (activeMode == Mode.USB_WS) R.drawable.btn_arm_bg else R.drawable.btn_neutral_bg)
    }

    private fun toggleArm() {
        armedUi = !armedUi
        lastArmTapMs = SystemClock.elapsedRealtime()
        if (armedUi) {
            lastRawSample?.let { s ->
                neutralPitchDeg = s.pitchDeg
                neutralRollDeg = s.rollDeg
                hasNeutral = true
            }
        } else {
            hasNeutral = false
        }
        sensorStreamer.triggerButton(if (armedUi) Protocol.BTN_ARM else Protocol.BTN_DISARM)
        updateArmButton()
    }

    private fun updateArmButton() {
        if (armedUi) {
            btnArm.text = "DISARM  (FLIGHT ARMED)"
            btnArm.setBackgroundResource(R.drawable.tile_attack_bg)
        } else {
            btnArm.text = "ARM FLIGHT"
            btnArm.setBackgroundResource(R.drawable.btn_arm_bg)
        }
    }

    private fun requiredBlePermissions(): Array<String> {
        return if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.S) {
            arrayOf(
                Manifest.permission.BLUETOOTH_ADVERTISE,
                Manifest.permission.BLUETOOTH_CONNECT
            )
        } else {
            emptyArray()
        }
    }

    private fun hasBlePermissions(): Boolean {
        return requiredBlePermissions().all {
            checkSelfPermission(it) == PackageManager.PERMISSION_GRANTED
        }
    }

    private fun ensurePermissionsAndStart() {
        if (activeMode == Mode.BLE && !hasBlePermissions()) {
            requestPermissions(requiredBlePermissions(), REQ_BLE_PERMS)
            updateConnectionUi(false, "Grant Nearby Devices (BLE) permissions...")
            return
        }
        startActiveTransport()
    }

    override fun onRequestPermissionsResult(
        requestCode: Int,
        permissions: Array<out String>,
        grantResults: IntArray
    ) {
        super.onRequestPermissionsResult(requestCode, permissions, grantResults)
        if (requestCode == REQ_BLE_PERMS) {
            if (hasBlePermissions()) {
                updateIdentityLine()
                startActiveTransport()
            } else {
                updateConnectionUi(false, "BLE permission denied — allow Nearby Devices or switch to USB WS")
            }
        }
    }

    private fun startActiveTransport() {
        helloAckText = "WAIT"
        val token = etToken.text.toString().trim()
        val devName = bleTransport.adapterDisplayName()
        if (activeMode == Mode.BLE) {
            usbTransport.stop()
            if (!hasBlePermissions()) {
                ensurePermissionsAndStart()
                return
            }
            bleTransport.start(devName, token)
        } else {
            bleTransport.stop()
            usbTransport.start(devName, token)
        }
        updateIdentityLine()
    }

    private fun updateIdentityLine() {
        val name = bleTransport.adapterDisplayName()
        tvBleIdentity.text = "BLE Name: $name  ·  MTU: $currentMtu  ·  Auth: $helloAckText"
    }

    private fun updateConnectionUi(connected: Boolean, statusText: String) {
        val label = if (connected) {
            if (activeMode == Mode.BLE) "● BLE · ${currentMtu}B" else "● USB WS"
        } else {
            "● WAIT"
        }
        tvConnBadge.text = label
        tvConnBadge.setTextColor(Color.parseColor(if (connected) "#10B981" else "#F59E0B"))
        if (connected && !setupUserToggled) {
            panelSetup.visibility = View.GONE
        } else if (!connected && !setupUserToggled) {
            panelSetup.visibility = View.VISIBLE
        }
        if (lastDisplay == null) {
            tvMathCaption.text = statusText
        }
        updateIdentityLine()
    }

    private fun handleIncoming(frame: Protocol.IncomingFrame) {
        runOnUiThread {
            when (frame) {
                is Protocol.IncomingFrame.HelloAck -> {
                    helloAckText = if (frame.accepted) "OK" else "REJECTED"
                    updateIdentityLine()
                    if (!frame.accepted) {
                        panelSetup.visibility = View.VISIBLE
                        tvAttackBanner.text = "ALLOWLIST / TOKEN REJECTED"
                        tvAttackBanner.setTextColor(Color.parseColor("#EF4444"))
                        tvMathCaption.text = "Check --allow-name '${bleTransport.adapterDisplayName()}' and --token."
                    }
                }
                is Protocol.IncomingFrame.Display -> {
                    rxDisplayCount += 1
                    lastDisplay = frame.frame
                    renderDisplayUi(frame.frame)
                }
            }
        }
    }

    private fun wrapDeg(a: Float): Float {
        var r = (a + 180f) % 360f
        if (r < 0f) r += 360f
        return r - 180f
    }

    private fun renderRawUi(s: SensorSample) {
        val relP = if (hasNeutral) s.pitchDeg - neutralPitchDeg else s.pitchDeg
        val relR = if (hasNeutral) wrapDeg(s.rollDeg - neutralRollDeg) else s.rollDeg

        tvRawRot.text = String.format(Locale.US, "%+5.1f° / %+5.1f°", relP, relR)
        tvRawCmd.text = String.format(Locale.US, "AZ %5.1f°", s.azimuthDeg)
        tvRawAccel.text = String.format(Locale.US, "%+.1f,%+.1f,%+.1f", s.ax, s.ay, s.az)
        tvRawGyro.text = String.format(Locale.US, "%+.2f,%+.2f,%+.2f", s.gx, s.gy, s.gz)
        tvRawMag.text = String.format(
            Locale.US,
            "MAG (disp): %+.0f, %+.0f, %+.0f µT  ·  Vol+/Vol- climb/descend",
            s.mx, s.my, s.mz
        )
        refreshReticle(relP, relR, lastDisplay)
    }

    private fun refreshReticle(handP: Float, handR: Float, d: DisplayFrameData?) {
        if (d == null) {
            tiltCompareView.updateState(handP, handR, handP, handR, Color.parseColor("#38BDF8"), "STANDBY")
            return
        }
        val attackActive = (d.bannerFlags and Protocol.BANNER_ATTACK_ACTIVE) != 0
        val hijacked = (d.bannerFlags and Protocol.BANNER_HIJACKED) != 0
        val rejected = (d.bannerFlags and Protocol.BANNER_REJECTED) != 0

        val uavP: Float
        val uavR: Float
        if (hijacked && attackActive) {
            uavP = d.cmdEquivPitchDeg
            uavR = d.cmdEquivRollDeg
        } else {
            uavP = if (hasNeutral) d.perceivedPitchDeg - neutralPitchDeg else d.perceivedPitchDeg
            uavR = if (hasNeutral) wrapDeg(d.perceivedRollDeg - neutralRollDeg) else d.perceivedRollDeg
        }

        val diverged = abs(handP - uavP) > 5f || abs(handR - uavR) > 5f
        val (accent, label) = when {
            hijacked && attackActive -> Color.parseColor("#EF4444") to "HIJACKED"
            attackActive && rejected -> Color.parseColor("#10B981") to "BLOCKED"
            attackActive && d.actCode == Protocol.ACT_REPLAY -> Color.parseColor("#F59E0B") to "REPLAYING"
            diverged -> Color.parseColor("#F59E0B") to "DIVERGED"
            else -> Color.parseColor("#38BDF8") to "SYNCED"
        }
        tiltCompareView.updateState(handP, handR, uavP, uavR, accent, label)
    }

    private fun updateStepper(activeStep: Int, attackHighlight: Boolean, danger: Boolean) {
        val steps = listOf(step1, step2, step3, step4)
        for ((idx, tv) in steps.withIndex()) {
            val stepNum = idx + 1
            when {
                stepNum == activeStep && stepNum == 3 && danger -> {
                    tv.setBackgroundResource(R.drawable.tile_danger_bg)
                    tv.setTextColor(Color.parseColor("#EF4444"))
                }
                stepNum == activeStep && stepNum == 3 && attackHighlight -> {
                    tv.setBackgroundResource(R.drawable.tile_attack_bg)
                    tv.setTextColor(Color.parseColor("#F59E0B"))
                }
                stepNum == activeStep -> {
                    tv.setBackgroundResource(R.drawable.tile_ok_bg)
                    tv.setTextColor(Color.parseColor("#10B981"))
                }
                stepNum < activeStep -> {
                    tv.setBackgroundResource(R.drawable.pill_bg)
                    tv.setTextColor(Color.parseColor("#CBD5E1"))
                }
                else -> {
                    tv.setBackgroundResource(R.drawable.pill_bg)
                    tv.setTextColor(Color.parseColor("#64748B"))
                }
            }
        }
    }

    private fun renderDisplayUi(d: DisplayFrameData) {
        val armedFromLap = (d.bannerFlags and Protocol.BANNER_ARMED) != 0
        val sinceTapMs = SystemClock.elapsedRealtime() - lastArmTapMs
        if (armedFromLap != armedUi && sinceTapMs > 700L) {
            armedUi = armedFromLap
            if (armedUi && !hasNeutral) {
                lastRawSample?.let { s ->
                    neutralPitchDeg = s.pitchDeg
                    neutralRollDeg = s.rollDeg
                    hasNeutral = true
                }
            } else if (!armedUi) {
                hasNeutral = false
            }
            updateArmButton()
        }

        val attackActive = (d.bannerFlags and Protocol.BANNER_ATTACK_ACTIVE) != 0
        val hijacked = (d.bannerFlags and Protocol.BANNER_HIJACKED) != 0
        val rejected = (d.bannerFlags and Protocol.BANNER_REJECTED) != 0
        val breach = (d.bannerFlags and Protocol.BANNER_SAFETY_BREACH) != 0

        // Perceived ledger values
        val percP = if (hasNeutral) d.perceivedPitchDeg - neutralPitchDeg else d.perceivedPitchDeg
        val percR = if (hasNeutral) wrapDeg(d.perceivedRollDeg - neutralRollDeg) else d.perceivedRollDeg
        val raw = lastRawSample
        val handP = if (raw != null) (if (hasNeutral) raw.pitchDeg - neutralPitchDeg else raw.pitchDeg) else 0f
        val handR = if (raw != null) (if (hasNeutral) wrapDeg(raw.rollDeg - neutralRollDeg) else raw.rollDeg) else 0f

        val rotDiverged = abs(handP - percP) > 5f || abs(handR - percR) > 5f
        tvPercRot.text = String.format(Locale.US, "%+5.1f° / %+5.1f°", percP, percR)
        tvPercRot.setTextColor(Color.parseColor(if (rotDiverged) "#F59E0B" else "#F1F5F9"))

        tvPercCmd.text = String.format(Locale.US, "(%+.1f,%+.1f) · %+.0f°", d.cmdVx, d.cmdVy, d.cmdEquivPitchDeg)
        tvPercCmd.setTextColor(
            Color.parseColor(
                when {
                    hijacked && attackActive -> "#EF4444"
                    rejected && attackActive -> "#10B981"
                    else -> "#F1F5F9"
                }
            )
        )
        tvPercAccel.text = String.format(Locale.US, "%+.1f,%+.1f,%+.1f", d.perceivedAx, d.perceivedAy, d.perceivedAz)
        tvPercGyro.text = String.format(Locale.US, "%+.2f,%+.2f,%+.2f", d.perceivedGx, d.perceivedGy, d.perceivedGz)

        tvSimGnss.text = String.format(
            Locale.US,
            "GNSS [SIM]: %.4f, %.4f · %.0fm",
            d.simLat, d.simLon, d.simAltM
        )
        val safeStr = if (d.safetyCode == Protocol.SAFETY_BREACH) "BREACH" else "SAFE"
        val outStr = Protocol.outcomeName(d.outcomeCode)
        tvDefenseStatus.text = "DEF: ${Protocol.defenseStateName(d.defenseState)} · $safeStr"
        tvDefenseStatus.setTextColor(Color.parseColor(if (breach) "#EF4444" else "#10B981"))
        tvActBadge.text = Protocol.actName(d.actCode)

        // Update both dials
        refreshReticle(handP, handR, d)
        compassArrow.bearingDeg = d.arrowBearingDeg
        val distText = if (attackActive && d.actCode == Protocol.ACT_REPLAY) {
            String.format(Locale.US, "GOAL %+.0f° · Δ%.1fs", d.arrowBearingDeg, d.deltaS)
        } else if (d.instructionCode == 2) {
            String.format(Locale.US, "GOAL %+.0f° · REC %.1fs", d.arrowBearingDeg, d.deltaS)
        } else {
            String.format(Locale.US, "GOAL %+.0f° · %.0f m", d.arrowBearingDeg, d.deltaS)
        }
        tvArrowDeg.text = distText
        compassArrow.accentColor = when {
            breach -> Color.parseColor("#EF4444")
            hijacked && attackActive -> Color.parseColor("#EF4444")
            attackActive && !rejected -> Color.parseColor("#F59E0B")
            else -> Color.parseColor("#38BDF8")
        }

        // Update 4-step stepper
        val stepNum = when {
            d.outcomeCode != Protocol.OUTCOME_IN_PROGRESS -> 4
            attackActive || d.defenseState == Protocol.DEF_CONFIRMED -> 3
            armedFromLap -> 2
            else -> 1
        }
        updateStepper(stepNum, attackHighlight = attackActive && !rejected, danger = hijacked && attackActive)

        // Banner, card surface, and live equation
        val (bannerText, bannerColor, captionText, cardBg) = when {
            d.outcomeCode != Protocol.OUTCOME_IN_PROGRESS -> Quad(
                "OUTCOME: $outStr · $safeStr [SIMULATED]",
                if (breach) "#EF4444" else "#10B981",
                String.format(Locale.US, "t=%.1fs · %s · Safety: %s [SIMULATED]", d.simTMs / 1000.0, outStr, safeStr),
                if (breach) R.drawable.tile_danger_bg else R.drawable.tile_ok_bg
            )
            attackActive && d.actCode == Protocol.ACT_REPLAY -> Quad(
                "ACT 1 · SIMULATED REPLAY LIVE",
                "#F59E0B",
                String.format(Locale.US, "perceived(t) = raw(t - delta)  ·  delta = %.2f s", d.deltaS),
                R.drawable.tile_attack_bg
            )
            attackActive && hijacked -> Quad(
                "ACT 2 · CONTROLS HIJACKED (AUTH OFF)",
                "#EF4444",
                String.format(
                    Locale.US,
                    "forged v=(%+.1f,%+.1f) m/s · equiv tilt (%+.0f°,%+.0f°) · auth=OFF",
                    d.cmdVx, d.cmdVy, d.cmdEquivPitchDeg, d.cmdEquivRollDeg
                ),
                R.drawable.tile_danger_bg
            )
            attackActive && rejected -> Quad(
                "ACT 2 · FORGED CMD BLOCKED (AUTH ON)",
                "#10B981",
                String.format(Locale.US, "forged frame rejected · obeying phone v=(%+.1f,%+.1f) m/s", d.cmdVx, d.cmdVy),
                R.drawable.tile_ok_bg
            )
            d.defenseState == Protocol.DEF_THREAT_ID -> Quad(
                "THREAT_ID · DEFENSE ENGAGING",
                "#38BDF8",
                String.format(Locale.US, "Inside 210 m zone (%.0f m left) — gate checking...", d.deltaS),
                R.drawable.tile_bg
            )
            d.instructionCode == 2 -> Quad(
                "STEP 2 · RECORDING LEFT BANK",
                "#38BDF8",
                String.format(Locale.US, "Bank LEFT & hold: %.1f / 3.5 s captured", d.deltaS),
                R.drawable.tile_bg
            )
            armedFromLap -> Quad(
                "STEP 2 · FLY TOWARD FACILITY",
                "#38BDF8",
                String.format(Locale.US, "%.0f m to target · defense triggers at 210 m", d.deltaS),
                R.drawable.tile_bg
            )
            else -> Quad(
                "STEP 1 · READY TO ARM",
                "#10B981",
                String.format(Locale.US, "Hold phone comfortably & tap ARM (%.0f m to target)", d.deltaS),
                R.drawable.tile_bg
            )
        }

        tvAttackBanner.text = bannerText
        tvAttackBanner.setTextColor(Color.parseColor(bannerColor))
        tvMathCaption.text = captionText
        tvMathCaption.setTextColor(Color.parseColor(bannerColor))
        tvInstruction.text = Protocol.INSTRUCTION_TEXT[d.instructionCode]
            ?: "Follow the arrow toward the facility."
        panelGuidance.setBackgroundResource(cardBg)
    }

    private data class Quad<A, B, C, D>(val a: A, val b: B, val c: C, val d: D)

    companion object {
        private const val REQ_BLE_PERMS = 1001
    }
}
