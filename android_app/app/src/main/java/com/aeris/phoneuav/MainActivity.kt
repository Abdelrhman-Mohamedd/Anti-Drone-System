package com.aeris.phoneuav

import android.Manifest
import android.app.Activity
import android.content.pm.PackageManager
import android.graphics.Color
import android.os.Build
import android.os.Bundle
import android.view.KeyEvent
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.TextView
import java.util.Locale
import kotlin.math.abs

/**
 * AERIS Phone-as-UAV single-activity sensor & showcase console.
 *
 * Dark Samsung-sensor-menu aesthetic (plain Android Views, zero Compose).
 * - Keeps screen awake (FLAG_KEEP_SCREEN_ON).
 * - Streams real hardware sensors (RAW) over BLE GATT server (primary) or USB WebSocket backup.
 * - Renders laptop-computed PERCEIVED values, [SIMULATED] GNSS, rotating guidance arrow,
 *   instruction text, and live attack math captions.
 */
class MainActivity : Activity() {

    private enum class Mode { BLE, USB_WS }

    private var activeMode = Mode.BLE
    private var armedUi = false
    private var lastArmTapMs = 0L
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
    private lateinit var tvBleIdentity: TextView
    private lateinit var btnModeBle: Button
    private lateinit var btnModeUsb: Button
    private lateinit var etToken: EditText
    private lateinit var btnReconnect: Button
    private lateinit var btnArm: Button
    private lateinit var btnResetAct: Button
    private lateinit var panelGuidance: LinearLayout
    private lateinit var compassArrow: CompassArrowView
    private lateinit var tvArrowDeg: TextView
    private lateinit var tvAttackBanner: TextView
    private lateinit var tvMathCaption: TextView
    private lateinit var tvInstruction: TextView
    private lateinit var tilePercRot: LinearLayout
    private lateinit var tilePercCmd: LinearLayout
    private lateinit var tvRawRot: TextView
    private lateinit var tvPercRot: TextView
    private lateinit var tvRawAccel: TextView
    private lateinit var tvPercAccel: TextView
    private lateinit var tvRawGyro: TextView
    private lateinit var tvPercGyro: TextView
    private lateinit var tvRawMag: TextView
    private lateinit var tvPercCmd: TextView
    private lateinit var tvSimGnss: TextView
    private lateinit var tvDefenseStatus: TextView

    override fun onCreate(savedInstanceState: Bundle?) {
        super.onCreate(savedInstanceState)
        window.addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON)
        setContentView(R.layout.activity_main)

        bindViews()

        bleTransport = BleGattServerTransport(
            context = this,
            onStatus = { connected, text, mtu ->
                currentMtu = mtu
                runOnUiThread {
                    updateConnectionUi(connected, text)
                }
            },
            onIncoming = { frame -> handleIncoming(frame) }
        )

        usbTransport = UsbWsTransport(
            onStatus = { connected, text ->
                runOnUiThread {
                    updateConnectionUi(connected, text)
                }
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

        btnModeBle.setOnClickListener { switchMode(Mode.BLE) }
        btnModeUsb.setOnClickListener { switchMode(Mode.USB_WS) }
        btnReconnect.setOnClickListener { startActiveTransport() }
        btnArm.setOnClickListener { toggleArm() }
        btnResetAct.setOnClickListener {
            armedUi = false
            updateArmButton()
            sensorStreamer.triggerButton(Protocol.BTN_RESET_ACT)
        }

        updateModeButtons()
        updateIdentityLine()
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
        tvBleIdentity = findViewById(R.id.tvBleIdentity)
        btnModeBle = findViewById(R.id.btnModeBle)
        btnModeUsb = findViewById(R.id.btnModeUsb)
        etToken = findViewById(R.id.etToken)
        btnReconnect = findViewById(R.id.btnReconnect)
        btnArm = findViewById(R.id.btnArm)
        btnResetAct = findViewById(R.id.btnResetAct)
        panelGuidance = findViewById(R.id.panelGuidance)
        compassArrow = findViewById(R.id.compassArrow)
        tvArrowDeg = findViewById(R.id.tvArrowDeg)
        tvAttackBanner = findViewById(R.id.tvAttackBanner)
        tvMathCaption = findViewById(R.id.tvMathCaption)
        tvInstruction = findViewById(R.id.tvInstruction)
        tilePercRot = findViewById(R.id.tilePercRot)
        tilePercCmd = findViewById(R.id.tilePercCmd)
        tvRawRot = findViewById(R.id.tvRawRot)
        tvPercRot = findViewById(R.id.tvPercRot)
        tvRawAccel = findViewById(R.id.tvRawAccel)
        tvPercAccel = findViewById(R.id.tvPercAccel)
        tvRawGyro = findViewById(R.id.tvRawGyro)
        tvPercGyro = findViewById(R.id.tvPercGyro)
        tvRawMag = findViewById(R.id.tvRawMag)
        tvPercCmd = findViewById(R.id.tvPercCmd)
        tvSimGnss = findViewById(R.id.tvSimGnss)
        tvDefenseStatus = findViewById(R.id.tvDefenseStatus)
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
        lastArmTapMs = android.os.SystemClock.elapsedRealtime()
        sensorStreamer.triggerButton(if (armedUi) Protocol.BTN_ARM else Protocol.BTN_DISARM)
        updateArmButton()
    }

    private fun updateArmButton() {
        if (armedUi) {
            btnArm.text = "DISARM (ARMED)"
            btnArm.setBackgroundResource(R.drawable.tile_attack_bg)
        } else {
            btnArm.text = "ARM (CAPTURE NEUTRAL)"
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
                updateConnectionUi(false, "BLE permission denied — allow Nearby Devices or use USB WS")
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
        val rotSrc = sensorStreamer.rotationSensorLabel
        tvBleIdentity.text = "BLE Name: $name  |  MTU: $currentMtu  |  Auth: $helloAckText  |  $rotSrc"
    }

    private fun updateConnectionUi(connected: Boolean, statusText: String) {
        tvConnBadge.text = if (connected) "LINK OK" else "WAIT"
        tvConnBadge.setTextColor(
            Color.parseColor(if (connected) "#22C55E" else "#F59E0B")
        )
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

    private fun renderRawUi(s: SensorSample) {
        tvRawRot.text = String.format(
            Locale.US,
            "Az: %6.1f°\nPi: %+6.1f°\nRo: %+6.1f°",
            s.azimuthDeg, s.pitchDeg, s.rollDeg
        )
        tvRawAccel.text = String.format(
            Locale.US,
            "X: %+6.2f\nY: %+6.2f\nZ: %+6.2f",
            s.ax, s.ay, s.az
        )
        tvRawGyro.text = String.format(
            Locale.US,
            "X: %+6.2f\nY: %+6.2f\nZ: %+6.2f",
            s.gx, s.gy, s.gz
        )
        tvRawMag.text = String.format(
            Locale.US,
            "X: %+6.1f\nY: %+6.1f\nZ: %+6.1f",
            s.mx, s.my, s.mz
        )
    }

    private fun renderDisplayUi(d: DisplayFrameData) {
        val armedFromLap = (d.bannerFlags and Protocol.BANNER_ARMED) != 0
        val sinceTapMs = android.os.SystemClock.elapsedRealtime() - lastArmTapMs
        if (armedFromLap != armedUi && sinceTapMs > 700L) {
            armedUi = armedFromLap
            updateArmButton()
        }

        // PERCEIVED sensor tiles
        tvPercRot.text = String.format(
            Locale.US,
            "Az: %6.1f°\nPi: %+6.1f°\nRo: %+6.1f°",
            d.perceivedAzimuthDeg, d.perceivedPitchDeg, d.perceivedRollDeg
        )
        tvPercAccel.text = String.format(
            Locale.US,
            "X: %+6.2f\nY: %+6.2f\nZ: %+6.2f",
            d.perceivedAx, d.perceivedAy, d.perceivedAz
        )
        tvPercGyro.text = String.format(
            Locale.US,
            "X: %+6.2f\nY: %+6.2f\nZ: %+6.2f",
            d.perceivedGx, d.perceivedGy, d.perceivedGz
        )
        tvPercCmd.text = String.format(
            Locale.US,
            "v:(%+.1f,%+.1f,%+.1f)\nEqP: %+5.1f°\nEqR: %+5.1f°",
            d.cmdVx, d.cmdVy, d.cmdVz, d.cmdEquivPitchDeg, d.cmdEquivRollDeg
        )
        tvSimGnss.text = String.format(
            Locale.US,
            "Lat: %.5f\nLon: %.5f\nAlt: %.1f m",
            d.simLat, d.simLon, d.simAltM
        )

        val safeStr = if (d.safetyCode == Protocol.SAFETY_BREACH) "BREACH" else "SAFE"
        val outStr = Protocol.outcomeName(d.outcomeCode)
        tvDefenseStatus.text = String.format(
            Locale.US,
            "%s\nDef: %s\nOut: %s | %s",
            Protocol.actName(d.actCode),
            Protocol.defenseStateName(d.defenseState),
            outStr,
            safeStr
        )

        // Highlight divergence between RAW and PERCEIVED
        val raw = lastRawSample
        val rotDiverged = raw != null && (
            abs(raw.pitchDeg - d.perceivedPitchDeg) > 5f ||
                abs(raw.rollDeg - d.perceivedRollDeg) > 5f
            )
        tilePercRot.setBackgroundResource(if (rotDiverged) R.drawable.tile_attack_bg else R.drawable.tile_bg)

        val attackActive = (d.bannerFlags and Protocol.BANNER_ATTACK_ACTIVE) != 0
        val hijacked = (d.bannerFlags and Protocol.BANNER_HIJACKED) != 0
        val rejected = (d.bannerFlags and Protocol.BANNER_REJECTED) != 0
        val breach = (d.bannerFlags and Protocol.BANNER_SAFETY_BREACH) != 0
        tilePercCmd.setBackgroundResource(if (hijacked) R.drawable.tile_attack_bg else R.drawable.tile_bg)

        // Rotating guidance arrow
        compassArrow.bearingDeg = d.arrowBearingDeg
        tvArrowDeg.text = String.format(Locale.US, "GOAL %+.0f°", d.arrowBearingDeg)
        val arrowCol = when {
            breach -> Color.parseColor("#EF4444")
            attackActive && !rejected -> Color.parseColor("#F59E0B")
            else -> Color.parseColor("#38BDF8")
        }
        compassArrow.accentColor = arrowCol

        // Guidance banner + live math caption + instruction text
        val (bannerText, bannerColor, captionText) = when {
            d.outcomeCode != Protocol.OUTCOME_IN_PROGRESS -> Triple(
                "OUTCOME: $outStr — $safeStr [SIMULATED]",
                if (breach) "#EF4444" else "#22C55E",
                "t=${d.simTMs / 1000.0}s | Outcome=$outStr | Safety=$safeStr [SIMULATED]"
            )
            attackActive && d.actCode == Protocol.ACT_REPLAY -> Triple(
                "SIMULATED REPLAY ATTACK",
                "#F59E0B",
                String.format(Locale.US, "perceived(t) = raw(t - delta), delta = %.2f s", d.deltaS)
            )
            attackActive && hijacked -> Triple(
                "SIMULATED UNAUTH CMD (auth=OFF)",
                "#F59E0B",
                String.format(
                    Locale.US,
                    "forged setpoint accepted: v=(%+.1f,%+.1f,%+.1f) m/s, equiv tilt (%+.1f,%+.1f)°, auth=OFF",
                    d.cmdVx, d.cmdVy, d.cmdVz, d.cmdEquivPitchDeg, d.cmdEquivRollDeg
                )
            )
            attackActive && rejected -> Triple(
                "FORGED CMD REJECTED (auth=ON)",
                "#22C55E",
                String.format(
                    Locale.US,
                    "forged cmd rejected; genuine v=(%+.1f,%+.1f,%+.1f) m/s, auth=ON",
                    d.cmdVx, d.cmdVy, d.cmdVz
                )
            )
            d.defenseState == Protocol.DEF_THREAT_ID -> Triple(
                "THREAT_ID RAISED [SIMULATED]",
                "#A78BFA",
                String.format(Locale.US, "Dist: %.0f m — UAV inside zone; defense checking gate.", d.deltaS)
            )
            d.instructionCode == 2 -> Triple(
                "BANK LEFT TO RECORD [SIMULATED]",
                "#38BDF8",
                String.format(Locale.US, "Recording left bank: %.1f / 3.5 s — tilt LEFT and hold!", d.deltaS)
            )
            else -> Triple(
                if (armedFromLap) "FLYING — ${Protocol.actName(d.actCode)} [SIM]" else "STANDBY [SIMULATED]",
                if (armedFromLap) "#38BDF8" else "#22C55E",
                if (armedFromLap) {
                    String.format(Locale.US, "Dist: %.0f m to facility | t=%.1f s | follow arrow", d.deltaS, d.simTMs / 1000.0)
                } else {
                    String.format(Locale.US, "Dist: %.0f m | Tap ARM when holding comfortably (%s)", d.deltaS, activeMode.name)
                }
            )
        }
        tvAttackBanner.text = bannerText
        tvAttackBanner.setTextColor(Color.parseColor(bannerColor))
        tvMathCaption.text = captionText
        tvInstruction.text = Protocol.INSTRUCTION_TEXT[d.instructionCode]
            ?: "Follow guidance arrow [SIMULATED]."
        panelGuidance.setBackgroundResource(
            if (attackActive && !rejected) R.drawable.tile_attack_bg else R.drawable.tile_bg
        )
    }

    companion object {
        private const val REQ_BLE_PERMS = 1001
    }
}
