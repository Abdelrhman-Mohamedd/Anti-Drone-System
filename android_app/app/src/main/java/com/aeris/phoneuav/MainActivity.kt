package com.aeris.phoneuav

import android.Manifest
import android.app.Activity
import android.content.pm.PackageManager
import android.content.res.ColorStateList
import android.graphics.Color
import android.graphics.drawable.GradientDrawable
import android.os.Build
import android.os.Bundle
import android.os.SystemClock
import android.view.KeyEvent
import android.view.View
import android.view.WindowInsetsController
import android.view.WindowManager
import android.widget.Button
import android.widget.EditText
import android.widget.LinearLayout
import android.widget.ProgressBar
import android.widget.ScrollView
import android.widget.TextView
import java.util.Locale
import kotlin.math.abs

/**
 * AERIS Phone-as-UAV precision flight-instrument & cyberattack showcase console.
 *
 * Plain Android Views (no Compose) with instant Dark / Light mode toggle:
 * - FLAG_KEEP_SCREEN_ON for stage demos.
 * - Calibrated Cockpit Obsidian (Dark) & Daylight Telemetry Paper (Light) themes
 *   switched instantaneously without reconnecting BLE or losing ARM state.
 * - Precision TiltCompareView + HSI CompassArrowView + 4-step hairline track +
 *   live left-bank recording progress bar + unified RAW vs. PERCEIVED ledger.
 */
class MainActivity : Activity() {

    private enum class Mode { AUTO, BLE, USB_WS }

    private data class Palette(
        val bgRoot: Int,
        val bgCard: Int,
        val bgRecessed: Int,
        val border: Int,
        val divider: Int,
        val textPrimary: Int,
        val textSecondary: Int,
        val textMuted: Int,
        val accentSky: Int,
        val accentGreen: Int,
        val accentAmber: Int,
        val accentRed: Int,
        val bgAttack: Int,
        val bgDanger: Int,
        val bgOk: Int,
        val armFill: Int,
        val armText: Int,
        val btnNeutralFill: Int
    )

    private val darkPalette = Palette(
        bgRoot = Color.parseColor("#0B0D10"),
        bgCard = Color.parseColor("#13171E"),
        bgRecessed = Color.parseColor("#0D1016"),
        border = Color.parseColor("#222934"),
        divider = Color.parseColor("#1D2430"),
        textPrimary = Color.parseColor("#F4F6F9"),
        textSecondary = Color.parseColor("#CBD5E1"),
        textMuted = Color.parseColor("#7B8797"),
        accentSky = Color.parseColor("#38BDF8"),
        accentGreen = Color.parseColor("#10B981"),
        accentAmber = Color.parseColor("#F59E0B"),
        accentRed = Color.parseColor("#EF4444"),
        bgAttack = Color.parseColor("#23170A"),
        bgDanger = Color.parseColor("#250F13"),
        bgOk = Color.parseColor("#0D2118"),
        armFill = Color.parseColor("#0F3B2B"),
        armText = Color.parseColor("#ECFDF5"),
        btnNeutralFill = Color.parseColor("#181E27")
    )

    private val lightPalette = Palette(
        bgRoot = Color.parseColor("#F2F4F7"),
        bgCard = Color.parseColor("#FFFFFF"),
        bgRecessed = Color.parseColor("#EBEEF3"),
        border = Color.parseColor("#DCE1E9"),
        divider = Color.parseColor("#E6EAF0"),
        textPrimary = Color.parseColor("#0F172A"),
        textSecondary = Color.parseColor("#334155"),
        textMuted = Color.parseColor("#64748B"),
        accentSky = Color.parseColor("#0284C7"),
        accentGreen = Color.parseColor("#059669"),
        accentAmber = Color.parseColor("#D97706"),
        accentRed = Color.parseColor("#DC2626"),
        bgAttack = Color.parseColor("#FFFBEB"),
        bgDanger = Color.parseColor("#FEF2F2"),
        bgOk = Color.parseColor("#ECFDF5"),
        armFill = Color.parseColor("#059669"),
        armText = Color.parseColor("#FFFFFF"),
        btnNeutralFill = Color.parseColor("#FFFFFF")
    )

    private var isLightMode = false
    private val pal: Palette get() = if (isLightMode) lightPalette else darkPalette

    private var activeMode = Mode.AUTO
    private var armedUi = false
    private var lastArmTapMs = 0L
    private var setupUserToggled = false
    private var neutralPitchDeg = 0f
    private var neutralRollDeg = 0f
    private var hasNeutral = false

    private var lastRawSample: SensorSample? = null
    private var lastDisplay: DisplayFrameData? = null
    private var currentMtu = 23
    private var bleConnected = false
    private var usbConnected = false
    private var isConnected = false
    private var lastBleStatus = "BLE Waiting..."
    private var lastUsbStatus = "USB WS Waiting..."
    private var txCount = 0
    private var rxDisplayCount = 0
    private var helloAckText = "WAIT"

    private lateinit var sensorStreamer: SensorStreamer
    private lateinit var bleTransport: BleGattServerTransport
    private lateinit var usbTransport: UsbWsTransport

    private lateinit var rootScroll: ScrollView
    private lateinit var tvBrand: TextView
    private lateinit var tvSimPill: TextView
    private lateinit var tvConnBadge: TextView
    private lateinit var btnTheme: Button
    private lateinit var btnToggleSetup: Button
    private lateinit var panelSetup: LinearLayout
    private lateinit var tvBleIdentity: TextView
    private lateinit var btnModeBle: Button
    private lateinit var btnModeUsb: Button
    private lateinit var etToken: EditText
    private lateinit var btnReconnect: Button
    private lateinit var stepBar1: View
    private lateinit var stepBar2: View
    private lateinit var stepBar3: View
    private lateinit var stepBar4: View
    private lateinit var step1: TextView
    private lateinit var step2: TextView
    private lateinit var step3: TextView
    private lateinit var step4: TextView
    private lateinit var panelGuidance: LinearLayout
    private lateinit var tvAttackBanner: TextView
    private lateinit var tvActBadge: TextView
    private lateinit var tiltCompareView: TiltCompareView
    private lateinit var tvReticleCaption: TextView
    private lateinit var compassArrow: CompassArrowView
    private lateinit var tvArrowDeg: TextView
    private lateinit var tvInstruction: TextView
    private lateinit var pbRecordBank: ProgressBar
    private lateinit var tvMathCaption: TextView
    private lateinit var btnArm: Button
    private lateinit var btnResetAct: Button
    private lateinit var panelLedger: LinearLayout
    private lateinit var tvColChannel: TextView
    private lateinit var tvColRaw: TextView
    private lateinit var tvColPerc: TextView
    private lateinit var tvLblTilt: TextView
    private lateinit var tvLblCmd: TextView
    private lateinit var tvLblAccel: TextView
    private lateinit var tvLblGyro: TextView
    private lateinit var dividers: List<View>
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

        isLightMode = getSharedPreferences("aeris_ui", MODE_PRIVATE).getBoolean("light_mode", false)
        bindViews()

        bleTransport = BleGattServerTransport(
            context = this,
            onStatus = { connected, text, mtu ->
                currentMtu = mtu
                bleConnected = connected
                lastBleStatus = text
                runOnUiThread { refreshConnectionUi() }
            },
            onIncoming = { frame -> handleIncoming(frame) }
        )

        usbTransport = UsbWsTransport(
            onStatus = { connected, text ->
                usbConnected = connected
                lastUsbStatus = text
                runOnUiThread { refreshConnectionUi() }
            },
            onIncoming = { frame -> handleIncoming(frame) }
        )

        sensorStreamer = SensorStreamer(this) { sample ->
            lastRawSample = sample
            txCount += 1
            when {
                usbConnected -> usbTransport.sendSensorSample(sample)
                bleConnected -> bleTransport.sendSensorSample(sample)
            }
            if (txCount % 2 == 0) {
                renderRawUi(sample)
            }
        }

        btnTheme.setOnClickListener {
            isLightMode = !isLightMode
            getSharedPreferences("aeris_ui", MODE_PRIVATE).edit().putBoolean("light_mode", isLightMode).apply()
            applyFullTheme()
        }
        btnToggleSetup.setOnClickListener {
            setupUserToggled = true
            panelSetup.visibility = if (panelSetup.visibility == View.VISIBLE) View.GONE else View.VISIBLE
        }
        btnModeBle.setOnClickListener { switchMode(Mode.BLE) }
        btnModeUsb.setOnClickListener { switchMode(Mode.USB_WS) }
        btnReconnect.setOnClickListener {
            activeMode = Mode.AUTO
            updateModeButtons()
            ensurePermissionsAndStart()
        }
        btnArm.setOnClickListener { toggleArm() }
        btnResetAct.setOnClickListener {
            armedUi = false
            hasNeutral = false
            lastArmTapMs = SystemClock.elapsedRealtime()
            updateArmButton()
            sensorStreamer.triggerButton(Protocol.BTN_RESET_ACT)
        }

        applyFullTheme()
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
        rootScroll = findViewById(R.id.rootScroll)
        tvBrand = findViewById(R.id.tvBrand)
        tvSimPill = findViewById(R.id.tvSimPill)
        tvConnBadge = findViewById(R.id.tvConnBadge)
        btnTheme = findViewById(R.id.btnTheme)
        btnToggleSetup = findViewById(R.id.btnToggleSetup)
        panelSetup = findViewById(R.id.panelSetup)
        tvBleIdentity = findViewById(R.id.tvBleIdentity)
        btnModeBle = findViewById(R.id.btnModeBle)
        btnModeUsb = findViewById(R.id.btnModeUsb)
        etToken = findViewById(R.id.etToken)
        btnReconnect = findViewById(R.id.btnReconnect)
        stepBar1 = findViewById(R.id.stepBar1)
        stepBar2 = findViewById(R.id.stepBar2)
        stepBar3 = findViewById(R.id.stepBar3)
        stepBar4 = findViewById(R.id.stepBar4)
        step1 = findViewById(R.id.step1)
        step2 = findViewById(R.id.step2)
        step3 = findViewById(R.id.step3)
        step4 = findViewById(R.id.step4)
        panelGuidance = findViewById(R.id.panelGuidance)
        tvAttackBanner = findViewById(R.id.tvAttackBanner)
        tvActBadge = findViewById(R.id.tvActBadge)
        tiltCompareView = findViewById(R.id.tiltCompareView)
        tvReticleCaption = findViewById(R.id.tvReticleCaption)
        compassArrow = findViewById(R.id.compassArrow)
        tvArrowDeg = findViewById(R.id.tvArrowDeg)
        tvInstruction = findViewById(R.id.tvInstruction)
        pbRecordBank = findViewById(R.id.pbRecordBank)
        tvMathCaption = findViewById(R.id.tvMathCaption)
        btnArm = findViewById(R.id.btnArm)
        btnResetAct = findViewById(R.id.btnResetAct)
        panelLedger = findViewById(R.id.panelLedger)
        tvColChannel = findViewById(R.id.tvColChannel)
        tvColRaw = findViewById(R.id.tvColRaw)
        tvColPerc = findViewById(R.id.tvColPerc)
        tvLblTilt = findViewById(R.id.tvLblTilt)
        tvLblCmd = findViewById(R.id.tvLblCmd)
        tvLblAccel = findViewById(R.id.tvLblAccel)
        tvLblGyro = findViewById(R.id.tvLblGyro)
        dividers = listOf(
            findViewById(R.id.div1),
            findViewById(R.id.div2),
            findViewById(R.id.div3),
            findViewById(R.id.div4),
            findViewById(R.id.div5)
        )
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

    private fun dp(value: Float): Float = value * resources.displayMetrics.density

    private fun makeBox(fill: Int, stroke: Int, radiusDp: Float = 12f, strokeDp: Float = 1f): GradientDrawable {
        return GradientDrawable().apply {
            shape = GradientDrawable.RECTANGLE
            cornerRadius = dp(radiusDp)
            setColor(fill)
            setStroke(dp(strokeDp).toInt().coerceAtLeast(1), stroke)
        }
    }

    private fun applyFullTheme() {
        val p = pal
        rootScroll.setBackgroundColor(p.bgRoot)
        window.statusBarColor = p.bgRoot
        window.navigationBarColor = p.bgRoot
        if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.R) {
            val mask = WindowInsetsController.APPEARANCE_LIGHT_STATUS_BARS or
                WindowInsetsController.APPEARANCE_LIGHT_NAVIGATION_BARS
            window.insetsController?.setSystemBarsAppearance(if (isLightMode) mask else 0, mask)
        }

        tvBrand.setTextColor(p.textPrimary)
        tvSimPill.background = makeBox(p.bgRecessed, p.border, 6f)
        tvSimPill.setTextColor(p.textMuted)
        tvConnBadge.background = makeBox(p.bgCard, p.border, 8f)
        tvConnBadge.setTextColor(if (isConnected) p.accentGreen else p.accentAmber)

        btnTheme.text = if (isLightMode) "Dark" else "Light"
        btnTheme.background = makeBox(p.btnNeutralFill, p.border, 8f)
        btnTheme.setTextColor(p.textSecondary)
        btnToggleSetup.background = makeBox(p.btnNeutralFill, p.border, 8f)
        btnToggleSetup.setTextColor(p.textSecondary)

        panelSetup.background = makeBox(p.bgCard, p.border, 14f)
        tvBleIdentity.setTextColor(p.textMuted)
        etToken.background = makeBox(p.bgRecessed, p.border, 8f)
        etToken.setTextColor(p.textPrimary)
        etToken.setHintTextColor(p.textMuted)
        btnReconnect.background = makeBox(p.btnNeutralFill, p.border, 8f)
        btnReconnect.setTextColor(p.accentSky)

        panelLedger.background = makeBox(p.bgCard, p.border, 14f)
        tvColChannel.setTextColor(p.textMuted)
        tvColRaw.setTextColor(p.accentGreen)
        tvColPerc.setTextColor(p.accentAmber)
        for (lbl in listOf(tvLblTilt, tvLblCmd, tvLblAccel, tvLblGyro, tvReticleCaption, tvRawMag)) {
            lbl.setTextColor(p.textMuted)
        }
        for (d in dividers) d.setBackgroundColor(p.divider)
        tvRawRot.setTextColor(p.textPrimary)
        tvRawCmd.setTextColor(p.textSecondary)
        tvRawAccel.setTextColor(p.textSecondary)
        tvRawGyro.setTextColor(p.textSecondary)
        tvPercAccel.setTextColor(p.textSecondary)
        tvPercGyro.setTextColor(p.textSecondary)
        tvSimGnss.setTextColor(p.accentSky)

        tvActBadge.background = makeBox(p.bgRecessed, p.border, 6f)
        tvActBadge.setTextColor(p.textMuted)
        tvInstruction.setTextColor(p.textPrimary)
        tvMathCaption.background = makeBox(p.bgRecessed, p.border, 8f)
        pbRecordBank.progressTintList = ColorStateList.valueOf(p.accentSky)
        pbRecordBank.progressBackgroundTintList = ColorStateList.valueOf(p.border)

        btnResetAct.background = makeBox(p.btnNeutralFill, p.border, 12f)
        btnResetAct.setTextColor(p.textSecondary)

        tiltCompareView.applyTheme(isLightMode)
        compassArrow.applyTheme(isLightMode)
        updateModeButtons()
        updateArmButton()

        val d = lastDisplay
        if (d != null) {
            renderDisplayUi(d)
        } else {
            panelGuidance.background = makeBox(p.bgCard, p.border, 16f)
            tvAttackBanner.setTextColor(p.accentGreen)
            tvMathCaption.setTextColor(p.accentAmber)
            tvArrowDeg.setTextColor(p.accentSky)
            tvPercRot.setTextColor(p.textPrimary)
            tvPercCmd.setTextColor(p.textPrimary)
            tvDefenseStatus.setTextColor(p.accentGreen)
            updateStepper(activeStep = 1, attackHighlight = false, danger = false)
            lastRawSample?.let { renderRawUi(it) }
        }
    }

    private fun switchMode(newMode: Mode) {
        if (activeMode == newMode) return
        bleTransport.stop()
        usbTransport.stop()
        bleConnected = false
        usbConnected = false
        activeMode = newMode
        helloAckText = "WAIT"
        updateModeButtons()
        if (activeMode == Mode.BLE || activeMode == Mode.AUTO) {
            ensurePermissionsAndStart()
        } else {
            startActiveTransport()
        }
    }

    private fun updateModeButtons() {
        val p = pal
        when (activeMode) {
            Mode.AUTO -> {
                btnModeBle.background = makeBox(p.bgOk, p.accentGreen, 8f, 1.2f)
                btnModeBle.setTextColor(p.accentGreen)
                btnModeUsb.background = makeBox(p.bgOk, p.accentGreen, 8f, 1.2f)
                btnModeUsb.setTextColor(p.accentGreen)
            }
            Mode.BLE -> {
                btnModeBle.background = makeBox(p.armFill, p.accentGreen, 8f, 1.5f)
                btnModeBle.setTextColor(p.armText)
                btnModeUsb.background = makeBox(p.btnNeutralFill, p.border, 8f)
                btnModeUsb.setTextColor(p.textSecondary)
            }
            Mode.USB_WS -> {
                btnModeUsb.background = makeBox(p.armFill, p.accentGreen, 8f, 1.5f)
                btnModeUsb.setTextColor(p.armText)
                btnModeBle.background = makeBox(p.btnNeutralFill, p.border, 8f)
                btnModeBle.setTextColor(p.textSecondary)
            }
        }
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
        val p = pal
        if (armedUi) {
            btnArm.text = "Disarm Flight"
            btnArm.background = makeBox(p.bgAttack, p.accentAmber, 12f, 1.5f)
            btnArm.setTextColor(p.accentAmber)
        } else {
            btnArm.text = "Arm Flight"
            btnArm.background = makeBox(p.armFill, p.accentGreen, 12f, 1.5f)
            btnArm.setTextColor(p.armText)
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
        if ((activeMode == Mode.BLE || activeMode == Mode.AUTO) && !hasBlePermissions()) {
            // In AUTO mode, start USB WS immediately even while waiting on BLE permissions.
            if (activeMode == Mode.AUTO) {
                val token = etToken.text.toString().trim()
                usbTransport.start(bleTransport.adapterDisplayName(), token)
            }
            requestPermissions(requiredBlePermissions(), REQ_BLE_PERMS)
            refreshConnectionUi("Grant Nearby Devices for wireless BLE (USB auto-connect active)...")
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
                refreshConnectionUi("BLE permission denied — USB auto-connect still active")
            }
        }
    }

    private fun startActiveTransport() {
        helloAckText = "WAIT"
        val token = etToken.text.toString().trim()
        val devName = bleTransport.adapterDisplayName()
        when (activeMode) {
            Mode.AUTO -> {
                usbTransport.start(devName, token)
                if (hasBlePermissions()) {
                    bleTransport.start(devName, token)
                }
            }
            Mode.BLE -> {
                usbTransport.stop()
                usbConnected = false
                if (!hasBlePermissions()) {
                    ensurePermissionsAndStart()
                    return
                }
                bleTransport.start(devName, token)
            }
            Mode.USB_WS -> {
                bleTransport.stop()
                bleConnected = false
                usbTransport.start(devName, token)
            }
        }
        updateIdentityLine()
    }

    private fun updateIdentityLine() {
        val name = bleTransport.adapterDisplayName()
        val modeLabel = when {
            usbConnected -> "USB"
            bleConnected -> "BLE"
            activeMode == Mode.AUTO -> "AUTO"
            activeMode == Mode.BLE -> "BLE"
            else -> "USB"
        }
        tvBleIdentity.text = "Name: $name  ·  Link: $modeLabel  ·  MTU: $currentMtu  ·  Auth: $helloAckText"
    }

    private fun refreshConnectionUi(overrideStatus: String? = null) {
        val connected = usbConnected || bleConnected
        isConnected = connected
        val statusText = overrideStatus ?: when {
            usbConnected -> lastUsbStatus
            bleConnected -> lastBleStatus
            activeMode == Mode.AUTO -> "Auto-connecting (USB cable or wireless BLE)..."
            activeMode == Mode.BLE -> lastBleStatus
            else -> lastUsbStatus
        }
        updateConnectionUi(connected, statusText)
    }

    private fun updateConnectionUi(connected: Boolean, statusText: String) {
        val p = pal
        tvConnBadge.text = when {
            usbConnected -> "● USB WS"
            bleConnected -> "● BLE · ${currentMtu}B"
            else -> "● WAIT"
        }
        tvConnBadge.setTextColor(if (connected) p.accentGreen else p.accentAmber)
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
                        tvAttackBanner.setTextColor(pal.accentRed)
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
        val p = pal
        if (d == null) {
            tiltCompareView.updateState(handP, handR, handP, handR, p.accentSky, "STANDBY")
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
            hijacked && attackActive -> p.accentRed to "HIJACKED"
            attackActive && rejected -> p.accentGreen to "BLOCKED"
            attackActive && d.actCode == Protocol.ACT_REPLAY -> p.accentAmber to "REPLAY"
            diverged -> p.accentAmber to "DIVERGED"
            else -> p.accentSky to "SYNCED"
        }
        tiltCompareView.updateState(handP, handR, uavP, uavR, accent, label)
    }

    private fun updateStepper(activeStep: Int, attackHighlight: Boolean, danger: Boolean) {
        val p = pal
        val bars = listOf(stepBar1, stepBar2, stepBar3, stepBar4)
        val labels = listOf(step1, step2, step3, step4)
        for (i in 0 until 4) {
            val stepNum = i + 1
            val color = when {
                stepNum == activeStep && stepNum == 3 && danger -> p.accentRed
                stepNum == activeStep && stepNum == 3 && attackHighlight -> p.accentAmber
                stepNum == activeStep -> p.accentGreen
                stepNum < activeStep -> p.accentSky
                else -> p.border
            }
            val textColor = when {
                stepNum == activeStep -> color
                stepNum < activeStep -> p.textSecondary
                else -> p.textMuted
            }
            bars[i].setBackgroundColor(color)
            labels[i].setTextColor(textColor)
        }
    }

    private fun renderDisplayUi(d: DisplayFrameData) {
        val p = pal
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

        val percP = if (hasNeutral) d.perceivedPitchDeg - neutralPitchDeg else d.perceivedPitchDeg
        val percR = if (hasNeutral) wrapDeg(d.perceivedRollDeg - neutralRollDeg) else d.perceivedRollDeg
        val raw = lastRawSample
        val handP = if (raw != null) (if (hasNeutral) raw.pitchDeg - neutralPitchDeg else raw.pitchDeg) else 0f
        val handR = if (raw != null) (if (hasNeutral) wrapDeg(raw.rollDeg - neutralRollDeg) else raw.rollDeg) else 0f

        val rotDiverged = abs(handP - percP) > 5f || abs(handR - percR) > 5f
        tvPercRot.text = String.format(Locale.US, "%+5.1f° / %+5.1f°", percP, percR)
        tvPercRot.setTextColor(if (rotDiverged) p.accentAmber else p.textPrimary)

        tvPercCmd.text = String.format(Locale.US, "(%+.1f,%+.1f) · %+.0f°", d.cmdVx, d.cmdVy, d.cmdEquivPitchDeg)
        tvPercCmd.setTextColor(
            when {
                hijacked && attackActive -> p.accentRed
                rejected && attackActive -> p.accentGreen
                else -> p.textPrimary
            }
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
        tvDefenseStatus.setTextColor(if (breach) p.accentRed else p.accentGreen)
        tvActBadge.text = Protocol.actName(d.actCode)

        refreshReticle(handP, handR, d)
        compassArrow.bearingDeg = d.arrowBearingDeg
        tvArrowDeg.text = if (attackActive && d.actCode == Protocol.ACT_REPLAY) {
            String.format(Locale.US, "Goal %+.0f° · Δ%.1fs", d.arrowBearingDeg, d.deltaS)
        } else if (d.instructionCode == 2) {
            String.format(Locale.US, "Goal %+.0f° · %.1f/3.5s", d.arrowBearingDeg, d.deltaS)
        } else {
            String.format(Locale.US, "Goal %+.0f° · %.0f m", d.arrowBearingDeg, d.deltaS)
        }
        val arrowAccent = when {
            breach -> p.accentRed
            hijacked && attackActive -> p.accentRed
            attackActive && !rejected -> p.accentAmber
            else -> p.accentSky
        }
        compassArrow.accentColor = arrowAccent
        tvArrowDeg.setTextColor(arrowAccent)

        // Show live filling progress bar during Act 1 left-bank capture
        if (!attackActive && d.instructionCode == 2 && d.outcomeCode == Protocol.OUTCOME_IN_PROGRESS) {
            pbRecordBank.visibility = View.VISIBLE
            pbRecordBank.progress = ((d.deltaS / 3.5f) * 100f).toInt().coerceIn(0, 100)
        } else {
            pbRecordBank.visibility = View.GONE
        }

        val stepNum = when {
            d.outcomeCode != Protocol.OUTCOME_IN_PROGRESS -> 4
            attackActive || d.defenseState == Protocol.DEF_CONFIRMED -> 3
            armedFromLap -> 2
            else -> 1
        }
        updateStepper(stepNum, attackHighlight = attackActive && !rejected, danger = hijacked && attackActive)

        val (bannerText, bannerColor, captionText, cardBg) = when {
            d.outcomeCode != Protocol.OUTCOME_IN_PROGRESS -> Quad(
                "OUTCOME · $outStr · $safeStr [SIM]",
                if (breach) p.accentRed else p.accentGreen,
                String.format(Locale.US, "t=%.1fs · %s · Safety: %s [SIMULATED]", d.simTMs / 1000.0, outStr, safeStr),
                makeBox(if (breach) p.bgDanger else p.bgOk, if (breach) p.accentRed else p.accentGreen, 16f, 1.5f)
            )
            attackActive && d.actCode == Protocol.ACT_REPLAY -> Quad(
                "ACT 1 · SIMULATED REPLAY LIVE",
                p.accentAmber,
                String.format(Locale.US, "perceived(t) = raw(t - delta)  ·  delta = %.2f s", d.deltaS),
                makeBox(p.bgAttack, p.accentAmber, 16f, 1.5f)
            )
            attackActive && hijacked -> Quad(
                "ACT 2 · CONTROLS HIJACKED (AUTH OFF)",
                p.accentRed,
                String.format(
                    Locale.US,
                    "forged v=(%+.1f,%+.1f) m/s · equiv (%+.0f°,%+.0f°) · auth=OFF",
                    d.cmdVx, d.cmdVy, d.cmdEquivPitchDeg, d.cmdEquivRollDeg
                ),
                makeBox(p.bgDanger, p.accentRed, 16f, 1.5f)
            )
            attackActive && rejected -> Quad(
                "ACT 2 · FORGED CMD BLOCKED (AUTH ON)",
                p.accentGreen,
                String.format(Locale.US, "forged frame rejected · obeying phone v=(%+.1f,%+.1f) m/s", d.cmdVx, d.cmdVy),
                makeBox(p.bgOk, p.accentGreen, 16f, 1.5f)
            )
            d.defenseState == Protocol.DEF_THREAT_ID -> Quad(
                "THREAT_ID · DEFENSE ENGAGING",
                p.accentSky,
                String.format(Locale.US, "Inside 210 m zone (%.0f m left) — gate checking...", d.deltaS),
                makeBox(p.bgCard, p.accentSky, 16f, 1.5f)
            )
            d.instructionCode == 2 -> Quad(
                "STEP 2 · RECORDING LEFT BANK",
                p.accentSky,
                String.format(Locale.US, "Bank LEFT & hold: %.1f / 3.5 s captured", d.deltaS),
                makeBox(p.bgCard, p.border, 16f, 1f)
            )
            armedFromLap -> Quad(
                "STEP 2 · FLY TOWARD FACILITY",
                p.accentSky,
                String.format(Locale.US, "%.0f m to target · defense triggers at 210 m", d.deltaS),
                makeBox(p.bgCard, p.border, 16f, 1f)
            )
            else -> Quad(
                "STEP 1 · READY TO ARM",
                p.accentGreen,
                String.format(Locale.US, "Hold phone comfortably & tap Arm Flight (%.0f m)", d.deltaS),
                makeBox(p.bgCard, p.border, 16f, 1f)
            )
        }

        tvAttackBanner.text = bannerText
        tvAttackBanner.setTextColor(bannerColor)
        tvMathCaption.text = captionText
        tvMathCaption.setTextColor(bannerColor)
        tvInstruction.text = Protocol.INSTRUCTION_TEXT[d.instructionCode]
            ?: "Follow the arrow toward the facility."
        panelGuidance.background = cardBg
    }

    private data class Quad<A, B, C, D>(val a: A, val b: B, val c: C, val d: D)

    companion object {
        private const val REQ_BLE_PERMS = 1001
    }
}
