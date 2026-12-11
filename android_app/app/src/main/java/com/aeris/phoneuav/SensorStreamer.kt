package com.aeris.phoneuav

import android.content.Context
import android.hardware.Sensor
import android.hardware.SensorEvent
import android.hardware.SensorEventListener
import android.hardware.SensorManager
import android.os.BatteryManager
import android.os.Handler
import android.os.Looper
import android.os.SystemClock
import kotlin.math.asin
import kotlin.math.atan2
import kotlin.math.sqrt

/**
 * Streams real unmodified hardware sensor readings at ~25 Hz (40 ms period).
 *
 * Sensors:
 * - TYPE_ACCELEROMETER (m/s^2)
 * - TYPE_GYROSCOPE (rad/s)
 * - TYPE_GAME_ROTATION_VECTOR (preferred to avoid indoor magnetic jitter; falls back to TYPE_ROTATION_VECTOR)
 * - TYPE_MAGNETIC_FIELD (uT, display-only)
 *
 * Body-axis quaternion alignment to match AERIS `channel.py` / `pilot.py`:
 * Android portrait device frame has +X right, +Y top (forward), +Z out of screen.
 * Aerospace/AERIS body frame has +x forward (+Y_and), +y left (-X_and), +z up (+Z_and):
 *   q_body = (w_and, y_and, -x_and, z_and)
 * -> tilting top of phone DOWN produces +pitch (fly forward),
 * -> rolling right edge DOWN produces +roll (bank right),
 * -> turning phone CCW produces +azimuth.
 */
class SensorStreamer(
    private val context: Context,
    private val onSample: (SensorSample) -> Unit
) : SensorEventListener {

    private val sensorManager = context.getSystemService(Context.SENSOR_SERVICE) as SensorManager
    private val batteryManager = context.getSystemService(Context.BATTERY_SERVICE) as? BatteryManager
    private val handler = Handler(Looper.getMainLooper())

    @Volatile private var ax = 0f
    @Volatile private var ay = 0f
    @Volatile private var az = 9.81f
    @Volatile private var gx = 0f
    @Volatile private var gy = 0f
    @Volatile private var gz = 0f
    @Volatile private var mx = 0f
    @Volatile private var my = 0f
    @Volatile private var mz = 0f
    @Volatile private var qw = 1f
    @Volatile private var qx = 0f
    @Volatile private var qy = 0f
    @Volatile private var qz = 0f

    private var seq = 0
    private var startElapsedMs = 0L
    private var running = false
    private var heldButtonFlag = 0
    private var heldButtonFramesLeft = 0
    @Volatile var heldClimb = false
    @Volatile var heldDescend = false
    var rotationSensorLabel: String = "NONE"
        private set

    private val tickRunnable = object : Runnable {
        override fun run() {
            if (!running) return
            emitSample()
            handler.postDelayed(this, 40L) // 25 Hz
        }
    }

    fun start() {
        if (running) return
        running = true
        seq = 0
        startElapsedMs = SystemClock.elapsedRealtime()

        val accel = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER)
        val gyro = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE)
        val gameRot = sensorManager.getDefaultSensor(Sensor.TYPE_GAME_ROTATION_VECTOR)
        val rot = gameRot ?: sensorManager.getDefaultSensor(Sensor.TYPE_ROTATION_VECTOR)
        val mag = sensorManager.getDefaultSensor(Sensor.TYPE_MAGNETIC_FIELD)

        rotationSensorLabel = when {
            gameRot != null -> "GAME_ROTATION_VECTOR"
            rot != null -> "ROTATION_VECTOR"
            else -> "UNAVAILABLE"
        }

        val periodUs = 20_000 // ~50 Hz internal sensor rate for clean 25 Hz sampling
        accel?.let { sensorManager.registerListener(this, it, periodUs) }
        gyro?.let { sensorManager.registerListener(this, it, periodUs) }
        rot?.let { sensorManager.registerListener(this, it, periodUs) }
        mag?.let { sensorManager.registerListener(this, it, SensorManager.SENSOR_DELAY_UI) }

        handler.post(tickRunnable)
    }

    fun stop() {
        if (!running) return
        running = false
        handler.removeCallbacks(tickRunnable)
        sensorManager.unregisterListener(this)
    }

    /** Hold ARM / DISARM / RESET flag for 5 consecutive frames (~200 ms) so BLE never drops a tap. */
    fun triggerButton(flag: Int, repeatFrames: Int = 5) {
        synchronized(this) {
            heldButtonFlag = flag
            heldButtonFramesLeft = repeatFrames.coerceAtLeast(1)
        }
    }

    override fun onSensorChanged(event: SensorEvent) {
        when (event.sensor.type) {
            Sensor.TYPE_ACCELEROMETER -> {
                ax = event.values[0]
                ay = event.values[1]
                az = event.values[2]
            }
            Sensor.TYPE_GYROSCOPE -> {
                gx = event.values[0]
                gy = event.values[1]
                gz = event.values[2]
            }
            Sensor.TYPE_MAGNETIC_FIELD -> {
                mx = event.values[0]
                my = event.values[1]
                mz = event.values[2]
            }
            Sensor.TYPE_GAME_ROTATION_VECTOR, Sensor.TYPE_ROTATION_VECTOR -> {
                val q = FloatArray(4)
                SensorManager.getQuaternionFromVector(q, event.values)
                // Remap Android device axes (+X right, +Y top, +Z out) -> AERIS body axes (+x fwd, +y left, +z up)
                val w = q[0]
                val xBody = q[2]
                val yBody = -q[1]
                val zBody = q[3]
                val n = sqrt(w * w + xBody * xBody + yBody * yBody + zBody * zBody)
                if (n > 1e-5f) {
                    qw = w / n
                    qx = xBody / n
                    qy = yBody / n
                    qz = zBody / n
                }
            }
        }
    }

    override fun onAccuracyChanged(sensor: Sensor?, accuracy: Int) = Unit

    private fun emitSample() {
        seq += 1
        val tMs = (SystemClock.elapsedRealtime() - startElapsedMs).coerceAtLeast(0L).toInt()
        val oneShot = synchronized(this) {
            if (heldButtonFramesLeft > 0) {
                heldButtonFramesLeft -= 1
                val f = heldButtonFlag
                if (heldButtonFramesLeft == 0) heldButtonFlag = 0
                f
            } else {
                0
            }
        }
        var btn = oneShot
        if (heldClimb) btn = btn or Protocol.BTN_CLIMB
        if (heldDescend) btn = btn or Protocol.BTN_DESCEND

        val (azDeg, piDeg, roDeg) = quatToEulerDeg(qw, qx, qy, qz)
        val battery = batteryManager?.getIntProperty(BatteryManager.BATTERY_PROPERTY_CAPACITY)
            ?.takeIf { it in 0..100 } ?: 100

        onSample(
            SensorSample(
                seq = seq,
                tMs = tMs,
                ax = ax, ay = ay, az = az,
                gx = gx, gy = gy, gz = gz,
                qw = qw, qx = qx, qy = qy, qz = qz,
                mx = mx, my = my, mz = mz,
                azimuthDeg = azDeg, pitchDeg = piDeg, rollDeg = roDeg,
                batteryPct = battery,
                buttonFlags = btn
            )
        )
    }

    companion object {
        /** Matches `anti_drone/phone_bridge/channel.py:quat_to_euler_deg` verbatim. */
        fun quatToEulerDeg(w: Float, x: Float, y: Float, z: Float): Triple<Float, Float, Float> {
            val sinrCosp = 2.0 * (w * x + y * z)
            val cosrCosp = 1.0 - 2.0 * (x * x + y * y)
            val roll = Math.toDegrees(atan2(sinrCosp, cosrCosp)).toFloat()

            val sinp = (2.0 * (w * y - z * x)).coerceIn(-1.0, 1.0)
            val pitch = Math.toDegrees(asin(sinp)).toFloat()

            val sinyCosp = 2.0 * (w * z + x * y)
            val cosyCosp = 1.0 - 2.0 * (y * y + z * z)
            var azimuth = Math.toDegrees(atan2(sinyCosp, cosyCosp)).toFloat() % 360f
            if (azimuth < 0f) azimuth += 360f
            return Triple(azimuth, pitch, roll)
        }
    }
}
