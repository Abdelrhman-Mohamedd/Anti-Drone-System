package com.aeris.phoneuav

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.util.AttributeSet
import android.view.View
import kotlin.math.hypot
import kotlin.math.min

/**
 * Avionics-style 2D attitude reticle comparing RAW hand tilt (solid emerald dot)
 * against UAV PERCEIVED tilt / accepted command (hollow ring).
 *
 * When synced, both markers sit concentrically. During Replay or Unauthorized
 * Command (auth=OFF), the markers visibly separate with a dashed divergence vector
 * so anyone watching immediately sees the cyberattack effect in real time.
 */
class TiltCompareView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    var handPitchDeg: Float = 0f
    var handRollDeg: Float = 0f
    var uavPitchDeg: Float = 0f
    var uavRollDeg: Float = 0f
    var uavAccentColor: Int = Color.parseColor("#38BDF8")
    var statusLabel: String = "SYNCED"

    fun updateState(
        handPitch: Float,
        handRoll: Float,
        uavPitch: Float,
        uavRoll: Float,
        accent: Int,
        label: String
    ) {
        handPitchDeg = handPitch.coerceIn(-30f, 30f)
        handRollDeg = handRoll.coerceIn(-30f, 30f)
        uavPitchDeg = uavPitch.coerceIn(-30f, 30f)
        uavRollDeg = uavRoll.coerceIn(-30f, 30f)
        uavAccentColor = accent
        statusLabel = label
        invalidate()
    }

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#0C1016")
    }

    private val outerRingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        color = Color.parseColor("#26303E")
    }

    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#1D2530")
    }

    private val deadzonePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#334155")
        pathEffect = DashPathEffect(floatArrayOf(6f, 6f), 0f)
    }

    private val vectorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 3f
        pathEffect = DashPathEffect(floatArrayOf(8f, 6f), 0f)
    }

    private val uavRingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 4.5f
    }

    private val handDotPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#10B981")
    }

    private val handOutlinePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2f
        color = Color.parseColor("#090B0E")
    }

    private val axisTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#64748B")
        textAlign = Paint.Align.CENTER
        textSize = 22f
    }

    private val badgeTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textAlign = Paint.Align.CENTER
        textSize = 23f
        isFakeBoldText = true
    }

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val cx = width * 0.5f
        val cy = height * 0.5f
        val r = min(cx, cy) - 14f
        if (r <= 12f) return

        canvas.drawCircle(cx, cy, r, bgPaint)
        canvas.drawCircle(cx, cy, r, outerRingPaint)

        // Crosshair + 5 deg deadzone ring
        canvas.drawLine(cx - r, cy, cx + r, cy, gridPaint)
        canvas.drawLine(cx, cy - r, cx, cy + r, gridPaint)
        canvas.drawCircle(cx, cy, r * (5f / 30f), deadzonePaint)

        // Cardinal cues
        axisTextPaint.textSize = (r * 0.16f).coerceIn(14f, 24f)
        canvas.drawText("FWD", cx, cy - r + axisTextPaint.textSize + 4f, axisTextPaint)
        canvas.drawText("L", cx - r + axisTextPaint.textSize * 0.85f, cy + axisTextPaint.textSize * 0.35f, axisTextPaint)
        canvas.drawText("R", cx + r - axisTextPaint.textSize * 0.85f, cy + axisTextPaint.textSize * 0.35f, axisTextPaint)

        // Plot relative Roll (+X right) and Pitch (-Y forward/up)
        val hx = cx + (handRollDeg / 30f) * (r * 0.82f)
        val hy = cy - (handPitchDeg / 30f) * (r * 0.82f)
        val ux = cx + (uavRollDeg / 30f) * (r * 0.82f)
        val uy = cy - (uavPitchDeg / 30f) * (r * 0.82f)

        val sepPx = hypot((hx - ux).toDouble(), (hy - uy).toDouble()).toFloat()
        if (sepPx > 10f) {
            vectorPaint.color = uavAccentColor
            canvas.drawLine(hx, hy, ux, uy, vectorPaint)
        }

        // UAV perceived ring
        uavRingPaint.color = uavAccentColor
        canvas.drawCircle(ux, uy, r * 0.16f, uavRingPaint)

        // Hand RAW solid dot
        canvas.drawCircle(hx, hy, r * 0.105f, handDotPaint)
        canvas.drawCircle(hx, hy, r * 0.105f, handOutlinePaint)

        // Crisp status caption at bottom inside ring
        badgeTextPaint.color = uavAccentColor
        badgeTextPaint.textSize = (r * 0.165f).coerceIn(14f, 24f)
        canvas.drawText(statusLabel, cx, cy + r - 10f, badgeTextPaint)
    }
}
