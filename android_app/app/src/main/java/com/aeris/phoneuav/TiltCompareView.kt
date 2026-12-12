package com.aeris.phoneuav

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.DashPathEffect
import android.graphics.Paint
import android.graphics.RectF
import android.util.AttributeSet
import android.view.View
import kotlin.math.hypot
import kotlin.math.min

/**
 * Precision 2D flight-attitude comparison scope (Dark & Light calibrated).
 *
 * - Solid emerald dot: RAW hand tilt relative to ARM neutral pose.
 * - Hollow precision ring: UAV PERCEIVED tilt (or accepted forged cmd equiv tilt).
 * - Dashed vector + angle delta appear automatically the instant they diverge.
 */
class TiltCompareView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    private var handPitchDeg: Float = 0f
    private var handRollDeg: Float = 0f
    private var uavPitchDeg: Float = 0f
    private var uavRollDeg: Float = 0f
    private var uavAccentColor: Int = Color.parseColor("#38BDF8")
    private var statusLabel: String = "SYNCED"
    private var lightMode: Boolean = false

    fun applyTheme(isLight: Boolean) {
        lightMode = isLight
        if (isLight) {
            bgPaint.color = Color.parseColor("#EFF2F6")
            outerRingPaint.color = Color.parseColor("#CBD5E1")
            midRingPaint.color = Color.parseColor("#DCE2EA")
            gridPaint.color = Color.parseColor("#D5DCE6")
            deadzonePaint.color = Color.parseColor("#94A3B8")
            axisTextPaint.color = Color.parseColor("#64748B")
            handDotPaint.color = Color.parseColor("#059669")
            handOutlinePaint.color = Color.parseColor("#FFFFFF")
            pillBgPaint.color = Color.parseColor("#FFFFFF")
            pillStrokePaint.color = Color.parseColor("#D5DCE6")
        } else {
            bgPaint.color = Color.parseColor("#0D1016")
            outerRingPaint.color = Color.parseColor("#252D3A")
            midRingPaint.color = Color.parseColor("#1A212C")
            gridPaint.color = Color.parseColor("#1C2330")
            deadzonePaint.color = Color.parseColor("#3B4759")
            axisTextPaint.color = Color.parseColor("#64748B")
            handDotPaint.color = Color.parseColor("#10B981")
            handOutlinePaint.color = Color.parseColor("#0B0D10")
            pillBgPaint.color = Color.parseColor("#13171E")
            pillStrokePaint.color = Color.parseColor("#252D3A")
        }
        invalidate()
    }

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
        color = Color.parseColor("#0D1016")
    }

    private val outerRingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        color = Color.parseColor("#252D3A")
    }

    private val midRingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#1A212C")
    }

    private val gridPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#1C2330")
    }

    private val deadzonePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#3B4759")
        pathEffect = DashPathEffect(floatArrayOf(5f, 5f), 0f)
    }

    private val vectorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 3.2f
        strokeCap = Paint.Cap.ROUND
        pathEffect = DashPathEffect(floatArrayOf(8f, 6f), 0f)
    }

    private val uavHaloPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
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
        strokeWidth = 2.5f
        color = Color.parseColor("#0B0D10")
    }

    private val axisTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        color = Color.parseColor("#64748B")
        textAlign = Paint.Align.CENTER
        isFakeBoldText = true
    }

    private val pillBgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#13171E")
    }

    private val pillStrokePaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#252D3A")
    }

    private val badgeTextPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        textAlign = Paint.Align.CENTER
        isFakeBoldText = true
    }

    private val pillRect = RectF()

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val cx = width * 0.5f
        val cy = height * 0.5f
        val r = min(cx, cy) - 10f
        if (r <= 14f) return

        // Recessed instrument well
        canvas.drawCircle(cx, cy, r, bgPaint)
        canvas.drawCircle(cx, cy, r * 0.5f, midRingPaint)
        canvas.drawCircle(cx, cy, r * (5f / 30f), deadzonePaint)
        canvas.drawCircle(cx, cy, r, outerRingPaint)

        // Precision crosshairs + subtle axis ticks at 15 deg
        canvas.drawLine(cx - r * 0.92f, cy, cx + r * 0.92f, cy, gridPaint)
        canvas.drawLine(cx, cy - r * 0.92f, cx, cy + r * 0.92f, gridPaint)
        val tick = r * 0.045f
        for (sign in intArrayOf(-1, 1)) {
            val o = sign * r * 0.5f
            canvas.drawLine(cx + o, cy - tick, cx + o, cy + tick, outerRingPaint)
            canvas.drawLine(cx - tick, cy + o, cx + tick, cy + o, outerRingPaint)
        }

        // Subtle axis labels
        val axisSize = (r * 0.145f).coerceIn(13f, 22f)
        axisTextPaint.textSize = axisSize
        canvas.drawText("FWD", cx, cy - r + axisSize + 6f, axisTextPaint)
        canvas.drawText("L", cx - r + axisSize * 0.9f, cy + axisSize * 0.35f, axisTextPaint)
        canvas.drawText("R", cx + r - axisSize * 0.9f, cy + axisSize * 0.35f, axisTextPaint)

        // Plot coordinates (+roll -> right, +pitch -> up/forward)
        val scale = r * 0.78f
        val hx = cx + (handRollDeg / 30f) * scale
        val hy = cy - (handPitchDeg / 30f) * scale
        val ux = cx + (uavRollDeg / 30f) * scale
        val uy = cy - (uavPitchDeg / 30f) * scale

        val sepPx = hypot((hx - ux).toDouble(), (hy - uy).toDouble()).toFloat()
        if (sepPx > 10f) {
            vectorPaint.color = uavAccentColor
            canvas.drawLine(hx, hy, ux, uy, vectorPaint)
        }

        // UAV perceived reticle with subtle translucent fill
        uavHaloPaint.color = uavAccentColor
        uavHaloPaint.alpha = if (lightMode) 32 else 38
        canvas.drawCircle(ux, uy, r * 0.165f, uavHaloPaint)
        uavRingPaint.color = uavAccentColor
        canvas.drawCircle(ux, uy, r * 0.165f, uavRingPaint)

        // Hand RAW crisp solid dot
        canvas.drawCircle(hx, hy, r * 0.10f, handDotPaint)
        canvas.drawCircle(hx, hy, r * 0.10f, handOutlinePaint)

        // Clean recessed bottom status pill inside outer edge
        val badgeSize = (r * 0.145f).coerceIn(13f, 21f)
        badgeTextPaint.textSize = badgeSize
        badgeTextPaint.color = uavAccentColor
        val textW = badgeTextPaint.measureText(statusLabel)
        val pillHalfW = (textW * 0.5f + 12f).coerceAtLeast(r * 0.34f)
        val pillCenterY = cy + r - badgeSize * 0.95f - 4f
        pillRect.set(
            cx - pillHalfW,
            pillCenterY - badgeSize * 0.75f,
            cx + pillHalfW,
            pillCenterY + badgeSize * 0.65f
        )
        canvas.drawRoundRect(pillRect, badgeSize * 0.7f, badgeSize * 0.7f, pillBgPaint)
        canvas.drawRoundRect(pillRect, badgeSize * 0.7f, badgeSize * 0.7f, pillStrokePaint)
        canvas.drawText(statusLabel, cx, pillCenterY + badgeSize * 0.32f, badgeTextPaint)
    }
}
