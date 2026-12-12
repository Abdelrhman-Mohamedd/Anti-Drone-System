package com.aeris.phoneuav

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.util.AttributeSet
import android.view.View
import kotlin.math.abs
import kotlin.math.min

/**
 * Precision Horizontal Situation Indicator (HSI) target-bearing dial (Dark & Light calibrated).
 *
 * - 36-tick outer degree bezel with fixed 12-o'clock nose lubber triangle.
 * - Smoothly damped chevron needle pointing toward the simulated facility relative to phone heading.
 */
class CompassArrowView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    private var targetBearingDeg: Float = 0f
    private var displayBearingDeg: Float = 0f
    private var initialized: Boolean = false

    var bearingDeg: Float
        get() = targetBearingDeg
        set(value) {
            targetBearingDeg = value
            if (!initialized) {
                displayBearingDeg = value
                initialized = true
                invalidate()
            } else {
                // Smooth shortest-arc damping so BLE updates glide without step jitter
                var diff = ((value - displayBearingDeg + 180f) % 360f)
                if (diff < 0f) diff += 360f
                diff -= 180f
                displayBearingDeg = if (abs(diff) < 0.8f) value else displayBearingDeg + diff * 0.42f
                invalidate()
            }
        }

    var accentColor: Int = Color.parseColor("#38BDF8")
        set(value) {
            field = value
            arrowPaint.color = value
            invalidate()
        }

    fun applyTheme(isLight: Boolean) {
        if (isLight) {
            bgPaint.color = Color.parseColor("#EFF2F6")
            ringPaint.color = Color.parseColor("#CBD5E1")
            innerRingPaint.color = Color.parseColor("#DCE2EA")
            tickMajorPaint.color = Color.parseColor("#64748B")
            tickMinorPaint.color = Color.parseColor("#CBD5E1")
            lubberPaint.color = Color.parseColor("#0F172A")
            pivotPaint.color = Color.parseColor("#EFF2F6")
            tailPaint.color = Color.parseColor("#94A3B8")
        } else {
            bgPaint.color = Color.parseColor("#0D1016")
            ringPaint.color = Color.parseColor("#252D3A")
            innerRingPaint.color = Color.parseColor("#1A212C")
            tickMajorPaint.color = Color.parseColor("#5C6B7E")
            tickMinorPaint.color = Color.parseColor("#252E3C")
            lubberPaint.color = Color.parseColor("#E2E8F0")
            pivotPaint.color = Color.parseColor("#0D1016")
            tailPaint.color = Color.parseColor("#334155")
        }
        invalidate()
    }

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#0D1016")
    }

    private val ringPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        color = Color.parseColor("#252D3A")
    }

    private val innerRingPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#1A212C")
    }

    private val tickMajorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        color = Color.parseColor("#5C6B7E")
    }

    private val tickMinorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.4f
        color = Color.parseColor("#252E3C")
    }

    private val lubberPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#E2E8F0")
    }

    private val tailPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        color = Color.parseColor("#334155")
    }

    private val arrowPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#38BDF8")
    }

    private val pivotPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#0D1016")
    }

    private val arrowPath = Path()
    private val lubberPath = Path()

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val cx = width * 0.5f
        val cy = height * 0.5f
        val r = min(cx, cy) - 10f
        if (r <= 14f) return

        canvas.drawCircle(cx, cy, r, bgPaint)
        canvas.drawCircle(cx, cy, r * 0.72f, innerRingPaint)
        canvas.drawCircle(cx, cy, r, ringPaint)

        // 36 degree bezel ticks (every 10 deg; major every 30 deg)
        for (i in 0 until 36) {
            canvas.save()
            canvas.rotate(i * 10f, cx, cy)
            val major = (i % 3 == 0)
            val tickLen = if (major) r * 0.11f else r * 0.055f
            canvas.drawLine(
                cx,
                cy - r + 2f,
                cx,
                cy - r + 2f + tickLen,
                if (major) tickMajorPaint else tickMinorPaint
            )
            canvas.restore()
        }

        // Fixed 12-o'clock nose lubber triangle (where the top of the phone points)
        val lub = r * 0.075f
        lubberPath.reset()
        lubberPath.moveTo(cx, cy - r + 2f)
        lubberPath.lineTo(cx - lub * 0.85f, cy - r - lub * 0.7f)
        lubberPath.lineTo(cx + lub * 0.85f, cy - r - lub * 0.7f)
        lubberPath.close()
        canvas.drawPath(lubberPath, lubberPaint)

        // Rotating HSI target pointer
        canvas.save()
        canvas.rotate(displayBearingDeg, cx, cy)
        // Subtle tail reference line
        canvas.drawLine(cx, cy + r * 0.22f, cx, cy + r * 0.56f, tailPaint)
        // Crisp directional chevron
        arrowPath.reset()
        arrowPath.moveTo(cx, cy - r * 0.64f)
        arrowPath.lineTo(cx + r * 0.27f, cy + r * 0.28f)
        arrowPath.lineTo(cx, cy + r * 0.12f)
        arrowPath.lineTo(cx - r * 0.27f, cy + r * 0.28f)
        arrowPath.close()
        canvas.drawPath(arrowPath, arrowPaint)
        canvas.drawCircle(cx, cy, r * 0.075f, pivotPaint)
        canvas.restore()
    }
}
