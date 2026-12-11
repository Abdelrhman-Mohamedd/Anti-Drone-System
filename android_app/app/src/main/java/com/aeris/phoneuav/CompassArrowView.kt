package com.aeris.phoneuav

import android.content.Context
import android.graphics.Canvas
import android.graphics.Color
import android.graphics.Paint
import android.graphics.Path
import android.util.AttributeSet
import android.view.View
import kotlin.math.min

/**
 * Clean avionics target-bearing dial rotating to `bearingDeg`
 * (0 deg = facility straight ahead, +90 = turn right, -90 = turn left).
 */
class CompassArrowView @JvmOverloads constructor(
    context: Context,
    attrs: AttributeSet? = null
) : View(context, attrs) {

    var bearingDeg: Float = 0f
        set(value) {
            field = value
            invalidate()
        }

    var accentColor: Int = Color.parseColor("#38BDF8")
        set(value) {
            field = value
            arrowPaint.color = value
            invalidate()
        }

    private val bgPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#0C1016")
    }

    private val ringPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        color = Color.parseColor("#26303E")
    }

    private val tickMajorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 2.5f
        color = Color.parseColor("#475569")
    }

    private val tickMinorPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.STROKE
        strokeWidth = 1.5f
        color = Color.parseColor("#25303F")
    }

    private val arrowPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#38BDF8")
    }

    private val pivotPaint = Paint(Paint.ANTI_ALIAS_FLAG).apply {
        style = Paint.Style.FILL
        color = Color.parseColor("#0C1016")
    }

    private val arrowPath = Path()

    override fun onDraw(canvas: Canvas) {
        super.onDraw(canvas)
        val cx = width * 0.5f
        val cy = height * 0.5f
        val r = min(cx, cy) - 14f
        if (r <= 12f) return

        canvas.drawCircle(cx, cy, r, bgPaint)
        canvas.drawCircle(cx, cy, r, ringPaint)

        // 12 bezel ticks (every 30 deg)
        for (i in 0 until 12) {
            canvas.save()
            canvas.rotate(i * 30f, cx, cy)
            val major = (i % 3 == 0)
            canvas.drawLine(
                cx,
                cy - r + 2f,
                cx,
                cy - r + (if (major) 12f else 7f),
                if (major) tickMajorPaint else tickMinorPaint
            )
            canvas.restore()
        }

        // Sharp aircraft chevron pointer
        canvas.save()
        canvas.rotate(bearingDeg, cx, cy)
        arrowPath.reset()
        arrowPath.moveTo(cx, cy - r * 0.68f)
        arrowPath.lineTo(cx + r * 0.30f, cy + r * 0.38f)
        arrowPath.lineTo(cx, cy + r * 0.16f)
        arrowPath.lineTo(cx - r * 0.30f, cy + r * 0.38f)
        arrowPath.close()
        canvas.drawPath(arrowPath, arrowPaint)
        canvas.drawCircle(cx, cy + r * 0.04f, r * 0.08f, pivotPaint)
        canvas.restore()
    }
}
