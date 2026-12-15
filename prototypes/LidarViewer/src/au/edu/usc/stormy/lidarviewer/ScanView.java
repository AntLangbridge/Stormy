package au.edu.usc.stormy.lidarviewer;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.view.MotionEvent;
import android.view.ScaleGestureDetector;
import android.view.View;

/** Top-down plot of a LaserScan: robot at centre, forward (+x) pointing up. */
final class ScanView extends View {
    private volatile RosScanClient.Scan scan;
    private float metresAcross = 12f;
    private final Paint pt = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint ring = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint label = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint robot = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final ScaleGestureDetector pinch;

    ScanView(Context c) {
        super(c);
        setBackgroundColor(Color.rgb(12, 14, 20));
        pt.setColor(Color.rgb(80, 230, 120));
        pt.setStrokeCap(Paint.Cap.ROUND);
        ring.setColor(Color.rgb(50, 60, 80));
        ring.setStyle(Paint.Style.STROKE);
        ring.setStrokeWidth(1.5f);
        label.setColor(Color.rgb(120, 130, 150));
        label.setTextSize(22f);
        robot.setColor(Color.rgb(255, 170, 40));
        robot.setStyle(Paint.Style.STROKE);
        robot.setStrokeWidth(3f);
        pinch = new ScaleGestureDetector(c, new ScaleGestureDetector.SimpleOnScaleGestureListener() {
            @Override
            public boolean onScale(ScaleGestureDetector d) {
                zoom(1f / d.getScaleFactor());
                return true;
            }
        });
    }

    void setScan(RosScanClient.Scan s) {
        scan = s;
        postInvalidate();
    }

    void zoom(float factor) {
        metresAcross = Math.max(1f, Math.min(80f, metresAcross * factor));
        invalidate();
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        pinch.onTouchEvent(e);
        return true;
    }

    @Override
    protected void onDraw(Canvas c) {
        float w = getWidth(), h = getHeight();
        float cx = w / 2f, cy = h / 2f;
        float ppm = Math.min(w, h) / metresAcross; // pixels per metre

        float step = metresAcross > 30 ? 5f : (metresAcross > 8 ? 1f : 0.5f);
        for (float r = step; r * ppm < Math.max(w, h); r += step) {
            c.drawCircle(cx, cy, r * ppm, ring);
            c.drawText(String.format(java.util.Locale.US, "%.1f m", r), cx + 4, cy - r * ppm - 4, label);
        }
        c.drawLine(cx, 0, cx, h, ring);
        c.drawLine(0, cy, w, cy, ring);

        // Robot marker, pointing forward (up).
        c.drawCircle(cx, cy, 0.3f * ppm, robot);
        c.drawLine(cx, cy, cx, cy - 0.5f * ppm, robot);

        RosScanClient.Scan s = scan;
        if (s == null || s.ranges == null) return;
        pt.setStrokeWidth(Math.max(3f, Math.min(8f, ppm * 0.04f)));
        float a = s.angleMin;
        for (int i = 0; i < s.ranges.length; i++, a += s.angleIncrement) {
            float r = s.ranges[i];
            if (Float.isNaN(r) || Float.isInfinite(r) || r < s.rangeMin || r > s.rangeMax) continue;
            // ROS: x forward, y left. Screen: up = forward, left = +y.
            float x = (float) (r * Math.cos(a));
            float y = (float) (r * Math.sin(a));
            c.drawPoint(cx - y * ppm, cy - x * ppm, pt);
        }
    }
}
