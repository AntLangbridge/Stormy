package au.edu.usc.stormylidar;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.view.View;

/** Top-down plot of a LaserScan: robot at centre, forward (+x) pointing up. */
public class ScanView extends View {
    private final Paint ring = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint point = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint robot = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint label = new Paint(Paint.ANTI_ALIAS_FLAG);
    private volatile LaserScan scan;
    private float viewRangeM = 6f;

    public ScanView(Context c) {
        super(c);
        setBackgroundColor(Color.rgb(16, 18, 22));
        ring.setColor(Color.rgb(60, 66, 76));
        ring.setStyle(Paint.Style.STROKE);
        ring.setStrokeWidth(2f);
        point.setColor(Color.rgb(80, 220, 120));
        robot.setColor(Color.rgb(240, 180, 60));
        label.setColor(Color.rgb(150, 156, 166));
        label.setTextSize(26f);
    }

    public void setScan(LaserScan s) {
        scan = s;
        if (s != null && s.rangeMax > 0 && s.rangeMax < 40) viewRangeM = Math.min(s.rangeMax, 12f);
        postInvalidate();
    }

    @Override
    protected void onDraw(Canvas c) {
        float cx = getWidth() / 2f, cy = getHeight() / 2f;
        float scale = Math.min(cx, cy) / viewRangeM;
        for (int m = 1; m <= (int) viewRangeM; m++) {
            c.drawCircle(cx, cy, m * scale, ring);
            c.drawText(m + " m", cx + 4, cy - m * scale + 26, label);
        }
        c.drawCircle(cx, cy, 10f, robot);
        c.drawLine(cx, cy, cx, cy - 40f, robot);

        LaserScan s = scan;
        if (s == null || s.ranges == null) return;
        point.setStrokeWidth(Math.max(3f, scale * 0.03f));
        float a = s.angleMin;
        for (float r : s.ranges) {
            if (!Float.isNaN(r) && !Float.isInfinite(r) && r >= s.rangeMin && r <= s.rangeMax) {
                float x = (float) (r * Math.cos(a));   // forward
                float y = (float) (r * Math.sin(a));   // left
                c.drawPoint(cx - y * scale, cy - x * scale, point);
            }
            a += s.angleIncrement;
        }
    }
}
