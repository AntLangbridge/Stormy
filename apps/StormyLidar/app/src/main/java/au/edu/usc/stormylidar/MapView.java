package au.edu.usc.stormylidar;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Path;
import android.graphics.RectF;
import android.view.View;

/** Shows the map being built, the path driven and the robot's pose. Auto-fits the map. */
public class MapView extends View {
    private final Paint bmPaint = new Paint(Paint.FILTER_BITMAP_FLAG);
    private final Paint pathPaint = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint robot = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint label = new Paint(Paint.ANTI_ALIAS_FLAG);
    private Bitmap bitmap;
    private Mapper.Snapshot snap;
    private String text = "Map: tap \"Start mapping\", then drive slowly with the joystick.";

    public MapView(Context c) {
        super(c);
        setBackgroundColor(Color.rgb(16, 18, 22));
        pathPaint.setColor(Color.rgb(60, 140, 255));
        pathPaint.setStyle(Paint.Style.STROKE);
        pathPaint.setStrokeWidth(3f);
        robot.setColor(Color.rgb(240, 120, 40));
        robot.setStrokeWidth(5f);
        label.setColor(Color.rgb(200, 205, 215));
        label.setTextSize(26f);
    }

    public void setText(String s) { text = s; postInvalidate(); }

    /** Call on the UI thread. */
    public void setSnapshot(Mapper.Snapshot s) {
        if (s == null) return;
        if (bitmap == null || bitmap.getWidth() != s.w || bitmap.getHeight() != s.h) {
            if (bitmap != null) bitmap.recycle();
            bitmap = Bitmap.createBitmap(s.w, s.h, Bitmap.Config.ARGB_8888);
        }
        bitmap.setPixels(s.argb, 0, s.w, 0, 0, s.w, s.h);
        snap = s;
        invalidate();
    }

    public void clear() {
        snap = null;
        invalidate();
    }

    @Override
    protected void onDraw(Canvas c) {
        Mapper.Snapshot s = snap;
        if (s != null && bitmap != null) {
            float scale = Math.min((getWidth() - 20f) / s.w, (getHeight() - 60f) / s.h);
            float left = (getWidth() - s.w * scale) / 2f, top = 50f + (getHeight() - 60f - s.h * scale) / 2f;
            c.drawBitmap(bitmap, null, new RectF(left, top, left + s.w * scale, top + s.h * scale), bmPaint);
            double cellPx = scale / s.step;                 // screen px per map cell
            double pxPerM = cellPx / Mapper.RES;
            float baseY = top + s.h * scale;
            if (s.path != null && s.path.length > 1) {
                Path p = new Path();
                for (int i = 0; i < s.path.length; i++) {
                    float x = (float) (left + (s.path[i][0] - s.originX) * pxPerM);
                    float y = (float) (baseY - (s.path[i][1] - s.originY) * pxPerM);
                    if (i == 0) p.moveTo(x, y); else p.lineTo(x, y);
                }
                c.drawPath(p, pathPaint);
            }
            float rx = (float) (left + (s.px - s.originX) * pxPerM);
            float ry = (float) (baseY - (s.py - s.originY) * pxPerM);
            c.drawCircle(rx, ry, 10f, robot);
            c.drawLine(rx, ry, rx + (float) (30 * Math.cos(s.pth)), ry - (float) (30 * Math.sin(s.pth)), robot);
            // 1 m scale bar
            c.drawLine(20, getHeight() - 20, 20 + (float) pxPerM, getHeight() - 20, label);
            c.drawText("1 m", 24 + (float) pxPerM, getHeight() - 12, label);
        }
        c.drawText(text, 16, 34, label);
    }
}
