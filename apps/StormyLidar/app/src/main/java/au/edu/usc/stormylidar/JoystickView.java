package au.edu.usc.stormylidar;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.view.MotionEvent;
import android.view.View;

/** Dead-man virtual joystick: non-zero only while a finger is held on it. */
public class JoystickView extends View {
    private final Paint base = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint knob = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint knobActive = new Paint(Paint.ANTI_ALIAS_FLAG);
    private volatile float x, y;
    private volatile boolean active;
    private boolean enabled = false;

    public JoystickView(Context c) {
        super(c);
        base.setColor(Color.argb(90, 120, 130, 150));
        knob.setColor(Color.argb(200, 120, 130, 150));
        knobActive.setColor(Color.rgb(80, 160, 255));
    }

    public float getX01() { return active ? x : 0f; }
    public float getY01() { return active ? y : 0f; }
    public boolean isActive() { return active; }

    public void setDriveEnabled(boolean e) {
        enabled = e;
        release();
    }

    public void release() {
        active = false;
        x = 0;
        y = 0;
        postInvalidate();
    }

    @Override
    public boolean onTouchEvent(MotionEvent e) {
        if (!enabled) return false;
        switch (e.getActionMasked()) {
            case MotionEvent.ACTION_DOWN:
                if (getParent() != null) getParent().requestDisallowInterceptTouchEvent(true);   // never let a parent scroll steal the drag
                // fall through
            case MotionEvent.ACTION_MOVE:
                float r = radius();
                float dx = (e.getX() - getWidth() / 2f) / r;
                float dy = (getHeight() / 2f - e.getY()) / r;
                float len = (float) Math.sqrt(dx * dx + dy * dy);
                if (len > 1f) { dx /= len; dy /= len; }
                x = Math.abs(dx) < 0.08f ? 0f : dx;
                y = Math.abs(dy) < 0.08f ? 0f : dy;
                active = true;
                invalidate();
                return true;
            case MotionEvent.ACTION_UP:
            case MotionEvent.ACTION_CANCEL:
            case MotionEvent.ACTION_POINTER_DOWN:
                release();
                return true;
        }
        return super.onTouchEvent(e);
    }

    private float radius() {
        return Math.min(getWidth(), getHeight()) / 2f * 0.8f;
    }

    @Override
    protected void onDraw(Canvas c) {
        float cx = getWidth() / 2f, cy = getHeight() / 2f, r = radius();
        base.setAlpha(enabled ? 110 : 40);
        c.drawCircle(cx, cy, r, base);
        Paint k = active ? knobActive : knob;
        k.setAlpha(enabled ? 230 : 60);
        c.drawCircle(cx + (active ? x : 0) * r, cy - (active ? y : 0) * r, r * 0.35f, k);
    }
}
