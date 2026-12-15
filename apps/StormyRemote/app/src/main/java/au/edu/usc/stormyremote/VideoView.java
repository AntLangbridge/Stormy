package au.edu.usc.stormyremote;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.RectF;
import android.view.View;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;

/** Shows Stormy's camera: reads the head's MJPEG stream (/video.mjpg?code=NNNN) and draws each frame. */
public class VideoView extends View {
    private final Paint text = new Paint(Paint.ANTI_ALIAS_FLAG);
    private final Paint img = new Paint(Paint.FILTER_BITMAP_FLAG);
    private volatile Bitmap frame;
    private volatile String msg = "Video: connect to Stormy to see the camera.";
    private volatile Thread thread;
    private volatile HttpURLConnection conn;
    private int frames;
    private long fpsT0;
    private volatile float fps;

    public VideoView(Context c) {
        super(c);
        setBackgroundColor(Color.BLACK);
        text.setColor(Color.rgb(230, 230, 230));
        text.setTextSize(30f);
        text.setShadowLayer(3f, 1f, 1f, Color.BLACK);
    }

    public void start(final String ip, final String code) {
        stop();
        Thread t = new Thread(new Runnable() { @Override public void run() { loop(ip, code); } }, "video-rx");
        thread = t;
        t.start();
    }

    public void stop() {
        thread = null;
        HttpURLConnection c = conn;
        if (c != null) c.disconnect();
        msg = "Video stopped.";
        postInvalidate();
    }

    private void loop(String ip, String code) {
        Thread me = Thread.currentThread();
        int[] ports = {8080, 8765};
        int pi = 0;
        while (thread == me) {
            int port = ports[pi];
            try {
                msg = "Video: connecting to " + ip + ":" + port + " ...";
                postInvalidate();
                HttpURLConnection c = (HttpURLConnection) new URL("http://" + ip + ":" + port + "/video.mjpg?code=" + code).openConnection();
                conn = c;
                c.setConnectTimeout(3000);
                c.setReadTimeout(6000);
                int rc = c.getResponseCode();
                if (rc != 200) throw new IOException("HTTP " + rc + (rc == 503 ? " (Allow remote is off)" : rc == 403 ? " (wrong code)" : ""));
                InputStream in = new BufferedInputStream(c.getInputStream(), 65536);
                msg = null;
                while (thread == me) {
                    int len = -1;
                    String line;
                    // part headers up to the blank line
                    while ((line = readLine(in)) != null) {
                        if (line.isEmpty()) { if (len >= 0) break; else continue; }
                        if (line.toLowerCase().startsWith("content-length:")) len = Integer.parseInt(line.substring(15).trim());
                    }
                    if (line == null) throw new IOException("stream ended");
                    byte[] jpg = new byte[len];
                    int off = 0;
                    while (off < len) { int k = in.read(jpg, off, len - off); if (k < 0) throw new IOException("stream ended"); off += k; }
                    Bitmap b = BitmapFactory.decodeByteArray(jpg, 0, len);
                    if (b != null) {
                        frame = b;          // old frame is left to the GC (it may still be on screen)
                        frames++;
                        long now = System.currentTimeMillis();
                        if (now - fpsT0 > 1000) { fps = frames * 1000f / (now - fpsT0); frames = 0; fpsT0 = now; }
                        postInvalidate();
                    }
                }
            } catch (Exception e) {
                if (thread != me) break;
                if (e instanceof java.net.ConnectException) pi = (pi + 1) % ports.length;
                msg = "Video: " + e.getMessage() + " - retrying";
                postInvalidate();
                try { Thread.sleep(2000); } catch (InterruptedException ie) { break; }
            } finally {
                HttpURLConnection c = conn;
                if (c != null) c.disconnect();
            }
        }
    }

    private static String readLine(InputStream in) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        int c;
        while ((c = in.read()) >= 0) {
            if (c == '\n') break;
            if (c != '\r') b.write(c);
            if (b.size() > 1024) break;
        }
        if (c < 0 && b.size() == 0) return null;
        return b.toString("US-ASCII");
    }

    @Override
    protected void onDraw(Canvas c) {
        Bitmap b = frame;
        if (b != null) {
            float s = Math.min(getWidth() / (float) b.getWidth(), getHeight() / (float) b.getHeight());
            float w = b.getWidth() * s, h = b.getHeight() * s;
            float l = (getWidth() - w) / 2, t = (getHeight() - h) / 2;
            c.drawBitmap(b, null, new RectF(l, t, l + w, t + h), img);
            c.drawText(String.format(java.util.Locale.US, "%.0f fps", fps), 12, getHeight() - 14, text);
        }
        String m = msg;
        if (m != null) c.drawText(m, 12, 40, text);
    }
}
