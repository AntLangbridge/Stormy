package au.edu.usc.stormylidar;

import android.graphics.Bitmap;
import android.util.Log;

import java.io.ByteArrayOutputStream;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;
import java.util.List;

/**
 * Read-only relay of a robot camera from ROS to HTTP clients (MJPEG via MapServer).
 * Tries several camera topics in turn: JPEG-compressed ones are passed straight
 * through; raw sensor_msgs/Image ones are JPEG-encoded here (max ~8 fps, <= 640 px wide).
 * Subscribes only while someone is watching, and stops 5 s after the last viewer leaves.
 */
public class VideoRelay {
    static final String COMPRESSED_TYPE = "sensor_msgs/CompressedImage";
    static final String COMPRESSED_MD5 = "8f7a12909da2c9d3332d540a0977563f";
    static final String IMAGE_TYPE = "sensor_msgs/Image";
    static final String IMAGE_MD5 = "060021388200f6f0f447d0fcd9c64743";
    /** {topic, type} in order of preference. */
    static final String[][] SOURCES = {
            {"/camera/rgb/image_raw/compressed", COMPRESSED_TYPE},
            {"/usb_cam/image_raw", IMAGE_TYPE},
            {"/camera/rgb/image_rect_color/compressed", COMPRESSED_TYPE},
            {"/camera/rgb/image_raw", IMAGE_TYPE},
    };
    private static final String TAG = "StormyVideo";
    private static final long RAW_MIN_MS = 120;            // ~8 fps max
    static final int VIDEO_W = 800, VIDEO_H = 600, JPEG_QUALITY = 55;

    private final String master;
    private final Object lock = new Object();
    private byte[] frame;
    private long frameNo;
    private int viewers;
    private long lastViewerAt;
    private volatile Thread thread;
    private volatile RosClient.Subscription sub;
    public volatile String info = "camera idle";
    /** Per-source result of the last attempt, for diagnostics. */
    public final StringBuilder attempts = new StringBuilder();

    public VideoRelay(String master) { this.master = master; }

    public void addViewer() {
        synchronized (lock) {
            viewers++;
            lastViewerAt = System.currentTimeMillis();
            if (viewers == 1) { note("viewers 0 -> 1"); Log.i(TAG, "video: viewers 0 -> 1"); }
            if (thread == null) {
                Thread t = new Thread(new Runnable() { @Override public void run() { loop(); } }, "video-relay");
                thread = t;
                t.start();
            }
        }
    }

    public void removeViewer() {
        synchronized (lock) {
            viewers--;
            lastViewerAt = System.currentTimeMillis();
            if (viewers == 0) { note("viewers 1 -> 0 (camera handed back in ~5 s unless someone reconnects)"); Log.i(TAG, "video: viewers 1 -> 0"); }
        }
    }

    public int viewers() { synchronized (lock) { return viewers; } }

    public byte[] nextFrame(long afterNo, long[] outNo, long timeoutMs) throws InterruptedException {
        long until = System.currentTimeMillis() + timeoutMs;
        synchronized (lock) {
            while (frameNo <= afterNo || frame == null) {
                long left = until - System.currentTimeMillis();
                if (left <= 0) return null;
                lock.wait(left);
            }
            outNo[0] = frameNo;
            return frame;
        }
    }

    public void stop() {
        thread = null;
        RosClient.Subscription s = sub;
        if (s != null) s.close();
    }

    /** stop(), then waits up to ms for the relay thread to release the head camera (and hand it back). */
    public void stopAndWait(long ms) {
        Thread t = thread;
        stop();
        if (t != null && t != Thread.currentThread()) {
            try { t.join(ms); } catch (InterruptedException ignored) { }
        }
    }

    private boolean idleTooLong() {
        return viewers <= 0 && System.currentTimeMillis() - lastViewerAt > 5000;
    }

    private void loop() {
        Thread me = Thread.currentThread();
        RosClient ros = new RosClient(master);
        int idx = 0;
        boolean headTried = false;
        headStatus = null;
        try {
            if (restarting) { restarting = false; Thread.sleep(800); }   // let the previous camera user release it
            while (thread == me) {
                synchronized (lock) { if (idleTooLong()) { thread = null; break; } }
                // Head camera first (local to the head); if it can't be used, fall back to ROS topics.
                int m = mode;
                if (m < MODE_ROS && !headTried) {
                    headTried = true;
                    if (headCamera(me, m)) continue;   // ran until viewers left or relay stopped
                }
                String topic = SOURCES[idx][0], type = SOURCES[idx][1];
                boolean got = false;
                try {
                    List<String> pubs = ros.getPublishers(topic);
                    if (pubs.isEmpty()) throw new Exception("no publisher");
                    String uri = ros.lookupNode(pubs.get(0));
                    sub = ros.subscribe(uri, topic,
                            type.equals(IMAGE_TYPE) ? IMAGE_TYPE : COMPRESSED_TYPE,
                            type.equals(IMAGE_TYPE) ? IMAGE_MD5 : COMPRESSED_MD5);
                    info = "camera " + topic + " (connecting)";
                    Log.i(TAG, "video: subscribed " + topic + " via " + pubs.get(0) + ": " + ros.lastPublisherInfo);
                    long lastRaw = 0;
                    while (thread == me) {
                        byte[] msg = sub.next();
                        byte[] jpeg;
                        if (type.equals(IMAGE_TYPE)) {
                            long now = System.currentTimeMillis();
                            if (now - lastRaw < RAW_MIN_MS) continue;
                            lastRaw = now;
                            jpeg = encodeRaw(msg);
                            if (jpeg == null) continue;
                        } else {
                            jpeg = parseCompressed(msg);
                        }
                        if (!got) {
                            got = true;
                            info = "camera " + topic;
                            note(topic + ": OK");
                        }
                        synchronized (lock) {
                            frame = jpeg;
                            frameNo++;
                            lock.notifyAll();
                            if (idleTooLong()) { thread = null; break; }
                        }
                    }
                } catch (Exception e) {
                    if (thread != me) break;
                    String why = e.getMessage() == null ? e.toString() : e.getMessage();
                    note(topic + ": " + why + (ros.lastPublisherInfo.isEmpty() ? "" : " [" + ros.lastPublisherInfo + "]"));
                    Log.w(TAG, "video: " + topic + " failed: " + why + " " + ros.lastPublisherInfo);
                    ros.lastPublisherInfo = "";
                    idx = (idx + 1) % SOURCES.length;            // try the next camera source
                    info = (headStatus == null ? "" : headStatus + " | ") + "camera: trying " + SOURCES[idx][0] + " (last error: " + why + ")";
                    Thread.sleep(500);
                } finally {
                    RosClient.Subscription s = sub;
                    if (s != null) s.close();
                    sub = null;
                }
            }
        } catch (InterruptedException ignored) {
        } finally {
            synchronized (lock) {
                if (thread == me) thread = null;
                info = "camera idle";
            }
            Log.i(TAG, "video: relay stopped");
        }
    }

    /** 0 = head camera 0, 1 = head camera 1, 2 = ROS topics only. */
    public static final int MODE_ROS = 2;
    public volatile int mode = 0;
    private volatile boolean restarting;
    private volatile String headStatus;

    public static String modeName(int m) { return m == MODE_ROS ? "ROS topics" : "head cam " + m; }

    /** Switch source: ends the current relay thread and, if anyone is watching, starts a new one. */
    public void setMode(int m) {
        synchronized (lock) {
            mode = m;
            if (thread == null) return;
            thread = null;
            RosClient.Subscription s = sub;
            if (s != null) s.close();
            restarting = true;
            Thread t = new Thread(new Runnable() { @Override public void run() { loop(); } }, "video-relay");
            thread = t;
            t.start();
        }
    }

    @SuppressWarnings("deprecation")
    public static String describeCameras() {
        try {
            int n = android.hardware.Camera.getNumberOfCameras();
            StringBuilder sb = new StringBuilder();
            android.hardware.Camera.CameraInfo ci = new android.hardware.Camera.CameraInfo();
            for (int i = 0; i < n; i++) {
                android.hardware.Camera.getCameraInfo(i, ci);
                if (sb.length() > 0) sb.append(", ");
                sb.append(i).append(ci.facing == android.hardware.Camera.CameraInfo.CAMERA_FACING_FRONT ? ":front" : ":back")
                  .append(" rot ").append(ci.orientation);
            }
            return n + " camera(s)" + (n > 0 ? " [" + sb + "]" : "");
        } catch (Throwable t) {
            return "camera query failed: " + t;
        }
    }

    /**
     * Streams the head's own Android camera (android.hardware.Camera, NV21 preview -> JPEG).
     * Returns true if it delivered frames (and ran until the viewers left), false if it could not open.
     */
    @SuppressWarnings("deprecation")
    private boolean headCamera(Thread me, int want) throws InterruptedException {
        android.hardware.Camera cam = null;
        android.graphics.SurfaceTexture tex = null;
        final Object camLock = new Object();
        final byte[][] latest = new byte[1][];
        boolean got = false;
        try {
            int n = android.hardware.Camera.getNumberOfCameras();
            if (n <= 0) throw new Exception("no Android camera on the head");
            int id = want >= 0 && want < n ? want : 0;
            // Ask UBTECH's visual service to let go of the camera first (handed back in finally).
            info = "camera: asking UBTECH to close the head camera";
            boolean borrowed = UbtCamera.isBorrowed() || UbtCamera.borrow();
            note(borrowed ? "UBTECH closeCamera(): OK" : "UBTECH closeCamera(): failed, opening directly");
            info = "camera: opening head camera " + id + " (" + describeCameras() + ")";
            Log.i(TAG, "video: " + info);
            RuntimeException openErr = null;
            for (int attempt = 0; attempt < (borrowed ? 6 : 1) && thread == me; attempt++) {
                try {
                    cam = android.hardware.Camera.open(id);
                    openErr = null;
                    break;
                } catch (RuntimeException e) {
                    openErr = e;                       // UBTECH may still be releasing it
                    Thread.sleep(500);
                }
            }
            if (cam == null) {
                String e = openErr == null ? "relay stopped" : openErr.toString();
                note("head camera " + id + ": busy: " + e);
                Log.w(TAG, "video: head camera " + id + " open failed", openErr);
                UbtCamera.log("head camera " + id + " open failed after closeCamera=" + borrowed + ": " + e + " -> ROS topics");
                info = headStatus = "Head camera busy (UBTECH): " + (openErr == null ? e : openErr.getMessage());
                UbtCamera.giveBack("could not open head camera");
                return false;
            }
            UbtCamera.log("head camera " + id + " opened (UBTECH closeCamera " + (borrowed ? "OK" : "not used") + ")");
            android.hardware.Camera.Parameters prm = cam.getParameters();
            // Read-only diagnostics: what the module supports.
            List<String> focusModes = prm.getSupportedFocusModes();
            StringBuilder sizes = new StringBuilder();
            for (android.hardware.Camera.Size sz : prm.getSupportedPreviewSizes()) sizes.append(sz.width).append('x').append(sz.height).append(' ');
            UbtCamera.log("head camera " + id + " focus modes " + focusModes + ", current " + prm.getFocusMode()
                    + ", focus areas " + prm.getMaxNumFocusAreas() + ", preview sizes [" + sizes.toString().trim() + "]");
            // Preview size: 800x600 (4:3, full view, light enough not to crowd out drive packets); 640x480 fallback below.
            android.hardware.Camera.Size best = closestSize(prm, VIDEO_W, VIDEO_H);
            if (best != null) prm.setPreviewSize(best.width, best.height);
            prm.setPreviewFormat(android.graphics.ImageFormat.NV21);
            String focus = pickFocus(focusModes);
            if (focus != null) prm.setFocusMode(focus);
            try {
                cam.setParameters(prm);
            } catch (RuntimeException e) {
                UbtCamera.log("setParameters(" + (best == null ? "?" : best.width + "x" + best.height) + ", focus " + focus + ") failed: " + e + "; retrying at 640x480");
                prm = cam.getParameters();
                best = closestSize(prm, 640, 480);
                if (best != null) prm.setPreviewSize(best.width, best.height);
                prm.setPreviewFormat(android.graphics.ImageFormat.NV21);
                try { if (focus != null) prm.setFocusMode(focus); cam.setParameters(prm); }
                catch (RuntimeException e2) {
                    prm = cam.getParameters();
                    if (best != null) prm.setPreviewSize(best.width, best.height);
                    prm.setPreviewFormat(android.graphics.ImageFormat.NV21);
                    cam.setParameters(prm);
                    focus = null;
                }
            }
            String actualFocus = cam.getParameters().getFocusMode();
            boolean fixedFocus = focusModes == null || focusModes.isEmpty() || isFixedOnly(focusModes);
            focusInfo = (fixedFocus ? "FIXED-FOCUS module (" + focusModes + "): blur is optical, not a setting" : "focus " + actualFocus);
            UbtCamera.log("head camera " + id + " using " + focusInfo);
            final boolean autoOnce = android.hardware.Camera.Parameters.FOCUS_MODE_AUTO.equals(actualFocus)
                    || android.hardware.Camera.Parameters.FOCUS_MODE_MACRO.equals(actualFocus);
            final int w = cam.getParameters().getPreviewSize().width, h = cam.getParameters().getPreviewSize().height;
            tex = new android.graphics.SurfaceTexture(10);
            cam.setPreviewTexture(tex);
            final android.hardware.Camera fc = cam;
            int bufSize = w * h * 3 / 2;
            cam.addCallbackBuffer(new byte[bufSize]);
            cam.addCallbackBuffer(new byte[bufSize]);
            cam.setPreviewCallbackWithBuffer(new android.hardware.Camera.PreviewCallback() {
                @Override public void onPreviewFrame(byte[] data, android.hardware.Camera c) {
                    synchronized (camLock) {
                        if (latest[0] != null) fc.addCallbackBuffer(latest[0]);   // drop the unsent one
                        latest[0] = data;
                        camLock.notifyAll();
                    }
                }
            });
            cam.startPreview();
            long lastFocusAt = 0, lastStatAt = System.currentTimeMillis();
            int sent = 0;
            String name = "head camera " + id + " " + w + "x" + h + ", " + focusInfo;
            UbtCamera.log("head camera " + id + " preview " + w + "x" + h + " (JPEG q" + JPEG_QUALITY + ", max ~8 fps)");
            info = name + " (starting)";
            long lastAt = 0;
            long deadline = System.currentTimeMillis() + 6000;
            while (thread == me) {
                byte[] data;
                synchronized (camLock) {
                    while (latest[0] == null && thread == me) {
                        if (!got && System.currentTimeMillis() > deadline) throw new Exception("head camera opened but sent no frames");
                        camLock.wait(500);
                    }
                    data = latest[0];
                    latest[0] = null;
                }
                if (data == null) break;
                long now = System.currentTimeMillis();
                if (autoOnce && now - lastFocusAt > 5000) {     // AUTO/MACRO don't track: re-focus every 5 s
                    lastFocusAt = now;
                    try { cam.cancelAutoFocus(); cam.autoFocus(null); } catch (RuntimeException e) { Log.w(TAG, "autoFocus failed", e); }
                }
                byte[] jpeg = null;
                if (now - lastAt >= RAW_MIN_MS) {
                    lastAt = now;
                    android.graphics.YuvImage yuv = new android.graphics.YuvImage(data, android.graphics.ImageFormat.NV21, w, h, null);
                    ByteArrayOutputStream out = new ByteArrayOutputStream(64 * 1024);
                    yuv.compressToJpeg(new android.graphics.Rect(0, 0, w, h), JPEG_QUALITY, out);
                    jpeg = out.toByteArray();
                }
                cam.addCallbackBuffer(data);
                if (jpeg == null) continue;
                if (!got) { got = true; info = name; note(name + ": OK"); Log.i(TAG, "video: " + name + " streaming"); }
                sent++;
                if (now - lastStatAt >= 10000) {
                    Log.i(TAG, "video: head camera " + sent + " frames in last " + (now - lastStatAt) / 1000 + " s, viewers " + viewers());
                    sent = 0;
                    lastStatAt = now;
                }
                synchronized (lock) {
                    frame = jpeg;
                    frameNo++;
                    lock.notifyAll();
                    if (idleTooLong()) { thread = null; break; }
                }
            }
        } catch (InterruptedException e) {
            throw e;
        } catch (Throwable e) {
            String why = e.getMessage() == null ? e.toString() : e.getMessage();
            note("head camera: " + why);
            Log.w(TAG, "video: head camera failed: " + why, e);
            info = headStatus = "Head camera failed: " + why;
        } finally {
            if (cam != null) {
                try { cam.setPreviewCallbackWithBuffer(null); cam.stopPreview(); } catch (Throwable ignored) { }
                try { cam.release(); } catch (Throwable ignored) { }
            }
            if (tex != null) tex.release();
            UbtCamera.giveBack(viewers() <= 0 ? "last viewer left" : "relay stopped");
        }
        return got;
    }

    /** Last focus result, for diagnostics. */
    public volatile String focusInfo = "focus not set yet";

    @SuppressWarnings("deprecation")
    private static android.hardware.Camera.Size closestSize(android.hardware.Camera.Parameters prm, int tw, int th) {
        android.hardware.Camera.Size best = null;
        for (android.hardware.Camera.Size sz : prm.getSupportedPreviewSizes()) {
            if (best == null || Math.abs(sz.width - tw) + Math.abs(sz.height - th)
                    < Math.abs(best.width - tw) + Math.abs(best.height - th)) best = sz;
        }
        return best;
    }

    /** CONTINUOUS_VIDEO, then CONTINUOUS_PICTURE, AUTO, MACRO; null if none (fixed-focus module). */
    @SuppressWarnings("deprecation")
    private static String pickFocus(List<String> modes) {
        if (modes == null) return null;
        String[] order = {
                android.hardware.Camera.Parameters.FOCUS_MODE_CONTINUOUS_VIDEO,
                android.hardware.Camera.Parameters.FOCUS_MODE_CONTINUOUS_PICTURE,
                android.hardware.Camera.Parameters.FOCUS_MODE_AUTO,
                android.hardware.Camera.Parameters.FOCUS_MODE_MACRO };
        for (String m : order) if (modes.contains(m)) return m;
        return null;
    }

    @SuppressWarnings("deprecation")
    private static boolean isFixedOnly(List<String> modes) {
        for (String m : modes) {
            if (!m.equals(android.hardware.Camera.Parameters.FOCUS_MODE_FIXED)
                    && !m.equals(android.hardware.Camera.Parameters.FOCUS_MODE_INFINITY)
                    && !m.equals(android.hardware.Camera.Parameters.FOCUS_MODE_EDOF)) return false;
        }
        return true;
    }

    private void note(String s) {
        synchronized (attempts) {
            attempts.append(new java.text.SimpleDateFormat("HH:mm:ss", java.util.Locale.US).format(new java.util.Date()))
                    .append(' ').append(s).append('\n');
            if (attempts.length() > 4000) attempts.delete(0, attempts.length() - 4000);
        }
    }

    private static String str(ByteBuffer bb) {
        int n = bb.getInt();
        byte[] f = new byte[n];
        bb.get(f);
        return new String(f, Charset.forName("UTF-8"));
    }

    /** sensor_msgs/CompressedImage: header, string format, uint8[] data. */
    static byte[] parseCompressed(byte[] b) {
        ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
        bb.getInt(); bb.getInt(); bb.getInt();
        str(bb);            // frame_id
        str(bb);            // format
        int n = bb.getInt();
        byte[] data = new byte[n];
        bb.get(data);
        return data;
    }

    /** sensor_msgs/Image -> JPEG (rgb8, bgr8, rgba8, bgra8, mono8, yuv422/uyvy, yuyv). Null if unsupported. */
    static byte[] encodeRaw(byte[] b) {
        ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
        bb.getInt(); bb.getInt(); bb.getInt();
        str(bb);
        int h = bb.getInt(), w = bb.getInt();
        String enc = str(bb).toLowerCase(java.util.Locale.US);
        bb.get();                       // is_bigendian
        int step = bb.getInt();
        int n = bb.getInt();
        int off = bb.position();
        if (w <= 0 || h <= 0 || n > b.length - off) return null;
        int skip = Math.max(1, (w + 639) / 640);
        int ow = w / skip, oh = h / skip;
        int[] px = new int[ow * oh];
        for (int y = 0; y < oh; y++) {
            int row = off + y * skip * step;
            for (int x = 0; x < ow; x++) {
                int sx = x * skip, r, g, bl;
                switch (enc) {
                    case "rgb8": { int p = row + sx * 3; r = b[p] & 255; g = b[p + 1] & 255; bl = b[p + 2] & 255; break; }
                    case "bgr8": { int p = row + sx * 3; bl = b[p] & 255; g = b[p + 1] & 255; r = b[p + 2] & 255; break; }
                    case "rgba8": { int p = row + sx * 4; r = b[p] & 255; g = b[p + 1] & 255; bl = b[p + 2] & 255; break; }
                    case "bgra8": { int p = row + sx * 4; bl = b[p] & 255; g = b[p + 1] & 255; r = b[p + 2] & 255; break; }
                    case "mono8": { r = g = bl = b[row + sx] & 255; break; }
                    case "yuv422": case "uyvy": case "yuyv": case "yuv422_yuy2": {
                        int p = row + (sx & ~1) * 2;
                        boolean yuyv = enc.equals("yuyv") || enc.equals("yuv422_yuy2");
                        int Y = b[p + (yuyv ? 0 : 1) + ((sx & 1) * 2)] & 255;
                        int U = (b[p + (yuyv ? 1 : 0)] & 255) - 128;
                        int V = (b[p + (yuyv ? 3 : 2)] & 255) - 128;
                        r = clamp(Y + (int) (1.402f * V));
                        g = clamp(Y - (int) (0.344f * U + 0.714f * V));
                        bl = clamp(Y + (int) (1.772f * U));
                        break;
                    }
                    default: return null;
                }
                px[y * ow + x] = 0xFF000000 | (r << 16) | (g << 8) | bl;
            }
        }
        Bitmap bm = Bitmap.createBitmap(px, ow, oh, Bitmap.Config.ARGB_8888);
        ByteArrayOutputStream out = new ByteArrayOutputStream(64 * 1024);
        bm.compress(Bitmap.CompressFormat.JPEG, 65, out);
        bm.recycle();
        return out.toByteArray();
    }

    private static int clamp(int v) { return v < 0 ? 0 : (v > 255 ? 255 : v); }
}
