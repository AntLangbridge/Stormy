package au.edu.usc.stormylidar;

import java.io.BufferedReader;
import java.io.File;
import java.io.FileInputStream;
import java.io.InputStreamReader;
import java.io.OutputStream;
import java.net.Inet4Address;
import java.net.InetAddress;
import java.net.NetworkInterface;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URLDecoder;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.Collections;
import java.util.List;

/**
 * Read-only web page that lists the saved maps so they can be downloaded over Wi-Fi
 * (the head's USB port is broken). Runs only while the app is open.
 */
public class MapServer {
    public static volatile int PORT = 8080;
    private final File root;
    private volatile ServerSocket server;

    public MapServer(File root) { this.root = root; }

    /** Camera relay served at /video.mjpg (MJPEG, max ~12 fps) and /snapshot.jpg. */
    public static volatile VideoRelay video;
    /** Pairing code of the active remote; video is refused while null (Allow remote off). */
    public static volatile String videoCode;

    /** Read-only diagnostics page (/diag.txt?code=NNNN). */
    public interface Diag { String text(); }
    public static volatile Diag diag;
    private static final long MIN_FRAME_MS = 80;

    private static void streamVideo(VideoRelay v, OutputStream os, boolean single) throws Exception {
        v.addViewer();
        try {
            long[] no = {0};
            if (single) {
                byte[] f = v.nextFrame(0, no, 4000);
                if (f == null) reply(os, 504, "text/plain", ("no camera frame: " + v.info).getBytes("UTF-8"));
                else reply(os, 200, "image/jpeg", f);
                return;
            }
            os.write(("HTTP/1.0 200 OK\r\nContent-Type: multipart/x-mixed-replace; boundary=frame\r\n"
                    + "Cache-Control: no-cache\r\nConnection: close\r\n\r\n").getBytes("US-ASCII"));
            os.flush();
            long last = 0;
            String code = videoCode;
            while (code != null && code.equals(videoCode)) {   // ends when Allow remote is turned off
                byte[] f = v.nextFrame(no[0], no, 5000);
                if (f == null) break;                  // camera stalled; client reconnects
                os.write(("--frame\r\nContent-Type: image/jpeg\r\nContent-Length: " + f.length + "\r\n\r\n")
                        .getBytes("US-ASCII"));
                os.write(f);
                os.write("\r\n".getBytes("US-ASCII"));
                os.flush();
                long wait = MIN_FRAME_MS - (System.currentTimeMillis() - last);
                if (wait > 0) Thread.sleep(wait);
                last = System.currentTimeMillis();
            }
        } finally {
            v.removeViewer();
        }
    }

    public void start() throws java.io.IOException {
        ServerSocket tmp;
        try {
            tmp = new ServerSocket(8080);
            PORT = 8080;
        } catch (java.io.IOException e) {
            tmp = new ServerSocket(8765);     // 8080 already taken on the head
            PORT = 8765;
        }
        final ServerSocket ss = tmp;
        server = ss;
        new Thread(new Runnable() {
            @Override public void run() {
                while (server == ss) {
                    try {
                        final Socket s = ss.accept();
                        new Thread(new Runnable() { @Override public void run() { serve(s); } }, "map-http").start();
                    } catch (Exception e) {
                        break;
                    }
                }
            }
        }, "map-http-accept").start();
    }

    public void stop() {
        ServerSocket ss = server;
        server = null;
        if (ss != null) try { ss.close(); } catch (Exception ignored) { }
    }

    /** IPv4 of wlan0 (falls back to any non-loopback IPv4), or null. */
    public static String wlanIp() {
        String any = null;
        try {
            for (NetworkInterface ni : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                for (InetAddress a : Collections.list(ni.getInetAddresses())) {
                    if (!(a instanceof Inet4Address) || a.isLoopbackAddress()) continue;
                    if ("wlan0".equals(ni.getName())) return a.getHostAddress();
                    if (any == null) any = a.getHostAddress();
                }
            }
        } catch (Exception ignored) { }
        return any;
    }

    public static List<String> urls() {
        List<String> out = new ArrayList<>();
        try {
            for (NetworkInterface ni : Collections.list(NetworkInterface.getNetworkInterfaces())) {
                for (InetAddress a : Collections.list(ni.getInetAddresses())) {
                    if (a instanceof Inet4Address && !a.isLoopbackAddress()) {
                        out.add("http://" + a.getHostAddress() + ":" + PORT + "/  (" + ni.getName() + ")");
                    }
                }
            }
        } catch (Exception ignored) { }
        return out;
    }

    private void serve(Socket s) {
        try {
            s.setSoTimeout(5000);
            BufferedReader r = new BufferedReader(new InputStreamReader(s.getInputStream(), "UTF-8"));
            String line = r.readLine();
            OutputStream os = s.getOutputStream();
            if (line == null || !line.startsWith("GET ")) { reply(os, 405, "text/plain", "GET only".getBytes("UTF-8")); return; }
            String path = URLDecoder.decode(line.split(" ")[1].split("\\?")[0], "UTF-8");
            if (path.equals("/")) { reply(os, 200, "text/html; charset=utf-8", index().getBytes("UTF-8")); return; }
            if (path.equals("/diag.txt")) {
                String want = videoCode;
                String[] pq = line.split(" ")[1].split("\\?", 2);
                String given = pq.length > 1 && pq[1].startsWith("code=") ? pq[1].substring(5) : "";
                if (want == null || !want.equals(given)) { reply(os, 403, "text/plain", "need ?code= while Allow remote is on".getBytes("UTF-8")); return; }
                Diag d = diag;
                reply(os, 200, "text/plain; charset=utf-8", (d == null ? "no diag" : d.text()).getBytes("UTF-8"));
                return;
            }
            if (path.equals("/video.mjpg") || path.equals("/snapshot.jpg")) {
                VideoRelay v = video;
                String want = videoCode;
                String[] pq = line.split(" ")[1].split("\\?", 2);
                String given = pq.length > 1 && pq[1].startsWith("code=") ? pq[1].substring(5) : "";
                if (v == null || want == null) { reply(os, 503, "text/plain", "video off: turn on Allow remote".getBytes("UTF-8")); return; }
                if (!want.equals(given)) { reply(os, 403, "text/plain", "wrong code".getBytes("UTF-8")); return; }
                streamVideo(v, os, path.equals("/snapshot.jpg"));
                return;
            }
            File f = new File(root, path.substring(1)).getCanonicalFile();
            if (!f.getPath().startsWith(root.getCanonicalPath() + File.separator) || !f.isFile()) {
                reply(os, 404, "text/plain", "not found".getBytes("UTF-8"));
                return;
            }
            String n = f.getName();
            String type = n.endsWith(".png") ? "image/png" : n.endsWith(".yaml") ? "text/plain" : "application/octet-stream";
            byte[] body = new byte[(int) f.length()];
            FileInputStream in = new FileInputStream(f);
            try { int off = 0, k; while (off < body.length && (k = in.read(body, off, body.length - off)) > 0) off += k; } finally { in.close(); }
            reply(os, 200, type, body);
        } catch (Exception ignored) {
        } finally {
            try { s.close(); } catch (Exception ignored) { }
        }
    }

    private String index() {
        StringBuilder sb = new StringBuilder("<html><body style='font-family:sans-serif'><h2>Stormy maps</h2>");
        File[] dirs = root.listFiles();
        if (dirs == null || dirs.length == 0) sb.append("<p>No maps saved yet.</p>");
        else {
            Arrays.sort(dirs);
            for (File d : dirs) {
                if (!d.isDirectory()) continue;
                sb.append("<h3>").append(d.getName()).append("</h3><p>");
                File[] fs = d.listFiles();
                if (fs != null) {
                    Arrays.sort(fs);
                    for (File f : fs) {
                        String href = d.getName() + "/" + f.getName();
                        sb.append("<a href='/").append(href).append("' download>").append(f.getName()).append("</a> &nbsp; ");
                    }
                    sb.append("<br><img src='/").append(d.getName()).append("/map.png' style='max-width:600px;border:1px solid #888'>");
                }
                sb.append("</p>");
            }
        }
        return sb.append("</body></html>").toString();
    }

    private static void reply(OutputStream os, int code, String type, byte[] body) throws java.io.IOException {
        String h = "HTTP/1.0 " + code + (code == 200 ? " OK" : " Error") + "\r\nContent-Type: " + type
                + "\r\nContent-Length: " + body.length + "\r\nConnection: close\r\n\r\n";
        os.write(h.getBytes("US-ASCII"));
        os.write(body);
        os.flush();
    }
}
