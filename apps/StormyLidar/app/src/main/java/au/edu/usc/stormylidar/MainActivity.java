package au.edu.usc.stormylidar;

import android.app.Activity;
import android.graphics.Color;
import android.os.Bundle;
import android.text.InputType;
import android.util.Log;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.Spinner;
import android.widget.TextView;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.Set;
import java.util.TreeSet;

/**
 * Stormy Functions (formerly Stormy LiDAR): LiDAR viewer + manual drive. Talks to the ROS master on the lower
 * computer directly (not through UBTECH's port-6868 bridge), draws any
 * sensor_msgs/LaserScan topic, and when drive is enabled publishes
 * geometry_msgs/Twist from an on-screen dead-man joystick.
 */
public class MainActivity extends Activity {
    private static final String DEFAULT_MASTER = "http://192.168.100.10:11311";
    /** UBTECH's own joystick input: /joystick_controller applies /laser_boundary_limit, then drives /cmd_vel_chassis. */
    private static final String DEFAULT_DRIVE_TOPIC = "/joystick/cmd_vel";
    static final double MAX_LINEAR = 0.20;
    static final double MAX_ANGULAR = 0.50;
    /** Forward-stop distance choices (m); cycled by the Stop button, saved in prefs. */
    static final float[] STOP_CHOICES = {0.25f, 0.35f, 0.50f};
    static volatile float frontStopM = 0.35f;
    static final float FRONT_HALF_ANGLE = (float) Math.toRadians(20);
    static final long SCAN_FRESH_MS = 1000;
    static final long CONTROL_PERIOD_MS = 100;
    /** After the stick is released, keep sending zero for this many control periods (0.5 s), then go quiet. */
    static final int ZERO_TICKS_AFTER_RELEASE = 5;

    private EditText masterField;
    private Spinner topicSpinner;
    private TextView status;
    private TextView topicsText;
    private ScanView scanView;
    private Button connectButton;
    private final List<String> scanTopics = new ArrayList<>();
    private ArrayAdapter<String> topicAdapter;

    private EditText driveTopicField;
    private TextView driveStatus;
    private JoystickView joystick;
    private Button driveButton;
    private volatile LaserScan lastScan;
    private volatile long lastScanAt;
    private volatile TwistPublisher publisher;
    private volatile Thread controlThread;
    private volatile boolean resumed;

    private volatile Thread worker;
    private volatile RosClient.Subscription sub;

    // ---- on-screen log
    static final String TAG = "StormyLidar";
    private static final int LOG_LINES = 300;
    private Button logButton;
    private TextView logText;
    private ScrollView logScroll;
    private volatile boolean logVisible;
    private volatile Thread logThread;

    static void L(String s) { Log.i(TAG, s); }

    // ---- on-head mapping
    private MapView mapView;
    private Button mapButton, viewButton;
    private TextView mapStatus;
    private volatile Mapper mapper;
    private volatile Odometry lastOdom;
    // ---- remote drive (laptop / AX12 over Wi-Fi, UDP)
    private volatile RemoteDriveReceiver receiver;
    private volatile String driveState = "IDLE";
    private Button remoteButton;
    private TextView remoteStatus;
    private volatile long odomCount;
    private volatile Thread odomThread, mapThread;
    private volatile RosClient.Subscription odomSub;
    private final java.util.concurrent.atomic.AtomicReference<LaserScan> pendingScan =
            new java.util.concurrent.atomic.AtomicReference<>();
    private MapServer mapServer;
    private boolean showingMap;

    private java.io.File mapsDir() {
        java.io.File base = getExternalFilesDir(null);
        if (base == null) base = getFilesDir();
        return new java.io.File(base, "maps");
    }

    private void setMapStatus(final String s) {
        runOnUiThread(new Runnable() { @Override public void run() { mapStatus.setText(s); } });
    }

    private void showMapView(boolean map) {
        showingMap = map;
        mapView.setVisibility(map ? View.VISIBLE : View.GONE);
        scanView.setVisibility(map ? View.GONE : View.VISIBLE);
        viewButton.setText(map ? "Scan view" : "Map view");
    }

    private void startMapping() {
        if (worker == null) {
            int i = scanTopics.indexOf("/scan");
            if (i >= 0) topicSpinner.setSelection(i);
            startStream();
        }
        final String master = masterField.getText().toString().trim();
        mapButton.setText("Stop mapping");
        showMapView(true);
        mapView.clear();
        mapView.setText("Map: setting up ...");
        L("map: starting");
        Thread setup = new Thread(new Runnable() {
            @Override public void run() {
                Thread me = Thread.currentThread();
                try {
                    RosClient ros = new RosClient(master);
                    String odomTopic = null;
                    for (String t : new String[]{"/odom_filtered", "/odom"}) {
                        if (!ros.getPublishers(t).isEmpty()) { odomTopic = t; break; }
                    }
                    odomCount = 0;
                    lastOdom = null;
                    if (odomTopic != null) startOdom(master, odomTopic);
                    setMapStatus("Waiting for odometry (" + odomTopic + ") and a scan ...");
                    long until = System.currentTimeMillis() + 6000;
                    while (mapThread == me && System.currentTimeMillis() < until
                            && ((odomTopic != null && lastOdom == null) || lastScan == null)) Thread.sleep(100);
                    if (mapThread != me) return;
                    Odometry o = lastOdom;
                    LaserScan s = lastScan;
                    String base = o != null && o.childFrameId.length() > 0 ? o.childFrameId : "base_link";
                    String laserFrame = s != null && s.frameId.length() > 0
                            ? (s.frameId.startsWith("/") ? s.frameId.substring(1) : s.frameId) : "laser_link";
                    setMapStatus("Looking up LiDAR mounting " + base + " -> " + laserFrame + " ...");
                    TfLookup tf = new TfLookup();
                    TfLookup.Xf x = tf.lookup(ros, base, laserFrame);
                    L("map: odom " + odomTopic + (o == null ? " (no data!)" : " child " + o.childFrameId + " frame " + o.frameId));
                    L("map: tf " + base + " -> " + laserFrame + " = " + x + "\n" + tf.report);
                    if (mapThread != me) return;
                    Mapper m = new Mapper(x);
                    mapper = m;
                    final String setupInfo = "odom " + (o == null ? "NONE (scan matching only)" : odomTopic)
                            + ", LiDAR at " + m.laserInfo;
                    L("map: running, " + setupInfo);
                    long lastDraw = 0;
                    while (mapThread == me) {
                        LaserScan scan = pendingScan.getAndSet(null);
                        if (scan == null) { Thread.sleep(15); continue; }
                        m.addScan(scan, lastOdom);
                        long now = System.currentTimeMillis();
                        if (now - lastDraw > 500) {
                            lastDraw = now;
                            final Mapper.Snapshot sn = m.snapshot(900);
                            Odometry oo = lastOdom;
                            boolean odomStale = odomTopic != null && (oo == null || now - oo.receivedAt > 1500);
                            final String st = String.format(java.util.Locale.US,
                                    "Mapping: %d scans, %d added, %d odom msgs, matched %d, rejected %d, last match %.0f%%\n"
                                            + "pose x=%.2f y=%.2f yaw=%.0f°\n%s%s",
                                    m.scans, m.integratedCount(), odomCount, m.matched, m.rejected, m.lastScorePct,
                                    m.px, m.py, Math.toDegrees(m.pth), setupInfo,
                                    odomStale ? "\nWARNING: odometry stale" : "");
                            runOnUiThread(new Runnable() { @Override public void run() {
                                mapView.setSnapshot(sn);
                                mapStatus.setText(st);
                            } });
                        }
                    }
                } catch (InterruptedException ignored) {
                } catch (Throwable e) {
                    Log.w(TAG, "map: failed", e);
                    setMapStatus("Mapping failed: " + e);
                }
            }
        }, "mapper");
        mapThread = setup;
        setup.start();
    }

    private void startOdom(final String master, final String topic) {
        Thread t = new Thread(new Runnable() {
            @Override public void run() {
                Thread me = Thread.currentThread();
                RosClient ros = new RosClient(master);
                while (odomThread == me) {
                    try {
                        List<String> pubs = ros.getPublishers(topic);
                        if (pubs.isEmpty()) throw new Exception("no publisher for " + topic);
                        odomSub = ros.subscribe(ros.lookupNode(pubs.get(0)), topic, Odometry.TYPE, Odometry.MD5);
                        L("map: odometry connected " + topic + " via " + pubs.get(0));
                        while (odomThread == me) { lastOdom = Odometry.parse(odomSub.next()); odomCount++; }
                    } catch (Exception e) {
                        if (odomThread != me) break;
                        Log.w(TAG, "map: odometry error", e);
                        try { Thread.sleep(2000); } catch (InterruptedException ie) { break; }
                    } finally {
                        RosClient.Subscription s = odomSub;
                        if (s != null) s.close();
                        odomSub = null;
                    }
                }
            }
        }, "odom");
        odomThread = t;
        t.start();
    }

    private void stopMapping() {
        Thread m = mapThread, o = odomThread;
        mapThread = null;
        odomThread = null;
        RosClient.Subscription s = odomSub;
        if (s != null) s.close();
        if (m != null) m.interrupt();
        if (o != null) o.interrupt();
        if (mapButton != null) mapButton.setText("Start new map");
        if (m != null) L("map: stopped");
    }

    private void saveMap() {
        final Mapper m = mapper;
        if (m == null) { setMapStatus("Nothing to save yet: start mapping first."); return; }
        final String name = "map_" +new java.text.SimpleDateFormat("yyyyMMdd_HHmmss", java.util.Locale.US)
                .format(new java.util.Date());
        setMapStatus("Saving " + name + " ...");
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    java.io.File dir = new java.io.File(mapsDir(), name);
                    String info = m.save(dir, name);
                    L("map: saved " + dir + " " + info);
                    String ip = MapServer.wlanIp();
                    String base = "http://" + (ip == null ? "HEAD_IP" : ip) + ":" + MapServer.PORT + "/";
                    String sb = "Saved " + name + ": " + info + "\n" + dir
                            + "\nDownload: " + base + name + "/map.pgm\n          " + base + name + "/map.yaml"
                            + "\nAll maps: " + base;
                    L("map: download " + base + name + "/map.pgm");
                    setMapStatus(sb.toString());
                } catch (Exception e) {
                    Log.w(TAG, "map: save failed", e);
                    setMapStatus("Save failed: " + e);
                }
            }
        }, "map-save").start();
    }

    // ---- UBTECH voice assistant (corner helper face + prompt bubbles)
    private TextView assistStatus;

    private static final String ROSA_JAR = "/system/framework/rosa.jar";
    private static ClassLoader rosaLoader;

    /**
     * Gets UBTECH's AssistantManager from the head's own system library by loading rosa.jar at
     * runtime, so the APK needs no UBTECH permission or uses-library entry in its manifest.
     */
    private Object assistantManager() throws Exception {
        synchronized (MainActivity.class) {
            if (rosaLoader == null) {
                if (!new java.io.File(ROSA_JAR).exists()) throw new java.io.FileNotFoundException(ROSA_JAR);
                rosaLoader = new dalvik.system.PathClassLoader(ROSA_JAR, getClassLoader());
                L("assistant: loaded " + ROSA_JAR);
            }
        }
        Class<?> amClass = rosaLoader.loadClass("com.ubtechinc.cruzr.assistant.sdk.AssistantManager");
        return amClass.getMethod("get", android.content.Context.class).invoke(null, getApplicationContext());
    }

    /** Turns UBTECH's voice assistant overlay off or on via its SDK. Only ever called from the buttons. */
    private void setAssistant(final boolean show) {
        final String what = show ? "Show assistant" : "Hide assistant";
        assistStatus.setVisibility(View.VISIBLE);
        assistStatus.setText(what + " ...");
        new Thread(new Runnable() {
            @Override public void run() {
                String result;
                try {
                    Object am = assistantManager();
                    Class<?> c = am.getClass();
                    c.getMethod("switchAssistant", boolean.class).invoke(am, show);
                    java.lang.reflect.Method part = c.getMethod("showOrHidePart", int.class);
                    // AssistantManager constants: SHOW_WAKEUP=0, HIDE_WAKEUP=1, SHOW_MESSAGE=2, HIDE_MESSAGE=3
                    part.invoke(am, show ? 0 : 1);
                    part.invoke(am, show ? 2 : 3);
                    result = what + ": sent to UBTECH assistant (switchAssistant(" + show + ") + parts).";
                    L("assistant: " + result);
                } catch (Throwable t) {
                    Throwable cause = t instanceof java.lang.reflect.InvocationTargetException && t.getCause() != null
                            ? t.getCause() : t;
                    result = what + " failed: " + cause;
                    Log.w(TAG, "assistant: " + what + " failed", cause);
                }
                final String r = result;
                runOnUiThread(new Runnable() { @Override public void run() { assistStatus.setText(r); } });
            }
        }, "assistant").start();
    }

    private static final String PREFS = "stormy";
    private static final String PREF_HIDE = "hideAssistant";
    private static final String PREF_STOP = "frontStopM";
    private static final String PREF_CAM = "camMode";
    private Button camButton;
    private int camMode;

    /** Read-only diagnostics for /diag.txt: camera attempts, UBTECH limit parameters, drive state, own log tail. */
    private String diagText() {
        StringBuilder sb = new StringBuilder();
        sb.append("Stormy Functions ").append(versionName()).append("\n\n== Video ==\n");
        VideoRelay v = MapServer.video;
        if (v != null) {
            sb.append(v.info).append(", viewers ").append(v.viewers()).append('\n');
            synchronized (v.attempts) { sb.append(v.attempts); }
        }
        sb.append(UbtCamera.status()).append("\ncamera log (survives restarts):\n").append(readFileTail("camera_log.txt"));
        sb.append("\n== Drive ==\nstate ").append(driveState).append(", stop ").append(frontStopM)
          .append(" m, cone +/-").append(Math.round(Math.toDegrees(FRONT_HALF_ANGLE))).append(" deg");
        LaserScan s = lastScan;
        if (s != null) sb.append(", front clearance ").append(frontClearance(s)).append(" m, scan age ")
                .append(System.currentTimeMillis() - lastScanAt).append(" ms");
        sb.append("\n\n== Power ==\nbattery label: ").append(batteryText == null ? "?" : batteryText.getText())
          .append("\npower log (survives restarts):\n").append(readPowerLog());
        sb.append("\n== ROS services (read-only; probe=1 header only, never called) ==\n");
        try {
            RosClient ros = new RosClient(masterField.getText().toString().trim());
            Object[] st = ros.getSystemState();
            java.util.regex.Pattern interesting = java.util.regex.Pattern.compile("(?i)power|shutdown|poweroff|halt|relay|battery|chassis|system");
            java.util.List<String> lines = new ArrayList<>();
            for (Object o : (Object[]) st[2]) {
                Object[] e = (Object[]) o;
                String name = (String) e[0];
                StringBuilder line = new StringBuilder(name).append("  <- ").append(Arrays.toString((Object[]) e[1]));
                if (interesting.matcher(name).find()) {
                    try {
                        Map<String, String> h = ros.probeService(name);
                        line.append("  type=").append(h.get("type")).append(" md5=").append(h.get("md5sum"));
                        if (h.containsKey("error")) line.append(" error=").append(h.get("error"));
                    } catch (Exception ex) {
                        line.append("  (probe failed: ").append(ex.getMessage()).append(")");
                    }
                    line.insert(0, "* ");
                } else {
                    line.insert(0, "  ");
                }
                lines.add(line.toString());
            }
            java.util.Collections.sort(lines);
            sb.append(lines.size()).append(" services (* = power/chassis/system match, probed)\n");
            for (String l : lines) sb.append(l).append('\n');
            sb.append("\n== Topics matching power/chassis/battery/system/ubt/shutdown ==\n");
            java.util.regex.Pattern tp = java.util.regex.Pattern.compile("(?i)power|chassis|battery|system|ubt|shutdown|halt");
            Map<String, String> types = ros.getTopicTypes();
            Map<String, String> pubs = new HashMap<>(), subs = new HashMap<>();
            for (Object o : (Object[]) st[0]) { Object[] e = (Object[]) o; pubs.put((String) e[0], Arrays.toString((Object[]) e[1])); }
            for (Object o : (Object[]) st[1]) { Object[] e = (Object[]) o; subs.put((String) e[0], Arrays.toString((Object[]) e[1])); }
            Set<String> all = new TreeSet<>(types.keySet());
            all.addAll(pubs.keySet());
            all.addAll(subs.keySet());
            for (String t : all) {
                if (!tp.matcher(t).find()) continue;
                sb.append(t).append(" [").append(types.get(t)).append("] pub=").append(pubs.get(t)).append(" sub=").append(subs.get(t)).append('\n');
            }
        } catch (Exception e) {
            sb.append("service listing failed: ").append(e).append('\n');
        }
        sb.append("\n== ROS params matching boundary/limit/joystick/laser/obstacle/stop (read-only) ==\n");
        try {
            RosClient ros = new RosClient(masterField.getText().toString().trim());
            java.util.regex.Pattern p = java.util.regex.Pattern.compile("(?i)boundary|limit|joystick|laser|obstacle|stop|safe|dist");
            for (String n : ros.getParamNames()) {
                if (!p.matcher(n).find()) continue;
                Object val;
                try { val = ros.getParam(n); } catch (Exception e) { val = "(" + e.getMessage() + ")"; }
                sb.append(n).append(" = ").append(val instanceof Object[] ? Arrays.toString((Object[]) val) : val).append('\n');
            }
        } catch (Exception e) {
            sb.append("param read failed: ").append(e).append('\n');
        }
        sb.append("\n== App log (tail) ==\n").append(readOwnLog());
        return sb.toString();
    }

    private void rememberHidden(boolean hidden) {
        getSharedPreferences(PREFS, MODE_PRIVATE).edit().putBoolean(PREF_HIDE, hidden).apply();
        L("assistant: remember hidden=" + hidden);
    }

    private void toggleLog() {
        logVisible = !logVisible;
        logText.setVisibility(logVisible ? View.VISIBLE : View.GONE);
        topicsText.setVisibility(logVisible ? View.GONE : View.VISIBLE);
        logButton.setText(logVisible ? "Topics" : "Log");
        if (logVisible) startLogRefresh(); else logThread = null;
    }

    private void startLogRefresh() {
        Thread t = new Thread(new Runnable() {
            @Override public void run() {
                Thread me = Thread.currentThread();
                while (logThread == me && logVisible) {
                    final String s = readOwnLog();
                    runOnUiThread(new Runnable() { @Override public void run() {
                        logText.setText(s);
                        logScroll.post(new Runnable() { @Override public void run() {
                            logScroll.fullScroll(View.FOCUS_DOWN);
                        } });
                    } });
                    try { Thread.sleep(2000); } catch (InterruptedException e) { break; }
                }
            }
        }, "log-refresh");
        logThread = t;
        t.start();
    }

    /** Last LOG_LINES lines of this app's own logcat (Android 5 lets an app read its own lines). */
    static String readOwnLog() {
        String pid = String.valueOf(android.os.Process.myPid());
        java.util.ArrayDeque<String> lines = new java.util.ArrayDeque<>();
        Process p = null;
        try {
            p = new ProcessBuilder("logcat", "-d", "-v", "time").redirectErrorStream(true).start();
            java.io.BufferedReader r = new java.io.BufferedReader(
                    new java.io.InputStreamReader(p.getInputStream(), "UTF-8"));
            String line;
            // -v time lines look like "12-08 12:01:41.475 I/Tag( 7037): msg"; keep only our pid.
            java.util.regex.Pattern own = java.util.regex.Pattern.compile("\\(\\s*" + pid + "\\)");
            while ((line = r.readLine()) != null) {
                if (!own.matcher(line).find()) continue;
                lines.addLast(line);
                if (lines.size() > LOG_LINES) lines.removeFirst();
            }
        } catch (Exception e) {
            lines.addLast("(could not read logcat: " + e + ")");
        } finally {
            if (p != null) p.destroy();
        }
        StringBuilder sb = new StringBuilder();
        for (String l : lines) sb.append(l).append('\n');
        return sb.length() == 0 ? "(no log lines yet)" : sb.toString();
    }

    private void copyPanel() {
        String what = logVisible ? logText.getText().toString() : topicsText.getText().toString();
        android.content.ClipboardManager cm =
                (android.content.ClipboardManager) getSystemService(CLIPBOARD_SERVICE);
        cm.setPrimaryClip(android.content.ClipData.newPlainText("Stormy Functions", what));
        android.widget.Toast.makeText(this, (logVisible ? "Log" : "Topic list") + " copied ("
                + what.length() + " chars)", android.widget.Toast.LENGTH_SHORT).show();
    }

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.HORIZONTAL);
        root.setBackgroundColor(Color.rgb(24, 26, 31));

        LinearLayout side = new LinearLayout(this);
        side.setOrientation(LinearLayout.VERTICAL);
        side.setPadding(24, 24, 24, 24);

        side.addView(text("Stormy Functions  v" + versionName(), 30, Color.WHITE));

        // Top row, always visible: voice-assistant helper on/off + log/copy/exit.
        LinearLayout logRow = new LinearLayout(this);
        logRow.setOrientation(LinearLayout.HORIZONTAL);
        Button hideAssist = new Button(this);
        hideAssist.setText("Hide helper");
        hideAssist.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { rememberHidden(true); setAssistant(false); }
        });
        logRow.addView(hideAssist, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button showAssist = new Button(this);
        showAssist.setText("Show helper");
        showAssist.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { rememberHidden(false); setAssistant(true); }
        });
        logRow.addView(showAssist, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        side.addView(logRow);
        assistStatus = text("", 16, Color.rgb(200, 180, 255));
        assistStatus.setVisibility(View.GONE);
        side.addView(assistStatus);

        // Everything below the fixed top row scrolls. The scan/map view and joystick live
        // in the right-hand panel, outside this ScrollView, so joystick drags never scroll.
        final ScrollView controlsScroll = new ScrollView(this);
        controlsScroll.setFillViewport(true);
        final LinearLayout controls = new LinearLayout(this);
        controls.setOrientation(LinearLayout.VERTICAL);
        controlsScroll.addView(controls, new ScrollView.LayoutParams(
                ScrollView.LayoutParams.MATCH_PARENT, ScrollView.LayoutParams.WRAP_CONTENT));
        side.addView(controlsScroll, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));

        masterField = new EditText(this);
        masterField.setText(DEFAULT_MASTER);
        masterField.setSingleLine(true);
        masterField.setTextColor(Color.WHITE);
        masterField.setInputType(InputType.TYPE_TEXT_VARIATION_URI);
        controls.addView(masterField);

        LinearLayout scanRow = new LinearLayout(this);
        scanRow.setOrientation(LinearLayout.HORIZONTAL);
        Button find = new Button(this);
        find.setText("Find scan topics");
        find.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { findTopics(); }
        });
        scanRow.addView(find, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        connectButton = new Button(this);
        connectButton.setText("Show scan");
        connectButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                if (worker != null) stopStream(); else startStream();
            }
        });
        scanRow.addView(connectButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        controls.addView(scanRow);

        topicSpinner = new Spinner(this);
        topicAdapter = new ArrayAdapter<>(this, android.R.layout.simple_spinner_dropdown_item, scanTopics);
        topicSpinner.setAdapter(topicAdapter);
        controls.addView(topicSpinner);

        status = text("Tap \"Find scan topics\".", 22, Color.rgb(230, 200, 120));
        controls.addView(status);

        controls.addView(text("Drive topic (geometry_msgs/Twist):", 18, Color.rgb(160, 166, 176)));
        driveTopicField = new EditText(this);
        driveTopicField.setText(DEFAULT_DRIVE_TOPIC);
        driveTopicField.setSingleLine(true);
        driveTopicField.setTextColor(Color.WHITE);
        driveTopicField.setInputType(InputType.TYPE_TEXT_VARIATION_URI);
        controls.addView(driveTopicField);

        LinearLayout driveRow = new LinearLayout(this);
        driveRow.setOrientation(LinearLayout.HORIZONTAL);
        driveButton = new Button(this);
        driveButton.setText("Enable drive");
        driveButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                if (publisher != null) disableDrive("Drive disabled."); else { ensureScan(); enableDrive(); }
            }
        });
        driveRow.addView(driveButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        remoteButton = new Button(this);
        remoteButton.setText("Allow remote");
        remoteButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { toggleRemote(); }
        });
        driveRow.addView(remoteButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        camButton = new Button(this);
        camMode = getSharedPreferences(PREFS, MODE_PRIVATE).getInt(PREF_CAM, 0);
        camButton.setText("Cam: " + VideoRelay.modeName(camMode));
        camButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                int n = 0;
                try { n = android.hardware.Camera.getNumberOfCameras(); } catch (Throwable ignored) { }
                int next = camMode + 1;
                if (next == 1 && n < 2) next = VideoRelay.MODE_ROS;          // skip head cam 1 if absent
                if (next > VideoRelay.MODE_ROS) next = 0;
                camMode = next;
                getSharedPreferences(PREFS, MODE_PRIVATE).edit().putInt(PREF_CAM, camMode).apply();
                camButton.setText("Cam: " + VideoRelay.modeName(camMode));
                VideoRelay vr = MapServer.video;
                if (vr != null) vr.setMode(camMode);
                L("video: source set to " + VideoRelay.modeName(camMode));
            }
        });
        driveRow.addView(camButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        frontStopM = getSharedPreferences(PREFS, MODE_PRIVATE).getFloat(PREF_STOP, 0.35f);
        final Button stopDist = new Button(this);
        stopDist.setText(String.format(java.util.Locale.US, "Stop %.2f m", frontStopM));
        stopDist.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                int i = 0;
                for (int k = 0; k < STOP_CHOICES.length; k++) if (Math.abs(STOP_CHOICES[k] - frontStopM) < 0.01f) i = k;
                frontStopM = STOP_CHOICES[(i + 1) % STOP_CHOICES.length];
                getSharedPreferences(PREFS, MODE_PRIVATE).edit().putFloat(PREF_STOP, frontStopM).apply();
                stopDist.setText(String.format(java.util.Locale.US, "Stop %.2f m", frontStopM));
                L("drive: front stop distance " + frontStopM + " m");
            }
        });
        driveRow.addView(stopDist, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button stop = new Button(this);
        stop.setText("STOP");
        stop.setTextColor(Color.WHITE);
        stop.setBackgroundColor(Color.rgb(200, 40, 40));
        stop.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { disableDrive("STOP pressed."); }
        });
        logRow.addView(stop, 0, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));   // STOP: first in the fixed top row
        controls.addView(driveRow);

        driveStatus = text(String.format("Drive off. Caps: %.2f m/s, %.2f rad/s.", MAX_LINEAR, MAX_ANGULAR),
                18, Color.rgb(150, 200, 255));
        driveStatus.setMaxLines(3);
        controls.addView(driveStatus);
        remoteStatus = text("Remote: off (enable drive, then \"Allow remote\").", 16, Color.rgb(255, 170, 120));
        remoteStatus.setMaxLines(3);
        controls.addView(remoteStatus);

        controls.addView(text("Waist swivel (held automatically at start and on Enable drive):", 18, Color.rgb(160, 166, 176)));
        LinearLayout swivelRow = new LinearLayout(this);
        Button holdSwivel = new Button(this);
        holdSwivel.setText("Hold swivel");
        holdSwivel.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { holdSwivel("button"); }
        });
        swivelRow.addView(holdSwivel, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button freeSwivel = new Button(this);
        freeSwivel.setText("Free swivel");
        freeSwivel.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { freeSwivel(); }
        });
        swivelRow.addView(freeSwivel, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        controls.addView(swivelRow);
        swivelStatus = text("Swivel: not held yet.", 16, Color.rgb(255, 200, 80));
        swivelStatus.setMaxLines(2);
        controls.addView(swivelStatus);

        controls.addView(text("Mapping (Nav2 map, built on the head):", 18, Color.rgb(160, 166, 176)));
        LinearLayout mapRow = new LinearLayout(this);
        mapRow.setOrientation(LinearLayout.HORIZONTAL);
        mapButton = new Button(this);
        mapButton.setText("Start mapping");
        mapButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { if (mapThread != null) stopMapping(); else startMapping(); }
        });
        mapRow.addView(mapButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button saveMap = new Button(this);
        saveMap.setText("Save map");
        saveMap.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { saveMap(); }
        });
        mapRow.addView(saveMap, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        viewButton = new Button(this);
        viewButton.setText("Map view");
        viewButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { showMapView(!showingMap); }
        });
        mapRow.addView(viewButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        controls.addView(mapRow);
        mapStatus = text("Not mapping.", 16, Color.rgb(150, 230, 200));
        mapStatus.setMaxLines(6);
        status.setMaxLines(3);
        controls.addView(mapStatus);

        logButton = new Button(this);
        logButton.setText("Log");
        logButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { toggleLog(); }
        });
        logRow.addView(logButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button copy = new Button(this);
        copy.setText("Copy");
        copy.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { copyPanel(); }
        });
        logRow.addView(copy, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        Button exit = new Button(this);
        exit.setText("Exit");
        exit.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) {
                L("exit pressed");
                disableDrive("App closed.");
                stopStream();
                finish();
            }
        });
        logRow.addView(exit, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        batteryText = text("Batt --", 16, Color.rgb(200, 220, 160));
        batteryText.setGravity(Gravity.CENTER);
        logRow.addView(batteryText, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 0.8f));
        Button powerOff = new Button(this);
        powerOff.setText("Power off");
        powerOff.setTextColor(Color.WHITE);
        powerOff.setBackgroundColor(Color.rgb(110, 10, 10));
        powerOff.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { confirmPowerOff(); }
        });
        LinearLayout.LayoutParams pp = new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1.2f);
        pp.setMargins(24, 0, 0, 0);   // gap so it sits apart from the other buttons
        logRow.addView(powerOff, pp);

        topicsText = text("", 18, Color.rgb(160, 166, 176));
        logText = text("", 14, Color.rgb(190, 220, 170));
        logText.setTypeface(android.graphics.Typeface.MONOSPACE);
        logText.setVisibility(View.GONE);
        LinearLayout scrollBody = new LinearLayout(this);
        scrollBody.setOrientation(LinearLayout.VERTICAL);
        scrollBody.addView(topicsText);
        scrollBody.addView(logText);
        // Inner log/topic box: fixed height, scrolls on its own (stops the outer panel stealing the drag).
        logScroll = new ScrollView(this);
        logScroll.addView(scrollBody);
        logScroll.setOnTouchListener(new View.OnTouchListener() {
            @Override public boolean onTouch(View v, android.view.MotionEvent e) {
                v.getParent().requestDisallowInterceptTouchEvent(
                        e.getActionMasked() != android.view.MotionEvent.ACTION_UP
                        && e.getActionMasked() != android.view.MotionEvent.ACTION_CANCEL);
                return false;
            }
        });
        controls.addView(logScroll, new LinearLayout.LayoutParams(LinearLayout.LayoutParams.MATCH_PARENT, 450));

        scanView = new ScanView(this);
        joystick = new JoystickView(this);
        FrameLayout right = new FrameLayout(this);
        right.addView(scanView, new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        mapView = new MapView(this);
        mapView.setVisibility(View.GONE);
        right.addView(mapView, new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        FrameLayout.LayoutParams jp = new FrameLayout.LayoutParams(420, 420, Gravity.BOTTOM | Gravity.END);
        jp.setMargins(0, 0, 30, 30);
        right.addView(joystick, jp);

        root.addView(side, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.38f));
        root.addView(right, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.62f));
        setContentView(root);
        findTopics();
        try {
            sdkClass("com.ubtrobot.Robot").getMethod("initialize", android.content.Context.class)
                    .invoke(null, getApplicationContext());
            L("power: Cruzr SDK initialised");
        } catch (Throwable t) {
            Log.w(TAG, "power: Cruzr SDK init failed", t);
            L("power: Cruzr SDK init failed: " + t);
        }
        startBatteryRefresh();
        // UBTECH visual service: we borrow the head camera from it while a remote viewer watches.
        UbtCamera.setSink(new UbtCamera.Sink() { @Override public void log(String line) { fileLog("camera_log.txt", line); } });
        UbtCamera.bind(this);
        new Thread(new Runnable() {
            @Override public void run() { UbtCamera.openCamera("app start: in case an earlier crash left it closed"); }
        }, "camera-startup").start();
        MapServer.video = new VideoRelay(masterField.getText().toString().trim());
        MapServer.video.mode = camMode;
        L("video: " + VideoRelay.describeCameras() + ", source " + VideoRelay.modeName(camMode));
        MapServer.diag = new MapServer.Diag() { @Override public String text() { return diagText(); } };
        mapServer = new MapServer(mapsDir());
        try {
            mapsDir().mkdirs();
            mapServer.start();
            L("map: download server on port " + MapServer.PORT + " " + MapServer.urls());
        } catch (Exception e) {
            Log.w(TAG, "map: download server failed", e);
            mapServer = null;
        }
        swivel = new SwivelHold(masterField.getText().toString().trim());
        swivelStatus.postDelayed(new Runnable() {
            @Override public void run() { holdSwivel("app start"); }
        }, 2000);
    }

    // ---------------------------------------------------------------- swivel

    private SwivelHold swivel;
    private TextView swivelStatus;
    private volatile boolean swivelBusy;

    private void setSwivelStatus(final String s) {
        L("swivel: " + s);
        runOnUiThread(new Runnable() { @Override public void run() { swivelStatus.setText("Swivel: " + s); } });
    }

    /** Holds the waist swivel at its current angle (one command; see SwivelHold). */
    private void holdSwivel(final String why) {
        if (swivel == null || swivelBusy) return;
        swivelBusy = true;
        setSwivelStatus("holding (" + why + ") ...");
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    double a = swivel.hold();
                    setSwivelStatus(String.format(java.util.Locale.US, "HELD at %.1f° (%s).", a, why));
                } catch (Exception e) {
                    setSwivelStatus("hold failed (" + why + "): " + e.getMessage());
                    Log.w(TAG, "swivel hold failed", e);
                } finally {
                    swivelBusy = false;
                }
            }
        }, "swivel-hold").start();
    }

    /** Relaxes the swivel (and head pitch) so the top half can be turned by hand. */
    private void freeSwivel() {
        if (swivel == null || swivelBusy) return;
        swivelBusy = true;
        setSwivelStatus("freeing ...");
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    swivel.free();
                    setSwivelStatus("FREE (turn by hand; Hold swivel or Enable drive holds it again).");
                } catch (Exception e) {
                    setSwivelStatus("free failed: " + e.getMessage());
                    Log.w(TAG, "swivel free failed", e);
                } finally {
                    swivelBusy = false;
                }
            }
        }, "swivel-free").start();
    }

    private String versionName() {
        try {
            return getPackageManager().getPackageInfo(getPackageName(), 0).versionName;
        } catch (Exception e) {
            return "?";
        }
    }

    private TextView text(String s, int sp, int color) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(sp * 0.6f);
        t.setTextColor(color);
        t.setGravity(Gravity.START);
        t.setPadding(0, 8, 0, 8);
        return t;
    }

    private void setStatus(final String s) {
        runOnUiThread(new Runnable() { @Override public void run() { status.setText(s); } });
    }

    private void findTopics() {
        final String master = masterField.getText().toString().trim();
        setStatus("Asking ROS master " + master + " ...");
        L("findTopics: asking " + master);
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    RosClient rc = new RosClient(master);
                    final Map<String, String> types = rc.getTopicTypes();
                    logSystemState(rc, types);
                    final List<String> scans = new ArrayList<>();
                    final StringBuilder all = new StringBuilder();
                    for (Map.Entry<String, String> e : types.entrySet()) {
                        all.append(e.getKey()).append("  [").append(e.getValue()).append("]\n");
                        if (LaserScan.TYPE.equals(e.getValue())) scans.add(e.getKey());
                    }
                    L("findTopics: " + types.size() + " topics, scan topics " + scans);
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            scanTopics.clear();
                            scanTopics.addAll(scans);
                            topicAdapter.notifyDataSetChanged();
                            if (scans.contains("/scan")) topicSpinner.setSelection(scans.indexOf("/scan"));
                            if (scanWanted && worker == null && !scans.isEmpty()) { scanWanted = false; L("drive: starting LiDAR scan automatically"); startStream(); }
                            topicsText.setText("All topics (" + types.size() + "):\n" + all);
                            status.setText(scans.isEmpty()
                                    ? "Master answered, but no sensor_msgs/LaserScan topic is published."
                                    : "Found " + scans.size() + " scan topic(s). Pick one and tap \"Show scan\".");
                        }
                    });
                } catch (Exception e) {
                    setStatus("Master error: " + e);
                    Log.w(TAG, "findTopics failed", e);
                }
            }
        }).start();
    }

    /** Logs every topic with its type, publishers and subscribers (logcat tag StormyTopics). */
    private static void logSystemState(RosClient rc, Map<String, String> types) {
        try {
            Object[] st = rc.getSystemState();
            Map<String, String> pubs = new HashMap<>(), subs = new HashMap<>();
            for (Object o : (Object[]) st[0]) { Object[] e = (Object[]) o; pubs.put((String) e[0], Arrays.toString((Object[]) e[1])); }
            for (Object o : (Object[]) st[1]) { Object[] e = (Object[]) o; subs.put((String) e[0], Arrays.toString((Object[]) e[1])); }
            Set<String> all = new TreeSet<>(types.keySet());
            all.addAll(pubs.keySet());
            all.addAll(subs.keySet());
            for (String t : all) {
                Log.i("StormyTopics", t + " | " + types.get(t) + " | pub=" + pubs.get(t) + " | sub=" + subs.get(t));
            }
        } catch (Exception ex) {
            Log.w("StormyTopics", "system state failed", ex);
        }
    }

    private boolean scanWanted;

    /** Drive needs a fresh scan for the forward stop; start the scan stream if it is not running (UI thread). */
    private void ensureScan() {
        if (worker != null) return;
        if (topicSpinner.getSelectedItem() != null) {
            L("drive: starting LiDAR scan automatically");
            startStream();
        } else {
            scanWanted = true;
            findTopics();
        }
    }

    private void startStream() {
        final String master = masterField.getText().toString().trim();
        final Object sel = topicSpinner.getSelectedItem();
        if (sel == null) { setStatus("Find scan topics first."); return; }
        final String topic = sel.toString();
        connectButton.setText("Stop scan");
        Thread t = new Thread(new Runnable() {
            @Override public void run() { stream(master, topic); }
        });
        worker = t;
        t.start();
    }

    private void stopStream() {
        Thread t = worker;
        worker = null;
        lastScan = null;
        RosClient.Subscription s = sub;
        if (s != null) s.close();
        if (t != null) t.interrupt();
        connectButton.setText("Show scan");
    }

    private void stream(String master, String topic) {
        Thread me = Thread.currentThread();
        RosClient ros = new RosClient(master);
        while (worker == me) {
            try {
                setStatus("Looking up publishers of " + topic + " ...");
                List<String> pubs = ros.getPublishers(topic);
                if (pubs.isEmpty()) throw new Exception("no publisher for " + topic);
                String node = pubs.get(0);
                String uri = ros.lookupNode(node);
                setStatus("Subscribing via " + node + " (" + uri + ") ...");
                L("scan: subscribing " + topic + " via " + node + " " + uri);
                sub = ros.subscribe(uri, topic, LaserScan.TYPE, LaserScan.MD5);
                L("scan: connected to " + sub.endpoint);
                int frames = 0;
                long t0 = System.currentTimeMillis();
                while (worker == me) {
                    LaserScan scan = LaserScan.parse(sub.next());
                    lastScan = scan;
                    lastScanAt = System.currentTimeMillis();
                    if (mapThread != null) pendingScan.set(scan);
                    scanView.setScan(scan);
                    frames++;
                    long dt = System.currentTimeMillis() - t0;
                    if (dt >= 1000) {
                        setStatus(String.format("Live: %s from %s\n%.1f Hz, %d points, frame %s",
                                topic, sub.endpoint, frames * 1000f / dt, scan.ranges.length, scan.frameId));
                        frames = 0;
                        t0 = System.currentTimeMillis();
                    }
                }
            } catch (Exception e) {
                if (worker != me) break;
                setStatus("Stream error: " + e + "\nRetrying in 3 s ...");
                Log.w(TAG, "scan stream error", e);
                try { Thread.sleep(3000); } catch (InterruptedException ie) { break; }
            } finally {
                RosClient.Subscription s = sub;
                if (s != null) s.close();
                sub = null;
            }
        }
    }

    // ---------------------------------------------------------------- drive

    static float frontClearance(LaserScan s) {
        float best = Float.POSITIVE_INFINITY;
        float a = s.angleMin;
        for (float r : s.ranges) {
            if (Math.abs(a) <= FRONT_HALF_ANGLE && !Float.isNaN(r) && !Float.isInfinite(r)
                    && r >= s.rangeMin && r <= s.rangeMax && r < best) {
                best = r;
            }
            a += s.angleIncrement;
        }
        return best;
    }

    private void setDriveStatus(final String s) {
        runOnUiThread(new Runnable() { @Override public void run() { driveStatus.setText(s); } });
    }

    private void enableDrive() {
        final String master = masterField.getText().toString().trim();
        final String topic = driveTopicField.getText().toString().trim();
        driveButton.setEnabled(false);
        setDriveStatus("Connecting drive to " + topic + " ...");
        L("drive: enabling on " + topic);
        new Thread(new Runnable() {
            @Override public void run() {
                TwistPublisher p = null;
                try {
                    RosClient ros = new RosClient(master);
                    String type = ros.getTopicTypes().get(topic);
                    if (type != null && !TwistPublisher.TYPE.equals(type)) {
                        throw new Exception(topic + " is " + type + ", not " + TwistPublisher.TYPE);
                    }
                    List<String> subs = ros.getSubscribers(topic);
                    if (subs.isEmpty()) throw new Exception("nothing on the robot subscribes to " + topic);
                    p = new TwistPublisher(master, topic);
                    p.start();
                    if (!resumed) {
                        p.stop();
                        throw new Exception("app left the foreground while connecting");
                    }
                    publisher = p;
                    L("drive: ENABLED as " + p.getCallerApi() + ", master subscribers " + subs);
                    startControlLoop(p, subs.toString());
                    holdSwivel("drive enabled");
                    runOnUiThread(new Runnable() {
                        @Override public void run() {
                            joystick.setDriveEnabled(true);
                            driveButton.setText("Disable drive");
                            driveButton.setEnabled(true);
                        }
                    });
                } catch (Exception e) {
                    if (p != null && publisher != p) p.stop();
                    setDriveStatus("Drive not enabled: " + e.getMessage());
                    Log.w(TAG, "drive enable failed", e);
                    runOnUiThread(new Runnable() {
                        @Override public void run() { driveButton.setEnabled(true); }
                    });
                }
            }
        }).start();
    }

    private volatile long lastLinkStatAt;

    private void startControlLoop(final TwistPublisher p, final String subs) {
        Thread t = new Thread(new Runnable() {
            @Override public void run() {
                Thread me = Thread.currentThread();
                int zeroTicks = 0;
                int lastLinks = -1;
                while (controlThread == me && publisher == p) {
                    double lin = 0, ang = 0;
                    String note = "";
                    boolean send;
                    RemoteDriveReceiver rx = receiver;
                    boolean local = joystick.isActive();
                    boolean remote = !local && rx != null && rx.isActive();
                    LaserScan s = lastScan;
                    boolean fresh = s != null && System.currentTimeMillis() - lastScanAt < SCAN_FRESH_MS;
                    float clear = fresh ? frontClearance(s) : Float.NaN;
                    float stopM = frontStopM;
                    boolean blocked = fresh && clear < stopM;
                    driveState = !fresh ? "NOSCAN" : blocked ? "BLOCKED" : "OK";
                    if (local || remote) {
                        if (local) {
                            lin = joystick.getY01() * MAX_LINEAR;
                            ang = -joystick.getX01() * MAX_ANGULAR;
                        } else {
                            lin = rx.lin() * MAX_LINEAR;
                            ang = rx.ang() * MAX_ANGULAR;     // receiver ang is already left-positive
                            note = "  [remote]";
                        }
                        if (lin > 0) {
                            if (!fresh) {
                                lin = 0;
                                note += "  Forward blocked: start the LiDAR scan first.";
                            } else if (blocked) {
                                lin = 0;
                                note += String.format("  Forward blocked: obstacle %.2f m ahead.", clear);
                            }
                        }
                        send = true;
                        zeroTicks = ZERO_TICKS_AFTER_RELEASE;
                    } else if (zeroTicks > 0) {
                        send = true;
                        zeroTicks--;
                    } else {
                        send = false;
                    }
                    if (send) p.publish(lin, ang);
                    int links = p.subscriberCount();
                    if (links != lastLinks) {
                        L("drive: subscriber links " + lastLinks + " -> " + links);
                        lastLinks = links;
                    }
                    setDriveStatus(String.format("Drive ON -> %d link(s) %s\nfront %s (stop %.2f)  linear %.2f m/s, angular %.2f rad/s%s%s",
                            p.subscriberCount(), subs,
                            !fresh ? "no scan" : Float.isInfinite(clear) ? "clear" : String.format("%.2f m", clear),
                            stopM, lin, ang, note, send ? "" : "  (idle, not sending)"));
                    if (rx != null) updateRemoteStatus(rx);
                    if (rx != null && System.currentTimeMillis() - lastLinkStatAt >= 10000) {
                        lastLinkStatAt = System.currentTimeMillis();
                        if (rx.isLinked() || rx.packets() > 0) L(rx.stats());
                    }
                    try { Thread.sleep(CONTROL_PERIOD_MS); } catch (InterruptedException e) { break; }
                }
                driveState = "IDLE";
            }
        }, "teleop-control");
        controlThread = t;
        t.start();
    }

    // ---------------------------------------------------------- remote drive

    private void setRemoteStatus(final String s) {
        runOnUiThread(new Runnable() { @Override public void run() { remoteStatus.setText(s); } });
    }

    private void updateRemoteStatus(RemoteDriveReceiver rx) {
        java.net.InetSocketAddress who = rx.sender();
        VideoRelay v = MapServer.video;
        setRemoteStatus(String.format(java.util.Locale.US, "Remote: %s:%d  code %s  |  %s%s  pkts %d, rejected %d\nVideo: %d viewer(s), %s",
                remoteIp(), rx.port(), rx.code(),
                rx.isActive() ? "DRIVING" : rx.isLinked() ? "linked" : "no link",
                who != null && rx.isLinked() ? " (" + who.getAddress().getHostAddress() + ")" : "",
                rx.packets(), rx.rejected(),
                v == null ? 0 : v.viewers(), v == null ? "off" : v.info));
    }

    private static String remoteIp() {
        String ip = MapServer.wlanIp();
        return ip == null ? "HEAD_IP" : ip;
    }

    private void toggleRemote() {
        if (receiver != null) { stopRemote("Remote off."); return; }
        if (publisher == null) { setRemoteStatus("Enable drive first."); return; }
        ensureScan();
        final RemoteDriveReceiver rx = new RemoteDriveReceiver(RemoteDriveReceiver.DEFAULT_PORT,
                new RemoteDriveReceiver.StateSource() {
                    @Override public String state() { return publisher == null ? "IDLE" : driveState; }
                });
        remoteButton.setEnabled(false);
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    rx.start();
                    if (publisher == null) { rx.stop(); throw new Exception("drive was turned off"); }
                    receiver = rx;
                    MapServer.videoCode = rx.code();
                    L("remote: listening on UDP " + rx.port() + " at " + remoteIp() + ", code " + rx.code());
                    RemoteKeepAliveService.start(getApplicationContext());
                    updateRemoteStatus(rx);
                    runOnUiThread(new Runnable() { @Override public void run() {
                        remoteButton.setText("Remote ON");
                        remoteButton.setEnabled(true);
                    } });
                } catch (Exception e) {
                    Log.w(TAG, "remote: start failed", e);
                    setRemoteStatus("Remote failed: " + e.getMessage());
                    runOnUiThread(new Runnable() { @Override public void run() { remoteButton.setEnabled(true); } });
                }
            }
        }, "remote-start").start();
    }

    private void stopRemote(String why) {
        RemoteDriveReceiver rx = receiver;
        receiver = null;
        MapServer.videoCode = null;
        if (rx != null) {
            rx.stop();
            L("remote: stopped (" + why + ")");
        }
        if (remoteButton != null) {
            remoteButton.setText("Allow remote");
            if (rx != null) setRemoteStatus(why);
        }
        releaseHeadCamera(why);   // covers Allow remote off, STOP, disable drive and exit
        RemoteKeepAliveService.stop(getApplicationContext());
    }

    /** Stops the video relay and, if we closed UBTECH's camera, hands it back (openCamera) off the UI thread. */
    private void releaseHeadCamera(final String why) {
        final VideoRelay v = MapServer.video;
        if (v == null && !UbtCamera.isBorrowed()) return;
        new Thread(new Runnable() {
            @Override public void run() {
                if (v != null) v.stopAndWait(3000);   // relay releases the camera and gives it back itself
                UbtCamera.giveBack(why);               // no-op unless still borrowed
            }
        }, "camera-release").start();
    }

    private void disableDrive(final String why) {
        stopRemote(why);
        joystick.setDriveEnabled(false);
        if (publisher != null || why.startsWith("STOP")) L("drive: disable (" + why + ")");
        final TwistPublisher p = publisher;
        publisher = null;
        Thread c = controlThread;
        controlThread = null;
        if (c != null) c.interrupt();
        driveButton.setText("Enable drive");
        if (p == null) { setDriveStatus(why); return; }
        new Thread(new Runnable() {
            @Override public void run() {
                for (int i = 0; i < 5; i++) {
                    p.publish(0, 0);
                    try { Thread.sleep(50); } catch (InterruptedException ignored) { }
                }
                p.stop();
                setDriveStatus(why + " Zero velocity sent; drive off.");
            }
        }).start();
    }

    // ---------------------------------------------------------------- power

    private TextView batteryText;
    private volatile Thread batteryThread;
    private volatile boolean shuttingDown;

    /** Loads a UBTECH SDK class from the head's rosa.jar (same loader as the helper buttons use). */
    private Class<?> sdkClass(String name) throws Exception {
        synchronized (MainActivity.class) {
            if (rosaLoader == null) {
                if (!new java.io.File(ROSA_JAR).exists()) throw new java.io.FileNotFoundException(ROSA_JAR);
                rosaLoader = new dalvik.system.PathClassLoader(ROSA_JAR, getClassLoader());
            }
        }
        return rosaLoader.loadClass(name);
    }

    /** UBTECH PowerManager via Robot.globalContext().getSystemService("power"). */
    private Object powerManager() throws Exception {
        Object gc = sdkClass("com.ubtrobot.Robot").getMethod("globalContext").invoke(null);
        Object pm = gc.getClass().getMethod("getSystemService", String.class).invoke(gc, "power");
        if (pm == null) throw new IllegalStateException("no \"power\" system service");
        return pm;
    }

    private static Object call(Object o, String m) throws Exception {
        try {
            return o.getClass().getMethod(m).invoke(o);
        } catch (java.lang.reflect.InvocationTargetException e) {
            Throwable c = e.getCause();
            if (c instanceof Exception) throw (Exception) c;
            throw e;
        }
    }

    /** Battery % in the top row every 30 s; any failure just leaves "Batt --". */
    private void startBatteryRefresh() {
        Thread t = new Thread(new Runnable() {
            @Override public void run() {
                Thread me = Thread.currentThread();
                boolean logged = false;
                while (batteryThread == me) {
                    String label = "Batt --";
                    try {
                        Object bp = call(powerManager(), "getBatteryProperties");
                        if (bp != null) {
                            boolean charging = Boolean.TRUE.equals(call(bp, "isChargerAcOnline"))
                                    || Boolean.TRUE.equals(call(bp, "isChargingStationOnline"));
                            Object lv = call(bp, "getLevel");
                            int level = lv instanceof Number ? ((Number) lv).intValue() : -1;
                            // 255 (and anything outside 0..100) means the base has not reported a level.
                            label = level >= 0 && level <= 100 ? "Batt " + level + "%" + (charging ? "+" : "") : "Batt --";
                        }
                    } catch (Throwable e) {
                        if (!logged) {
                            Log.w(TAG, "power: battery read failed", e);
                            java.io.StringWriter sw = new java.io.StringWriter();
                            e.printStackTrace(new java.io.PrintWriter(sw));
                            powerLog("power: battery read failed: " + sw);
                            logged = true;
                        }
                    }
                    final String fl = label;
                    runOnUiThread(new Runnable() { @Override public void run() { batteryText.setText(fl); } });
                    try { Thread.sleep(30000); } catch (InterruptedException e) { break; }
                }
            }
        }, "battery");
        batteryThread = t;
        t.start();
    }

    /** Appends to files/power_log.txt and syncs to disk, so it survives a hang and a master-switch restart. */
    private void powerLog(String line) {
        L(line);
        fileLog("power_log.txt", line);
    }

    /** Appends one line to files/NAME, synced to disk (survives hangs and restarts). */
    private void fileLog(String name, String line) {
        java.io.FileOutputStream f = null;
        try {
            f = new java.io.FileOutputStream(new java.io.File(getFilesDir(), name), true);
            f.write((new java.text.SimpleDateFormat("yyyy-MM-dd HH:mm:ss", java.util.Locale.US).format(new java.util.Date())
                    + " v" + versionName() + " " + line + "\n").getBytes("UTF-8"));
            f.flush();
            f.getFD().sync();
        } catch (Exception e) {
            Log.w(TAG, "power log write failed", e);
        } finally {
            if (f != null) try { f.close(); } catch (Exception ignored) { }
        }
    }

    private String readPowerLog() { return readFileTail("power_log.txt"); }

    private String readFileTail(String name) {
        java.io.File f = new java.io.File(getFilesDir(), name);
        if (!f.exists()) return "(empty)\n";
        try {
            byte[] b = new byte[(int) Math.min(f.length(), 20000)];
            java.io.RandomAccessFile r = new java.io.RandomAccessFile(f, "r");
            r.seek(f.length() - b.length);
            r.readFully(b);
            r.close();
            return new String(b, "UTF-8");
        } catch (Exception e) {
            return "(read failed: " + e + ")\n";
        }
    }

    private void confirmPowerOff() {
        new android.app.AlertDialog.Builder(this)
                .setTitle("Power off")
                .setMessage("Shut down Stormy? This powers off the head and the base. "
                        + "You\u0027ll need the power button to turn it back on.")
                .setNegativeButton("Cancel", null)
                .setPositiveButton("Shut down", new android.content.DialogInterface.OnClickListener() {
                    @Override public void onClick(android.content.DialogInterface d, int w) { powerOff(); }
                })
                .show();
    }

    private void powerOff() {
        if (shuttingDown) return;
        shuttingDown = true;
        powerLog("power: shutdown confirmed by user");
        disableDrive("Shutting down.");
        stopMapping();                       // stop only; nothing new is saved
        VideoRelay v = MapServer.video;
        if (v != null) v.stop();
        stopStream();
        setStatus("Shutting down...");
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    Object pr = call(powerManager(), "shutdown");
                    powerLog("power: shutdown requested (" + pr.getClass().getName() + "), waiting up to 15 s");
                    try {
                        pr.getClass().getMethod("get", long.class, java.util.concurrent.TimeUnit.class)
                                .invoke(pr, 15L, java.util.concurrent.TimeUnit.SECONDS);
                    } catch (java.lang.reflect.InvocationTargetException e) {
                        throw e.getCause() != null ? e.getCause() : e;
                    }
                    powerLog("power: shutdown promise resolved (accepted by the power service)");
                    setStatus("Shutting down... (accepted)");
                } catch (Throwable e) {
                    shuttingDown = false;
                    Log.e(TAG, "power: shutdown failed", e);
                    java.io.StringWriter sw = new java.io.StringWriter();
                    e.printStackTrace(new java.io.PrintWriter(sw));
                    powerLog("power: shutdown FAILED: " + sw);
                    setStatus("Power off failed: " + e);
                }
            }
        }, "power-off").start();
    }

    @Override
    protected void onResume() {
        super.onResume();
        resumed = true;
        // Re-hide UBTECH's helper each time the app comes to the front, if the user hid it before.
        if (getSharedPreferences(PREFS, MODE_PRIVATE).getBoolean(PREF_HIDE, false)) setAssistant(false);
        if (logVisible && logThread == null) startLogRefresh();
    }

    /**
     * Back used to close the app (finish -> onDestroy), which handed the camera back and dropped the
     * AX12: that is what "minimising" did in 0.8.5 (camera log: "give back (app closed)").
     * Now Back just sends the app to the background; use Exit to close it.
     */
    @Override
    public void onBackPressed() {
        L("app: Back pressed -> moved to background (drive/remote/camera keep running; use Exit to close)");
        moveTaskToBack(true);
    }

    @Override
    protected void onPause() {
        resumed = false;
        logThread = null;
        // 0.8.4: minimising keeps drive, the remote link and the borrowed camera running, so the AX12
        // stays connected. The control loop and UDP receiver are plain threads, not tied to the
        // Activity, and keep their 300 ms watchdog, speed caps and LiDAR front-stop. Everything is
        // still torn down (and the camera handed back) on Allow remote off, STOP, Disable drive and exit.
        L("app: left the foreground; drive " + (publisher != null ? "ON" : "off") + ", remote "
                + (receiver != null ? "ON" : "off") + " kept running");
        super.onPause();
    }

    @Override
    protected void onDestroy() {
        disableDrive("App closed.");
        batteryThread = null;
        stopMapping();
        if (mapServer != null) mapServer.stop();
        VideoRelay v = MapServer.video;
        MapServer.video = null;
        MapServer.diag = null;
        if (v != null) v.stopAndWait(1500);   // releases our camera and hands it back to UBTECH
        UbtCamera.giveBack("app closed");      // in case it is still ours
        UbtCamera.unbind();
        stopStream();
        final SwivelHold sw = swivel;   // the servo keeps holding; this only unregisters our publisher
        swivel = null;
        if (sw != null) new Thread(new Runnable() { @Override public void run() { sw.close(); } }).start();
        super.onDestroy();
    }
}
