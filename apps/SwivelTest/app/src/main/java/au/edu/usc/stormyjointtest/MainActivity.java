package au.edu.usc.stormyjointtest;

import android.app.Activity;
import android.graphics.Color;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;

/**
 * One-screen test: read the swivel joint (HeadYaw) angle from /joint_current and send a single
 * "hold at the current angle" command on /cruiser_joint_control.
 */
public class MainActivity extends Activity {
    private static final String MASTER = "http://192.168.100.10:11311";
    private static final String JOINT = "HeadYaw";
    private static final int JOINT_INDEX = 13;      // joint_device_node param robot/joint/HeadYaw/sequence
    private static final double SPEED = 1.0;
    private static final long DURATION_MS = 8000;
    private static final String JC_TYPE = "cruiser_msgs/JointResult";
    private static final String JC_MD5 = "60682833e270feaa2ef1ee50b6380b52";

    private final Handler ui = new Handler(Looper.getMainLooper());
    private TextView angleText, logText;
    private ScrollView scroll;
    private Button readButton, holdButton;
    private volatile boolean busy;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(32, 24, 32, 24);
        root.setBackgroundColor(Color.rgb(20, 20, 24));

        TextView title = new TextView(this);
        title.setText("Stormy swivel hold test");
        title.setTextSize(28);
        title.setTextColor(Color.WHITE);
        root.addView(title);

        angleText = new TextView(this);
        angleText.setText("Swivel angle: ?");
        angleText.setTextSize(24);
        angleText.setTextColor(Color.rgb(255, 200, 80));
        angleText.setPadding(0, 16, 0, 16);
        root.addView(angleText);

        LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        readButton = button("Read angle");
        holdButton = button("Hold at current angle");
        Button closeButton = button("Close");
        row.addView(readButton);
        row.addView(holdButton);
        row.addView(closeButton);
        root.addView(row);

        LinearLayout row2 = new LinearLayout(this);
        row2.setOrientation(LinearLayout.HORIZONTAL);
        for (int i = 0; i < RELAX_NAMES.length; i++) {
            final int v = i;
            Button rb = button(RELAX_NAMES[i]);
            rb.setOnClickListener(new View.OnClickListener() {
                @Override public void onClick(View x) { runRelax(v); }
            });
            row2.addView(rb);
            relaxButtons[i] = rb;
        }
        root.addView(row2);

        scroll = new ScrollView(this);
        logText = new TextView(this);
        logText.setTextSize(16);
        logText.setTextColor(Color.rgb(200, 200, 200));
        logText.setTypeface(android.graphics.Typeface.MONOSPACE);
        scroll.addView(logText);
        root.addView(scroll, new LinearLayout.LayoutParams(
                LinearLayout.LayoutParams.MATCH_PARENT, 0, 1f));
        setContentView(root);

        readButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { runTask(false); }
        });
        holdButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { runTask(true); }
        });
        closeButton.setOnClickListener(new View.OnClickListener() {
            @Override public void onClick(View v) { finish(); }
        });
        log("Hold the top half, then press \"Hold at current angle\". It sends ONE command: "
                + JOINT + " to its current angle, speed " + SPEED + ", over " + DURATION_MS + " ms.");
        handleRelaxList(getIntent());
    }

    private Button button(String text) {
        Button bt = new Button(this);
        bt.setText(text);
        bt.setTextSize(20);
        bt.setAllCaps(false);
        bt.setGravity(Gravity.CENTER);
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, 140, 1f);
        lp.setMargins(8, 8, 8, 8);
        bt.setLayoutParams(lp);
        return bt;
    }

    private void runTask(final boolean hold) {
        if (busy) return;
        busy = true;
        setButtons(false);
        new Thread(new Runnable() {
            @Override public void run() {
                try {
                    if (hold) doHold(); else showAngle(readAngle());
                } catch (Exception e) {
                    log("ERROR: " + e);
                } finally {
                    busy = false;
                    ui.post(new Runnable() { @Override public void run() { setButtons(true); } });
                }
            }
        }, "joint-test").start();
    }

    // ------------------------------------------------------------ relax candidates

    static final String[] RELAX_NAMES = {"Relax A", "Relax B", "Relax C"};
    private final Button[] relaxButtons = new Button[RELAX_NAMES.length];
    private static final String STRING_MD5 = "992ce8a1687cec8c8bd883ec73ca41d1";
    private static final String BEHAV_MD5 = "1fa06883f2e6627b210d8fd6b7397ec6";
    private static final String BEHAV_DEF = "Header header\nstring datapacket\nuint32 clientFd\n"
            + "================================================================================\n"
            + "MSG: std_msgs/Header\nuint32 seq\ntime stamp\nstring frame_id\n";

    private void runRelax(final int v) {
        if (busy) return;
        busy = true;
        setButtons(false);
        new Thread(new Runnable() {
            @Override public void run() {
                try { doRelax(v); } catch (Exception e) { log("ERROR: " + e); }
                finally {
                    busy = false;
                    ui.post(new Runnable() { @Override public void run() { setButtons(true); } });
                }
            }
        }, "joint-relax").start();
    }

    private static byte[] rosString(String s) {
        byte[] b = s.getBytes(Charset.forName("UTF-8"));
        ByteBuffer bb = ByteBuffer.allocate(4 + b.length).order(ByteOrder.LITTLE_ENDIAN);
        bb.putInt(b.length).put(b);
        return bb.array();
    }

    private void doRelax(int v) throws Exception {
        String topic, type, md5, def;
        byte[] body;
        String what;
        if (v == 0 || v == 1) {
            String data = v == 0 ? JOINT : "all";
            topic = "/cruiser_joint_relax"; type = "std_msgs/String"; md5 = STRING_MD5; def = "string data\n";
            body = rosString(data);
            what = "/cruiser_joint_relax \"" + data + "\"";
        } else {
            String json = "{\"title\":\"request_servo_engery_release\",\"sessionid\":" + (int) (System.currentTimeMillis() % 100000) + "}";
            topic = "/cruiser/joint"; type = "cruiser_msgs/behaviours"; md5 = BEHAV_MD5; def = BEHAV_DEF;
            byte[] js = rosString(json);
            long now = System.currentTimeMillis();
            ByteBuffer bb = ByteBuffer.allocate(4 + 8 + 4 + js.length + 4).order(ByteOrder.LITTLE_ENDIAN);
            bb.putInt(0).putInt((int) (now / 1000)).putInt((int) ((now % 1000) * 1000000)).putInt(0);
            bb.put(js).putInt(0);
            body = bb.array();
            what = "/cruiser/joint " + json;
        }
        log("Relax " + (char) ('A' + v) + ": " + what);
        RawPublisher pub = new RawPublisher(MASTER, topic, type, md5, def, new RawPublisher.Log() {
            @Override public void log(String s) { MainActivity.this.log("  " + s); }
        });
        try {
            int subs = pub.start();
            log("registered; master lists " + subs + " subscriber(s)");
            long t0 = System.currentTimeMillis();
            while (pub.subscriberCount() < subs && System.currentTimeMillis() - t0 < 6000) Thread.sleep(100);
            if (pub.subscriberCount() == 0) { log("No subscriber connected; nothing sent."); return; }
            Thread.sleep(300);
            log("SENT to " + pub.publishRaw(body) + " subscriber(s). Try turning the top half now.");
            Thread.sleep(1500);
        } finally {
            pub.stop();
        }
    }

    @Override
    protected void onNewIntent(android.content.Intent intent) {
        super.onNewIntent(intent);
        setIntent(intent);
        handleRelaxList(intent);
    }

    /** Debug hook: am start ... --es relax_list "a,b,c" sends each word on /cruiser_joint_relax, 2 s apart. */
    private void handleRelaxList(android.content.Intent intent) {
        final String list = intent == null ? null : intent.getStringExtra("relax_list");
        if (list == null || busy) return;
        busy = true;
        setButtons(false);
        new Thread(new Runnable() {
            @Override public void run() {
                RawPublisher pub = new RawPublisher(MASTER, "/cruiser_joint_relax", "std_msgs/String",
                        STRING_MD5, "string data\n", new RawPublisher.Log() {
                    @Override public void log(String s) { MainActivity.this.log("  " + s); }
                });
                try {
                    pub.start();
                    long t0 = System.currentTimeMillis();
                    while (pub.subscriberCount() == 0 && System.currentTimeMillis() - t0 < 6000) Thread.sleep(100);
                    Thread.sleep(300);
                    for (String w : list.split(",")) {
                        log("relax word \"" + w + "\" sent to " + pub.publishRaw(rosString(w)));
                        Thread.sleep(2000);
                    }
                } catch (Exception e) {
                    log("ERROR: " + e);
                } finally {
                    pub.stop();
                    busy = false;
                    ui.post(new Runnable() { @Override public void run() { setButtons(true); } });
                }
            }
        }, "relax-list").start();
    }

    private void doHold() throws Exception {
        double before = readAngle();
        showAngle(before);
        if (Double.isNaN(before) || before < 5 || before > 265) {
            log("Angle reading missing or outside 5..265 degrees; not sending.");
            return;
        }
        JointPublisher pub = new JointPublisher(MASTER, new JointPublisher.Log() {
            @Override public void log(String s) { MainActivity.this.log("  " + s); }
        });
        try {
            int subs = pub.start();
            log("registered; master lists " + subs + " subscriber(s)");
            long t0 = System.currentTimeMillis();
            while (pub.subscriberCount() == 0 && System.currentTimeMillis() - t0 < 6000) Thread.sleep(100);
            if (pub.subscriberCount() == 0) {
                log("No subscriber connected within 6 s; nothing sent.");
                return;
            }
            Thread.sleep(300);
            double target = Math.round(before * 100) / 100.0;
            int sent = pub.publish(JOINT, JOINT_INDEX, target, SPEED, DURATION_MS);
            log("SENT hold " + JOINT + " -> " + target + " deg to " + sent + " subscriber(s)");
            for (int i = 1; i <= 5; i++) {
                Thread.sleep(2000);
                double a = readAngle();
                showAngle(a);
                log("t+" + (2 * i) + " s: angle " + fmt(a));
            }
            log("Done. Try turning the top half: does it resist?");
        } finally {
            pub.stop();
        }
    }

    /** Reads one /joint_current message and returns the HeadYaw position (degrees). */
    private double readAngle() throws Exception {
        RosClient ros = new RosClient(MASTER);
        String node = ros.lookupNode("/joint_device_node");
        RosClient.Subscription sub = ros.subscribe(node, "/joint_current", JC_TYPE, JC_MD5);
        try {
            byte[] m = sub.next();
            return parseJoint(m, JOINT);
        } finally {
            sub.close();
        }
    }

    static double parseJoint(byte[] m, String joint) {
        ByteBuffer b = ByteBuffer.wrap(m).order(ByteOrder.LITTLE_ENDIAN);
        Charset utf8 = Charset.forName("UTF-8");
        int sl = b.getInt(); b.position(b.position() + sl);   // string id
        b.position(b.position() + 8 + 4 + 16 * 8);          // stamp, errCode, joints[16]
        int n = b.getInt();
        String[] names = new String[n];
        for (int i = 0; i < n; i++) {
            int l = b.getInt(); byte[] s = new byte[l]; b.get(s); names[i] = new String(s, utf8);
        }
        int ni = b.getInt(); b.position(b.position() + 4 * ni); // jointIndex
        int np = b.getInt();
        for (int i = 0; i < np && i < n; i++) {
            double v = b.getDouble();
            if (joint.equals(names[i])) return v;
        }
        return Double.NaN;
    }

    private void showAngle(final double a) {
        ui.post(new Runnable() {
            @Override public void run() { angleText.setText("Swivel angle: " + fmt(a) + " deg"); }
        });
    }

    private static String fmt(double a) {
        return Double.isNaN(a) ? "?" : String.format(Locale.US, "%.1f", a);
    }

    private void setButtons(boolean on) {
        readButton.setEnabled(on);
        holdButton.setEnabled(on);
        for (Button b : relaxButtons) if (b != null) b.setEnabled(on);
    }

    private void log(final String s) {
        final String line = new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date()) + "  " + s + "\n";
        android.util.Log.i("StormyJointTest", s);
        ui.post(new Runnable() {
            @Override public void run() {
                logText.append(line);
                scroll.post(new Runnable() { @Override public void run() { scroll.fullScroll(View.FOCUS_DOWN); } });
            }
        });
    }
}
