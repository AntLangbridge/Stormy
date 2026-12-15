package au.edu.usc.stormyremote;

import android.app.Activity;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.os.Bundle;
import android.text.InputType;
import android.view.Gravity;
import android.view.InputDevice;
import android.view.KeyEvent;
import android.view.MotionEvent;
import android.view.View;
import android.view.WindowManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.Charset;
import java.util.Locale;

/**
 * Stormy Remote: drives the Cruzr over Wi-Fi by sending STRMY1 packets to the
 * StormyLidar app on the head (UDP 9750, 20 Hz) and shows the robot's camera.
 *
 * Driving: the AX12's own sticks (or any gamepad) once ARMED on screen, or while
 * L1/R1 is held; or the optional on-screen touch stick while a finger is on it.
 * "Learn sticks" works out which stick axes to use. Speed caps, front-stop and
 * the 300 ms watchdog are enforced on the head, not here.
 */
public class RemoteActivity extends Activity {
    private static final int PORT = 9750;
    private static final int RATE_HZ = 20;
    private static final float DEAD_ZONE = 0.10f;
    private static final Charset ASCII = Charset.forName("US-ASCII");
    private static final int NAXES = 48;
    /** Link shown as OK for this long after the last ack (rides out Wi-Fi blips). */
    private static final long LINK_MS = 2500;
    /** Disarm only after this long with no ack. The head's own 300 ms watchdog stops the robot meanwhile. */
    private static final long DISARM_MS = 3000;
    // ack round-trip stats (5 s window)
    private final long[] sentAt = new long[256];
    private final long[] sentSeq = new long[256];
    private volatile String linkStats = "ack: waiting";

    private EditText ipField, codeField;
    private Button connectButton, armButton, learnButton, touchButton;
    private TextView status, input, diag;
    private JoystickView joystick;
    private VideoView video;
    private SharedPreferences prefs;

    private volatile Thread sender;
    private volatile String ackState = "";
    private volatile long ackAt;
    private volatile boolean armed;

    // physical stick state
    private final float[] axes = new float[NAXES];
    private volatile long lastStickAt;
    private volatile float hatX, hatY;
    private volatile boolean l1, r1;
    private volatile String padName = "none seen yet";
    private volatile String lastKey = "";

    // learned mapping
    private int linAxis, angAxis;
    private float linSign, angSign, linCentre, angCentre;
    private int learnStep;
    private final float[] learnBase = new float[NAXES];

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        prefs = getPreferences(MODE_PRIVATE);
        linAxis = prefs.getInt("linAxis", MotionEvent.AXIS_Y);
        linSign = prefs.getFloat("linSign", -1f);
        linCentre = prefs.getFloat("linCentre", 0f);
        angAxis = prefs.getInt("angAxis", MotionEvent.AXIS_X);
        angSign = prefs.getFloat("angSign", -1f);
        angCentre = prefs.getFloat("angCentre", 0f);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.HORIZONTAL);
        root.setBackgroundColor(Color.rgb(18, 18, 22));

        LinearLayout left = new LinearLayout(this);
        left.setOrientation(LinearLayout.VERTICAL);
        int pad = dp(10);
        left.setPadding(pad, pad, pad, pad);

        left.addView(text("Stormy Remote 1.3", 20));
        LinearLayout ipRow = new LinearLayout(this);
        ipField = new EditText(this);
        ipField.setText(prefs.getString("ip", "10.48.238.239"));
        ipField.setInputType(InputType.TYPE_CLASS_TEXT | InputType.TYPE_TEXT_VARIATION_URI);
        ipField.setTextColor(Color.WHITE);
        ipField.setSingleLine(true);
        ipField.setHint("head IP");
        ipRow.addView(ipField, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 2f));
        codeField = new EditText(this);
        codeField.setInputType(InputType.TYPE_CLASS_NUMBER);
        codeField.setTextColor(Color.WHITE);
        codeField.setSingleLine(true);
        codeField.setHint("code");
        ipRow.addView(codeField, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        left.addView(ipRow);

        connectButton = button("Connect", new View.OnClickListener() {
            @Override public void onClick(View v) { if (sender != null) stopSending(); else startSending(); }
        });
        left.addView(connectButton);

        status = text("Not connected.", 15);
        left.addView(status);

        armButton = button("ARM sticks", new View.OnClickListener() {
            @Override public void onClick(View v) { toggleArm(); }
        });
        armButton.setTextSize(20);
        left.addView(armButton);

        input = text("", 14);
        left.addView(input);

        LinearLayout row = new LinearLayout(this);
        learnButton = button("Learn sticks", new View.OnClickListener() {
            @Override public void onClick(View v) { learnNext(); }
        });
        row.addView(learnButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        touchButton = button("Touch stick", new View.OnClickListener() {
            @Override public void onClick(View v) {
                boolean show = joystick.getVisibility() != View.VISIBLE;
                joystick.setVisibility(show ? View.VISIBLE : View.GONE);
                joystick.release();
                touchButton.setText(show ? "Hide touch" : "Touch stick");
            }
        });
        row.addView(touchButton, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.WRAP_CONTENT, 1f));
        left.addView(row);

        diag = text("", 12);
        diag.setTextColor(Color.rgb(160, 170, 185));
        left.addView(diag);
        left.addView(text("ARM, then drive with the stick you taught in \"Learn sticks\" "
                + "(use a self-centring stick). Or hold L1/R1. Disarms on disconnect or lost link.", 12));

        ScrollView leftScroll = new ScrollView(this);
        leftScroll.addView(left);
        root.addView(leftScroll, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 0.9f));

        FrameLayout right = new FrameLayout(this);
        video = new VideoView(this);
        right.addView(video, new FrameLayout.LayoutParams(
                FrameLayout.LayoutParams.MATCH_PARENT, FrameLayout.LayoutParams.MATCH_PARENT));
        joystick = new JoystickView(this);
        joystick.setVisibility(View.GONE);
        FrameLayout.LayoutParams jp = new FrameLayout.LayoutParams(dp(170), dp(170), Gravity.BOTTOM | Gravity.END);
        jp.setMargins(0, 0, dp(10), dp(10));
        right.addView(joystick, jp);
        root.addView(right, new LinearLayout.LayoutParams(0, LinearLayout.LayoutParams.MATCH_PARENT, 2f));

        setContentView(root);
        showDevices();
    }

    private TextView text(String s, int sp) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(sp);
        t.setTextColor(Color.rgb(225, 225, 230));
        t.setGravity(Gravity.START);
        return t;
    }

    private Button button(String s, View.OnClickListener l) {
        Button b = new Button(this);
        b.setText(s);
        b.setOnClickListener(l);
        b.setFocusable(false);          // keep stick/button events going to the activity
        return b;
    }

    private int dp(int v) { return Math.round(v * getResources().getDisplayMetrics().density); }

    // ---------------- input devices ----------------

    private static boolean isPad(InputDevice d) {
        if (d == null) return false;
        int s = d.getSources();
        return (s & InputDevice.SOURCE_JOYSTICK) == InputDevice.SOURCE_JOYSTICK
                || (s & InputDevice.SOURCE_GAMEPAD) == InputDevice.SOURCE_GAMEPAD;
    }

    /** Lists every input device Android reports, flagging joysticks/gamepads and their axes. */
    private void showDevices() {
        StringBuilder sb = new StringBuilder("Input devices:\n");
        for (int id : InputDevice.getDeviceIds()) {
            InputDevice d = InputDevice.getDevice(id);
            if (d == null) continue;
            sb.append(isPad(d) ? "* " : "  ").append(d.getName());
            if (isPad(d)) {
                sb.append(" [");
                for (InputDevice.MotionRange r : d.getMotionRanges()) {
                    if ((r.getSource() & InputDevice.SOURCE_JOYSTICK) != 0) sb.append(MotionEvent.axisToString(r.getAxis()).replace("AXIS_", "")).append(' ');
                }
                sb.append(']');
            }
            sb.append('\n');
        }
        sb.append(String.format(Locale.US, "Drive: fwd=%s%s  turn=%s%s",
                linSign > 0 ? "+" : "-", MotionEvent.axisToString(linAxis).replace("AXIS_", ""),
                angSign > 0 ? "+" : "-", MotionEvent.axisToString(angAxis).replace("AXIS_", "")));
        diag.setText(sb.toString());
    }

    @Override
    public boolean onGenericMotionEvent(MotionEvent e) {
        if ((e.getSource() & InputDevice.SOURCE_JOYSTICK) == InputDevice.SOURCE_JOYSTICK
                && e.getAction() == MotionEvent.ACTION_MOVE) {
            InputDevice d = e.getDevice();
            if (d != null) {
                padName = d.getName();
                for (InputDevice.MotionRange r : d.getMotionRanges()) {
                    int a = r.getAxis();
                    if (a < NAXES && (r.getSource() & InputDevice.SOURCE_JOYSTICK) != 0) axes[a] = e.getAxisValue(a);
                }
            }
            hatX = e.getAxisValue(MotionEvent.AXIS_HAT_X);
            hatY = e.getAxisValue(MotionEvent.AXIS_HAT_Y);
            lastStickAt = System.currentTimeMillis();
            return true;
        }
        return super.onGenericMotionEvent(e);
    }

    @Override
    public boolean onKeyDown(int code, KeyEvent e) {
        if (setButton(code, true, e)) return true;
        return super.onKeyDown(code, e);
    }

    @Override
    public boolean onKeyUp(int code, KeyEvent e) {
        if (setButton(code, false, e)) return true;
        return super.onKeyUp(code, e);
    }

    private boolean setButton(int code, boolean down, KeyEvent e) {
        if (!isPad(e.getDevice())) return false;
        padName = e.getDevice().getName();
        lastKey = KeyEvent.keyCodeToString(code).replace("KEYCODE_", "") + (down ? " down" : " up");
        switch (code) {
            case KeyEvent.KEYCODE_BUTTON_L1: l1 = down; return true;
            case KeyEvent.KEYCODE_BUTTON_R1: r1 = down; return true;
            case KeyEvent.KEYCODE_DPAD_UP: hatY = down ? -1 : 0; return true;
            case KeyEvent.KEYCODE_DPAD_DOWN: hatY = down ? 1 : 0; return true;
            case KeyEvent.KEYCODE_DPAD_LEFT: hatX = down ? -1 : 0; return true;
            case KeyEvent.KEYCODE_DPAD_RIGHT: hatX = down ? 1 : 0; return true;
        }
        return true;    // swallow other gamepad buttons (shown in the input line)
    }

    private static float dz(float v) {
        v = Math.max(-1f, Math.min(1f, v));
        return Math.abs(v) < DEAD_ZONE ? 0f : v;
    }

    private float stickLin() {
        if (hatY != 0) return -hatY;
        return dz(linSign * (axes[linAxis] - linCentre));
    }

    private float stickAng() {
        if (hatX != 0) return -hatX;
        return dz(angSign * (axes[angAxis] - angCentre));
    }

    // ---------------- learning the stick axes ----------------

    private void learnNext() {
        switch (learnStep) {
            case 0:
                disarm("Learning sticks.");
                learnStep = 1;
                status.setText("Learn 1/3: let go of both sticks (centred), then tap Next.");
                learnButton.setText("Next");
                break;
            case 1:
                System.arraycopy(axes, 0, learnBase, 0, NAXES);
                learnStep = 2;
                status.setText("Learn 2/3: push the DRIVE stick fully FORWARD and hold it, then tap Next.");
                break;
            case 2: {
                int a = biggestChange(-1);
                if (a < 0) { learnFail(); return; }
                linAxis = a; linCentre = learnBase[a];
                linSign = axes[a] - learnBase[a] > 0 ? 1f : -1f;
                learnStep = 3;
                status.setText("Learn 3/3: push the same stick fully LEFT and hold it, then tap Next.");
                break;
            }
            case 3: {
                int a = biggestChange(linAxis);
                if (a < 0) { learnFail(); return; }
                angAxis = a; angCentre = learnBase[a];
                angSign = axes[a] - learnBase[a] > 0 ? 1f : -1f;     // left = positive turn
                prefs.edit().putInt("linAxis", linAxis).putFloat("linSign", linSign).putFloat("linCentre", linCentre)
                        .putInt("angAxis", angAxis).putFloat("angSign", angSign).putFloat("angCentre", angCentre).apply();
                learnStep = 0;
                learnButton.setText("Learn sticks");
                status.setText("Sticks learned. Let go, then tap ARM to drive.");
                showDevices();
                break;
            }
        }
    }

    private int biggestChange(int except) {
        int best = -1;
        float bestD = 0.3f;
        for (int a = 0; a < NAXES; a++) {
            if (a == except || a == MotionEvent.AXIS_HAT_X || a == MotionEvent.AXIS_HAT_Y) continue;
            float d = Math.abs(axes[a] - learnBase[a]);
            if (d > bestD) { bestD = d; best = a; }
        }
        return best;
    }

    private void learnFail() {
        learnStep = 0;
        learnButton.setText("Learn sticks");
        status.setText("No stick movement reached this app. The AX12's sticks are not showing up as a "
                + "gamepad to Android apps (see the input devices list).");
        showDevices();
    }

    // ---------------- arming ----------------

    private void toggleArm() {
        if (armed) { disarm("Disarmed."); return; }
        if (sender == null) { status.setText("Connect first."); return; }
        if (System.currentTimeMillis() - ackAt > LINK_MS) { status.setText("No link to Stormy; can't arm."); return; }
        if (stickLin() != 0 || stickAng() != 0) { status.setText("Centre the sticks before arming."); return; }
        armed = true;
        armButton.setText("ARMED - tap to disarm");
        armButton.setBackgroundColor(Color.rgb(200, 60, 40));
        armButton.setTextColor(Color.WHITE);
    }

    private void disarm(final String why) {
        runOnUiThread(new Runnable() {
            @Override public void run() {
                boolean was = armed;
                armed = false;
                armButton.setText("ARM sticks");
                armButton.setBackgroundColor(Color.rgb(70, 74, 82));
                armButton.setTextColor(Color.WHITE);
                if (was) status.setText(why);
            }
        });
    }

    // ---------------- sending ----------------

    private void startSending() {
        final String ip = ipField.getText().toString().trim();
        final String code = codeField.getText().toString().trim();
        if (ip.isEmpty() || !code.matches("\\d{4}")) {
            status.setText("Enter the head IP and the 4-digit code shown on Stormy.");
            return;
        }
        prefs.edit().putString("ip", ip).apply();
        connectButton.setText("Disconnect");
        ackAt = 0;
        Thread t = new Thread(new Runnable() {
            @Override public void run() { sendLoop(ip, code); }
        }, "stormy-remote-tx");
        sender = t;
        t.start();
        video.start(ip, code);
    }

    private void stopSending() {
        sender = null;
        disarm("Disconnected.");
        joystick.release();
        video.stop();
        connectButton.setText("Connect");
    }

    private void sendLoop(String ip, String code) {
        DatagramSocket s = null;
        long seq = System.currentTimeMillis();
        long linkedSince = 0;
        try {
            InetAddress head = InetAddress.getByName(ip);
            s = new DatagramSocket();
            s.setSoTimeout(5);
            byte[] rbuf = new byte[128];
            DatagramPacket rp = new DatagramPacket(rbuf, rbuf.length);
            long period = 1000 / RATE_HZ;
            int winSent = 0, winAcked = 0; long winRttSum = 0, winRttMax = 0, winGapMax = 0, winStart = System.currentTimeMillis();
            long lostTotal = 0, sentTotal = 0;
            while (sender == Thread.currentThread()) {
                long t0 = System.currentTimeMillis();
                float lin = 0, ang = 0;
                boolean deadman = false;
                String src = "idle";
                if (joystick.getVisibility() == View.VISIBLE && joystick.isActive()) {
                    lin = joystick.getY01();
                    ang = -joystick.getX01();      // stick right = turn right (negative z)
                    deadman = true;
                    src = "touch";
                } else if (armed || l1 || r1) {
                    lin = stickLin();
                    ang = stickAng();
                    deadman = true;
                    src = armed ? "sticks (armed)" : "sticks (L1/R1)";
                }
                seq++;
                sentSeq[(int) (seq & 255)] = seq;
                sentAt[(int) (seq & 255)] = System.currentTimeMillis();
                winSent++; sentTotal++;
                send(s, head, String.format(Locale.US, "STRMY1 %s %d %.3f %.3f %d",
                        code, seq, lin, ang, deadman ? 1 : 0));
                try {
                    while (true) {
                        rp.setLength(rbuf.length);
                        s.receive(rp);
                        String[] f = new String(rbuf, 0, rp.getLength(), ASCII).trim().split("\\s+");
                        if (f.length == 4 && "ACK".equals(f[1])) {
                            long now = System.currentTimeMillis();
                            ackState = f[3];
                            if (ackAt > 0) winGapMax = Math.max(winGapMax, now - ackAt);
                            ackAt = now;
                            try {
                                long as = Long.parseLong(f[2]);
                                int k = (int) (as & 255);
                                if (sentSeq[k] == as) {
                                    long rtt = now - sentAt[k];
                                    winAcked++; winRttSum += rtt; winRttMax = Math.max(winRttMax, rtt);
                                    sentSeq[k] = -1;   // count each ack once
                                }
                            } catch (NumberFormatException ignored) { }
                        }
                    }
                } catch (SocketTimeoutException ignored) { }
                long nowL = System.currentTimeMillis();
                if (nowL - winStart >= 5000) {
                    int lost = Math.max(0, winSent - winAcked);
                    lostTotal += lost;
                    linkStats = String.format(Locale.US, "ack rtt avg %d ms, max %d ms | lost %d/%d (%.0f%%) last 5 s, %d total | longest gap %d ms",
                            winAcked == 0 ? 0 : winRttSum / winAcked, winRttMax, lost, winSent,
                            winSent == 0 ? 0f : 100f * lost / winSent, lostTotal, winGapMax);
                    android.util.Log.i("StormyRemote", linkStats);
                    winSent = 0; winAcked = 0; winRttSum = 0; winRttMax = 0; winGapMax = 0; winStart = nowL;
                }
                long sinceAck = nowL - ackAt;
                boolean linked = sinceAck < LINK_MS;
                if (linked && linkedSince == 0) linkedSince = System.currentTimeMillis();
                if (!linked) linkedSince = 0;
                if (sinceAck >= DISARM_MS && armed) disarm("Link to Stormy lost for 3 s: disarmed.");
                showStatus(src, lin, ang, deadman, linked);
                long sleep = period - (System.currentTimeMillis() - t0);
                if (sleep > 0) Thread.sleep(sleep);
            }
        } catch (final Exception e) {
            runOnUiThread(new Runnable() {
                @Override public void run() { status.setText("Error: " + e.getMessage()); stopSending(); }
            });
        } finally {
            if (s != null) {
                try {
                    InetAddress head = InetAddress.getByName(ip);
                    for (int i = 0; i < 5; i++) {
                        send(s, head, String.format(Locale.US, "STRMY1 %s %d 0 0 0", code, ++seq));
                    }
                } catch (Exception ignored) { }
                s.close();
            }
        }
    }

    private static void send(DatagramSocket s, InetAddress head, String msg) throws Exception {
        byte[] b = msg.getBytes(ASCII);
        s.send(new DatagramPacket(b, b.length, head, PORT));
    }

    private void showStatus(final String src, final float lin, final float ang, final boolean dm, final boolean linked) {
        final float rawLin = stickLin(), rawAng = stickAng();
        final long stickAge = System.currentTimeMillis() - lastStickAt;
        runOnUiThread(new Runnable() {
            @Override public void run() {
                if (sender == null) return;
                if (learnStep == 0) {
                    String st;
                    if (!linked) st = "NO LINK: check Wi-Fi, IP, code, and that Allow remote is on.";
                    else if ("BLOCKED".equals(ackState)) st = "Linked. Obstacle ahead: forward blocked.";
                    else if ("NOSCAN".equals(ackState)) st = "Linked. No LiDAR on the head: forward blocked.";
                    else if ("IDLE".equals(ackState)) st = "Linked, but drive is off on the head.";
                    else st = "Linked. Ready.";
                    status.setText(st);
                    status.setTextColor(!linked ? Color.rgb(255, 120, 110)
                            : "OK".equals(ackState) ? Color.rgb(120, 220, 140) : Color.rgb(255, 200, 90));
                }
                input.setText(String.format(Locale.US, "%s %s fwd %+.2f turn %+.2f\nsticks: fwd %+.2f turn %+.2f (%s)\npad: %s  %s\n%s",
                        src, dm ? "DRIVING" : "", lin, ang, rawLin, rawAng,
                        lastStickAt == 0 ? "no stick events yet" : stickAge < 1000 ? "live" : (stickAge / 1000) + " s ago",
                        padName, lastKey, linkStats));
            }
        });
    }

    @Override
    protected void onPause() {
        super.onPause();
        stopSending();          // never keep driving in the background
    }
}
