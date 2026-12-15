package au.edu.usc.stormy.lidarviewer;

import android.app.Activity;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.os.Bundle;
import android.view.Gravity;
import android.view.View;
import android.view.WindowManager;
import android.view.inputmethod.InputMethodManager;
import android.widget.Button;
import android.widget.EditText;
import android.widget.FrameLayout;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.util.Locale;

public final class MainActivity extends Activity implements RosScanClient.Listener {
    private static final String DEFAULT_MASTER = "http://192.168.100.10:11311";

    private EditText masterField, topicField;
    private TextView status, info;
    private ScanView scanView;
    private RosScanClient client;
    private Thread worker;
    private SharedPreferences prefs;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        getWindow().addFlags(WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        prefs = getSharedPreferences("lidar", MODE_PRIVATE);

        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(Color.rgb(12, 14, 20));

        LinearLayout bar = new LinearLayout(this);
        bar.setOrientation(LinearLayout.HORIZONTAL);
        bar.setGravity(Gravity.CENTER_VERTICAL);
        bar.setPadding(8, 4, 8, 4);

        masterField = field(prefs.getString("master", DEFAULT_MASTER), "ROS master URI");
        topicField = field(prefs.getString("topic", ""), "topic (blank = auto /scan)");
        bar.addView(masterField, new LinearLayout.LayoutParams(0, -2, 3f));
        bar.addView(topicField, new LinearLayout.LayoutParams(0, -2, 2f));
        bar.addView(button("Connect", new View.OnClickListener() {
            @Override public void onClick(View v) { connect(); }
        }));
        bar.addView(button("−", new View.OnClickListener() {
            @Override public void onClick(View v) { scanView.zoom(1.4f); }
        }));
        bar.addView(button("+", new View.OnClickListener() {
            @Override public void onClick(View v) { scanView.zoom(1f / 1.4f); }
        }));
        root.addView(bar, new LinearLayout.LayoutParams(-1, -2));

        FrameLayout frame = new FrameLayout(this);
        scanView = new ScanView(this);
        frame.addView(scanView, new FrameLayout.LayoutParams(-1, -1));

        info = new TextView(this);
        info.setTextColor(Color.rgb(200, 210, 230));
        info.setTextSize(13f);
        info.setPadding(12, 8, 12, 8);
        frame.addView(info, new FrameLayout.LayoutParams(-2, -2, Gravity.TOP | Gravity.LEFT));

        status = new TextView(this);
        status.setTextColor(Color.rgb(255, 200, 120));
        status.setBackgroundColor(Color.argb(170, 0, 0, 0));
        status.setTextSize(12f);
        status.setPadding(12, 8, 12, 8);
        status.setMaxLines(14);
        frame.addView(status, new FrameLayout.LayoutParams(-1, -2, Gravity.BOTTOM));

        root.addView(frame, new LinearLayout.LayoutParams(-1, 0, 1f));
        setContentView(root);
    }

    private EditText field(String value, String hint) {
        EditText e = new EditText(this);
        e.setSingleLine(true);
        e.setText(value);
        e.setHint(hint);
        e.setTextColor(Color.WHITE);
        e.setHintTextColor(Color.GRAY);
        e.setTextSize(14f);
        return e;
    }

    private Button button(String text, View.OnClickListener l) {
        Button btn = new Button(this);
        btn.setText(text);
        btn.setOnClickListener(l);
        return btn;
    }

    @Override
    protected void onResume() {
        super.onResume();
        connect();
    }

    @Override
    protected void onPause() {
        super.onPause();
        disconnect();
    }

    private void connect() {
        disconnect();
        String master = masterField.getText().toString().trim();
        String topic = topicField.getText().toString().trim();
        prefs.edit().putString("master", master).putString("topic", topic).apply();
        InputMethodManager imm = (InputMethodManager) getSystemService(INPUT_METHOD_SERVICE);
        if (imm != null) imm.hideSoftInputFromWindow(masterField.getWindowToken(), 0);
        info.setText("");
        client = new RosScanClient(master, topic, this);
        worker = new Thread(client, "ros-scan");
        worker.start();
    }

    private void disconnect() {
        if (client != null) client.stop();
        if (worker != null) worker.interrupt();
        client = null;
        worker = null;
    }

    @Override
    public void onStatus(final String s) {
        runOnUiThread(new Runnable() {
            @Override public void run() {
                status.setVisibility(View.VISIBLE);
                status.setText(s);
            }
        });
    }

    private long lastInfo;

    @Override
    public void onScan(final RosScanClient.Scan s) {
        scanView.setScan(s);
        long now = System.currentTimeMillis();
        if (now - lastInfo < 250) return;
        lastInfo = now;
        int valid = 0;
        float min = Float.MAX_VALUE;
        for (float r : s.ranges) {
            if (!Float.isNaN(r) && !Float.isInfinite(r) && r >= s.rangeMin && r <= s.rangeMax) {
                valid++;
                if (r < min) min = r;
            }
        }
        final String text = String.format(Locale.US,
                "%s  [%s]\n%s\nseq %d   %.1f Hz   %d/%d valid points\n"
                        + "angle %.1f° .. %.1f°   step %.2f°   range %.2f–%.1f m\nnearest %s",
                s.topic, s.frameId, s.publisher, s.seq, s.hz, valid, s.ranges.length,
                Math.toDegrees(s.angleMin), Math.toDegrees(s.angleMax),
                Math.toDegrees(s.angleIncrement), s.rangeMin, s.rangeMax,
                valid > 0 ? String.format(Locale.US, "%.2f m", min) : "—");
        runOnUiThread(new Runnable() {
            @Override public void run() {
                info.setText(text);
                status.setVisibility(View.GONE);
            }
        });
    }
}
