package au.edu.usc.stormyservices;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.DialogInterface;
import android.content.SharedPreferences;
import android.graphics.Color;
import android.graphics.Typeface;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.CheckBox;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.text.SimpleDateFormat;
import java.util.ArrayList;
import java.util.Date;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

/**
 * Stormy Services: switches UBTECH's own services on Stormy's head off and on again.
 * Works without root by running "pm hide" / "pm unhide" through the head's own adbd (see AdbLink).
 */
public class MainActivity extends Activity {

    private static final int BG = Color.rgb(18, 22, 28);
    private static final int CARD = Color.rgb(30, 36, 44);
    private static final int FG = Color.rgb(230, 234, 238);
    private static final int DIM = Color.rgb(150, 158, 168);
    private static final int GREEN = Color.rgb(90, 200, 120);
    private static final int RED = Color.rgb(235, 100, 90);
    private static final int AMBER = Color.rgb(235, 180, 70);

    private final Handler ui = new Handler(Looper.getMainLooper());
    private final ExecutorService worker = Executors.newSingleThreadExecutor();
    private AdbLink adb;
    private SharedPreferences prefs;

    private TextView statusLine, logView;
    private ScrollView logScroll;
    private Button disableBtn, enableBtn, refreshBtn, rebootBtn;
    private final Map<String, CheckBox> boxes = new HashMap<>();
    private final Map<String, TextView> states = new HashMap<>();
    private boolean busy;

    @Override
    protected void onCreate(Bundle b) {
        super.onCreate(b);
        adb = new AdbLink(this);
        prefs = getSharedPreferences("services", MODE_PRIVATE);
        getWindow().addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);   // stops UBTECH's screensaver (and its admin-mode exit) while open
        setContentView(buildUi());
        log("Ubtech Services Toggle " + versionName() + " started.");
        refresh();
    }

    @Override
    protected void onDestroy() {
        worker.shutdownNow();
        super.onDestroy();
    }

    // ---------------------------------------------------------------- UI

    private View buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(BG);
        root.setPadding(dp(16), dp(12), dp(16), dp(12));

        TextView title = text("Ubtech Services Toggle", 26, FG);
        title.setTypeface(Typeface.DEFAULT_BOLD);
        root.addView(title);
        statusLine = text("Connecting to the head's adb...", 16, DIM);
        root.addView(statusLine);

        LinearLayout buttons = new LinearLayout(this);
        buttons.setOrientation(LinearLayout.HORIZONTAL);
        buttons.setPadding(0, dp(8), 0, dp(8));
        disableBtn = button("Disable ticked services", RED);
        enableBtn = button("Enable all services", GREEN);
        refreshBtn = button("Refresh", DIM);
        rebootBtn = button("Restart head", AMBER);
        buttons.addView(disableBtn, weight(3));
        buttons.addView(enableBtn, weight(3));
        buttons.addView(refreshBtn, weight(2));
        buttons.addView(rebootBtn, weight(2));
        root.addView(buttons);

        disableBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { confirmDisable(); } });
        enableBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { confirmEnable(); } });
        refreshBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { refresh(); } });
        rebootBtn.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { confirmReboot(); } });

        LinearLayout body = new LinearLayout(this);
        body.setOrientation(LinearLayout.HORIZONTAL);

        ScrollView listScroll = new ScrollView(this);
        LinearLayout list = new LinearLayout(this);
        list.setOrientation(LinearLayout.VERTICAL);
        listScroll.addView(list);
        Set<String> ticked = prefs.getStringSet("ticked", null);
        for (Catalog.Group g : Catalog.Group.values()) {
            TextView h = text(g.title, 18, FG);
            h.setTypeface(Typeface.DEFAULT_BOLD);
            h.setPadding(0, dp(12), 0, 0);
            list.addView(h);
            list.addView(text(g.note, 13, DIM));
            for (Catalog.Pkg p : Catalog.ALL) {
                if (p.group != g) continue;
                list.addView(row(p, ticked));
            }
        }

        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.MATCH_PARENT, 3);
        lp.rightMargin = dp(12);
        body.addView(listScroll, lp);

        logScroll = new ScrollView(this);
        logScroll.setBackgroundColor(CARD);
        logView = text("", 12, DIM);
        logView.setTypeface(Typeface.MONOSPACE);
        logView.setPadding(dp(8), dp(8), dp(8), dp(8));
        logScroll.addView(logView);
        body.addView(logScroll, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.MATCH_PARENT, 2));

        root.addView(body, new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, 0, 1));
        return root;
    }

    private View row(final Catalog.Pkg p, Set<String> ticked) {
        LinearLayout r = new LinearLayout(this);
        r.setOrientation(LinearLayout.HORIZONTAL);
        r.setGravity(Gravity.CENTER_VERTICAL);
        r.setBackgroundColor(CARD);
        r.setPadding(dp(8), dp(6), dp(8), dp(6));
        LinearLayout.LayoutParams rlp = new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT);
        rlp.topMargin = dp(4);
        r.setLayoutParams(rlp);

        LinearLayout labels = new LinearLayout(this);
        labels.setOrientation(LinearLayout.VERTICAL);
        if (p.group.locked) {
            TextView lock = text("KEEP", 12, DIM);
            lock.setPadding(0, 0, dp(10), 0);
            r.addView(lock);
        } else {
            CheckBox cb = new CheckBox(this);
            cb.setChecked(ticked == null ? p.group.tickedByDefault : ticked.contains(p.pkg));
            cb.setOnClickListener(new View.OnClickListener() { @Override public void onClick(View v) { saveTicks(); } });
            boxes.put(p.pkg, cb);
            r.addView(cb);
        }
        labels.addView(text(p.name + "   " + p.pkg, 15, FG));
        labels.addView(text(p.note, 12, DIM));
        r.addView(labels, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1));

        TextView st = text("?", 14, DIM);
        st.setGravity(Gravity.RIGHT);
        states.put(p.pkg, st);
        r.addView(st, new LinearLayout.LayoutParams(dp(110), ViewGroup.LayoutParams.WRAP_CONTENT));
        return r;
    }

    private void saveTicks() {
        Set<String> s = new HashSet<>();
        for (Map.Entry<String, CheckBox> e : boxes.entrySet()) if (e.getValue().isChecked()) s.add(e.getKey());
        prefs.edit().putStringSet("ticked", s).apply();
    }

    // ---------------------------------------------------------------- actions

    private void confirmDisable() {
        final List<String> pkgs = new ArrayList<>();
        StringBuilder names = new StringBuilder();
        for (Catalog.Pkg p : Catalog.ALL) {
            CheckBox cb = boxes.get(p.pkg);
            if (p.group.locked || cb == null || !cb.isChecked()) continue;
            pkgs.add(p.pkg);
            names.append("â€¢ ").append(p.name).append('\n');
        }
        if (pkgs.isEmpty()) { log("Nothing ticked."); return; }
        new AlertDialog.Builder(this)
                .setTitle("Disable " + pkgs.size() + " UBTECH services?")
                .setMessage(names + "\nThey stop now and stay off after a restart, until you press Enable all services.")
                .setPositiveButton("Disable", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int w) { run("Disabling", pkgs, true); }
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void confirmEnable() {
        final List<String> pkgs = new ArrayList<>();
        for (Catalog.Pkg p : Catalog.ALL) if (!p.group.locked) pkgs.add(p.pkg);
        new AlertDialog.Builder(this)
                .setTitle("Enable all UBTECH services?")
                .setMessage("Turns every service in the list back on. Some only start again after a restart of the head.")
                .setPositiveButton("Enable", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int w) { run("Enabling", pkgs, false); }
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void confirmReboot() {
        new AlertDialog.Builder(this)
                .setTitle("Restart the head?")
                .setMessage("The head's Android restarts (about a minute). Make sure Stormy is not driving.")
                .setPositiveButton("Restart", new DialogInterface.OnClickListener() {
                    @Override public void onClick(DialogInterface d, int w) {
                        background(new Job() { @Override public void run() throws Exception {
                            log("Restarting the head...");
                            adb.reboot(listener());
                        } });
                    }
                })
                .setNegativeButton("Cancel", null)
                .show();
    }

    private void run(final String verb, final List<String> pkgs, final boolean hide) {
        background(new Job() { @Override public void run() throws Exception {
            log(verb + " " + pkgs.size() + " services...");
            StringBuilder cmd = new StringBuilder("for p in");
            for (String p : pkgs) cmd.append(' ').append(p);
            cmd.append("; do pm ").append(hide ? "hide" : "unhide").append(" $p 2>&1; done");
            String out = adb.shell(cmd.toString(), listener(), 120000);
            for (String line : out.split("\n")) if (line.trim().length() > 0) log(line.trim());
            log(verb + " done." + (hide ? "" : " Restart the head if some services do not come back."));
            loadStatus();
        } });
    }

    private void refresh() {
        background(new Job() { @Override public void run() throws Exception { loadStatus(); } });
    }

    /** Visible packages (hidden ones drop out of "pm list packages"), all packages (-u), and running processes. */
    private void loadStatus() throws Exception {
        String out = adb.shell("echo @VISIBLE; pm list packages; echo @ALL; pm list packages -u; echo @PS; ps", listener(), 60000);
        final Set<String> visible = new HashSet<>(), all = new HashSet<>(), running = new HashSet<>();
        Set<String> into = null;
        for (String raw : out.split("\n")) {
            String line = raw.trim();
            if (line.equals("@VISIBLE")) { into = visible; continue; }
            if (line.equals("@ALL")) { into = all; continue; }
            if (line.equals("@PS")) { into = running; continue; }
            if (into == null || line.isEmpty()) continue;
            if (into == running) {
                String[] f = line.split("\\s+");
                String name = f[f.length - 1];
                int colon = name.indexOf(':');
                running.add(colon > 0 ? name.substring(0, colon) : name);
            } else if (line.startsWith("package:")) {
                into.add(line.substring(8));
            }
        }
        ui.post(new Runnable() { @Override public void run() {
            int off = 0;
            for (Catalog.Pkg p : Catalog.ALL) {
                TextView t = states.get(p.pkg);
                if (!all.contains(p.pkg)) { t.setText("not installed"); t.setTextColor(DIM); }
                else if (!visible.contains(p.pkg)) { t.setText("DISABLED"); t.setTextColor(RED); off++; }
                else if (running.contains(p.pkg)) { t.setText("running"); t.setTextColor(GREEN); }
                else { t.setText("enabled, idle"); t.setTextColor(FG); }
            }
            statusLine.setText("Connected to the head's adb. " + (off == 0 ? "All UBTECH services enabled." : off + " UBTECH services disabled."));
            statusLine.setTextColor(off == 0 ? GREEN : AMBER);
        } });
    }

    // ---------------------------------------------------------------- plumbing

    private interface Job { void run() throws Exception; }

    private void background(final Job job) {
        if (busy) { log("Still working, please wait."); return; }
        setBusy(true);
        worker.execute(new Runnable() { @Override public void run() {
            try {
                job.run();
            } catch (Exception e) {
                log("Failed: " + e);
                ui.post(new Runnable() { @Override public void run() {
                    statusLine.setText("Could not use the head's adb (127.0.0.1:5555). See the log on the right, then press Refresh.");
                    statusLine.setTextColor(RED);
                } });
            } finally {
                setBusy(false);
            }
        } });
    }

    private void setBusy(final boolean b) {
        busy = b;
        ui.post(new Runnable() { @Override public void run() {
            disableBtn.setEnabled(!b); enableBtn.setEnabled(!b); refreshBtn.setEnabled(!b); rebootBtn.setEnabled(!b);
        } });
    }

    private AdbLink.Listener listener() {
        return new AdbLink.Listener() { @Override public void status(final String line) {
            log(line);
            ui.post(new Runnable() { @Override public void run() { statusLine.setText(line); statusLine.setTextColor(AMBER); } });
        } };
    }

    private void log(final String line) {
        final String stamped = new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date()) + "  " + line + "\n";
        ui.post(new Runnable() { @Override public void run() {
            logView.append(stamped);
            logScroll.post(new Runnable() { @Override public void run() { logScroll.fullScroll(View.FOCUS_DOWN); } });
        } });
    }

    private TextView text(String s, int sp, int color) {
        TextView t = new TextView(this);
        t.setText(s);
        t.setTextSize(sp);
        t.setTextColor(color);
        return t;
    }

    private Button button(String label, int color) {
        Button b = new Button(this);
        b.setText(label);
        b.setTextColor(color);
        b.setTextSize(16);
        return b;
    }

    private LinearLayout.LayoutParams weight(float w) {
        LinearLayout.LayoutParams lp = new LinearLayout.LayoutParams(0, dp(56), w);
        lp.rightMargin = dp(8);
        return lp;
    }

    private int dp(int v) { return Math.round(v * getResources().getDisplayMetrics().density); }

    private String versionName() {
        try { return getPackageManager().getPackageInfo(getPackageName(), 0).versionName; }
        catch (Exception e) { return "?"; }
    }
}
