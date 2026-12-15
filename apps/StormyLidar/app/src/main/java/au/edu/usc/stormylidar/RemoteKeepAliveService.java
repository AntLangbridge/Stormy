package au.edu.usc.stormylidar;

import android.app.Notification;
import android.app.PendingIntent;
import android.app.Service;
import android.content.Context;
import android.content.Intent;
import android.net.wifi.WifiManager;
import android.os.IBinder;
import android.os.PowerManager;
import android.util.Log;

/**
 * Runs while "Allow remote" is on. It does no work itself: the drive receiver, control loop and
 * video relay are plain threads in this process. It makes the process a foreground service
 * (ongoing notification) so Android won't reclaim it while the app is in the background, and
 * holds a high-performance Wi-Fi lock plus a partial wake lock so power saving doesn't stall
 * drive packets or video.
 */
public class RemoteKeepAliveService extends Service {
    private static final String TAG = "StormyKeepAlive";
    private static final int NOTE_ID = 9750;
    private WifiManager.WifiLock wifiLock;
    private PowerManager.WakeLock wakeLock;

    static void start(Context c) {
        try { c.startService(new Intent(c, RemoteKeepAliveService.class)); }
        catch (Throwable t) { Log.w(TAG, "start failed", t); }
    }

    static void stop(Context c) {
        try { c.stopService(new Intent(c, RemoteKeepAliveService.class)); }
        catch (Throwable t) { Log.w(TAG, "stop failed", t); }
    }

    @SuppressWarnings("deprecation")
    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        if (wifiLock == null) {
            try {
                WifiManager wm = (WifiManager) getApplicationContext().getSystemService(Context.WIFI_SERVICE);
                wifiLock = wm.createWifiLock(WifiManager.WIFI_MODE_FULL_HIGH_PERF, "StormyRemote");
                wifiLock.setReferenceCounted(false);
                wifiLock.acquire();
            } catch (Throwable t) { Log.w(TAG, "wifi lock failed", t); }
            try {
                PowerManager pm = (PowerManager) getSystemService(Context.POWER_SERVICE);
                wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "Stormy:remote");
                wakeLock.setReferenceCounted(false);
                wakeLock.acquire();
            } catch (Throwable t) { Log.w(TAG, "wake lock failed", t); }
        }
        PendingIntent open = PendingIntent.getActivity(this, 0,
                new Intent(this, MainActivity.class).setFlags(Intent.FLAG_ACTIVITY_NEW_TASK | Intent.FLAG_ACTIVITY_SINGLE_TOP),
                android.os.Build.VERSION.SDK_INT >= 23 ? PendingIntent.FLAG_IMMUTABLE : 0);
        Notification n = new Notification.Builder(this)
                .setSmallIcon(android.R.drawable.ic_menu_camera)
                .setContentTitle("Stormy remote active")
                .setContentText("Remote drive and camera are on. Tap to open Stormy Functions.")
                .setOngoing(true)
                .setContentIntent(open)
                .build();
        startForeground(NOTE_ID, n);
        MainActivity.L("keepalive: foreground service on (wifi lock " + (wifiLock != null && wifiLock.isHeld())
                + ", wake lock " + (wakeLock != null && wakeLock.isHeld()) + ")");
        return START_NOT_STICKY;
    }

    @Override
    public void onDestroy() {
        stopForeground(true);
        try { if (wifiLock != null && wifiLock.isHeld()) wifiLock.release(); } catch (Throwable ignored) { }
        try { if (wakeLock != null && wakeLock.isHeld()) wakeLock.release(); } catch (Throwable ignored) { }
        wifiLock = null;
        wakeLock = null;
        MainActivity.L("keepalive: foreground service off, locks released");
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) { return null; }
}
