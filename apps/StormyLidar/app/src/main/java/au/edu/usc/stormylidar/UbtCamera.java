package au.edu.usc.stormylidar;

import android.content.ComponentName;
import android.content.Context;
import android.content.Intent;
import android.content.ServiceConnection;
import android.os.IBinder;
import android.os.Parcel;
import android.util.Log;

/**
 * Borrows the head camera from UBTECH's visual service while a remote viewer is watching.
 *
 * Same calls as the Cruzr SDK's com.ubtechinc.cruzr.visual.VisualManager.closeCamera()/openCamera():
 * it binds action "com.ubtechinc.cruzr.visual.service.VisualService" in package
 * "com.ubtechinc.cruzr.visual" and calls IVisualInterface (openCamera = transaction 1,
 * closeCamera = transaction 2). We make the binder calls ourselves because VisualManager swallows
 * RemoteException and throws NullPointerException when not yet bound, so its result can't be logged.
 *
 * Invariant: once closeCamera() succeeded, giveBack() calls openCamera() exactly once.
 */
public final class UbtCamera {
    static final String TAG = "StormyCam";
    static final String SERVICE_PACKAGE = "com.ubtechinc.cruzr.visual";
    static final String SERVICE_ACTION = "com.ubtechinc.cruzr.visual.service.VisualService";
    static final String DESCRIPTOR = "com.ubtechinc.cruzr.visual.IVisualInterface";
    static final int TX_OPEN_CAMERA = IBinder.FIRST_CALL_TRANSACTION;       // 1
    static final int TX_CLOSE_CAMERA = IBinder.FIRST_CALL_TRANSACTION + 1;  // 2

    /** Where each result goes besides logcat (the app's log file / diagnostics). */
    public interface Sink { void log(String line); }

    private static final Object lock = new Object();
    private static volatile IBinder binder;
    private static volatile boolean bound;
    private static volatile String bindInfo = "not bound";
    private static boolean borrowed;
    private static Context appContext;
    private static volatile Sink sink;

    private static final ServiceConnection conn = new ServiceConnection() {
        @Override public void onServiceConnected(ComponentName name, IBinder service) {
            synchronized (lock) { binder = service; bindInfo = "connected " + name.flattenToShortString(); lock.notifyAll(); }
            log("visual service connected: " + name.flattenToShortString());
        }
        @Override public void onServiceDisconnected(ComponentName name) {
            synchronized (lock) { binder = null; bindInfo = "disconnected " + name.flattenToShortString(); }
            log("visual service disconnected: " + name.flattenToShortString());
        }
    };

    private UbtCamera() { }

    public static void setSink(Sink s) { sink = s; }

    static void log(String s) {
        Log.i(TAG, s);
        Sink k = sink;
        if (k != null) try { k.log("camera: " + s); } catch (Throwable ignored) { }
    }

    static String describe(Throwable t) {
        java.io.StringWriter sw = new java.io.StringWriter();
        t.printStackTrace(new java.io.PrintWriter(sw));
        return sw.toString();
    }

    /** Starts binding (asynchronous; the connection arrives on the main thread). Safe to call again. */
    public static void bind(Context ctx) {
        synchronized (lock) {
            appContext = ctx.getApplicationContext();
            if (bound) return;
        }
        try {
            Intent i = new Intent(SERVICE_ACTION);
            i.setPackage(SERVICE_PACKAGE);
            boolean ok = appContext.bindService(i, conn, Context.BIND_AUTO_CREATE);
            synchronized (lock) { bound = ok; bindInfo = ok ? "binding" : "bindService returned false (service absent?)"; }
            log("bindService(" + SERVICE_ACTION + ", " + SERVICE_PACKAGE + ") = " + ok);
        } catch (Throwable t) {
            synchronized (lock) { bindInfo = "bindService failed: " + t; }
            log("bindService failed: " + describe(t));
        }
    }

    public static void unbind() {
        synchronized (lock) {
            if (!bound || appContext == null) return;
            bound = false;
        }
        try { appContext.unbindService(conn); } catch (Throwable ignored) { }
        binder = null;
    }

    /** Waits (off the main thread only) for the service connection. */
    private static IBinder waitBinder(long ms) throws InterruptedException {
        long until = System.currentTimeMillis() + ms;
        synchronized (lock) {
            while (binder == null && bound) {
                long left = until - System.currentTimeMillis();
                if (left <= 0) break;
                lock.wait(left);
            }
            return binder;
        }
    }

    private static void transact(IBinder b, int code) throws Exception {
        Parcel data = Parcel.obtain(), reply = Parcel.obtain();
        try {
            data.writeInterfaceToken(DESCRIPTOR);
            if (!b.transact(code, data, reply, 0)) throw new IllegalStateException("transact(" + code + ") returned false (unknown call)");
            reply.readException();
        } finally {
            data.recycle();
            reply.recycle();
        }
    }

    /**
     * Asks UBTECH to close its camera. Call off the UI thread. Returns true if UBTECH accepted;
     * on any failure logs the full exception and returns false (caller falls back to opening directly).
     */
    public static boolean borrow() {
        try {
            IBinder b = waitBinder(3000);
            if (b == null) throw new IllegalStateException("visual service not connected (" + bindInfo + ")");
            synchronized (lock) {
                transact(b, TX_CLOSE_CAMERA);
                borrowed = true;
            }
            log("VisualService.closeCamera() OK: UBTECH released the head camera");
            return true;
        } catch (Throwable t) {
            log("VisualService.closeCamera() FAILED, opening the camera directly instead: " + describe(t));
            return false;
        }
    }

    public static boolean isBorrowed() { synchronized (lock) { return borrowed; } }

    /** If we closed UBTECH's camera, hands it back with openCamera(). Idempotent; safe from any thread once bound. */
    public static void giveBack(String why) {
        synchronized (lock) {
            if (!borrowed) return;
            // Stays "borrowed" if openCamera() fails, so the next guard (STOP, pause, exit ...) tries again.
            if (openCamera("give back (" + why + ")")) borrowed = false;
        }
    }

    /** Unconditional openCamera(), also used at app start in case an earlier crash left UBTECH's camera closed. */
    public static boolean openCamera(String why) {
        try {
            IBinder b = binder;
            if (b == null && android.os.Looper.myLooper() != android.os.Looper.getMainLooper()) b = waitBinder(3000);
            if (b == null) throw new IllegalStateException("visual service not connected (" + bindInfo + ")");
            transact(b, TX_OPEN_CAMERA);
            log("VisualService.openCamera() OK [" + why + "]");
            return true;
        } catch (Throwable t) {
            log("VisualService.openCamera() FAILED [" + why + "]: " + describe(t));
            return false;
        }
    }

    public static String status() {
        synchronized (lock) { return "visual service: " + bindInfo + ", borrowed=" + borrowed; }
    }
}
