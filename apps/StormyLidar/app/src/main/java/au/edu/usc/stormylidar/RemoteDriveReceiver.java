package au.edu.usc.stormylidar;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetSocketAddress;
import java.net.SocketTimeoutException;
import java.nio.charset.Charset;
import java.security.SecureRandom;
import java.util.Locale;

/**
 * Receives drive commands from a remote controller over UDP.
 *
 * Packet (ASCII, one line):  STRMY1 <code> <seq> <lin> <ang> <deadman>
 *   code    - pairing code shown on the head screen (4 digits)
 *   seq     - increasing integer per sender
 *   lin,ang - normalised stick values in [-1, 1] (lin forward +, ang left +)
 *   deadman - 1 while the operator is holding the enable button, else 0
 *
 * Reply to the sender: STRMY1 ACK <seq> <state>
 *   state - OK, BLOCKED (front stop), NOSCAN (no fresh LiDAR), IDLE (drive off)
 *
 * Only one sender is bound at a time (the first with the right code). Another
 * sender can take over only after the current one has been silent for 2 s.
 * If no valid packet arrives for WATCHDOG_MS, isActive() goes false and the
 * caller must send zero velocity. Speeds/safety are applied by the caller.
 */
final class RemoteDriveReceiver {
    static final int DEFAULT_PORT = 9750;
    static final long WATCHDOG_MS = 300;
    static final long TAKEOVER_MS = 2000;
    private static final Charset ASCII = Charset.forName("US-ASCII");

    interface StateSource { String state(); }

    private final int port;
    private final String code;
    private final StateSource stateSource;
    private volatile DatagramSocket socket;
    private volatile Thread thread;

    private volatile float lin, ang;
    private volatile boolean deadman;
    private volatile long lastAt;
    private volatile InetSocketAddress sender;
    private long lastSeq = Long.MIN_VALUE;
    private volatile int packets, rejected;
    // link-quality stats since the last stats() call (drive packets AX12 -> head)
    private int winPackets, winMissed;
    private long winMaxGap, winStart = System.currentTimeMillis();

    RemoteDriveReceiver(int port, StateSource stateSource) {
        this(port, String.format(Locale.US, "%04d", new SecureRandom().nextInt(10000)), stateSource);
    }

    RemoteDriveReceiver(int port, String code, StateSource stateSource) {
        this.port = port;
        this.code = code;
        this.stateSource = stateSource;
    }

    String code() { return code; }
    int port() { return port; }
    int packets() { return packets; }
    int rejected() { return rejected; }
    InetSocketAddress sender() { return sender; }

    /** True while a bound sender is holding the dead-man and packets are fresh. */
    boolean isActive() {
        return deadman && System.currentTimeMillis() - lastAt < WATCHDOG_MS;
    }

    /** True if a sender has been heard from recently (for status display). */
    boolean isLinked() {
        return sender != null && System.currentTimeMillis() - lastAt < TAKEOVER_MS;
    }

    float lin() { return isActive() ? lin : 0f; }
    float ang() { return isActive() ? ang : 0f; }

    void start() throws Exception {
        final DatagramSocket s = new DatagramSocket(null);
        s.setReuseAddress(true);
        s.bind(new InetSocketAddress(port));
        s.setSoTimeout(200);
        socket = s;
        Thread t = new Thread(new Runnable() {
            @Override public void run() { loop(s); }
        }, "remote-drive-rx");
        t.setDaemon(true);
        thread = t;
        t.start();
    }

    void stop() {
        thread = null;
        deadman = false;
        lin = 0; ang = 0;
        sender = null;
        DatagramSocket s = socket;
        socket = null;
        if (s != null) s.close();
    }

    private void loop(DatagramSocket s) {
        byte[] buf = new byte[256];
        DatagramPacket p = new DatagramPacket(buf, buf.length);
        while (thread != null && !s.isClosed()) {
            try {
                p.setLength(buf.length);
                s.receive(p);
                handle(s, new String(p.getData(), 0, p.getLength(), ASCII).trim(),
                        new InetSocketAddress(p.getAddress(), p.getPort()));
            } catch (SocketTimeoutException e) {
                // just re-check the running flag
            } catch (Exception e) {
                if (thread == null) return;
            }
        }
    }

    /** Package-private for tests. Returns the reply sent, or null if rejected. */
    String handle(DatagramSocket s, String line, InetSocketAddress from) {
        String[] f = line.split("\\s+");
        if (f.length != 6 || !"STRMY1".equals(f[0]) || !code.equals(f[1])) { rejected++; return null; }
        long seq; float l, a; boolean dm;
        try {
            seq = Long.parseLong(f[2]);
            l = Float.parseFloat(f[3]);
            a = Float.parseFloat(f[4]);
            dm = "1".equals(f[5]);
        } catch (NumberFormatException e) { rejected++; return null; }
        if (Float.isNaN(l) || Float.isNaN(a)) { rejected++; return null; }

        long now = System.currentTimeMillis();
        boolean sameSender = from.equals(sender);
        if (!sameSender) {
            if (sender != null && now - lastAt < TAKEOVER_MS) { rejected++; return null; }
            sender = from;
            lastSeq = Long.MIN_VALUE;
        }
        if (seq <= lastSeq) { rejected++; return null; }   // stale / reordered
        synchronized (this) {
            if (sameSender && lastSeq != Long.MIN_VALUE && seq - lastSeq > 1) winMissed += (int) Math.min(seq - lastSeq - 1, 1000);
            if (sameSender && lastAt > 0) winMaxGap = Math.max(winMaxGap, now - lastAt);
            winPackets++;
        }
        lastSeq = seq;

        lin = clamp(l);
        ang = clamp(a);
        deadman = dm;
        lastAt = now;
        packets++;

        String reply = "STRMY1 ACK " + seq + " " + (stateSource == null ? "OK" : stateSource.state());
        if (s != null) {
            try {
                byte[] r = reply.getBytes(ASCII);
                s.send(new DatagramPacket(r, r.length, from.getAddress(), from.getPort()));
            } catch (Exception ignored) { }
        }
        return reply;
    }

    /** One-line link summary since the last call (packets received, missing seqs, longest gap), then resets. */
    synchronized String stats() {
        long now = System.currentTimeMillis();
        String r = String.format(Locale.US, "remote link %d s: %d pkts, %d missing (%.0f%%), longest gap %d ms",
                (now - winStart) / 1000, winPackets, winMissed,
                winPackets + winMissed == 0 ? 0f : 100f * winMissed / (winPackets + winMissed), winMaxGap);
        winPackets = 0; winMissed = 0; winMaxGap = 0; winStart = now;
        return r;
    }

    private static float clamp(float v) { return v > 1f ? 1f : (v < -1f ? -1f : v); }
}
