package au.edu.usc.stormylidar;

import java.io.DataInputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.URI;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;
import java.util.LinkedHashMap;
import java.util.Map;

/**
 * Holds or frees the waist swivel (the joint UBTECH calls "HeadYaw").
 *
 * After boot nothing commands this servo (UBTECH's head normally does it over the broken
 * head-to-base link), so it reports its angle but gives no torque and the top half swings
 * when the base turns. hold() reads the current angle from /joint_current and sends one
 * /cruiser_joint_control command to that same angle (degrees). free() publishes "head" on
 * /cruiser_joint_relax, which relaxes it again.
 */
public class SwivelHold {
    public static final String JOINT = "HeadYaw";
    public static final int JOINT_INDEX = 13;           // joint_device_node robot/joint/HeadYaw/sequence
    public static final double SPEED = 1.0;
    public static final long DURATION_MS = 4000;        // ease-in time for the hold command
    private static final String JC_TYPE = "cruiser_msgs/JointResult";
    private static final String JC_MD5 = "60682833e270feaa2ef1ee50b6380b52";
    private static final String RELAX_TOPIC = "/cruiser_joint_relax";
    private static final String RELAX_WORD = "head";
    private static final String STRING_MD5 = "992ce8a1687cec8c8bd883ec73ca41d1";

    private final String master;
    private JointPublisher pub;
    private RawPublisher relaxPub;

    public SwivelHold(String master) { this.master = master; }

    /** Current swivel angle in degrees (NaN if not reported). */
    public double readAngle() throws Exception {
        RosClient ros = new RosClient(master);
        String node = ros.lookupNode("/joint_device_node");
        RosClient.Subscription sub = ros.subscribe(node, "/joint_current", JC_TYPE, JC_MD5);
        try {
            return parseJoint(sub.next(), JOINT);
        } finally {
            sub.close();
        }
    }

    /** Holds the swivel where it is now. Returns the angle it was told to hold. Blocking. */
    public synchronized double hold() throws Exception {
        double a = readAngle();
        if (Double.isNaN(a) || a < 5 || a > 265) {
            throw new IOException("swivel angle " + a + " missing or outside 5..265 deg; not sent");
        }
        if (pub == null) {
            JointPublisher p = new JointPublisher(master, new JointPublisher.Log() {
                @Override public void log(String s) { MainActivity.L("swivel: " + s); }
            });
            p.start();
            pub = p;
        }
        long t0 = System.currentTimeMillis();
        while (pub.subscriberCount() == 0 && System.currentTimeMillis() - t0 < 6000) Thread.sleep(100);
        if (pub.subscriberCount() == 0) throw new IOException("joint controller did not connect");
        double target = Math.round(a * 100) / 100.0;
        if (pub.publish(JOINT, JOINT_INDEX, target, SPEED, DURATION_MS) == 0) {
            throw new IOException("send failed");
        }
        return target;
    }

    /**
     * Relaxes the swivel: publishes "head" on /cruiser_joint_relax (std_msgs/String). joint_device_node
     * then sets zero resistance on channels 13 and 14 (HeadYaw, HeadPitch). "ALL" would relax every
     * joint; other words are rejected with "can't found command" (found by trial, 2026-12-15).
     * Blocking.
     */
    public synchronized void free() throws Exception {
        if (relaxPub == null) {
            RawPublisher p = new RawPublisher(master, RELAX_TOPIC, "std_msgs/String", STRING_MD5,
                    "string data\n", new RawPublisher.Log() {
                @Override public void log(String s) { MainActivity.L("swivel: " + s); }
            });
            p.start();
            relaxPub = p;
        }
        long t0 = System.currentTimeMillis();
        while (relaxPub.subscriberCount() == 0 && System.currentTimeMillis() - t0 < 6000) Thread.sleep(100);
        if (relaxPub.subscriberCount() == 0) throw new IOException("joint controller did not connect");
        byte[] w = RELAX_WORD.getBytes(Charset.forName("UTF-8"));
        ByteBuffer bb = ByteBuffer.allocate(4 + w.length).order(ByteOrder.LITTLE_ENDIAN);
        bb.putInt(w.length).put(w);
        if (relaxPub.publishRaw(bb.array()) == 0) throw new IOException("send failed");
    }
    public synchronized void close() {
        if (pub != null) { pub.stop(); pub = null; }
        if (relaxPub != null) { relaxPub.stop(); relaxPub = null; }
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
}
