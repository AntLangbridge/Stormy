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
 * /cruiser_joint_control command to that same angle (degrees). free() calls the base's
 * /joint_power_off service (std_srvs/Empty), which relaxes the joints again.
 */
public class SwivelHold {
    public static final String JOINT = "HeadYaw";
    public static final int JOINT_INDEX = 13;           // joint_device_node robot/joint/HeadYaw/sequence
    public static final double SPEED = 1.0;
    public static final long DURATION_MS = 4000;        // ease-in time for the hold command
    private static final String JC_TYPE = "cruiser_msgs/JointResult";
    private static final String JC_MD5 = "60682833e270feaa2ef1ee50b6380b52";
    private static final String POWER_OFF_SRV = "/joint_power_off";
    private static final String EMPTY_MD5 = "d41d8cd98f00b204e9800998ecf8427e";

    private final String master;
    private JointPublisher pub;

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

    /** Relaxes the joints (calls /joint_power_off). Blocking. */
    public synchronized void free() throws Exception {
        RosClient ros = new RosClient(master);
        URI u = URI.create(ros.lookupService(POWER_OFF_SRV).replace("rosrpc://", "http://"));
        String host = u.getHost();
        try {
            if (java.net.InetAddress.getByName(host).isLoopbackAddress()) host = URI.create(master).getHost();
        } catch (IOException e) {
            host = URI.create(master).getHost();
        }
        Socket s = new Socket();
        try {
            s.connect(new InetSocketAddress(host, u.getPort()), 3000);
            s.setSoTimeout(5000);
            Map<String, String> hdr = new LinkedHashMap<>();
            hdr.put("callerid", JointPublisher.CALLER_ID);
            hdr.put("service", POWER_OFF_SRV);
            hdr.put("md5sum", EMPTY_MD5);
            hdr.put("persistent", "0");
            OutputStream out = s.getOutputStream();
            out.write(RosClient.encodeHeader(hdr));
            out.flush();
            DataInputStream in = new DataInputStream(s.getInputStream());
            Map<String, String> reply = RosClient.decodeHeader(RosClient.readFrame(in));
            if (reply.containsKey("error")) throw new IOException("service refused: " + reply.get("error"));
            out.write(RosClient.le32(0));           // empty request
            out.flush();
            int ok = in.read();
            if (ok != 1) throw new IOException("service call failed (ok=" + ok + ")");
        } finally {
            try { s.close(); } catch (IOException ignored) { }
        }
    }

    public synchronized void close() {
        if (pub != null) { pub.stop(); pub = null; }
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
