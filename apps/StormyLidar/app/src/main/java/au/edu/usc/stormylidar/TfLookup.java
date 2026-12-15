package au.edu.usc.stormylidar;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Finds where the LiDAR sits on the robot (base frame -> laser frame) by reading the
 * robot's latched /tf_static (and briefly /tf) messages. Read-only.
 */
public class TfLookup {
    public static final String TYPE = "tf2_msgs/TFMessage";
    public static final String MD5 = "94810edda583a504dfda3829e70d7eec";

    /** Rigid 3D transform: p' = R p + t. */
    public static class Xf {
        public final double[] r = new double[9];
        public final double[] t = new double[3];

        static Xf identity() { Xf x = new Xf(); x.r[0] = x.r[4] = x.r[8] = 1; return x; }

        static Xf of(double tx, double ty, double tz, double qx, double qy, double qz, double qw) {
            Xf x = new Xf();
            x.t[0] = tx; x.t[1] = ty; x.t[2] = tz;
            x.r[0] = 1 - 2 * (qy * qy + qz * qz); x.r[1] = 2 * (qx * qy - qz * qw); x.r[2] = 2 * (qx * qz + qy * qw);
            x.r[3] = 2 * (qx * qy + qz * qw); x.r[4] = 1 - 2 * (qx * qx + qz * qz); x.r[5] = 2 * (qy * qz - qx * qw);
            x.r[6] = 2 * (qx * qz - qy * qw); x.r[7] = 2 * (qy * qz + qx * qw); x.r[8] = 1 - 2 * (qx * qx + qy * qy);
            return x;
        }

        /** this * b */
        Xf mul(Xf b) {
            Xf o = new Xf();
            for (int i = 0; i < 3; i++) {
                for (int j = 0; j < 3; j++) {
                    o.r[i * 3 + j] = r[i * 3] * b.r[j] + r[i * 3 + 1] * b.r[3 + j] + r[i * 3 + 2] * b.r[6 + j];
                }
                o.t[i] = r[i * 3] * b.t[0] + r[i * 3 + 1] * b.t[1] + r[i * 3 + 2] * b.t[2] + t[i];
            }
            return o;
        }

        Xf inv() {
            Xf o = new Xf();
            for (int i = 0; i < 3; i++) for (int j = 0; j < 3; j++) o.r[i * 3 + j] = r[j * 3 + i];
            for (int i = 0; i < 3; i++) o.t[i] = -(o.r[i * 3] * t[0] + o.r[i * 3 + 1] * t[1] + o.r[i * 3 + 2] * t[2]);
            return o;
        }

        double yaw() { return Math.atan2(r[3], r[0]); }

        @Override public String toString() {
            return String.format("x=%.3f y=%.3f z=%.3f yaw=%.1f° %s", t[0], t[1], t[2],
                    Math.toDegrees(yaw()), r[8] < 0 ? "(upside down)" : "");
        }
    }

    private static class Edge { String parent; Xf xf; }

    public String report = "";

    /** Returns base->laser, or null if the robot's TF tree doesn't connect them. */
    public Xf lookup(RosClient ros, String baseFrame, String laserFrame) {
        Map<String, Edge> tree = new HashMap<>();
        StringBuilder rep = new StringBuilder();
        read(ros, "/tf_static", tree, rep, 1);
        Xf x = solve(tree, baseFrame, laserFrame);
        if (x == null) {
            read(ros, "/tf", tree, rep, 40);
            x = solve(tree, baseFrame, laserFrame);
        }
        rep.append(tree.size()).append(" frames known: ").append(tree.keySet()).append('\n');
        report = rep.toString();
        return x;
    }

    private static void read(RosClient ros, String topic, Map<String, Edge> tree, StringBuilder rep, int maxMsgs) {
        List<String> pubs;
        try { pubs = ros.getPublishers(topic); } catch (Exception e) { rep.append(topic).append(": ").append(e).append('\n'); return; }
        for (String node : pubs) {
            RosClient.Subscription s = null;
            try {
                s = ros.subscribe(ros.lookupNode(node), topic, TYPE, MD5);
                s.socket.setSoTimeout(1500);
                long until = System.currentTimeMillis() + 1500;
                for (int i = 0; i < maxMsgs && System.currentTimeMillis() < until; i++) parse(s.next(), tree);
            } catch (Exception e) {
                rep.append(topic).append(" via ").append(node).append(": ").append(e.getClass().getSimpleName()).append('\n');
            } finally {
                if (s != null) s.close();
            }
        }
    }

    static void parse(byte[] b, Map<String, Edge> tree) {
        ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
        int n = bb.getInt();
        for (int i = 0; i < n; i++) {
            bb.getInt(); bb.getInt(); bb.getInt();
            String parent = Odometry.str(bb);
            String child = Odometry.str(bb);
            double tx = bb.getDouble(), ty = bb.getDouble(), tz = bb.getDouble();
            double qx = bb.getDouble(), qy = bb.getDouble(), qz = bb.getDouble(), qw = bb.getDouble();
            Edge e = new Edge();
            e.parent = parent;
            e.xf = Xf.of(tx, ty, tz, qx, qy, qz, qw);
            tree.put(child, e);
        }
    }

    /** Transform from root to frame, with the root's name in rootOut[0]. */
    private static Xf toRoot(Map<String, Edge> tree, String frame, String[] rootOut) {
        Xf acc = Xf.identity();
        String f = frame;
        for (int guard = 0; guard < 50; guard++) {
            Edge e = tree.get(f);
            if (e == null) { rootOut[0] = f; return acc; }
            acc = e.xf.mul(acc);
            f = e.parent;
        }
        return null;
    }

    static Xf solve(Map<String, Edge> tree, String base, String laser) {
        if (base.equals(laser)) return Xf.identity();
        List<String> bases = new ArrayList<>();
        bases.add(base);
        for (String alt : new String[]{"base_footprint", "base_link"}) if (!bases.contains(alt)) bases.add(alt);
        for (String b : bases) {
            String[] rb = new String[1], rl = new String[1];
            Xf tb = toRoot(tree, b, rb), tl = toRoot(tree, laser, rl);
            if (tb == null || tl == null || !rb[0].equals(rl[0])) continue;
            if (!tree.containsKey(laser) && !rl[0].equals(laser)) continue;
            return tb.inv().mul(tl);
        }
        return null;
    }
}
