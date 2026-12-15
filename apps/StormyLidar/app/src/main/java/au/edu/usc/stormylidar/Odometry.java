package au.edu.usc.stormylidar;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;

/** nav_msgs/Odometry, decoded from its ROS 1 wire format (2D pose only). */
public class Odometry {
    public static final String TYPE = "nav_msgs/Odometry";
    public static final String MD5 = "cd5e73d190d741a2f92e81eda573aca7";
    private static final Charset UTF8 = Charset.forName("UTF-8");

    public String frameId, childFrameId;
    public double x, y, yaw;
    public long receivedAt;

    public static Odometry parse(byte[] b) {
        ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
        Odometry o = new Odometry();
        bb.getInt(); bb.getInt(); bb.getInt();      // seq, stamp
        o.frameId = str(bb);
        o.childFrameId = str(bb);
        o.x = bb.getDouble();
        o.y = bb.getDouble();
        bb.getDouble();                             // z
        double qx = bb.getDouble(), qy = bb.getDouble(), qz = bb.getDouble(), qw = bb.getDouble();
        o.yaw = Math.atan2(2 * (qw * qz + qx * qy), 1 - 2 * (qy * qy + qz * qz));
        o.receivedAt = System.currentTimeMillis();
        return o;
    }

    static String str(ByteBuffer bb) {
        int n = bb.getInt();
        byte[] f = new byte[n];
        bb.get(f);
        String s = new String(f, UTF8);
        return s.startsWith("/") ? s.substring(1) : s;
    }
}
