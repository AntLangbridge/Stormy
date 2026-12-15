package au.edu.usc.stormylidar;

import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;

/** sensor_msgs/LaserScan, decoded from its ROS 1 wire format. */
public class LaserScan {
    public static final String TYPE = "sensor_msgs/LaserScan";
    public static final String MD5 = "90c7ef2dc6895d81024acba2ac42f369";

    public String frameId;
    public float angleMin, angleMax, angleIncrement, rangeMin, rangeMax;
    public float[] ranges;

    public static LaserScan parse(byte[] b) {
        ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
        LaserScan s = new LaserScan();
        bb.getInt();            // header.seq
        bb.getInt();            // header.stamp.secs
        bb.getInt();            // header.stamp.nsecs
        int n = bb.getInt();
        byte[] f = new byte[n];
        bb.get(f);
        s.frameId = new String(f, Charset.forName("UTF-8"));
        s.angleMin = bb.getFloat();
        s.angleMax = bb.getFloat();
        s.angleIncrement = bb.getFloat();
        bb.getFloat();          // time_increment
        bb.getFloat();          // scan_time
        s.rangeMin = bb.getFloat();
        s.rangeMax = bb.getFloat();
        int count = bb.getInt();
        s.ranges = new float[count];
        for (int i = 0; i < count; i++) s.ranges[i] = bb.getFloat();
        // intensities follow; not needed for display
        return s;
    }
}
