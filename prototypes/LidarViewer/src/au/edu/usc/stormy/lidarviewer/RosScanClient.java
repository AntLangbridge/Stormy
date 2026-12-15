package au.edu.usc.stormy.lidarviewer;

import java.io.BufferedInputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.URI;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/**
 * Subscribes to a sensor_msgs/LaserScan topic directly over ROS1 (XML-RPC + TCPROS),
 * without rosjava. Read-only: it never registers, publishes, or calls services.
 */
final class RosScanClient implements Runnable {
    static final String SCAN_TYPE = "sensor_msgs/LaserScan";
    static final String SCAN_MD5 = "90c7ef2dc6895d81024acba2ac42f369";
    private static final String CALLER_ID = "/stormy_lidar_viewer";

    interface Listener {
        void onStatus(String status);
        void onScan(Scan scan);
    }

    static final class Scan {
        String frameId;
        long seq;
        float angleMin, angleMax, angleIncrement, rangeMin, rangeMax;
        float[] ranges;
        float[] intensities;
        double hz;
        String topic;
        String publisher;
    }

    private final String masterUri;
    private final String requestedTopic;
    private final Listener listener;
    private volatile boolean running = true;
    private volatile Socket socket;

    RosScanClient(String masterUri, String topic, Listener listener) {
        this.masterUri = masterUri.trim();
        this.requestedTopic = topic == null ? "" : topic.trim();
        this.listener = listener;
    }

    void stop() {
        running = false;
        Socket s = socket;
        if (s != null) {
            try { s.close(); } catch (IOException ignored) {}
        }
    }

    @Override
    public void run() {
        while (running) {
            try {
                session();
            } catch (Exception e) {
                if (!running) break;
                listener.onStatus("Error: " + e.getClass().getSimpleName() + ": " + e.getMessage()
                        + "\nRetrying in 3 s...");
            }
            sleep(3000);
        }
    }

    private void session() throws Exception {
        listener.onStatus("Contacting ROS master " + masterUri + " ...");
        List<?> types = (List<?>) XmlRpc.rosCall(masterUri, "getTopicTypes", CALLER_ID);
        Map<String, String> topicTypes = new HashMap<String, String>();
        List<String> scanTopics = new ArrayList<String>();
        for (Object o : types) {
            List<?> pair = (List<?>) o;
            String t = String.valueOf(pair.get(0));
            String ty = String.valueOf(pair.get(1));
            topicTypes.put(t, ty);
            if (SCAN_TYPE.equals(ty)) scanTopics.add(t);
        }

        String topic = requestedTopic;
        if (topic.length() == 0) {
            if (scanTopics.isEmpty()) {
                throw new Exception("Master is up but no " + SCAN_TYPE + " topic is published.\n"
                        + "Topics on master (" + topicTypes.size() + "):\n" + describe(topicTypes));
            }
            topic = scanTopics.contains("/scan") ? "/scan" : scanTopics.get(0);
        }

        // Find publisher nodes for the topic via getSystemState (no registration needed).
        List<?> state = (List<?>) XmlRpc.rosCall(masterUri, "getSystemState", CALLER_ID);
        List<?> pubs = (List<?>) state.get(0);
        List<String> nodes = new ArrayList<String>();
        for (Object o : pubs) {
            List<?> entry = (List<?>) o;
            if (topic.equals(entry.get(0))) {
                for (Object n : (List<?>) entry.get(1)) nodes.add(String.valueOf(n));
            }
        }
        if (nodes.isEmpty()) {
            throw new Exception("No publisher for " + topic + ".\nLaserScan topics: " + scanTopics
                    + "\nTopics on master (" + topicTypes.size() + "):\n" + describe(topicTypes));
        }

        Exception last = null;
        for (String node : nodes) {
            if (!running) return;
            try {
                subscribe(topic, node);
                return;
            } catch (Exception e) {
                last = e;
                listener.onStatus("Publisher " + node + " failed: " + e.getMessage());
            }
        }
        if (last != null) throw last;
    }

    private void subscribe(String topic, String node) throws Exception {
        String nodeUri = String.valueOf(XmlRpc.rosCall(masterUri, "lookupNode", CALLER_ID, node));
        String reachableNodeUri = fixHost(nodeUri);
        listener.onStatus("Requesting " + topic + " from " + node + " at " + reachableNodeUri);

        Object[] protocols = new Object[] { new Object[] { "TCPROS" } };
        List<?> proto = (List<?>) XmlRpc.rosCall(reachableNodeUri, "requestTopic",
                CALLER_ID, topic, protocols);
        if (proto.size() < 3 || !"TCPROS".equals(proto.get(0)))
            throw new Exception("Publisher offered no TCPROS: " + proto);
        String host = fixHostName(String.valueOf(proto.get(1)));
        int port = ((Number) proto.get(2)).intValue();

        listener.onStatus("Connecting TCPROS " + host + ":" + port + " ...");
        Socket s = new Socket();
        socket = s;
        try {
            s.connect(new InetSocketAddress(host, port), 4000);
            s.setTcpNoDelay(true);
            s.setSoTimeout(8000);
            OutputStream os = s.getOutputStream();
            Map<String, String> hdr = new java.util.LinkedHashMap<String, String>();
            hdr.put("callerid", CALLER_ID);
            hdr.put("topic", topic);
            hdr.put("md5sum", SCAN_MD5);
            hdr.put("type", SCAN_TYPE);
            hdr.put("tcp_nodelay", "1");
            os.write(encodeHeader(hdr));
            os.flush();

            DataInputStream in = new DataInputStream(new BufferedInputStream(s.getInputStream(), 65536));
            Map<String, String> reply = decodeHeader(readBlock(in, 1 << 20));
            if (reply.containsKey("error")) throw new Exception("Publisher refused: " + reply.get("error"));

            listener.onStatus("Subscribed to " + topic + " (" + node + ", " + host + ":" + port
                    + "). Waiting for scans...");
            long windowStart = System.currentTimeMillis();
            int windowCount = 0;
            double hz = 0;
            while (running) {
                byte[] msg = readBlock(in, 16 << 20);
                windowCount++;
                long now = System.currentTimeMillis();
                if (now - windowStart >= 1000) {
                    hz = windowCount * 1000.0 / (now - windowStart);
                    windowStart = now;
                    windowCount = 0;
                }
                Scan scan = parseScan(msg);
                scan.hz = hz;
                scan.topic = topic;
                scan.publisher = node + " @ " + host + ":" + port;
                listener.onScan(scan);
            }
        } finally {
            socket = null;
            try { s.close(); } catch (IOException ignored) {}
        }
    }

    /** ROS nodes often advertise a hostname the head cannot resolve; fall back to the master's IP. */
    private String fixHost(String uri) throws Exception {
        URI u = new URI(uri);
        String h = fixHostName(u.getHost());
        return u.getScheme() + "://" + h + ":" + u.getPort() + "/";
    }

    private String fixHostName(String host) throws Exception {
        String masterHost = new URI(masterUri).getHost();
        try {
            InetAddress a = InetAddress.getByName(host);
            if (a.isLoopbackAddress()) return masterHost;
            return host;
        } catch (Exception e) {
            return masterHost;
        }
    }

    private static byte[] encodeHeader(Map<String, String> fields) throws Exception {
        List<byte[]> parts = new ArrayList<byte[]>();
        int total = 0;
        for (Map.Entry<String, String> e : fields.entrySet()) {
            byte[] b = (e.getKey() + "=" + e.getValue()).getBytes("UTF-8");
            parts.add(b);
            total += 4 + b.length;
        }
        ByteBuffer bb = ByteBuffer.allocate(4 + total).order(ByteOrder.LITTLE_ENDIAN);
        bb.putInt(total);
        for (byte[] b : parts) {
            bb.putInt(b.length);
            bb.put(b);
        }
        return bb.array();
    }

    private static Map<String, String> decodeHeader(byte[] data) throws Exception {
        Map<String, String> m = new HashMap<String, String>();
        ByteBuffer bb = ByteBuffer.wrap(data).order(ByteOrder.LITTLE_ENDIAN);
        while (bb.remaining() >= 4) {
            int len = bb.getInt();
            if (len < 0 || len > bb.remaining()) throw new Exception("Bad TCPROS header field");
            byte[] f = new byte[len];
            bb.get(f);
            String s = new String(f, "UTF-8");
            int eq = s.indexOf('=');
            if (eq > 0) m.put(s.substring(0, eq), s.substring(eq + 1));
        }
        return m;
    }

    private static byte[] readBlock(DataInputStream in, int max) throws IOException {
        byte[] lenBytes = new byte[4];
        in.readFully(lenBytes);
        int len = ByteBuffer.wrap(lenBytes).order(ByteOrder.LITTLE_ENDIAN).getInt();
        if (len < 0 || len > max) throw new IOException("Frame length out of range: " + len);
        byte[] b = new byte[len];
        in.readFully(b);
        return b;
    }

    static Scan parseScan(byte[] msg) throws Exception {
        ByteBuffer bb = ByteBuffer.wrap(msg).order(ByteOrder.LITTLE_ENDIAN);
        Scan s = new Scan();
        s.seq = bb.getInt() & 0xFFFFFFFFL;
        bb.getInt(); // stamp.sec
        bb.getInt(); // stamp.nsec
        int fl = bb.getInt();
        byte[] f = new byte[fl];
        bb.get(f);
        s.frameId = new String(f, "UTF-8");
        s.angleMin = bb.getFloat();
        s.angleMax = bb.getFloat();
        s.angleIncrement = bb.getFloat();
        bb.getFloat(); // time_increment
        bb.getFloat(); // scan_time
        s.rangeMin = bb.getFloat();
        s.rangeMax = bb.getFloat();
        int n = bb.getInt();
        if (n < 0 || n * 4 > bb.remaining()) throw new Exception("Bad ranges length " + n);
        s.ranges = new float[n];
        for (int i = 0; i < n; i++) s.ranges[i] = bb.getFloat();
        if (bb.remaining() >= 4) {
            int m = bb.getInt();
            if (m >= 0 && m * 4 <= bb.remaining()) {
                s.intensities = new float[m];
                for (int i = 0; i < m; i++) s.intensities[i] = bb.getFloat();
            }
        }
        return s;
    }

    private static String describe(Map<String, String> topicTypes) {
        StringBuilder sb = new StringBuilder();
        List<String> keys = new ArrayList<String>(topicTypes.keySet());
        java.util.Collections.sort(keys);
        int shown = 0;
        for (String k : keys) {
            if (shown++ >= 40) { sb.append("  ...\n"); break; }
            sb.append("  ").append(k).append("  [").append(topicTypes.get(k)).append("]\n");
        }
        return sb.toString();
    }

    private void sleep(long ms) {
        long end = System.currentTimeMillis() + ms;
        while (running && System.currentTimeMillis() < end) {
            try { Thread.sleep(100); } catch (InterruptedException e) { return; }
        }
    }
}
