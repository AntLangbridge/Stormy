package au.edu.usc.stormyjointtest;

import org.xmlpull.v1.XmlPullParser;
import org.xmlpull.v1.XmlPullParserFactory;

import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.StringReader;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.net.URI;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.CopyOnWriteArrayList;

/**
 * Minimal ROS 1 publisher for cruiser_msgs/CruiserJointSate on /cruiser_joint_control
 * (XML-RPC slave + TCPROS server). Same design as StormyLidar's TwistPublisher.
 */
public class RawPublisher {
    private final String TOPIC, TYPE, MD5, DEFINITION;
    public static final String CALLER_ID = "/stormy_joint_test_raw";
    private static final Charset UTF8 = Charset.forName("UTF-8");

    public interface Log extends JointPublisher.Log { }

    private final String masterUri;
    private final Log log;
    private ServerSocket xmlrpcServer;
    private ServerSocket tcprosServer;
    private String localHost;
    private String callerApi;
    private volatile boolean running;
    private final List<OutputStream> subscribers = new CopyOnWriteArrayList<>();

    public RawPublisher(String masterUri, String topic, String type, String md5, String definition, Log log) {
        this.masterUri = masterUri;
        this.log = log;
        this.TOPIC = topic; this.TYPE = type; this.MD5 = md5; this.DEFINITION = definition;
    }

    /** Sends one serialized message body (without the 4-byte length) to every subscriber. */
    public int publishRaw(byte[] body) {
        ByteBuffer bb = ByteBuffer.allocate(4 + body.length).order(ByteOrder.LITTLE_ENDIAN);
        bb.putInt(body.length).put(body);
        byte[] frame = bb.array();
        int sent = 0;
        for (OutputStream o : subscribers) {
            try {
                synchronized (o) { o.write(frame); o.flush(); }
                sent++;
            } catch (IOException e) {
                subscribers.remove(o);
            }
        }
        return sent;
    }

    public int start() throws IOException {
        URI m = URI.create(masterUri);
        localHost = localAddressTowards(m.getHost(), m.getPort());
        xmlrpcServer = new ServerSocket();
        xmlrpcServer.bind(new InetSocketAddress(0));
        tcprosServer = new ServerSocket();
        tcprosServer.bind(new InetSocketAddress(0));
        callerApi = "http://" + localHost + ":" + xmlrpcServer.getLocalPort() + "/";
        running = true;
        thread("xmlrpc", new Runnable() { @Override public void run() { serveXmlRpc(); } });
        thread("tcpros", new Runnable() { @Override public void run() { serveTcpros(); } });
        log.log("publisher at " + callerApi);
        Object[] r = (Object[]) RosClient.call(masterUri, "registerPublisher",
                CALLER_ID, TOPIC, TYPE, callerApi);
        if ((Integer) r[0] != 1) {
            stop();
            throw new IOException("registerPublisher failed: " + r[1]);
        }
        return ((Object[]) r[2]).length;
    }

    public int subscriberCount() { return subscribers.size(); }

    /** One joint command. position/speed as the base expects them; duration in ms. */
    public int publish(String name, int index, double position, double speed, long durationMs) {
        byte[] nb = name.getBytes(UTF8);
        int len = 2 + (4 + 4 + nb.length) + (4 + 4) + (4 + 8) + (4 + 8) + (4 + 8);
        ByteBuffer bb = ByteBuffer.allocate(4 + len).order(ByteOrder.LITTLE_ENDIAN);
        bb.putInt(len);
        bb.putShort((short) 1);
        bb.putInt(1).putInt(nb.length).put(nb);
        bb.putInt(1).putInt(index);
        bb.putInt(1).putDouble(position);
        bb.putInt(1).putDouble(speed);
        bb.putInt(1).putLong(durationMs);
        byte[] frame = bb.array();
        int sent = 0;
        for (OutputStream o : subscribers) {
            try {
                synchronized (o) { o.write(frame); o.flush(); }
                sent++;
            } catch (IOException e) {
                subscribers.remove(o);
            }
        }
        return sent;
    }

    public void stop() {
        if (!running) return;
        running = false;
        try {
            if (callerApi != null) {
                RosClient.call(masterUri, "unregisterPublisher", CALLER_ID, TOPIC, callerApi);
            }
        } catch (Exception ignored) { }
        closeQuietly(xmlrpcServer);
        closeQuietly(tcprosServer);
        for (OutputStream o : subscribers) {
            try { o.close(); } catch (IOException ignored) { }
        }
        subscribers.clear();
    }

    private void serveTcpros() {
        while (running) {
            try {
                final Socket s = tcprosServer.accept();
                thread("tcpros-client", new Runnable() {
                    @Override public void run() { handshake(s); }
                });
            } catch (IOException e) {
                if (!running) return;
            }
        }
    }

    private void handshake(Socket s) {
        try {
            s.setTcpNoDelay(true);
            DataInputStream in = new DataInputStream(s.getInputStream());
            Map<String, String> req = RosClient.decodeHeader(RosClient.readFrame(in));
            log.log("TCPROS connect from " + req.get("callerid"));
            Map<String, String> reply = new LinkedHashMap<>();
            String theirMd5 = req.get("md5sum");
            if (!TOPIC.equals(req.get("topic"))
                    || (theirMd5 != null && !"*".equals(theirMd5) && !MD5.equals(theirMd5))) {
                log.log("rejected: topic " + req.get("topic") + " md5 " + theirMd5);
                reply.put("error", "topic or md5sum mismatch");
                s.getOutputStream().write(RosClient.encodeHeader(reply));
                s.close();
                return;
            }
            reply.put("callerid", CALLER_ID);
            reply.put("md5sum", MD5);
            reply.put("type", TYPE);
            reply.put("topic", TOPIC);
            reply.put("latching", "0");
            reply.put("message_definition", DEFINITION);
            OutputStream out = s.getOutputStream();
            out.write(RosClient.encodeHeader(reply));
            out.flush();
            subscribers.add(out);
        } catch (IOException e) {
            log.log("TCPROS handshake failed: " + e);
            try { s.close(); } catch (IOException ignored) { }
        }
    }

    private void serveXmlRpc() {
        while (running) {
            try {
                final Socket s = xmlrpcServer.accept();
                thread("xmlrpc-client", new Runnable() {
                    @Override public void run() { handleHttp(s); }
                });
            } catch (IOException e) {
                if (!running) return;
            }
        }
    }

    private void handleHttp(Socket s) {
        try {
            s.setSoTimeout(5000);
            InputStream in = s.getInputStream();
            String head = readHttpHead(in);
            int len = 0;
            for (String line : head.split("\r\n")) {
                int c = line.indexOf(':');
                if (c > 0 && line.substring(0, c).trim().equalsIgnoreCase("content-length")) {
                    len = Integer.parseInt(line.substring(c + 1).trim());
                }
            }
            byte[] body = new byte[len];
            int off = 0;
            while (off < len) {
                int n = in.read(body, off, len - off);
                if (n < 0) break;
                off += n;
            }
            Object result = dispatch(new String(body, 0, off, UTF8));
            StringBuilder sb = new StringBuilder();
            sb.append("<?xml version=\"1.0\"?><methodResponse><params><param>");
            RosClient.appendValue(sb, result);
            sb.append("</param></params></methodResponse>");
            byte[] resp = sb.toString().getBytes(UTF8);
            OutputStream out = s.getOutputStream();
            out.write(("HTTP/1.1 200 OK\r\nContent-Type: text/xml\r\nContent-Length: "
                    + resp.length + "\r\nConnection: close\r\n\r\n").getBytes(UTF8));
            out.write(resp);
            out.flush();
        } catch (Exception ignored) {
        } finally {
            try { s.close(); } catch (IOException ignored) { }
        }
    }

    private Object dispatch(String xml) throws Exception {
        XmlPullParser p = XmlPullParserFactory.newInstance().newPullParser();
        p.setInput(new StringReader(xml));
        String method = null;
        List<Object> params = new ArrayList<>();
        int ev;
        while ((ev = p.next()) != XmlPullParser.END_DOCUMENT) {
            if (ev == XmlPullParser.START_TAG) {
                if ("methodName".equals(p.getName())) method = p.nextText().trim();
                else if ("value".equals(p.getName())) params.add(RosClient.parseValue(p));
            }
        }
        log.log("XML-RPC " + method);
        if ("requestTopic".equals(method)) {
            if (params.size() > 1 && TOPIC.equals(params.get(1))) {
                return new Object[]{1, "ready on " + localHost,
                        new Object[]{"TCPROS", localHost, tcprosServer.getLocalPort()}};
            }
            return new Object[]{-1, "not a publisher of " + (params.size() > 1 ? params.get(1) : "?"), 0};
        }
        if ("getPid".equals(method)) return new Object[]{1, "", android.os.Process.myPid()};
        if ("getBusStats".equals(method) || "getBusInfo".equals(method)
                || "getSubscriptions".equals(method)) {
            return new Object[]{1, "", new Object[0]};
        }
        if ("getPublications".equals(method)) {
            return new Object[]{1, "", new Object[]{new Object[]{TOPIC, TYPE}}};
        }
        if ("getMasterUri".equals(method)) return new Object[]{1, "", masterUri};
        if ("publisherUpdate".equals(method) || "paramUpdate".equals(method)) {
            return new Object[]{1, "", 0};
        }
        if ("shutdown".equals(method)) {
            thread("shutdown", new Runnable() { @Override public void run() { stop(); } });
            return new Object[]{1, "shutdown", 0};
        }
        return new Object[]{-1, "unsupported method " + method, 0};
    }

    private static String readHttpHead(InputStream in) throws IOException {
        ByteArrayOutputStream b = new ByteArrayOutputStream();
        int state = 0;
        while (state < 4) {
            int c = in.read();
            if (c < 0) break;
            b.write(c);
            if ((state % 2 == 0 && c == '\r') || (state % 2 == 1 && c == '\n')) state++;
            else state = (c == '\r') ? 1 : 0;
        }
        return new String(b.toByteArray(), UTF8);
    }

    static String localAddressTowards(String host, int port) throws IOException {
        DatagramSocket d = new DatagramSocket();
        try {
            d.connect(InetAddress.getByName(host), port);
            return d.getLocalAddress().getHostAddress();
        } finally {
            d.close();
        }
    }

    private static void thread(String name, Runnable r) {
        Thread t = new Thread(r, "joint-" + name);
        t.setDaemon(true);
        t.start();
    }

    private static void closeQuietly(ServerSocket s) {
        try { if (s != null) s.close(); } catch (IOException ignored) { }
    }
}
