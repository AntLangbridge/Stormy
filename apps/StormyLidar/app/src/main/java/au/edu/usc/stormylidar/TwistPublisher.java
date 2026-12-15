package au.edu.usc.stormylidar;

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

/** Minimal ROS 1 publisher for geometry_msgs/Twist (XML-RPC slave + TCPROS server). */
public class TwistPublisher {
    public static final String TYPE = "geometry_msgs/Twist";
    public static final String MD5 = "9f195f881246fdfa2798d1d3eebca84a";
    public static final String CALLER_ID = "/stormy_teleop";
    private static final Charset UTF8 = Charset.forName("UTF-8");

    private final String masterUri;
    private final String topic;
    private ServerSocket xmlrpcServer;
    private ServerSocket tcprosServer;
    private String localHost;
    private String callerApi;
    private volatile boolean running;
    private final List<OutputStream> subscribers = new CopyOnWriteArrayList<>();

    public TwistPublisher(String masterUri, String topic) {
        this.masterUri = masterUri;
        this.topic = topic;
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

        Object[] r = (Object[]) RosClient.call(masterUri, "registerPublisher",
                CALLER_ID, topic, TYPE, callerApi);
        if ((Integer) r[0] != 1) {
            stop();
            throw new IOException("registerPublisher failed: " + r[1]);
        }
        return ((Object[]) r[2]).length;
    }

    public String getCallerApi() { return callerApi; }

    public int subscriberCount() { return subscribers.size(); }

    public void publish(double linearX, double angularZ) {
        ByteBuffer bb = ByteBuffer.allocate(4 + 48).order(ByteOrder.LITTLE_ENDIAN);
        bb.putInt(48);
        bb.putDouble(linearX).putDouble(0).putDouble(0);
        bb.putDouble(0).putDouble(0).putDouble(angularZ);
        byte[] frame = bb.array();
        for (OutputStream o : subscribers) {
            try {
                synchronized (o) { o.write(frame); o.flush(); }
            } catch (IOException e) {
                subscribers.remove(o);
            }
        }
    }

    public void stop() {
        if (!running) return;
        running = false;
        try {
            if (callerApi != null) {
                RosClient.call(masterUri, "unregisterPublisher", CALLER_ID, topic, callerApi);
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
            Map<String, String> reply = new LinkedHashMap<>();
            String theirMd5 = req.get("md5sum");
            if (!topic.equals(req.get("topic"))
                    || (theirMd5 != null && !"*".equals(theirMd5) && !MD5.equals(theirMd5))) {
                reply.put("error", "topic or md5sum mismatch");
                s.getOutputStream().write(RosClient.encodeHeader(reply));
                s.close();
                return;
            }
            reply.put("callerid", CALLER_ID);
            reply.put("md5sum", MD5);
            reply.put("type", TYPE);
            reply.put("topic", topic);
            reply.put("latching", "0");
            reply.put("message_definition",
                    "Vector3  linear\nVector3  angular\n\n"
                    + "================================================================================\n"
                    + "MSG: geometry_msgs/Vector3\nfloat64 x\nfloat64 y\nfloat64 z\n");
            OutputStream out = s.getOutputStream();
            out.write(RosClient.encodeHeader(reply));
            out.flush();
            subscribers.add(out);
        } catch (IOException e) {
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
        if ("requestTopic".equals(method)) {
            if (params.size() > 1 && topic.equals(params.get(1))) {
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
            return new Object[]{1, "", new Object[]{new Object[]{topic, TYPE}}};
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
        Thread t = new Thread(r, "teleop-" + name);
        t.setDaemon(true);
        t.start();
    }

    private static void closeQuietly(ServerSocket s) {
        try { if (s != null) s.close(); } catch (IOException ignored) { }
    }
}
