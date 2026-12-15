package au.edu.usc.stormyjointtest;

import org.xmlpull.v1.XmlPullParser;
import org.xmlpull.v1.XmlPullParserFactory;

import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.io.StringReader;
import java.net.HttpURLConnection;
import java.net.InetAddress;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.net.URI;
import java.net.URL;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

/**
 * Minimal read-only ROS 1 client: XML-RPC calls to the master and a TCPROS
 * subscriber. It never registers with the master and never publishes.
 * Hostnames the head can't resolve (or that resolve to loopback) are replaced
 * with the master's host, because the lower computer's nodes may advertise a
 * bare hostname when ROS_IP / ROS_HOSTNAME are unset.
 */
public class RosClient {
    public static final String CALLER_ID = "/stormy_lidar_viewer";
    private static final Charset UTF8 = Charset.forName("UTF-8");
    private static final int CONNECT_TIMEOUT_MS = 4000;
    private static final int READ_TIMEOUT_MS = 6000;

    private final String masterUri;
    private final String masterHost;

    public RosClient(String masterUri) {
        this.masterUri = masterUri;
        this.masterHost = URI.create(masterUri).getHost();
    }

    /** Returns topic -> type for every topic the master knows about. */
    public Map<String, String> getTopicTypes() throws IOException {
        Object[] r = checked(call(masterUri, "getTopicTypes", CALLER_ID));
        Map<String, String> out = new LinkedHashMap<>();
        for (Object o : (Object[]) r[2]) {
            Object[] pair = (Object[]) o;
            out.put((String) pair[0], (String) pair[1]);
        }
        return out;
    }

    /** Returns the node names publishing a topic. */
    public List<String> getPublishers(String topic) throws IOException {
        return nodesFor(topic, 0);
    }

    public List<String> getSubscribers(String topic) throws IOException {
        return nodesFor(topic, 1);
    }

    private List<String> nodesFor(String topic, int which) throws IOException {
        Object[] r = checked(call(masterUri, "getSystemState", CALLER_ID));
        Object[] state = (Object[]) r[2];
        Object[] pubs = (Object[]) state[which];
        List<String> out = new ArrayList<>();
        for (Object o : pubs) {
            Object[] entry = (Object[]) o;
            if (topic.equals(entry[0])) {
                for (Object n : (Object[]) entry[1]) out.add((String) n);
            }
        }
        return out;
    }

    /** Raw getSystemState result: [publishers, subscribers, services], each a list of [name, [nodes]]. */
    public Object[] getSystemState() throws IOException {
        return (Object[]) checked(call(masterUri, "getSystemState", CALLER_ID))[2];
    }

    /** Diagnostic: what the last publisher said about its TCPROS endpoint. */
    public volatile String lastPublisherInfo = "";

    /** All parameter names on the parameter server (read-only). */
    public List<String> getParamNames() throws IOException {
        Object[] r = checked(call(masterUri, "getParamNames", CALLER_ID));
        List<String> out = new ArrayList<>();
        for (Object o : (Object[]) r[2]) out.add((String) o);
        return out;
    }

    /** Value of one parameter (read-only); structs come back empty. */
    public Object getParam(String name) throws IOException {
        return checked(call(masterUri, "getParam", CALLER_ID, name))[2];
    }

    public String lookupNode(String node) throws IOException {
        Object[] r = checked(call(masterUri, "lookupNode", CALLER_ID, node));
        return fixHost((String) r[2]);
    }

    /** rosrpc://host:port of a service's provider (read-only master query). */
    public String lookupService(String service) throws IOException {
        Object[] r = checked(call(masterUri, "lookupService", CALLER_ID, service));
        return (String) r[2];
    }

    /**
     * TCPROS service probe: sends a connection header with probe=1 and md5sum=*, reads the
     * provider's reply header (type, md5sum, request/response types) and closes. The service
     * itself is never called: no request message is sent.
     */
    public Map<String, String> probeService(String service) throws IOException {
        URI u = URI.create(lookupService(service).replace("rosrpc://", "http://"));
        String host = resolveHost(u.getHost());
        Socket s = new Socket();
        try {
            s.connect(new InetSocketAddress(host, u.getPort()), CONNECT_TIMEOUT_MS);
            s.setSoTimeout(3000);
            Map<String, String> hdr = new LinkedHashMap<>();
            hdr.put("callerid", CALLER_ID);
            hdr.put("service", service);
            hdr.put("md5sum", "*");
            hdr.put("probe", "1");
            OutputStream out = s.getOutputStream();
            out.write(encodeHeader(hdr));
            out.flush();
            return decodeHeader(readFrame(new DataInputStream(s.getInputStream())));
        } finally {
            try { s.close(); } catch (IOException ignored) { }
        }
    }

    /** Opens a TCPROS subscription to one publisher. Caller must close it. */
    public Subscription subscribe(String nodeUri, String topic, String type, String md5)
            throws IOException {
        Object[] protos = new Object[]{new Object[]{"TCPROS"}};
        Object[] r = checked(call(nodeUri, "requestTopic", CALLER_ID, topic, protos));
        Object[] params = (Object[]) r[2];
        String rawHost = (String) params[1];
        String host = resolveHost(rawHost);
        int port = (Integer) params[2];
        lastPublisherInfo = nodeUri + " says TCPROS at " + rawHost + ":" + port
                + (host.equals(rawHost) ? "" : " (using " + host + ")");

        Socket s = new Socket();
        s.connect(new InetSocketAddress(host, port), CONNECT_TIMEOUT_MS);
        s.setSoTimeout(READ_TIMEOUT_MS);
        s.setTcpNoDelay(true);

        Map<String, String> hdr = new LinkedHashMap<>();
        hdr.put("callerid", CALLER_ID);
        hdr.put("topic", topic);
        hdr.put("md5sum", md5);
        hdr.put("type", type);
        hdr.put("tcp_nodelay", "1");
        OutputStream out = s.getOutputStream();
        out.write(encodeHeader(hdr));
        out.flush();

        DataInputStream in = new DataInputStream(s.getInputStream());
        Map<String, String> reply = decodeHeader(readFrame(in));
        if (reply.containsKey("error")) {
            s.close();
            throw new IOException("Publisher refused: " + reply.get("error"));
        }
        return new Subscription(s, in, host + ":" + port, reply);
    }

    public static class Subscription {
        public final Socket socket;
        public final DataInputStream in;
        public final String endpoint;
        public final Map<String, String> header;

        Subscription(Socket socket, DataInputStream in, String endpoint, Map<String, String> header) {
            this.socket = socket;
            this.in = in;
            this.endpoint = endpoint;
            this.header = header;
        }

        public byte[] next() throws IOException {
            return readFrame(in);
        }

        public void close() {
            try { socket.close(); } catch (IOException ignored) { }
        }
    }

    // ---------------------------------------------------------------- hosts

    private String fixHost(String uri) {
        try {
            URI u = URI.create(uri);
            String h = resolveHost(u.getHost());
            if (h.equals(u.getHost())) return uri;
            return new URI(u.getScheme(), null, h, u.getPort(), u.getPath(), null, null).toString();
        } catch (Exception e) {
            return uri;
        }
    }

    private String resolveHost(String host) {
        if (host == null) return masterHost;
        try {
            InetAddress a = InetAddress.getByName(host);
            if (a.isLoopbackAddress()) return masterHost;
            return host;
        } catch (IOException e) {
            return masterHost;
        }
    }

    // --------------------------------------------------------------- TCPROS

    static byte[] readFrame(DataInputStream in) throws IOException {
        byte[] lenBytes = new byte[4];
        in.readFully(lenBytes);
        int len = ByteBuffer.wrap(lenBytes).order(ByteOrder.LITTLE_ENDIAN).getInt();
        if (len < 0 || len > 16 * 1024 * 1024) throw new IOException("Bad frame length " + len);
        byte[] body = new byte[len];
        in.readFully(body);
        return body;
    }

    static byte[] encodeHeader(Map<String, String> fields) {
        ByteArrayOutputStream body = new ByteArrayOutputStream();
        for (Map.Entry<String, String> e : fields.entrySet()) {
            byte[] f = (e.getKey() + "=" + e.getValue()).getBytes(UTF8);
            body.write(le32(f.length), 0, 4);
            body.write(f, 0, f.length);
        }
        byte[] b = body.toByteArray();
        ByteArrayOutputStream all = new ByteArrayOutputStream();
        all.write(le32(b.length), 0, 4);
        all.write(b, 0, b.length);
        return all.toByteArray();
    }

    static Map<String, String> decodeHeader(byte[] b) {
        Map<String, String> out = new HashMap<>();
        ByteBuffer bb = ByteBuffer.wrap(b).order(ByteOrder.LITTLE_ENDIAN);
        while (bb.remaining() >= 4) {
            int n = bb.getInt();
            if (n < 0 || n > bb.remaining()) break;
            byte[] f = new byte[n];
            bb.get(f);
            String s = new String(f, UTF8);
            int eq = s.indexOf('=');
            if (eq > 0) out.put(s.substring(0, eq), s.substring(eq + 1));
        }
        return out;
    }

    static byte[] le32(int v) {
        return ByteBuffer.allocate(4).order(ByteOrder.LITTLE_ENDIAN).putInt(v).array();
    }

    // -------------------------------------------------------------- XML-RPC

    static Object[] checked(Object result) throws IOException {
        Object[] r = (Object[]) result;
        int code = (Integer) r[0];
        if (code != 1) throw new IOException("ROS API error " + code + ": " + r[1]);
        return r;
    }

    static Object call(String url, String method, Object... params) throws IOException {
        StringBuilder sb = new StringBuilder();
        sb.append("<?xml version=\"1.0\"?><methodCall><methodName>")
          .append(method).append("</methodName><params>");
        for (Object p : params) {
            sb.append("<param>");
            appendValue(sb, p);
            sb.append("</param>");
        }
        sb.append("</params></methodCall>");
        byte[] req = sb.toString().getBytes(UTF8);

        HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
        try {
            c.setConnectTimeout(CONNECT_TIMEOUT_MS);
            c.setReadTimeout(READ_TIMEOUT_MS);
            c.setDoOutput(true);
            c.setRequestMethod("POST");
            c.setRequestProperty("Content-Type", "text/xml");
            c.setFixedLengthStreamingMode(req.length);
            OutputStream os = c.getOutputStream();
            os.write(req);
            os.close();
            InputStream is = c.getInputStream();
            ByteArrayOutputStream bo = new ByteArrayOutputStream();
            byte[] buf = new byte[8192];
            int n;
            while ((n = is.read(buf)) > 0) bo.write(buf, 0, n);
            return parseResponse(new String(bo.toByteArray(), UTF8));
        } finally {
            c.disconnect();
        }
    }

    static void appendValue(StringBuilder sb, Object v) {
        sb.append("<value>");
        if (v instanceof Integer) {
            sb.append("<i4>").append(v).append("</i4>");
        } else if (v instanceof Boolean) {
            sb.append("<boolean>").append((Boolean) v ? 1 : 0).append("</boolean>");
        } else if (v instanceof Double) {
            sb.append("<double>").append(v).append("</double>");
        } else if (v instanceof Object[]) {
            sb.append("<array><data>");
            for (Object o : (Object[]) v) appendValue(sb, o);
            sb.append("</data></array>");
        } else {
            sb.append("<string>").append(escape(String.valueOf(v))).append("</string>");
        }
        sb.append("</value>");
    }

    // Escapes XML special characters: ampersand first, then less-than and greater-than.
    private static String escape(String s) {
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;");
    }

    private static Object parseResponse(String xml) throws IOException {
        try {
            XmlPullParser p = XmlPullParserFactory.newInstance().newPullParser();
            p.setInput(new StringReader(xml));
            int ev;
            while ((ev = p.next()) != XmlPullParser.END_DOCUMENT) {
                if (ev == XmlPullParser.START_TAG) {
                    if ("fault".equals(p.getName())) throw new IOException("XML-RPC fault: " + xml);
                    if ("value".equals(p.getName())) return parseValue(p);
                }
            }
            throw new IOException("Empty XML-RPC response");
        } catch (IOException e) {
            throw e;
        } catch (Exception e) {
            throw new IOException("XML-RPC parse error: " + e, e);
        }
    }

    /** Parser is positioned on a value start tag; consumes through its end tag. */
    static Object parseValue(XmlPullParser p) throws Exception {
        Object result = null;
        StringBuilder text = new StringBuilder();
        boolean typed = false;
        while (true) {
            int ev = p.next();
            if (ev == XmlPullParser.TEXT) {
                text.append(p.getText());
            } else if (ev == XmlPullParser.START_TAG) {
                typed = true;
                String t = p.getName();
                if ("array".equals(t)) {
                    result = parseArray(p);
                } else if ("struct".equals(t)) {
                    skip(p);
                    result = new HashMap<String, Object>();
                } else {
                    String s = p.nextText();
                    if ("i4".equals(t) || "int".equals(t)) result = Integer.parseInt(s.trim());
                    else if ("boolean".equals(t)) result = "1".equals(s.trim());
                    else if ("double".equals(t)) result = Double.parseDouble(s.trim());
                    else result = s;
                }
            } else if (ev == XmlPullParser.END_TAG && "value".equals(p.getName())) {
                return typed ? result : text.toString();
            } else if (ev == XmlPullParser.END_DOCUMENT) {
                throw new EOFException();
            }
        }
    }

    /** Parser is on an array start tag; consumes through its end tag. */
    private static Object[] parseArray(XmlPullParser p) throws Exception {
        List<Object> items = new ArrayList<>();
        while (true) {
            int ev = p.next();
            if (ev == XmlPullParser.START_TAG && "value".equals(p.getName())) {
                items.add(parseValue(p));
            } else if (ev == XmlPullParser.END_TAG && "array".equals(p.getName())) {
                return items.toArray();
            } else if (ev == XmlPullParser.END_DOCUMENT) {
                throw new EOFException();
            }
        }
    }

    private static void skip(XmlPullParser p) throws Exception {
        int depth = 1;
        while (depth > 0) {
            int ev = p.next();
            if (ev == XmlPullParser.START_TAG) depth++;
            else if (ev == XmlPullParser.END_TAG) depth--;
        }
    }
}
