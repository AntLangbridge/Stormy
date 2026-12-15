package au.edu.usc.stormy.lidarviewer;

import android.util.Xml;

import org.xmlpull.v1.XmlPullParser;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;

/** Minimal XML-RPC client, enough for the ROS1 master and slave APIs. */
final class XmlRpc {
    private XmlRpc() {}

    static Object call(String url, String method, Object... params) throws Exception {
        StringBuilder sb = new StringBuilder();
        sb.append("<?xml version=\"1.0\"?><methodCall><methodName>")
          .append(esc(method)).append("</methodName><params>");
        for (Object p : params) {
            sb.append("<param>");
            writeValue(sb, p);
            sb.append("</param>");
        }
        sb.append("</params></methodCall>");
        byte[] body = sb.toString().getBytes("UTF-8");

        HttpURLConnection c = (HttpURLConnection) new URL(url).openConnection();
        c.setConnectTimeout(4000);
        c.setReadTimeout(6000);
        c.setDoOutput(true);
        c.setRequestMethod("POST");
        c.setRequestProperty("Content-Type", "text/xml");
        c.setFixedLengthStreamingMode(body.length);
        try {
            OutputStream os = c.getOutputStream();
            os.write(body);
            os.close();
            int code = c.getResponseCode();
            if (code != 200) throw new Exception("HTTP " + code + " from " + url);
            InputStream is = c.getInputStream();
            ByteArrayOutputStream bos = new ByteArrayOutputStream();
            byte[] buf = new byte[8192];
            int n;
            while ((n = is.read(buf)) > 0) bos.write(buf, 0, n);
            is.close();
            return parseResponse(bos.toString("UTF-8"));
        } finally {
            c.disconnect();
        }
    }

    /** ROS APIs return [code, statusMessage, value]; returns value or throws. */
    static Object rosCall(String url, String method, Object... params) throws Exception {
        Object r = call(url, method, params);
        if (!(r instanceof List) || ((List<?>) r).size() < 3)
            throw new Exception(method + ": unexpected reply " + r);
        List<?> l = (List<?>) r;
        int code = ((Number) l.get(0)).intValue();
        if (code != 1) throw new Exception(method + " failed (" + code + "): " + l.get(1));
        return l.get(2);
    }

    private static void writeValue(StringBuilder sb, Object v) {
        sb.append("<value>");
        if (v instanceof Integer) {
            sb.append("<i4>").append(v).append("</i4>");
        } else if (v instanceof Boolean) {
            sb.append("<boolean>").append(((Boolean) v) ? 1 : 0).append("</boolean>");
        } else if (v instanceof Double) {
            sb.append("<double>").append(v).append("</double>");
        } else if (v instanceof Object[]) {
            sb.append("<array><data>");
            for (Object o : (Object[]) v) writeValue(sb, o);
            sb.append("</data></array>");
        } else if (v instanceof List) {
            sb.append("<array><data>");
            for (Object o : (List<?>) v) writeValue(sb, o);
            sb.append("</data></array>");
        } else {
            sb.append("<string>").append(esc(String.valueOf(v))).append("</string>");
        }
        sb.append("</value>");
    }

    private static String esc(String s) {
        return s.replace("&", "&amp;").replace("<", "&lt;").replace(">", "&gt;");
    }

    private static Object parseResponse(String xml) throws Exception {
        XmlPullParser p = Xml.newPullParser();
        p.setInput(new java.io.StringReader(xml));
        int ev;
        while ((ev = p.next()) != XmlPullParser.END_DOCUMENT) {
            if (ev == XmlPullParser.START_TAG) {
                if ("fault".equals(p.getName())) {
                    nextStart(p, "value");
                    throw new Exception("XML-RPC fault: " + parseValue(p));
                }
                if ("param".equals(p.getName())) {
                    nextStart(p, "value");
                    return parseValue(p);
                }
            }
        }
        throw new Exception("Empty XML-RPC response");
    }

    private static void nextStart(XmlPullParser p, String name) throws Exception {
        int ev;
        while ((ev = p.next()) != XmlPullParser.END_DOCUMENT) {
            if (ev == XmlPullParser.START_TAG && name.equals(p.getName())) return;
        }
        throw new Exception("Missing <" + name + ">");
    }

    /** Parser is positioned on a <value> start tag; consumes through </value>. */
    private static Object parseValue(XmlPullParser p) throws Exception {
        StringBuilder text = new StringBuilder();
        Object result = null;
        boolean typed = false;
        int ev;
        while ((ev = p.next()) != XmlPullParser.END_DOCUMENT) {
            if (ev == XmlPullParser.TEXT) {
                text.append(p.getText());
            } else if (ev == XmlPullParser.START_TAG) {
                String t = p.getName();
                typed = true;
                if ("array".equals(t)) {
                    List<Object> list = new ArrayList<Object>();
                    while ((ev = p.next()) != XmlPullParser.END_DOCUMENT) {
                        if (ev == XmlPullParser.START_TAG && "value".equals(p.getName())) {
                            list.add(parseValue(p));
                        } else if (ev == XmlPullParser.END_TAG && "array".equals(p.getName())) {
                            break;
                        }
                    }
                    result = list;
                } else if ("struct".equals(t)) {
                    Map<String, Object> map = new HashMap<String, Object>();
                    String key = null;
                    while ((ev = p.next()) != XmlPullParser.END_DOCUMENT) {
                        if (ev == XmlPullParser.START_TAG && "name".equals(p.getName())) {
                            key = p.nextText();
                        } else if (ev == XmlPullParser.START_TAG && "value".equals(p.getName())) {
                            map.put(key, parseValue(p));
                        } else if (ev == XmlPullParser.END_TAG && "struct".equals(p.getName())) {
                            break;
                        }
                    }
                    result = map;
                } else {
                    String s = p.nextText();
                    if ("int".equals(t) || "i4".equals(t)) result = Integer.valueOf(s.trim());
                    else if ("boolean".equals(t)) result = Boolean.valueOf("1".equals(s.trim()));
                    else if ("double".equals(t)) result = Double.valueOf(s.trim());
                    else result = s;
                }
            } else if (ev == XmlPullParser.END_TAG && "value".equals(p.getName())) {
                return typed ? result : text.toString();
            }
        }
        return result;
    }
}
