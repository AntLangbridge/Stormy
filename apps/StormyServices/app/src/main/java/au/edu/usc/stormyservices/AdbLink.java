package au.edu.usc.stormyservices;

import android.content.Context;

import java.io.ByteArrayOutputStream;
import java.io.DataInputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.math.BigInteger;
import java.net.InetSocketAddress;
import java.net.Socket;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.Charset;
import java.security.KeyFactory;
import java.security.KeyPair;
import java.security.KeyPairGenerator;
import java.security.PrivateKey;
import java.security.interfaces.RSAPublicKey;
import java.security.spec.PKCS8EncodedKeySpec;
import java.security.spec.X509EncodedKeySpec;

import javax.crypto.Cipher;

/**
 * Minimal ADB client that talks to the head's own adbd over 127.0.0.1:5555, so this app can run
 * shell commands with the shell user's rights (e.g. "pm hide", which needs MANAGE_USERS; shell has it,
 * a normal app does not). Network adb is switched on by "service.adb.tcp.port=5555" in the head's
 * /system/build.prop, so it is there after every reboot.
 *
 * First use: adbd does not know this app's key yet, so the head shows "Allow USB debugging?". Tick
 * "Always allow from this computer" and press OK. After that it connects silently.
 *
 * One command per connection: connect, open "shell:...", read until the shell closes, disconnect.
 */
public final class AdbLink {

    private static final int A_CNXN = 0x4e584e43;
    private static final int A_AUTH = 0x48545541;
    private static final int A_OPEN = 0x4e45504f;
    private static final int A_OKAY = 0x59414b4f;
    private static final int A_CLSE = 0x45534c43;
    private static final int A_WRTE = 0x45545257;

    private static final int AUTH_TOKEN = 1;
    private static final int AUTH_SIGNATURE = 2;
    private static final int AUTH_RSAPUBLICKEY = 3;

    private static final int VERSION = 0x01000000;
    private static final int MAX_PAYLOAD = 4096;   // Android 5.1 adbd limit
    private static final Charset UTF8 = Charset.forName("UTF-8");

    /** PKCS#1 v1.5 type-1 padding + SHA-1 DigestInfo, for a 2048-bit key (256 bytes) signing a 20-byte token. */
    private static final byte[] SHA1_DIGEST_INFO = {
            0x30, 0x21, 0x30, 0x09, 0x06, 0x05, 0x2b, 0x0e, 0x03, 0x02, 0x1a, 0x05, 0x00, 0x04, 0x14 };

    public interface Listener { void status(String line); }

    private final File keyDir;
    private KeyPair keys;

    public AdbLink(Context ctx) {
        keyDir = ctx.getFilesDir();
    }

    /** Runs one shell command on the head as the shell user and returns its output. Call off the UI thread. */
    public String shell(String command, Listener l, int timeoutMs) throws Exception {
        return service("shell:" + command, l, timeoutMs);
    }

    /** Opens one adb service ("shell:...", "reboot:") and returns what it printed before closing. */
    public synchronized String service(String service, Listener l, int timeoutMs) throws Exception {
        ensureKeys(l);
        Socket s = new Socket();
        try {
            s.connect(new InetSocketAddress("127.0.0.1", 5555), 3000);
            s.setSoTimeout(8000);
            s.setTcpNoDelay(true);
            DataInputStream in = new DataInputStream(s.getInputStream());
            OutputStream out = s.getOutputStream();

            send(out, A_CNXN, VERSION, MAX_PAYLOAD, "host::\0".getBytes(UTF8));
            boolean sentSig = false, sentKey = false;
            while (true) {
                Msg m;
                try {
                    m = read(in);
                } catch (java.net.SocketTimeoutException e) {
                    if (sentKey) throw new IOException("nobody pressed OK on \"Allow USB debugging?\"");
                    throw new IOException("the head's adb accepted the connection but did not answer. It may only allow one"
                            + " connection at a time: disconnect the laptop's adb (adb disconnect) and try again, or restart the head.");
                }
                if (m.cmd == A_CNXN) break;
                if (m.cmd != A_AUTH || m.arg0 != AUTH_TOKEN) throw new IOException("unexpected adb reply " + Integer.toHexString(m.cmd));
                if (!sentSig) {
                    send(out, A_AUTH, AUTH_SIGNATURE, 0, sign(m.data));
                    sentSig = true;
                } else if (!sentKey) {
                    // This head rejects the first signature on a fresh link, then accepts a known key by itself.
                    if (l != null) l.status("Offering the adb key to the head (usually connects by itself in a few seconds)...");
                    send(out, A_AUTH, AUTH_RSAPUBLICKEY, 0, publicKeyBlob());
                    sentKey = true;
                    s.setSoTimeout(60000);   // give the person time to tap OK
                } else {
                    throw new IOException("adb key was refused");
                }
            }
            s.setSoTimeout(timeoutMs);

            int localId = 1;
            send(out, A_OPEN, localId, 0, (service + "\0").getBytes(UTF8));
            ByteArrayOutputStream result = new ByteArrayOutputStream();
            int remoteId = 0;
            while (true) {
                Msg m = read(in);
                if (m.cmd == A_OKAY) { remoteId = m.arg0; continue; }
                if (m.cmd == A_WRTE) {
                    remoteId = m.arg0;
                    result.write(m.data);
                    send(out, A_OKAY, localId, remoteId, new byte[0]);
                    continue;
                }
                if (m.cmd == A_CLSE) {
                    if (remoteId != 0) send(out, A_CLSE, localId, remoteId, new byte[0]);
                    break;
                }
            }
            return new String(result.toByteArray(), UTF8);
        } finally {
            try { s.close(); } catch (IOException ignored) { }
        }
    }

    /** Asks adbd to reboot the head (the "reboot:" adb service). */
    public void reboot(Listener l) throws Exception {
        try {
            service("reboot:", l, 5000);
        } catch (IOException expected) {
            // adbd goes away as the head restarts
        }
    }

    // ---- wire format

    private static final class Msg { int cmd, arg0, arg1; byte[] data; }

    private static void send(OutputStream out, int cmd, int arg0, int arg1, byte[] data) throws IOException {
        ByteBuffer b = ByteBuffer.allocate(24 + data.length).order(ByteOrder.LITTLE_ENDIAN);
        int sum = 0;
        for (byte x : data) sum += (x & 0xff);
        b.putInt(cmd).putInt(arg0).putInt(arg1).putInt(data.length).putInt(sum).putInt(~cmd);
        b.put(data);
        out.write(b.array());
        out.flush();
    }

    private static Msg read(DataInputStream in) throws IOException {
        byte[] h = new byte[24];
        in.readFully(h);
        ByteBuffer b = ByteBuffer.wrap(h).order(ByteOrder.LITTLE_ENDIAN);
        Msg m = new Msg();
        m.cmd = b.getInt();
        m.arg0 = b.getInt();
        m.arg1 = b.getInt();
        int len = b.getInt();
        if (len < 0 || len > 1024 * 1024) throw new IOException("bad adb length " + len);
        m.data = new byte[len];
        in.readFully(m.data);
        return m;
    }

    // ---- keys

    private void ensureKeys(Listener l) throws Exception {
        if (keys != null) return;
        File priv = new File(keyDir, "adbkey.pk8"), pub = new File(keyDir, "adbkey.x509");
        KeyFactory kf = KeyFactory.getInstance("RSA");
        if (priv.exists() && pub.exists()) {
            keys = new KeyPair(kf.generatePublic(new X509EncodedKeySpec(readAll(pub))),
                    kf.generatePrivate(new PKCS8EncodedKeySpec(readAll(priv))));
            return;
        }
        if (l != null) l.status("Making this app's adb key (first run only, a few seconds)...");
        KeyPairGenerator g = KeyPairGenerator.getInstance("RSA");
        g.initialize(2048);
        keys = g.generateKeyPair();
        writeAll(priv, keys.getPrivate().getEncoded());
        writeAll(pub, keys.getPublic().getEncoded());
    }

    private byte[] sign(byte[] token) throws Exception {
        PrivateKey pk = keys.getPrivate();
        byte[] block = new byte[256];
        block[0] = 0x00;
        block[1] = 0x01;
        int psEnd = 256 - SHA1_DIGEST_INFO.length - token.length - 1;
        for (int i = 2; i < psEnd; i++) block[i] = (byte) 0xff;
        block[psEnd] = 0x00;
        System.arraycopy(SHA1_DIGEST_INFO, 0, block, psEnd + 1, SHA1_DIGEST_INFO.length);
        System.arraycopy(token, 0, block, psEnd + 1 + SHA1_DIGEST_INFO.length, token.length);
        Cipher c = Cipher.getInstance("RSA/ECB/NoPadding");
        c.init(Cipher.ENCRYPT_MODE, pk);
        return c.doFinal(block);
    }

    /** Android's adb public key format: base64 of the mincrypt RSAPublicKey struct, then " name\0". */
    private byte[] publicKeyBlob() {
        RSAPublicKey pub = (RSAPublicKey) keys.getPublic();
        BigInteger n = pub.getModulus();
        int words = 2048 / 32;
        BigInteger r32 = BigInteger.ONE.shiftLeft(32);
        BigInteger n0inv = r32.subtract(n.mod(r32).modInverse(r32));
        BigInteger rr = BigInteger.ONE.shiftLeft(4096).mod(n);
        ByteBuffer b = ByteBuffer.allocate(4 + 4 + words * 4 + words * 4 + 4).order(ByteOrder.LITTLE_ENDIAN);
        b.putInt(words);
        b.putInt(n0inv.intValue());
        putWords(b, n, words);
        putWords(b, rr, words);
        b.putInt(pub.getPublicExponent().intValue());
        String text = android.util.Base64.encodeToString(b.array(), android.util.Base64.NO_WRAP) + " stormy-services@head\0";
        return text.getBytes(UTF8);
    }

    private static void putWords(ByteBuffer b, BigInteger v, int words) {
        BigInteger mask = BigInteger.ONE.shiftLeft(32).subtract(BigInteger.ONE);
        for (int i = 0; i < words; i++) {
            b.putInt(v.and(mask).intValue());
            v = v.shiftRight(32);
        }
    }

    private static byte[] readAll(File f) throws IOException {
        InputStream in = new FileInputStream(f);
        try {
            ByteArrayOutputStream o = new ByteArrayOutputStream();
            byte[] buf = new byte[4096];
            int n;
            while ((n = in.read(buf)) > 0) o.write(buf, 0, n);
            return o.toByteArray();
        } finally { in.close(); }
    }

    private static void writeAll(File f, byte[] data) throws IOException {
        FileOutputStream o = new FileOutputStream(f);
        try { o.write(data); } finally { o.close(); }
    }
}
