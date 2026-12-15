package au.edu.usc.stormylidar;

import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStream;
import java.util.ArrayList;
import java.util.List;

/**
 * Small on-head 2D SLAM front end: log-odds occupancy grid + odometry-seeded
 * correlative scan matching (no loop closure). Exports a Nav2/map_server map.
 * Pure computation; it never publishes anything to the robot.
 */
public class Mapper {
    public static final double RES = 0.05;          // m per cell
    public static final int SIZE = 2000;            // cells per side (100 m)
    static final float L_HIT = 0.85f, L_MISS = -0.4f, L_MIN = -4f, L_MAX = 4f;
    static final float OCC_L = 0.62f;               // p > 0.65
    static final float FREE_L = -1.4f;              // p < 0.196
    static final float MIN_RANGE = 0.30f;           // ignore the robot's own body
    static final float MAX_RANGE = 8.0f;
    static final double MOVE_INTEGRATE_M = 0.05, TURN_INTEGRATE_RAD = Math.toRadians(2);
    static final int SEARCH_XY = 4;                 // Â±4 cells = Â±0.20 m
    static final double SEARCH_TH = Math.toRadians(6), STEP_TH = Math.toRadians(0.5);

    private final float[] logOdds = new float[SIZE * SIZE];
    private final byte[] lik = new byte[SIZE * SIZE];
    private int minCx = Integer.MAX_VALUE, minCy = Integer.MAX_VALUE, maxCx = -1, maxCy = -1;

    private final TfLookup.Xf laser;                // base -> laser
    public final String laserInfo;

    // pose of the robot base in the map frame
    public volatile double px, py, pth;
    private boolean haveOdom;
    private double lastOx, lastOy, lastOth;
    private double intX, intY, intTh;
    private int integrated;

    public volatile int scans, matched, rejected;
    public volatile float lastScorePct;
    public final List<float[]> path = new ArrayList<>();

    public Mapper(TfLookup.Xf baseToLaser) {
        laser = baseToLaser != null ? baseToLaser : TfLookup.Xf.identity();
        laserInfo = baseToLaser != null ? baseToLaser.toString() : "unknown (assumed at robot centre)";
    }

    public int integratedCount() { return integrated; }

    static double wrap(double a) { while (a > Math.PI) a -= 2 * Math.PI; while (a < -Math.PI) a += 2 * Math.PI; return a; }

    /** Processes one scan with the odometry pose current when it arrived. */
    public synchronized void addScan(LaserScan s, Odometry o) {
        scans++;
        // 1. predict from odometry
        if (o != null) {
            if (haveOdom) {
                double dx = o.x - lastOx, dy = o.y - lastOy;
                double c = Math.cos(-lastOth), sn = Math.sin(-lastOth);
                double fx = c * dx - sn * dy, fy = sn * dx + c * dy;     // motion in old base frame
                double dth = wrap(o.yaw - lastOth);
                double cc = Math.cos(pth), ss = Math.sin(pth);
                px += cc * fx - ss * fy;
                py += ss * fx + cc * fy;
                pth = wrap(pth + dth);
            }
            lastOx = o.x; lastOy = o.y; lastOth = o.yaw; haveOdom = true;
        }

        // 2. scan points in the base frame
        int n = s.ranges.length;
        float[] bx = new float[n], by = new float[n];
        int m = 0;
        float a = s.angleMin;
        float maxR = Math.min(MAX_RANGE, s.rangeMax);
        for (float r : s.ranges) {
            if (!Float.isNaN(r) && !Float.isInfinite(r) && r >= Math.max(s.rangeMin, MIN_RANGE) && r <= maxR) {
                double lx = r * Math.cos(a), ly = r * Math.sin(a);
                bx[m] = (float) (laser.r[0] * lx + laser.r[1] * ly + laser.t[0]);
                by[m] = (float) (laser.r[3] * lx + laser.r[4] * ly + laser.t[1]);
                m++;
            }
            a += s.angleIncrement;
        }
        if (m < 20) return;

        // 3. correct the prediction by matching against the map
        if (integrated >= 3) match(bx, by, m);

        // 4. add to the map when the robot has moved
        boolean moved = integrated == 0
                || Math.hypot(px - intX, py - intY) > MOVE_INTEGRATE_M
                || Math.abs(wrap(pth - intTh)) > TURN_INTEGRATE_RAD;
        if (moved) {
            integrate(bx, by, m);
            intX = px; intY = py; intTh = pth;
            integrated++;
            if (path.isEmpty() || Math.hypot(path.get(path.size() - 1)[0] - px, path.get(path.size() - 1)[1] - py) > 0.1) {
                path.add(new float[]{(float) px, (float) py});
            }
        }
    }

    private static int cell(double w) { return (int) Math.floor(w / RES) + SIZE / 2; }

    private void match(float[] bx, float[] by, int m) {
        int best = Integer.MIN_VALUE, bi = 0, bj = 0;
        double bth = pth;
        int[] cx = new int[m], cy = new int[m];
        int steps = (int) Math.round(SEARCH_TH / STEP_TH);
        int[][] around = null;
        for (int k = -steps; k <= steps; k++) {
            double th = pth + k * STEP_TH;
            double c = Math.cos(th), sn = Math.sin(th);
            for (int i = 0; i < m; i++) {
                cx[i] = cell(px + c * bx[i] - sn * by[i]);
                cy[i] = cell(py + sn * bx[i] + c * by[i]);
            }
            int[][] sc = new int[2 * SEARCH_XY + 1][2 * SEARCH_XY + 1];
            for (int dj = -SEARCH_XY; dj <= SEARCH_XY; dj++) {
                for (int di = -SEARCH_XY; di <= SEARCH_XY; di++) {
                    int sum = 0;
                    for (int i = 0; i < m; i++) {
                        int x = cx[i] + di, y = cy[i] + dj;
                        if (x >= 0 && y >= 0 && x < SIZE && y < SIZE) sum += lik[y * SIZE + x];
                    }
                    sum -= 3 * (Math.abs(di) + Math.abs(dj) + Math.abs(k));
                    sc[dj + SEARCH_XY][di + SEARCH_XY] = sum;
                    if (sum > best) { best = sum; bi = di; bj = dj; bth = th; around = sc; }
                }
            }
        }
        lastScorePct = best * 100f / (100f * m);
        if (lastScorePct < 15f) { rejected++; return; }
        // sub-cell refinement along x and y (parabola through neighbours)
        double fi = bi, fj = bj;
        int ci = bi + SEARCH_XY, cj = bj + SEARCH_XY;
        if (around != null) {
            if (ci > 0 && ci < 2 * SEARCH_XY) fi += vertex(around[cj][ci - 1], around[cj][ci], around[cj][ci + 1]);
            if (cj > 0 && cj < 2 * SEARCH_XY) fj += vertex(around[cj - 1][ci], around[cj][ci], around[cj + 1][ci]);
        }
        px += fi * RES;
        py += fj * RES;
        pth = wrap(bth);
        matched++;
    }

    private static double vertex(int l, int c, int r) {
        double d = l - 2.0 * c + r;
        if (d >= 0) return 0;
        double v = 0.5 * (l - r) / d;
        return Math.max(-0.5, Math.min(0.5, v));
    }

    private void integrate(float[] bx, float[] by, int m) {
        double c = Math.cos(pth), sn = Math.sin(pth);
        int ox = cell(px + c * laser.t[0] - sn * laser.t[1]);
        int oy = cell(py + sn * laser.t[0] + c * laser.t[1]);
        for (int i = 0; i < m; i++) {
            int hx = cell(px + c * bx[i] - sn * by[i]);
            int hy = cell(py + sn * bx[i] + c * by[i]);
            ray(ox, oy, hx, hy);
        }
        for (int i = 0; i < m; i++) {
            int hx = cell(px + c * bx[i] - sn * by[i]);
            int hy = cell(py + sn * bx[i] + c * by[i]);
            if (hx < 2 || hy < 2 || hx >= SIZE - 2 || hy >= SIZE - 2) continue;
            int idx = hy * SIZE + hx;
            logOdds[idx] = Math.min(L_MAX, logOdds[idx] + L_HIT);
            touch(hx, hy);
            if (logOdds[idx] > 0.5f) stamp(hx, hy);
        }
    }

    private void ray(int x0, int y0, int x1, int y1) {
        int dx = Math.abs(x1 - x0), dy = -Math.abs(y1 - y0);
        int sx = x0 < x1 ? 1 : -1, sy = y0 < y1 ? 1 : -1;
        int err = dx + dy;
        int x = x0, y = y0;
        while (!(x == x1 && y == y1)) {
            if (x < 0 || y < 0 || x >= SIZE || y >= SIZE) return;
            int idx = y * SIZE + x;
            logOdds[idx] = Math.max(L_MIN, logOdds[idx] + L_MISS);
            touch(x, y);
            int e2 = 2 * err;
            if (e2 >= dy) { err += dy; x += sx; }
            if (e2 <= dx) { err += dx; y += sy; }
        }
    }

    private void touch(int x, int y) {
        if (x < minCx) minCx = x;
        if (y < minCy) minCy = y;
        if (x > maxCx) maxCx = x;
        if (y > maxCy) maxCy = y;
    }

    private void stamp(int x, int y) {
        for (int dy = -2; dy <= 2; dy++) {
            for (int dx = -2; dx <= 2; dx++) {
                int d2 = dx * dx + dy * dy;
                int v = d2 == 0 ? 100 : d2 <= 2 ? 60 : d2 <= 5 ? 25 : 10;
                int idx = (y + dy) * SIZE + (x + dx);
                if (lik[idx] < v) lik[idx] = (byte) v;
            }
        }
    }

    // ------------------------------------------------------------ rendering

    /** Rendered view of the map: ARGB pixels, top row = max y. */
    public static class Snapshot {
        public int[] argb; public int w, h, step;
        public double originX, originY;            // world coords of the bottom-left pixel corner
        public double px, py, pth;
        public float[][] path;
    }

    public synchronized Snapshot snapshot(int maxDim) {
        if (maxCx < 0) return null;
        int x0 = Math.max(0, minCx - 20), y0 = Math.max(0, minCy - 20);
        int x1 = Math.min(SIZE - 1, maxCx + 20), y1 = Math.min(SIZE - 1, maxCy + 20);
        int step = Math.max(1, (int) Math.ceil(Math.max(x1 - x0 + 1, y1 - y0 + 1) / (double) maxDim));
        Snapshot sn = new Snapshot();
        sn.step = step;
        sn.w = (x1 - x0 + 1) / step;
        sn.h = (y1 - y0 + 1) / step;
        sn.argb = new int[sn.w * sn.h];
        for (int r = 0; r < sn.h; r++) {
            int cy = y0 + (sn.h - 1 - r) * step;
            for (int col = 0; col < sn.w; col++) {
                int cx = x0 + col * step;
                float l = 0;
                for (int j = 0; j < step; j++) for (int i = 0; i < step; i++) {
                    float v = logOdds[(cy + j) * SIZE + cx + i];
                    if (Math.abs(v) > Math.abs(l) || v > OCC_L) { l = v; if (v > OCC_L) break; }
                }
                int g;
                if (l == 0) { sn.argb[r * sn.w + col] = 0xFF464A52; continue; }
                g = (int) (255 * (1 - 1 / (1 + Math.exp(-l))));
                sn.argb[r * sn.w + col] = 0xFF000000 | (g << 16) | (g << 8) | g;
            }
        }
        sn.originX = (x0 - SIZE / 2) * RES;
        sn.originY = (y0 - SIZE / 2) * RES;
        sn.px = px; sn.py = py; sn.pth = pth;
        sn.path = path.toArray(new float[0][]);
        return sn;
    }

    // --------------------------------------------------------------- export

    /** Writes name.pgm + name.yaml (map_server / Nav2 format) and name.png into dir. Returns a summary. */
    public synchronized String save(File dir, String name) throws IOException {
        if (maxCx < 0) throw new IOException("map is empty");
        if (!dir.isDirectory() && !dir.mkdirs()) throw new IOException("cannot create " + dir);
        int x0 = minCx, y0 = minCy, w = maxCx - minCx + 1, h = maxCy - minCy + 1;
        byte[] pgm = new byte[w * h];
        int[] png = new int[w * h];
        int occ = 0, free = 0;
        for (int r = 0; r < h; r++) {
            int cy = y0 + (h - 1 - r);
            for (int c = 0; c < w; c++) {
                float l = logOdds[cy * SIZE + x0 + c];
                int v;
                if (l > OCC_L) { v = 0; occ++; } else if (l < FREE_L) { v = 254; free++; } else v = 205;
                pgm[r * w + c] = (byte) v;
                png[r * w + c] = 0xFF000000 | (v << 16) | (v << 8) | v;
            }
        }
        OutputStream os = new FileOutputStream(new File(dir, "map.pgm"));
        try {
            os.write(("P5\n# Stormy on-head map\n" + w + " " + h + "\n255\n").getBytes("US-ASCII"));
            os.write(pgm);
        } finally { os.close(); }
        double ox = (x0 - SIZE / 2) * RES, oy = (y0 - SIZE / 2) * RES;
        String yaml = "image: map.pgm\n"
                + "mode: trinary\n"
                + "resolution: " + RES + "\n"
                + String.format(java.util.Locale.US, "origin: [%.3f, %.3f, 0.0]\n", ox, oy)
                + "negate: 0\noccupied_thresh: 0.65\nfree_thresh: 0.196\n";
        os = new FileOutputStream(new File(dir, "map.yaml"));
        try { os.write(yaml.getBytes("US-ASCII")); } finally { os.close(); }
        android.graphics.Bitmap bm = android.graphics.Bitmap.createBitmap(png, w, h, android.graphics.Bitmap.Config.ARGB_8888);
        os = new FileOutputStream(new File(dir, "map.png"));
        try { bm.compress(android.graphics.Bitmap.CompressFormat.PNG, 100, os); } finally { os.close(); bm.recycle(); }
        return String.format(java.util.Locale.US, "%d x %d cells (%.1f x %.1f m), %d occupied, %d free",
                w, h, w * RES, h * RES, occ, free);
    }
}
