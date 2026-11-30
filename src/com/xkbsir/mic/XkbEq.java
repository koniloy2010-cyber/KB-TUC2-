package com.xkbsir.mic;

import java.util.HashMap;

/** XKB-SIR MIC equalizer. Developer-fixed. No UI, no switch, no sliders. */
public final class XkbEq {
    private XkbEq() {}

    private static final float GAIN_REF = 120.00f, TRIM_REF = 40.00f, DRIVE = 1.00f, COMP_REF = 0.00f,
            PRESENCE_REF = 50.00f, BASS_REF = 102.00f, TREBLE_REF = 60.00f, LIMIT_REF = 0.00f, NOISE_REF = 80.0f;

    // 120 dB real gain only clips, so it is capped at +30 dB.
    private static final float GAIN_DB = Math.min(GAIN_REF * 0.25f, 30f);
    private static final float TRIM_DB = (TRIM_REF - 40f) * 0.1f;
    private static final float BASS_DB = Math.min(BASS_REF * 0.1f, 12f);
    private static final float PRESENCE_DB = Math.min(PRESENCE_REF * 0.1f, 12f);
    private static final float TREBLE_DB = Math.min(TREBLE_REF * 0.1f, 12f);
    private static final float COMP_DB = Math.min(COMP_REF, -1f);
    private static final float LIMIT_DB = Math.min(LIMIT_REF, -1f);
    private static final float GATE_AMOUNT = Math.min(NOISE_REF / 100f, 0.95f);

    private static final class Bq {
        double b0, b1, b2, a1, a2, x1, x2, y1, y2;
        float p(float in) {
            double y = b0 * in + b1 * x1 + b2 * x2 - a1 * y1 - a2 * y2;
            x2 = x1; x1 = in; y2 = y1; y1 = y;
            return (float) y;
        }
        void reset() { x1 = x2 = y1 = y2 = 0; }
        static Bq shelf(boolean high, int sr, double f, double db) {
            double A = Math.pow(10, db / 40.0), w = 2 * Math.PI * f / sr, cw = Math.cos(w);
            double al = Math.sin(w) / 2.0 * Math.sqrt(2.0), t = 2 * Math.sqrt(A) * al, s = high ? 1 : -1;
            double a0 = (A + 1) - s * (A - 1) * cw + t;
            Bq q = new Bq();
            q.b0 = A * ((A + 1) + s * (A - 1) * cw + t) / a0;
            q.b1 = -s * 2 * A * ((A - 1) + s * (A + 1) * cw) / a0;
            q.b2 = A * ((A + 1) + s * (A - 1) * cw - t) / a0;
            q.a1 = s * 2 * ((A - 1) - s * (A + 1) * cw) / a0;
            q.a2 = ((A + 1) - s * (A - 1) * cw - t) / a0;
            return q;
        }
        static Bq peak(int sr, double f, double db, double Q) {
            double A = Math.pow(10, db / 40.0), w = 2 * Math.PI * f / sr;
            double al = Math.sin(w) / (2 * Q), cw = Math.cos(w), a0 = 1 + al / A;
            Bq q = new Bq();
            q.b0 = (1 + al * A) / a0; q.b1 = -2 * cw / a0; q.b2 = (1 - al * A) / a0;
            q.a1 = -2 * cw / a0; q.a2 = (1 - al / A) / a0;
            return q;
        }
    }

    private static final class Dsp {
        final int ch;
        final Bq[][] f;
        final float[] env, gate, comp;
        final float gain, trim, ceil, thr, drive, driveNorm;
        Dsp(int sr, int ch) {
            this.ch = ch;
            f = new Bq[ch][3];
            env = new float[ch]; gate = new float[ch]; comp = new float[ch];
            for (int c = 0; c < ch; c++) {
                f[c][0] = Bq.shelf(false, sr, 120.0, BASS_DB);
                f[c][1] = Bq.peak(sr, 3000.0, PRESENCE_DB, 1.0);
                f[c][2] = Bq.shelf(true, sr, 6000.0, TREBLE_DB);
                gate[c] = 1f; comp[c] = 1f;
            }
            gain = (float) Math.pow(10, GAIN_DB / 20.0);
            trim = (float) Math.pow(10, TRIM_DB / 20.0);
            ceil = (float) Math.pow(10, LIMIT_DB / 20.0);
            thr = Math.max((float) Math.pow(10, COMP_DB / 20.0), 0.05f);
            drive = Math.max(DRIVE, 0.1f);
            driveNorm = (float) Math.tanh(drive);
        }
        void reset(int c) {
            for (int i = 0; i < 3; i++) f[c][i].reset();
            env[c] = 0f; gate[c] = 1f; comp[c] = 1f;
        }
        float one(int c, float x) {
            float a = Math.abs(x);
            env[c] += (a - env[c]) * (a > env[c] ? 0.01f : 0.0005f);
            float gt = env[c] < 0.003f ? 1f - GATE_AMOUNT : 1f;
            gate[c] += (gt - gate[c]) * 0.002f;
            x *= gate[c];
            x *= gain;
            Bq[] b = f[c];
            x = b[2].p(b[1].p(b[0].p(x)));
            x = (float) Math.tanh(x * drive) / driveNorm;
            float ax = Math.abs(x);
            float tg = ax > thr ? (thr + (ax - thr) / 4f) / ax : 1f;
            comp[c] += (tg - comp[c]) * (tg < comp[c] ? 0.02f : 0.002f);
            x *= comp[c];
            x *= trim;
            if (Float.isNaN(x) || Float.isInfinite(x)) { reset(c); return 0f; }
            if (x > ceil) x = ceil;
            if (x < -ceil) x = -ceil;
            return x;
        }
    }

    private static final HashMap<Integer, Dsp> MAP = new HashMap<Integer, Dsp>();

    private static Dsp get(int sr, int ch) {
        if (sr < 8000) sr = 16000;
        if (ch < 1) ch = 1;
        int key = sr * 10 + ch;
        synchronized (MAP) {
            Dsp d = MAP.get(key);
            if (d == null) { d = new Dsp(sr, ch); MAP.put(key, d); }
            return d;
        }
    }

    public static void onRead(int sampleRate, int channels, byte[] data, int off, int len) {
        if (data == null || len <= 1) return;
        Dsp d = get(sampleRate, channels);
        synchronized (d) {
            int end = off + (len & ~1), n = 0;
            for (int i = off; i < end; i += 2, n++) {
                short s = (short) ((data[i + 1] << 8) | (data[i] & 0xFF));
                float y = d.one(n % d.ch, s / 32768f);
                int o = Math.round(y * 32767f);
                if (o > 32767) o = 32767;
                if (o < -32768) o = -32768;
                data[i] = (byte) (o & 0xFF);
                data[i + 1] = (byte) ((o >> 8) & 0xFF);
            }
        }
    }

    public static void onRead(int sampleRate, int channels, short[] data, int off, int count) {
        if (data == null || count <= 0) return;
        Dsp d = get(sampleRate, channels);
        synchronized (d) {
            for (int n = 0; n < count; n++) {
                float y = d.one(n % d.ch, data[off + n] / 32768f);
                int o = Math.round(y * 32767f);
                if (o > 32767) o = 32767;
                if (o < -32768) o = -32768;
                data[off + n] = (short) o;
            }
        }
    }

    public static void onStop() { synchronized (MAP) { MAP.clear(); } }
  }
