package org.embeddedcars.voice;

import java.io.IOException;
import java.io.OutputStream;
import java.util.zip.CRC32;

/** Streaming representation shared by AudioRecord and the UART replay fixture. */
public final class AudioRequest {
    private final OutputStream out;
    private final CRC32 crc = new CRC32();
    private final byte[] block = new byte[161];
    private int samples;
    private final int maxSamples;

    public static final int MAX_SAMPLES = 16000;

    public AudioRequest(OutputStream out, boolean headerSent) throws IOException {
        this(out, headerSent, MAX_SAMPLES);
    }

    public AudioRequest(OutputStream out, boolean headerSent, int maxSamples) throws IOException {
        this.out = out;
        this.maxSamples = maxSamples;
        if (headerSent) return;
        out.write(new byte[] {'!', 'K', '1', 10});
    }
    AudioRequest(OutputStream out) throws IOException { this(out, false); }

    public void write(short[] pcm, int count) throws IOException {
        if (count < 1 || count > 160 || count > pcm.length)
            throw new IOException("录音块长度无效");
        if (samples + count > maxSamples)
            throw new IOException("录音超过本次采样上限");
        samples += count;
        block[0] = (byte)count;
        for (int i = 0; i < count; ++i) {
            int value = Math.min(Math.abs((int)pcm[i]), 32635) + 132;
            int exp = 31 - Integer.numberOfLeadingZeros(value) - 7;
            block[1 + i] = (byte) ~((pcm[i] < 0 ? 128 : 0) | (exp << 4) | ((value >> (exp + 3)) & 15));
        }
        crc.update(block, 1, count);
        out.write(block, 0, count + 1);
    }
    public void finish() throws IOException {
        finish(false);
    }
    public void finish(boolean cancelled) throws IOException {
        long v = crc.getValue() ^ (cancelled ? 1 : 0);
        out.write(new byte[] {0, (byte)v, (byte)(v >> 8), (byte)(v >> 16), (byte)(v >> 24)});
    }
}
