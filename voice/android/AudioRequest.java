package org.embeddedcars.voice;

import java.io.IOException;
import java.io.OutputStream;
import java.util.zip.CRC32;

/** Streaming representation shared by AudioRecord and the UART replay fixture. */
final class AudioRequest {
    private final OutputStream out;
    private final CRC32 crc = new CRC32();
    private final byte[] block = new byte[161];
    private int samples;

    AudioRequest(OutputStream out) throws IOException {
        this.out = out;
        out.write(new byte[] {'!', 'K', '1', 10});
    }
    void write(short[] pcm, int count) throws IOException {
        if (count < 1 || count > 160 || count > pcm.length)
            throw new IOException("录音块长度无效");
        if (samples + count > 16000)
            throw new IOException("超过两秒，请重新连接并缩短口令");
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
    void finish() throws IOException {
        long v = crc.getValue();
        out.write(new byte[] {0, (byte)v, (byte)(v >> 8), (byte)(v >> 16), (byte)(v >> 24)});
    }
}
