package org.embeddedcars.voice;

import java.io.*;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.file.Files;
import java.nio.file.Paths;

/** Emit the exact binary TCP payload the app sends, starting with raw PCM16LE. */
public final class PhoneReplay {
    public static void main(String[] args) throws IOException {
        for (int i = 0; i < args.length; i += 2) {
            ByteBuffer pcm =
                ByteBuffer.wrap(Files.readAllBytes(Paths.get(args[i]))).order(ByteOrder.LITTLE_ENDIAN);
            try (OutputStream out = new BufferedOutputStream(new FileOutputStream(args[i + 1]))) {
                AudioRequest request = new AudioRequest(out);
                short[] block = new short[160];
                while (pcm.remaining() > 0) {
                    int n = Math.min(block.length, pcm.remaining() / 2);
                    if (n == 0)
                        throw new IOException("Truncated PCM16 sample");
                    for (int j = 0; j < n; ++j)
                        block[j] = pcm.getShort();
                    request.write(block, n);
                }
                request.finish();
            }
        }
    }
}
