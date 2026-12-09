package org.embeddedcars.patrol;

import android.media.AudioFormat;
import android.media.AudioRecord;
import android.media.MediaRecorder;
import java.io.EOFException;
import java.io.IOException;
import java.io.InputStream;
import java.io.OutputStream;
import java.nio.charset.StandardCharsets;
import org.embeddedcars.voice.AudioRequest;

/** A single recording, serialized with telemetry on the current vehicle socket. */
final class VoiceInput {
    final boolean easter;
    volatile boolean finished, cancelled;

    VoiceInput(boolean easter) { this.easter = easter; }

    String recognize(InputStream in, OutputStream out) throws IOException {
        int channel = AudioFormat.CHANNEL_IN_MONO, format = AudioFormat.ENCODING_PCM_16BIT;
        int min = AudioRecord.getMinBufferSize(8000, channel, format);
        if (min <= 0) throw new IOException("手机无法使用 8 kHz 麦克风");
        AudioRecord mic = new AudioRecord(MediaRecorder.AudioSource.VOICE_RECOGNITION,
                8000, channel, format, Math.max(3200, min));
        try {
            if (mic.getState() != AudioRecord.STATE_INITIALIZED) throw new IOException("麦克风初始化失败");
            out.write((easter ? "!T1\n" : "!K2\n").getBytes(StandardCharsets.US_ASCII));
            out.flush();
            if (!(easter ? "T1 READY" : "K READY2").equals(line(in))) throw new IOException("需要配套的语音固件");
            mic.startRecording();
            if (mic.getRecordingState() != AudioRecord.RECORDSTATE_RECORDING) throw new IOException("录音启动失败");
            int limit = easter ? 40000 : AudioRequest.MAX_SAMPLES;
            AudioRequest audio = new AudioRequest(out, true, limit);
            short[] pcm = new short[160];
            int remaining = limit;
            while (!finished && !cancelled && remaining > 0) {
                int n = mic.read(pcm, 0, Math.min(remaining, pcm.length));
                if (n <= 0) throw new IOException("麦克风读取失败");
                audio.write(pcm, n);
                remaining -= n;
            }
            audio.finish(cancelled);
            out.flush();
            String result = line(in);
            if (!result.matches(easter ? "T1 (BEST_TEACHER|BEST_TEACHING_ASSISTANT|UNKNOWN)"
                                       : "K2 (STOP|UNKNOWN|STRAIGHT|LEFT90|RIGHT90|REVERSE)"))
                throw new IOException("车端语音回包无效");
            return result.substring(3);
        } finally {
            mic.release();
        }
    }
    private static String line(InputStream in) throws IOException {
        StringBuilder result = new StringBuilder();
        int c;
        while ((c = in.read()) != '\n') {
            if (c == -1) throw new EOFException();
            if (c < 32 || c > 126 || result.length() >= 40) throw new IOException("语音回包无效");
            result.append((char)c);
        }
        return result.toString();
    }
}
