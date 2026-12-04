package dev.g3view.g3ar;

import android.content.Context;
import android.graphics.Bitmap;
import android.graphics.BitmapFactory;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.Rect;
import android.view.View;

import java.io.ByteArrayOutputStream;

/**
 * The goggles' screen as the pilot sees it (drone video, DJI's HUD, the AR), from g3cap's JPEG stream:
 * "G3CJ" | u32 LE length | JPEG, repeated. Feed raw stream bytes to feed(); it decodes the newest frame.
 */
public class LiveView extends View {
    private final Paint p = new Paint(Paint.FILTER_BITMAP_FLAG);
    private final ByteArrayOutputStream buf = new ByteArrayOutputStream();
    private volatile Bitmap frame;
    private volatile String note = "Live view: waiting for the goggles";
    private int frames;
    private long t0;
    private volatile float fps;

    public LiveView(Context c) {
        super(c);
        setBackgroundColor(Color.BLACK);
    }

    void setNote(String s) {
        note = s;
        postInvalidate();
    }

    /** Raw bytes from the stream (any chunking). Called on the adb thread. */
    void feed(byte[] data) {
        buf.write(data, 0, data.length);
        byte[] b = buf.toByteArray();
        int i = 0, lastStart = -1, lastLen = 0;
        while (i + 8 <= b.length) {
            if (b[i] != 'G' || b[i + 1] != '3' || b[i + 2] != 'C' || b[i + 3] != 'J') { i++; continue; } // resync
            int len = (b[i + 4] & 0xFF) | (b[i + 5] & 0xFF) << 8 | (b[i + 6] & 0xFF) << 16 | (b[i + 7] & 0xFF) << 24;
            if (len <= 0 || len > 8 << 20) { i++; continue; }
            if (i + 8 + len > b.length) break;
            lastStart = i + 8;
            lastLen = len;
            i += 8 + len;
        }
        if (lastStart >= 0) { // decode only the newest complete frame: never fall behind
            Bitmap bm = BitmapFactory.decodeByteArray(b, lastStart, lastLen);
            if (bm != null) {
                frame = bm;
                long t = System.currentTimeMillis();
                if (t0 == 0) t0 = t;
                if (++frames >= 10) { fps = frames * 1000f / Math.max(1, t - t0); frames = 0; t0 = t; }
                postInvalidate();
            }
        }
        buf.reset();
        buf.write(b, i, b.length - i);
    }

    void clear() {
        frame = null;
        buf.reset();
        frames = 0;
        t0 = 0;
        postInvalidate();
    }

    @Override protected void onDraw(Canvas c) {
        super.onDraw(c);
        int w = getWidth(), h = getHeight();
        Bitmap bm = frame;
        p.setColor(Color.WHITE);
        if (bm != null) { // fit 16:9, centred
            float s = Math.min((float) w / bm.getWidth(), (float) h / bm.getHeight());
            int dw = Math.round(bm.getWidth() * s), dh = Math.round(bm.getHeight() * s);
            int x = (w - dw) / 2, y = (h - dh) / 2;
            c.drawBitmap(bm, null, new Rect(x, y, x + dw, y + dh), p);
            p.setTextSize(24);
            p.setColor(Color.argb(160, 255, 255, 255));
            c.drawText(String.format("LIVE %.0f fps", fps), x + 12, y + 30, p);
        } else {
            p.setTextSize(34);
            c.drawText(note, 24, h / 2f, p);
        }
    }
}
