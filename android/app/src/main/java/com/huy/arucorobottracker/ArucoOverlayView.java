package com.huy.arucorobottracker;

import android.content.Context;
import android.graphics.Canvas;
import android.graphics.Color;
import android.graphics.Paint;
import android.graphics.PointF;
import android.util.AttributeSet;
import android.view.View;

public class ArucoOverlayView extends View {

    private final Paint linePaint = new Paint();
    private final Paint centerPaint = new Paint();
    private final Paint textPaint = new Paint();
    private final Paint textBackgroundPaint = new Paint();

    private PointF[] markerCorners = null;
    private float markerCx = -1;
    private float markerCy = -1;

    private int frameWidth = 640;
    private int frameHeight = 480;
    private int rotationDegrees = 0;

    private String visionState = "";
    private String labelText = "";

    public ArucoOverlayView(Context context) {
        super(context);
        init();
    }

    public ArucoOverlayView(Context context, AttributeSet attrs) {
        super(context, attrs);
        init();
    }

    public ArucoOverlayView(Context context, AttributeSet attrs, int defStyleAttr) {
        super(context, attrs, defStyleAttr);
        init();
    }

    private void init() {
        linePaint.setColor(Color.RED);
        linePaint.setStrokeWidth(6f);
        linePaint.setStyle(Paint.Style.STROKE);
        linePaint.setAntiAlias(true);

        centerPaint.setColor(Color.GREEN);
        centerPaint.setStyle(Paint.Style.FILL);
        centerPaint.setAntiAlias(true);

        textPaint.setColor(Color.WHITE);
        textPaint.setTextSize(42f);
        textPaint.setFakeBoldText(true);
        textPaint.setAntiAlias(true);

        textBackgroundPaint.setColor(Color.argb(190, 0, 0, 0));
        textBackgroundPaint.setStyle(Paint.Style.FILL);
        textBackgroundPaint.setAntiAlias(true);
    }

    public void updateMarker(
            PointF[] corners,
            int frameWidth,
            int frameHeight,
            int rotationDegrees,
            String visionState,
            String labelText
    ) {
        this.markerCorners = corners;
        this.frameWidth = frameWidth;
        this.frameHeight = frameHeight;
        this.rotationDegrees = rotationDegrees;
        this.visionState = visionState;
        this.labelText = labelText;

        if (corners != null && corners.length == 4) {
            float sumX = 0;
            float sumY = 0;

            for (PointF p : corners) {
                sumX += p.x;
                sumY += p.y;
            }

            markerCx = sumX / 4f;
            markerCy = sumY / 4f;
        } else {
            markerCx = -1;
            markerCy = -1;
        }

        postInvalidate();
    }

    public void clearMarker() {
        markerCorners = null;
        markerCx = -1;
        markerCy = -1;
        visionState = "";
        labelText = "";
        postInvalidate();
    }

    @Override
    protected void onDraw(Canvas canvas) {
        super.onDraw(canvas);

        if (markerCorners == null || markerCorners.length != 4) {
            return;
        }

        if ("HOLD".equals(visionState)) {
            linePaint.setColor(Color.YELLOW);
            centerPaint.setColor(Color.YELLOW);
        } else {
            linePaint.setColor(Color.RED);
            centerPaint.setColor(Color.GREEN);
        }

        PointF p0 = mapFramePointToView(markerCorners[0]);
        PointF p1 = mapFramePointToView(markerCorners[1]);
        PointF p2 = mapFramePointToView(markerCorners[2]);
        PointF p3 = mapFramePointToView(markerCorners[3]);

        canvas.drawLine(p0.x, p0.y, p1.x, p1.y, linePaint);
        canvas.drawLine(p1.x, p1.y, p2.x, p2.y, linePaint);
        canvas.drawLine(p2.x, p2.y, p3.x, p3.y, linePaint);
        canvas.drawLine(p3.x, p3.y, p0.x, p0.y, linePaint);

        if (markerCx >= 0 && markerCy >= 0) {
            PointF center = mapFramePointToView(new PointF(markerCx, markerCy));
            canvas.drawCircle(center.x, center.y, 10f, centerPaint);
        }

        drawLabel(canvas, p0, p1, p2, p3);
    }

    private void drawLabel(Canvas canvas, PointF p0, PointF p1, PointF p2, PointF p3) {
        if (labelText == null || labelText.isEmpty()) {
            return;
        }

        float minX = Math.min(Math.min(p0.x, p1.x), Math.min(p2.x, p3.x));
        float minY = Math.min(Math.min(p0.y, p1.y), Math.min(p2.y, p3.y));

        float textPaddingX = 14f;
        float textPaddingY = 10f;

        float textWidth = textPaint.measureText(labelText);
        Paint.FontMetrics fm = textPaint.getFontMetrics();
        float textHeight = fm.descent - fm.ascent;

        float labelLeft = minX;
        float labelBottom = minY - 12f;

        if (labelBottom - textHeight - textPaddingY * 2 < 0) {
            labelBottom = minY + textHeight + textPaddingY * 2 + 12f;
        }

        float labelTop = labelBottom - textHeight - textPaddingY * 2;
        float labelRight = labelLeft + textWidth + textPaddingX * 2;

        if (labelRight > getWidth()) {
            labelLeft = getWidth() - textWidth - textPaddingX * 2 - 8f;
            labelRight = getWidth() - 8f;
        }

        if (labelLeft < 0) {
            labelLeft = 8f;
            labelRight = labelLeft + textWidth + textPaddingX * 2;
        }

        canvas.drawRoundRect(
                labelLeft,
                labelTop,
                labelRight,
                labelBottom,
                12f,
                12f,
                textBackgroundPaint
        );

        canvas.drawText(
                labelText,
                labelLeft + textPaddingX,
                labelBottom - textPaddingY - fm.descent,
                textPaint
        );
    }

    private PointF mapFramePointToView(PointF framePoint) {
        float x = framePoint.x;
        float y = framePoint.y;

        float rotatedX;
        float rotatedY;
        float rotatedWidth;
        float rotatedHeight;

        int rot = ((rotationDegrees % 360) + 360) % 360;

        if (rot == 90) {
            rotatedX = frameHeight - y;
            rotatedY = x;
            rotatedWidth = frameHeight;
            rotatedHeight = frameWidth;
        } else if (rot == 270) {
            rotatedX = y;
            rotatedY = frameWidth - x;
            rotatedWidth = frameHeight;
            rotatedHeight = frameWidth;
        } else if (rot == 180) {
            rotatedX = frameWidth - x;
            rotatedY = frameHeight - y;
            rotatedWidth = frameWidth;
            rotatedHeight = frameHeight;
        } else {
            rotatedX = x;
            rotatedY = y;
            rotatedWidth = frameWidth;
            rotatedHeight = frameHeight;
        }

        float viewWidth = getWidth();
        float viewHeight = getHeight();

        float scale = Math.max(viewWidth / rotatedWidth, viewHeight / rotatedHeight);

        float drawnWidth = rotatedWidth * scale;
        float drawnHeight = rotatedHeight * scale;

        float offsetX = (viewWidth - drawnWidth) / 2f;
        float offsetY = (viewHeight - drawnHeight) / 2f;

        float viewX = rotatedX * scale + offsetX;
        float viewY = rotatedY * scale + offsetY;

        return new PointF(viewX, viewY);
    }
}