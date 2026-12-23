package com.huy.arucorobottracker;

import android.Manifest;
import android.content.pm.PackageManager;
import android.graphics.PointF;
import android.os.Bundle;
import android.widget.TextView;
import android.widget.Toast;

import androidx.activity.EdgeToEdge;
import androidx.activity.result.ActivityResultLauncher;
import androidx.activity.result.contract.ActivityResultContracts;
import androidx.appcompat.app.AppCompatActivity;
import androidx.camera.core.CameraSelector;
import androidx.camera.core.ImageAnalysis;
import androidx.camera.core.ImageProxy;
import androidx.camera.core.Preview;
import androidx.camera.lifecycle.ProcessCameraProvider;
import androidx.camera.view.PreviewView;
import androidx.core.content.ContextCompat;
import androidx.core.graphics.Insets;
import androidx.core.view.ViewCompat;
import androidx.core.view.WindowInsetsCompat;

import com.google.common.util.concurrent.ListenableFuture;

import org.opencv.android.OpenCVLoader;
import org.opencv.core.Core;
import org.opencv.core.CvType;
import org.opencv.core.Mat;
import org.opencv.objdetect.ArucoDetector;
import org.opencv.objdetect.DetectorParameters;
import org.opencv.objdetect.Dictionary;
import org.opencv.objdetect.Objdetect;

import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.nio.ByteBuffer;
import java.nio.charset.StandardCharsets;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public class MainActivity extends AppCompatActivity {

    private static final int TARGET_MARKER_ID = 7;

    private static final String STATE_FOUND = "FOUND";
    private static final String STATE_HOLD = "HOLD";
    private static final String STATE_LOST = "LOST";

    private static final long MARKER_HOLD_MS = 400;

    // ESP32 UDP config
    private static final String ESP32_IP = "192.168.4.1";
    private static final int ESP32_UDP_PORT = 4210;
    private static final long UDP_SEND_INTERVAL_MS = 100;

    private PreviewView previewView;
    private TextView statusText;
    private ArucoOverlayView arucoOverlay;

    private ExecutorService cameraExecutor;

    private long frameCount = 0;
    private long lastUpdateTimeMs = 0;
    private long lastUdpSendTimeMs = 0;

    private boolean isOpenCvLoaded = false;
    private ArucoDetector arucoDetector;

    // Last valid marker data, used for HOLD state
    private boolean hasLastMarkerData = false;
    private long lastMarkerSeenTimeMs = 0;
    private int lastDetectedId = TARGET_MARKER_ID;
    private double lastCx = -1;
    private double lastArea = -1;
    private PointF[] lastOverlayCorners = null;

    private final ActivityResultLauncher<String> requestCameraPermissionLauncher =
            registerForActivityResult(new ActivityResultContracts.RequestPermission(), isGranted -> {
                if (isGranted) {
                    statusText.setText("Camera permission granted");
                    startCamera();
                } else {
                    statusText.setText("Camera permission denied");
                    Toast.makeText(this, "Cần cấp quyền Camera để chạy app", Toast.LENGTH_LONG).show();
                }
            });

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);

        EdgeToEdge.enable(this);
        setContentView(R.layout.activity_main);

        previewView = findViewById(R.id.previewView);
        statusText = findViewById(R.id.statusText);
        arucoOverlay = findViewById(R.id.arucoOverlay);

        cameraExecutor = Executors.newSingleThreadExecutor();

        isOpenCvLoaded = OpenCVLoader.initLocal();

        if (isOpenCvLoaded) {
            Toast.makeText(this, "OpenCV loaded: " + Core.VERSION, Toast.LENGTH_LONG).show();
            initArucoDetector();
        } else {
            Toast.makeText(this, "OpenCV load failed", Toast.LENGTH_LONG).show();
        }

        ViewCompat.setOnApplyWindowInsetsListener(findViewById(R.id.main), (v, insets) -> {
            Insets systemBars = insets.getInsets(WindowInsetsCompat.Type.systemBars());
            v.setPadding(systemBars.left, systemBars.top, systemBars.right, systemBars.bottom);
            return insets;
        });

        checkCameraPermissionAndStart();
    }

    private void initArucoDetector() {
        Dictionary dictionary = Objdetect.getPredefinedDictionary(Objdetect.DICT_4X4_50);
        DetectorParameters parameters = new DetectorParameters();
        arucoDetector = new ArucoDetector(dictionary, parameters);
    }

    private void checkCameraPermissionAndStart() {
        if (ContextCompat.checkSelfPermission(this, Manifest.permission.CAMERA)
                == PackageManager.PERMISSION_GRANTED) {
            statusText.setText("Camera permission already granted");
            startCamera();
        } else {
            requestCameraPermissionLauncher.launch(Manifest.permission.CAMERA);
        }
    }

    private void startCamera() {
        ListenableFuture<ProcessCameraProvider> cameraProviderFuture =
                ProcessCameraProvider.getInstance(this);

        cameraProviderFuture.addListener(() -> {
            try {
                ProcessCameraProvider cameraProvider = cameraProviderFuture.get();

                Preview preview = new Preview.Builder().build();

                CameraSelector cameraSelector = new CameraSelector.Builder()
                        .requireLensFacing(CameraSelector.LENS_FACING_BACK)
                        .build();

                preview.setSurfaceProvider(previewView.getSurfaceProvider());

                ImageAnalysis imageAnalysis = new ImageAnalysis.Builder()
                        .setBackpressureStrategy(ImageAnalysis.STRATEGY_KEEP_ONLY_LATEST)
                        .build();

                imageAnalysis.setAnalyzer(cameraExecutor, this::analyzeFrame);

                cameraProvider.unbindAll();

                cameraProvider.bindToLifecycle(
                        this,
                        cameraSelector,
                        preview,
                        imageAnalysis
                );

                statusText.setText("Camera preview + ArUco overlay running");

            } catch (Exception e) {
                statusText.setText("Camera error: " + e.getMessage());
                e.printStackTrace();
            }
        }, ContextCompat.getMainExecutor(this));
    }

    private void analyzeFrame(ImageProxy image) {
        frameCount++;

        int width = image.getWidth();
        int height = image.getHeight();
        int rotation = image.getImageInfo().getRotationDegrees();

        Mat grayMat = null;
        Mat ids = new Mat();
        List<Mat> corners = new ArrayList<>();

        boolean detectedThisFrame = false;
        int detectedId = -1;
        double rawCx = -1;
        double rawArea = -1;
        PointF[] detectedOverlayCorners = null;

        try {
            long now = System.currentTimeMillis();

            if (isOpenCvLoaded && arucoDetector != null) {
                grayMat = imageProxyToGrayMat(image);

                arucoDetector.detectMarkers(grayMat, corners, ids);

                if (ids.rows() > 0) {
                    for (int i = 0; i < ids.rows(); i++) {
                        double[] idValue = ids.get(i, 0);

                        if (idValue == null || idValue.length == 0) {
                            continue;
                        }

                        int id = (int) idValue[0];

                        if (id == TARGET_MARKER_ID) {
                            detectedThisFrame = true;
                            detectedId = id;

                            Mat markerCorners = corners.get(i);

                            double[] result = calculateCxAndArea(markerCorners);
                            rawCx = result[0];
                            rawArea = result[1];

                            detectedOverlayCorners = extractOverlayCorners(markerCorners);

                            break;
                        }
                    }
                }
            }

            String visionState;
            int outputId;
            double outputCx;
            double outputArea;
            PointF[] outputOverlayCorners;
            long holdAgeMs = 0;

            if (detectedThisFrame && detectedOverlayCorners != null) {
                visionState = STATE_FOUND;

                outputId = detectedId;
                outputCx = rawCx;
                outputArea = rawArea;
                outputOverlayCorners = detectedOverlayCorners;

                hasLastMarkerData = true;
                lastMarkerSeenTimeMs = now;
                lastDetectedId = detectedId;
                lastCx = rawCx;
                lastArea = rawArea;
                lastOverlayCorners = copyCorners(detectedOverlayCorners);

            } else if (hasLastMarkerData && (now - lastMarkerSeenTimeMs <= MARKER_HOLD_MS)) {
                visionState = STATE_HOLD;

                holdAgeMs = now - lastMarkerSeenTimeMs;

                outputId = lastDetectedId;
                outputCx = lastCx;
                outputArea = lastArea;
                outputOverlayCorners = lastOverlayCorners;

            } else {
                visionState = STATE_LOST;

                outputId = 0;
                outputCx = 0;
                outputArea = 0;
                outputOverlayCorners = null;
            }

            String overlayLabel;

            if (STATE_FOUND.equals(visionState)) {
                overlayLabel = "FOUND";
            } else if (STATE_HOLD.equals(visionState)) {
                overlayLabel = "HOLD " + holdAgeMs + "ms";
            } else {
                overlayLabel = "LOST";
            }

            PointF[] finalOutputOverlayCorners = outputOverlayCorners;
            String finalVisionState = visionState;
            String finalOverlayLabel = overlayLabel;

            if ((STATE_FOUND.equals(visionState) || STATE_HOLD.equals(visionState))
                    && finalOutputOverlayCorners != null) {
                runOnUiThread(() -> arucoOverlay.updateMarker(
                        finalOutputOverlayCorners,
                        width,
                        height,
                        rotation,
                        finalVisionState,
                        finalOverlayLabel
                ));
            } else {
                runOnUiThread(() -> arucoOverlay.clearMarker());
            }

            String udpMessage;

            if (STATE_LOST.equals(visionState)) {
                udpMessage = "LOST,0,0,0";
            } else {
                udpMessage = visionState + "," + outputId + "," + (int) outputCx + "," + (int) outputArea;
            }

            if (now - lastUdpSendTimeMs >= UDP_SEND_INTERVAL_MS) {
                lastUdpSendTimeMs = now;
                sendUdpToEsp32(udpMessage);
            }

            if (now - lastUpdateTimeMs > 300) {
                lastUpdateTimeMs = now;

                String text;

                if (STATE_FOUND.equals(visionState)) {
                    text =
                            "TARGET FOUND\n"
                                    + "state = " + visionState + "\n"
                                    + "id = " + outputId + "\n"
                                    + "cx = " + String.format("%.1f", outputCx) + "\n"
                                    + "area = " + String.format("%.1f", outputArea) + "\n"
                                    + "udp = " + udpMessage + "\n"
                                    + "ESP32 = " + ESP32_IP + ":" + ESP32_UDP_PORT + "\n"
                                    + "Frame: " + width + " x " + height + "\n"
                                    + "Rotation: " + rotation;

                } else if (STATE_HOLD.equals(visionState)) {
                    text =
                            "TARGET HOLD\n"
                                    + "state = " + visionState + "\n"
                                    + "hold age = " + holdAgeMs + " ms\n"
                                    + "id = " + outputId + "\n"
                                    + "cx = " + String.format("%.1f", outputCx) + "\n"
                                    + "area = " + String.format("%.1f", outputArea) + "\n"
                                    + "udp = " + udpMessage + "\n"
                                    + "ESP32 = " + ESP32_IP + ":" + ESP32_UDP_PORT + "\n"
                                    + "Frame: " + width + " x " + height + "\n"
                                    + "Rotation: " + rotation;

                } else {
                    text =
                            "TARGET LOST\n"
                                    + "state = " + visionState + "\n"
                                    + "Looking for ArUco ID = " + TARGET_MARKER_ID + "\n"
                                    + "udp = " + udpMessage + "\n"
                                    + "OpenCV: " + (isOpenCvLoaded ? "loaded " + Core.VERSION : "failed") + "\n"
                                    + "Frame count: " + frameCount + "\n"
                                    + "Frame: " + width + " x " + height + "\n"
                                    + "Rotation: " + rotation;
                }

                runOnUiThread(() -> statusText.setText(text));
            }

        } catch (Exception e) {
            String errorText = "ArUco overlay / UDP error: " + e.getMessage();
            runOnUiThread(() -> statusText.setText(errorText));
            e.printStackTrace();

        } finally {
            if (grayMat != null) {
                grayMat.release();
            }

            ids.release();

            for (Mat corner : corners) {
                corner.release();
            }

            image.close();
        }
    }

    private void sendUdpToEsp32(String message) {
        new Thread(() -> {
            DatagramSocket socket = null;

            try {
                socket = new DatagramSocket();

                InetAddress esp32Address = InetAddress.getByName(ESP32_IP);
                byte[] data = message.getBytes(StandardCharsets.UTF_8);

                DatagramPacket packet = new DatagramPacket(
                        data,
                        data.length,
                        esp32Address,
                        ESP32_UDP_PORT
                );

                socket.send(packet);

            } catch (Exception e) {
                e.printStackTrace();

            } finally {
                if (socket != null) {
                    socket.close();
                }
            }
        }).start();
    }

    private PointF[] extractOverlayCorners(Mat markerCorners) {
        PointF[] points = new PointF[4];

        for (int j = 0; j < 4; j++) {
            double[] point = markerCorners.get(0, j);

            if (point == null || point.length < 2) {
                points[j] = new PointF(0, 0);
            } else {
                points[j] = new PointF((float) point[0], (float) point[1]);
            }
        }

        return points;
    }

    private PointF[] copyCorners(PointF[] source) {
        if (source == null || source.length != 4) {
            return null;
        }

        PointF[] copy = new PointF[4];

        for (int i = 0; i < 4; i++) {
            copy[i] = new PointF(source[i].x, source[i].y);
        }

        return copy;
    }

    private double[] calculateCxAndArea(Mat markerCorners) {
        double sumX = 0;

        double minX = Double.MAX_VALUE;
        double maxX = -Double.MAX_VALUE;
        double minY = Double.MAX_VALUE;
        double maxY = -Double.MAX_VALUE;

        for (int j = 0; j < 4; j++) {
            double[] point = markerCorners.get(0, j);

            if (point == null || point.length < 2) {
                continue;
            }

            double x = point[0];
            double y = point[1];

            sumX += x;

            minX = Math.min(minX, x);
            maxX = Math.max(maxX, x);
            minY = Math.min(minY, y);
            maxY = Math.max(maxY, y);
        }

        double cx = sumX / 4.0;
        double boxWidth = maxX - minX;
        double boxHeight = maxY - minY;
        double area = boxWidth * boxHeight;

        return new double[]{cx, area};
    }

    private Mat imageProxyToGrayMat(ImageProxy image) {
        int width = image.getWidth();
        int height = image.getHeight();

        ImageProxy.PlaneProxy yPlane = image.getPlanes()[0];
        ByteBuffer yBuffer = yPlane.getBuffer();

        int rowStride = yPlane.getRowStride();

        Mat grayMat = new Mat(height, width, CvType.CV_8UC1);

        byte[] rowData = new byte[width];

        for (int row = 0; row < height; row++) {
            yBuffer.position(row * rowStride);
            yBuffer.get(rowData, 0, width);
            grayMat.put(row, 0, rowData);
        }

        return grayMat;
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();

        if (cameraExecutor != null) {
            cameraExecutor.shutdown();
        }
    }
}