package br.com.miguel.wiimotionbridge;

import android.os.SystemClock;
import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public class SensorUserService extends ISensorService.Stub {
    private static final String DEVICE = "/dev/input/event16";
    private static final String TARGET_IP = "127.0.0.1";
    private static final int TARGET_PORT = 5555;
    private static final int MAGIC_KBQ1 = 0x3151424B;
    private static final int PACKET_SIZE = 46;
    private static final float GYRO_UNITS_PER_DPS = 167.564f;
    private static final float DEG_TO_RAD = (float) (Math.PI / 180.0);
    private static final long CALIBRATION_MS = 2500L;
    private static final long SEND_INTERVAL_MS = 10L;

    private final Pattern axisPattern = Pattern.compile(
            "EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)"
    );

    private volatile boolean running;
    private volatile Process motionProcess;
    private Thread motionThread;
    private Thread orientationThread;

    private volatile int rx, ry, rz;
    private volatile float biasX, biasY, biasZ;
    private volatile float qW = 1f, qX, qY, qZ;
    private volatile String status = "Aguardando controle";
    private volatile long calibrationStart;
    private volatile boolean calibrated;
    private volatile int sequence;

    public SensorUserService() {
        super();
    }

    @Override
    public synchronized void startReading() {
        if (running) return;

        running = true;
        rx = ry = rz = 0;
        biasX = biasY = biasZ = 0f;
        qW = 1f;
        qX = qY = qZ = 0f;
        calibrated = false;
        calibrationStart = SystemClock.elapsedRealtime();
        status = "Lendo " + DEVICE + " - calibrando";

        motionThread = new Thread(this::readMotion, "WiiMotion-Input");
        motionThread.start();

        orientationThread = new Thread(this::sendOrientation, "WiiMotion-UDP");
        orientationThread.start();
    }

    private void readMotion() {
        BufferedReader reader = null;
        try {
            Process process = new ProcessBuilder(
                    "/system/bin/getevent", "-lt", DEVICE
            ).redirectErrorStream(true).start();
            motionProcess = process;
            reader = new BufferedReader(new InputStreamReader(process.getInputStream()));

            String line;
            while (running && (line = reader.readLine()) != null) {
                Matcher matcher = axisPattern.matcher(line);
                if (!matcher.find()) continue;

                int value;
                try {
                    value = (int) Long.parseLong(matcher.group(2), 16);
                } catch (NumberFormatException ignored) {
                    continue;
                }

                switch (matcher.group(1)) {
                    case "RX": rx = value; break;
                    case "RY": ry = value; break;
                    case "RZ": rz = value; break;
                    default: break;
                }

                calibrateIfNeeded();
            }
