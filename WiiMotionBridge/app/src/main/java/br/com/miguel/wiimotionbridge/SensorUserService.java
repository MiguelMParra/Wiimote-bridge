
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

    private volatile boolean running = false;

    private Process motionProcess;
    private Process accelProcess;

    private Thread discoveryThread;
    private Thread motionThread;
    private Thread accelThread;
    private Thread orientationThread;

    private final Pattern axisPattern = Pattern.compile(
            "EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)"
    );

    private volatile int rx = 0;
    private volatile int ry = 0;
    private volatile int rz = 0;

    private volatile int ax = 0;
    private volatile int ay = 0;
    private volatile int az = 0;

    private final double[] calibrationSums = new double[3];
    private final double[] calibrationSquares = new double[3];
    private final int[] calibrationCounts = new int[3];

    private volatile float biasX = 0;
    private volatile float biasY = 0;
    private volatile float biasZ = 0;

    private volatile float noiseX = 20;
    private volatile float noiseY = 20;
    private volatile float noiseZ = 20;

    private volatile float filteredX = 0;
    private volatile float filteredY = 0;
    private volatile float filteredZ = 0;

    private volatile float qW = 1;
    private volatile float qX = 0;
    private volatile float qY = 0;
    private volatile float qZ = 0;

    private volatile boolean calibrationDone = false;
    private volatile long calibrationStartMs = 0;

    private volatile String motionStatus = "Aguardando sensores";
    private volatile String udpStatus = "UDP: aguardando calibração";

    private static final long CALIBRATION_TIME_MS = 2500;
    private static final int AXIS_LIMIT = 16000;

    private static final float FILTER_ALPHA = 0.50f;
    private static final float MIN_DEADZONE = 20f;
    private static final float MAX_DEADZONE = 120f;
    private static final float NOISE_MULTIPLIER = 2.5f;

    // Escala do driver Linux do Wii MotionPlus
    private static final float GYRO_UNITS_PER_DPS = 167.564f;
    private static final float DEG_TO_RAD =
            (float) (Math.PI / 180.0);

    // StormVR
    private static final String TARGET_IP = "127.0.0.1";
    private static final int TARGET_PORT = 5555;
    private static final int PACKET_MAGIC = 0x3151424B;
    private static final int PACKET_SIZE = 46;

    @Override
    public synchronized void startReading() {
        if (running) return;

        running = true;

        rx = ry = rz = 0;
        ax = ay = az = 0;

        biasX = biasY = biasZ = 0;
