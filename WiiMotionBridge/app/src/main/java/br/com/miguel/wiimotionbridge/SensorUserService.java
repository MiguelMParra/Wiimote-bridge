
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
    private static final String TARGET_IP = "127.0.0.1";
    private static final int TARGET_PORT = 5555;
    private static final int MAGIC_KBQ1 = 0x3151424B;
    private static final int PACKET_SIZE = 46;

    private static final float GYRO_UNITS_PER_DPS = 167.564f;
    private static final float DEG_TO_RAD = (float) (Math.PI / 180.0);

    private static final long CALIBRATION_MS = 2500L;
    private static final long SEND_INTERVAL_MS = 10L;

    private final Pattern devicePathPattern = Pattern.compile(
            "add device \\d+:\\s*(/dev/input/event\\d+)"
    );

    private final Pattern deviceNamePattern = Pattern.compile(
            "name:\\s*\"([^\"]+)\""
    );

    private final Pattern axisPattern = Pattern.compile(
            "\\[\\s*([0-9]+\\.[0-9]+)\\]\\s+.*EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)"
    );

    private volatile boolean running;
    private volatile Process motionProcess;

    private Thread motionThread;
    private Thread orientationThread;

    private String motionDevice = "";
    private String accelerometerDevice = "";

    private volatile int rx, ry, rz;

    private float biasX, biasY, biasZ;
    private float filteredX, filteredY, filteredZ;

    private float qW = 1f;
    private float qX, qY, qZ;

    private volatile String status = "Aguardando controle";

    private long calibrationStart;
    private boolean calibrated;

    private long lastSampleNs;
    private int sequence;

    public SensorUserService() {
        super();
    }

    @Override
    public synchronized void startReading() {
        if (running) return;

        running = true;

        rx = ry = rz = 0;

        biasX = biasY = biasZ = 0f;
        filteredX = filteredY = filteredZ = 0f;

        qW = 1f;
        qX = qY = qZ = 0f;

        calibrated = false;
        lastSampleNs = 0;
        sequence = 0;

        calibrationStart = SystemClock.elapsedRealtime();

        motionThread = new Thread(this::readMotion, "WiiMotion-Input");
        motionThread.start();

        orientationThread = new Thread(this::sendOrientation, "WiiMotion-UDP");
        orientationThread.start();
    }

    private boolean discoverDevices() throws Exception {
        Process process = new ProcessBuilder(
                "/system/bin/getevent", "-lp"
        ).redirectErrorStream(true).start();

        String currentPath = "";
        String currentName = "";

        try (BufferedReader reader = new BufferedReader(
                new InputStreamReader(process.getInputStream()))) {

            String line;

            while (running && (line = reader.readLine()) != null) {
                Matcher pathMatcher = devicePathPattern.matcher(line);

                if (pathMatcher.find()) {
                    currentPath = pathMatcher.group(1);
                    currentName = "";
                    continue;
                }

                Matcher nameMatcher = deviceNamePattern.matcher(line);

                if (nameMatcher.find()) {
                    currentName = nameMatcher.group(1).toLowerCase(Locale.ROOT);

                    if (currentName.contains("motion")
                            && currentName.contains("plus")) {
                        motionDevice = currentPath;
                    }

                    if (currentName.contains("accelerometer")) {
                        accelerometerDevice = currentPath;
                    }
                }
            }
        } finally {
            process.destroy();
        }

        return !motionDevice.isEmpty();
    }

    private void readMotion() {
        BufferedReader reader = null;

        try {
            status = "Procurando controles...";

            if (!discoverDevices()) {
                status = "MotionPlus não encontrado";
                running = false;
                return;
            }

            if (accelerometerDevice.isEmpty()) {
                status = "MotionPlus encontrado; acelerômetro não encontrado";
            } else {
                status = "MotionPlus e acelerômetro encontrados - calibrando";
            }

            Process process = new ProcessBuilder(
                    "/system/bin/getevent", "-lt", motionDevice
            ).redirectErrorStream(true).start();

            motionProcess = process;

            reader = new BufferedReader(
                    new InputStreamReader(process.getInputStream())
            );

            String line;

            while (running && (line = reader.readLine()) != null) {
                Matcher matcher = axisPattern.matcher(line);

                if (!matcher.find()) continue;

                int value;

                try {
                    value = (int) Long.parseLong(matcher.group(3), 16);
                } catch (NumberFormatException ignored) {
                    continue;
                }

                String axis = matcher.group(2);

                switch (axis) {
                    case "RX":
                        rx = value;
                        processNewSample();
                        break;

                    case "RY":
                        ry = value;
                        break;

                    case "RZ":
                        rz = value;
                        break;
                }
            }

            if (running) {
                status = "Leitura encerrada: " + motionDevice;
            }

        } catch (Exception e) {
            if (running) {
                status = "Erro ao ler MotionPlus: " + e.getMessage();
            }
        } finally {
            try {
                if (reader != null) reader.close();
            } catch (Exception ignored) { }

            Process p = motionProcess;
            motionProcess = null;

            if (p != null) p.destroy();
        }
    }

    private synchronized void processNewSample() {
        long now = SystemClock.elapsedRealtimeNanos();

        if (!calibrated) {
            float a = 0.02f;

            biasX += (rx - biasX) * a;
            biasY += (ry - biasY) * a;
            biasZ += (rz - biasZ) * a;

            if (SystemClock.elapsedRealtime() - calibrationStart
                    >= CALIBRATION_MS) {

                calibrated = true;
                lastSampleNs = now;

                status = "Calibrado - enviando orientação";
            }

            return;
        }

        if (lastSampleNs == 0) {
            lastSampleNs = now;
            return;
        }

        float dt = (now - lastSampleNs) / 1_000_000_000f;
        lastSampleNs = now;

        // Descarta intervalos anormais para evitar saltos na mira.
        if (dt <= 0f || dt > 0.05f) {
            return;
        }

        // RX = yaw, RY = roll, RZ = pitch.
        float rawX = (rx - biasX) / GYRO_UNITS_PER_DPS;
        float rawY = (ry - biasY) / GYRO_UNITS_PER_DPS;
        float rawZ = (rz - biasZ) / GYRO_UNITS_PER_DPS;

        // Reduz pequenas oscilações do sensor parado.
        if (Math.abs(rawX) < 1.0f) rawX = 0f;
        if (Math.abs(rawY) < 1.0f) rawY = 0f;
        if (Math.abs(rawZ) < 1.0f) rawZ = 0f;

        // Filtro passa-baixa.
        float alpha = 0.35f;

        filteredX += (rawX - filteredX) * alpha;
        filteredY += (rawY - filteredY) * alpha;
        filteredZ += (rawZ - filteredZ) * alpha;

        float wx = filteredY * DEG_TO_RAD;
        float wy = filteredZ * DEG_TO_RAD;
        float wz = filteredX * DEG_TO_RAD;

        integrateQuaternion(wx, wy, wz, dt);
    }

    private synchronized void integrateQuaternion(
            float wx, float wy, float wz, float dt) {

        float speed = (float) Math.sqrt(
                wx * wx + wy * wy + wz * wz
        );

        if (speed < 0.000001f) return;

        float halfAngle = speed * dt * 0.5f;
        float scale = (float) Math.sin(halfAngle) / speed;

        float dw = (float) Math.cos(halfAngle);
        float dx = wx * scale;
        float dy = wy * scale;
        float dz = wz * scale;

        float nw = qW * dw - qX * dx - qY * dy - qZ * dz;
        float nx = qW * dx + qX * dw + qY * dz - qZ * dy;
        float ny = qW * dy - qX * dz + qY * dw + qZ * dx;
        float nz = qW * dz + qX * dy - qY * dx + qZ * dw;

        float norm = (float) Math.sqrt(
                nw * nw + nx * nx + ny * ny + nz * nz
        );

        if (norm < 0.000001f
                || Float.isNaN(norm)
                || Float.isInfinite(norm)) {
            return;
        }

        qW = nw / norm;
        qX = nx / norm;
        qY = ny / norm;
        qZ = nz / norm;
    }

    private void sendOrientation() {
        DatagramSocket socket = null;

        try {
            socket = new DatagramSocket();

            InetAddress destination = InetAddress.getByName(TARGET_IP);

            byte[] packetData = new byte[PACKET_SIZE];

            ByteBuffer packet = ByteBuffer.wrap(packetData)
                    .order(ByteOrder.LITTLE_ENDIAN);

            while (running) {
                writePacket(packet, destination, socket);
                Thread.sleep(SEND_INTERVAL_MS);
            }

        } catch (InterruptedException ignored) {
            Thread.currentThread().interrupt();

        } catch (Exception e) {
            if (running) status = "Erro UDP: " + e.getMessage();

        } finally {
            if (socket != null) socket.close();
        }
    }

    private void writePacket(
            ByteBuffer packet,
            InetAddress destination,
            DatagramSocket socket) throws Exception {

        packet.clear();

        packet.putInt(MAGIC_KBQ1);
        packet.putShort((short) (sequence++ & 0xFFFF));
        packet.putShort((short) 0);
        packet.putShort((short) 2048);
        packet.putShort((short) 2048);

        synchronized (this) {
            packet.putFloat(qW);
            packet.putFloat(qX);
            packet.putFloat(qY);
            packet.putFloat(qZ);
        }

        while (packet.position() < 45) {
            packet.put((byte) 0);
        }

        packet.put((byte) 0);

        DatagramPacket datagram = new DatagramPacket(
                packet.array(),
                packet.array().length,
                destination,
                TARGET_PORT
        );

        socket.send(datagram);
    }

    @Override
    public synchronized void stopReading() {
        running = false;

        Process p = motionProcess;
        motionProcess = null;

        if (p != null) {
            p.destroy();

            try {
                p.getInputStream().close();
            } catch (Exception ignored) { }
        }

        if (motionThread != null) motionThread.interrupt();
        if (orientationThread != null) orientationThread.interrupt();

        status = "Parado";
    }

    @Override
    public String getLatest() {
        return String.format(
                Locale.US,
                "RX=%d RY=%d RZ=%d | QW=%.5f QX=%.5f QY=%.5f QZ=%.5f | %s",
                rx, ry, rz, qW, qX, qY, qZ, status
        );
    }

    @Override
    public void destroy() {
        stopReading();
    }

    @Override
    public void exit() {
        stopReading();
    }
}
