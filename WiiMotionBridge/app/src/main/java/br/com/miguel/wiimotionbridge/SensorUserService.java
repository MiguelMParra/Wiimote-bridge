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

            if (running) status = "Leitura encerrada: verifique o dispositivo " + DEVICE;
        } catch (Exception e) {
            if (running) status = "Erro ao ler " + DEVICE + ": " + e.getMessage();
        } finally {
            try {
                if (reader != null) reader.close();
            } catch (Exception ignored) { }
            Process p = motionProcess;
            motionProcess = null;
            if (p != null) p.destroy();
        }
    }

    private void calibrateIfNeeded() {
        if (calibrated) return;

        // A calibração usa uma média móvel simples dos valores em repouso.
        long elapsed = SystemClock.elapsedRealtime() - calibrationStart;
        if (elapsed < CALIBRATION_MS) {
            float a = 0.02f;
            biasX += (rx - biasX) * a;
            biasY += (ry - biasY) * a;
            biasZ += (rz - biasZ) * a;
        } else {
            calibrated = true;
            status = "Calibrado - enviando orientação";
        }
    }

    private void sendOrientation() {
        DatagramSocket socket = null;
        try {
            socket = new DatagramSocket();
            InetAddress destination = InetAddress.getByName(TARGET_IP);
            byte[] packetData = new byte[PACKET_SIZE];
            ByteBuffer packet = ByteBuffer.wrap(packetData).order(ByteOrder.LITTLE_ENDIAN);

            long lastUpdate = SystemClock.elapsedRealtime();
            while (running) {
                long now = SystemClock.elapsedRealtime();
                float dt = (now - lastUpdate) / 1000f;
                lastUpdate = now;
                if (dt > 0.05f) dt = 0.05f;
                if (dt < 0f) dt = 0f;

                if (calibrated) {
                    // Linux MotionPlus: RX=yaw, RY=roll, RZ=pitch.
                    float wx = (ry - biasY) / GYRO_UNITS_PER_DPS * DEG_TO_RAD;
                    float wy = (rz - biasZ) / GYRO_UNITS_PER_DPS * DEG_TO_RAD;
                    float wz = (rx - biasX) / GYRO_UNITS_PER_DPS * DEG_TO_RAD;
                    integrateQuaternion(wx, wy, wz, dt);
                    writePacket(packet, destination, socket);
                }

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

    private synchronized void integrateQuaternion(float wx, float wy, float wz, float dt) {
        float halfDt = 0.5f * dt;
        float nw = qW + (-qX * wx - qY * wy - qZ * wz) * halfDt;
        float nx = qX + ( qW * wx + qY * wz - qZ * wy) * halfDt;
        float ny = qY + ( qW * wy - qX * wz + qZ * wx) * halfDt;
        float nz = qZ + ( qW * wz + qX * wy - qY * wx) * halfDt;

        float norm = (float) Math.sqrt(nw * nw + nx * nx + ny * ny + nz * nz);
        if (norm < 0.000001f) return;
        qW = nw / norm;
        qX = nx / norm;
        qY = ny / norm;
        qZ = nz / norm;
    }

    private void writePacket(ByteBuffer packet, InetAddress destination, DatagramSocket socket)
            throws Exception {
        packet.clear();
        packet.putInt(MAGIC_KBQ1);
        packet.putShort((short) (sequence++ & 0xFFFF));
        packet.putShort((short) 0);       // botões
        packet.putShort((short) 2048);    // joystick X centralizado
        packet.putShort((short) 2048);    // joystick Y centralizado

        synchronized (this) {
            packet.putFloat(qW);
            packet.putFloat(qX);
            packet.putFloat(qY);
            packet.putFloat(qZ);
        }

        // Preenche os bytes reservados até o byte 44.
        while (packet.position() < 45) packet.put((byte) 0);
        packet.put((byte) 0);             // flags: controle direito
        DatagramPacket datagram = new DatagramPacket(
                packet.array(), packet.array().length, destination, TARGET_PORT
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
