package br.com.miguel.wiimotionbridge;

import android.os.SystemClock;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.net.DatagramPacket;
import java.net.DatagramSocket;
import java.net.InetAddress;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public class SensorUserService extends ISensorService.Stub {
    private static final String TARGET_IP = "127.0.0.1";
    private static final int TARGET_PORT = 5555;
    private static final int MAGIC_KBQ1 = 0x3151424B;
    private static final int PACKET_SIZE = 46;

    // Escala usada pelo driver Linux para o Wii MotionPlus.
    private static final float GYRO_UNITS_PER_DPS = 167.564f;
    private static final float DEG_TO_RAD = (float) (Math.PI / 180.0);

    private static final long CALIBRATION_MS = 3000L;
    private static final long SEND_INTERVAL_MS = 10L;
    private static final float MAX_INTEGRATION_DT = 0.05f;
    private static final float DEAD_ZONE_DPS = 0.8f;
    private static final float FILTER_ALPHA = 0.35f;

    private static final Pattern EVENT_PATH =
            Pattern.compile("(/dev/input/event\\d+)");
    private static final Pattern NAME_LINE =
            Pattern.compile("name:\\s*\"([^\"]+)\"");
    private static final Pattern GYRO_EVENT =
            Pattern.compile("EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)");
    private static final Pattern ACCEL_EVENT =
            Pattern.compile("EV_ABS\\s+ABS_(X|Y|Z|AX|AY|AZ)\\s+([0-9a-fA-F]+)");

    private volatile boolean running;
    private volatile Process motionProcess;
    private volatile Process accelProcess;

    private Thread discoveryThread;
    private Thread motionThread;
    private Thread accelThread;
    private Thread orientationThread;

    private volatile String motionDevice = "";
    private volatile String accelDevice = "";
    private volatile String status = "Aguardando controle";

    private volatile int rx;
    private volatile int ry;
    private volatile int rz;
    private volatile int ax;
    private volatile int ay;
    private volatile int az;

    private float biasX;
    private float biasY;
    private float biasZ;
    private double sumX;
    private double sumY;
    private double sumZ;
    private int countX;
    private int countY;
    private int countZ;

    private volatile boolean calibrated;
    private volatile long calibrationStartNs;

    private float filteredWx;
    private float filteredWy;
    private float filteredWz;

    private volatile float qW = 1f;
    private volatile float qX;
    private volatile float qY;
    private volatile float qZ;

    private volatile int sequence;

    public SensorUserService() {
        super();
    }

    @Override
    public synchronized void startReading() {
        if (running) return;

        running = true;
        motionDevice = "";
        accelDevice = "";
        rx = ry = rz = 0;
        ax = ay = az = 0;

        biasX = biasY = biasZ = 0f;
        sumX = sumY = sumZ = 0.0;
        countX = countY = countZ = 0;

        filteredWx = filteredWy = filteredWz = 0f;
        qW = 1f;
        qX = qY = qZ = 0f;

        calibrated = false;
        sequence = 0;
        calibrationStartNs = SystemClock.elapsedRealtimeNanos();
        status = "Procurando MotionPlus e acelerometro";

        discoveryThread = new Thread(this::discoverAndStartReaders,
                "WiiMotion-Discovery");
        discoveryThread.start();

        orientationThread = new Thread(this::sendOrientation,
                "WiiMotion-UDP");
        orientationThread.start();
    }

    private static final class InputDevice {
        final String path;
        final String name;

        InputDevice(String path, String name) {
            this.path = path;
            this.name = name;
        }
    }

    private List<InputDevice> listInputDevices() throws Exception {
        List<InputDevice> devices = new ArrayList<>();
        Process process = new ProcessBuilder(
                "/system/bin/getevent", "-lp"
        ).redirectErrorStream(true).start();

        String currentPath = null;
        BufferedReader reader = new BufferedReader(
                new InputStreamReader(process.getInputStream()));

        String line;
        while (running && (line = reader.readLine()) != null) {
            Matcher pathMatcher = EVENT_PATH.matcher(line);
            if (pathMatcher.find()) {
                currentPath = pathMatcher.group(1);
                continue;
            }

            Matcher nameMatcher = NAME_LINE.matcher(line);
            if (nameMatcher.find() && currentPath != null) {
                devices.add(new InputDevice(currentPath, nameMatcher.group(1)));
                currentPath = null;
            }
        }

        reader.close();
        process.destroy();
        return devices;
    }

    private void discoverAndStartReaders() {
        try {
            List<InputDevice> devices = listInputDevices();

            for (InputDevice device : devices) {
                String name = device.name.toLowerCase(Locale.ROOT);

                if (motionDevice.isEmpty()
                        && name.contains("motion")
                        && name.contains("plus")) {
                    motionDevice = device.path;
                }

                if (accelDevice.isEmpty()
                        && name.contains("accelerometer")) {
                    accelDevice = device.path;
                }
            }

            if (motionDevice.isEmpty()) {
                status = "MotionPlus nao encontrado pelo nome";
                return;
            }

            // A calibracao comeca somente depois que os dispositivos foram localizados.
            calibrationStartNs = SystemClock.elapsedRealtimeNanos();

            if (accelDevice.isEmpty()) {
                status = "MotionPlus encontrado; acelerometro nao encontrado";
            } else {
                status = "Sensores encontrados; segure o controle parado para calibrar";
                accelThread = new Thread(
                        () -> readAccelerometer(accelDevice),
                        "WiiMotion-Accelerometer");
                accelThread.start();
            }

            motionThread = new Thread(
                    () -> readMotion(motionDevice),
                    "WiiMotion-Gyro");
            motionThread.start();

        } catch (Exception e) {
            if (running) status = "Erro ao procurar sensores: " + e.getMessage();
        }
    }

    private void readMotion(String device) {
        BufferedReader reader = null;
        Process process = null;

        try {
            process = new ProcessBuilder(
                    "/system/bin/getevent", "-lt", device
            ).redirectErrorStream(true).start();
            motionProcess = process;
            if (!running) {
                process.destroy();
                return;
            }
            reader = new BufferedReader(
                    new InputStreamReader(process.getInputStream()));

            String line;
            while (running && (line = reader.readLine()) != null) {
                Matcher matcher = GYRO_EVENT.matcher(line);
                if (!matcher.find()) continue;

                int value = parseHexValue(matcher.group(2));
                String axis = matcher.group(1);

                synchronized (this) {
                    switch (axis) {
                        case "RX":
                            rx = value;
                            if (!calibrated) {
                                sumX += value;
                                countX++;
                            }
                            break;
                        case "RY":
                            ry = value;
                            if (!calibrated) {
                                sumY += value;
                                countY++;
                            }
                            break;
                        case "RZ":
                            rz = value;
                            if (!calibrated) {
                                sumZ += value;
                                countZ++;
                            }
                            break;
                        default:
                            break;
                    }
                    finishCalibrationIfReady();
                }
            }

            if (running) status = "Leitura do MotionPlus encerrada";
        } catch (Exception e) {
            if (running) status = "Erro no MotionPlus: " + e.getMessage();
        } finally {
            closeReader(reader);
            if (process != null) process.destroy();
            if (motionProcess == process) motionProcess = null;
        }
    }

    private void readAccelerometer(String device) {
        BufferedReader reader = null;
        Process process = null;

        try {
            process = new ProcessBuilder(
                    "/system/bin/getevent", "-lt", device
            ).redirectErrorStream(true).start();
            accelProcess = process;
            if (!running) {
                process.destroy();
                return;
            }
            reader = new BufferedReader(
                    new InputStreamReader(process.getInputStream()));

            String line;
            while (running && (line = reader.readLine()) != null) {
                Matcher matcher = ACCEL_EVENT.matcher(line);
                if (!matcher.find()) continue;

                int value = parseHexValue(matcher.group(2));
                switch (matcher.group(1)) {
                    case "X":
                    case "AX":
                        ax = value;
                        break;
                    case "Y":
                    case "AY":
                        ay = value;
                        break;
                    case "Z":
                    case "AZ":
                        az = value;
                        break;
                    default:
                        break;
                }
            }
        } catch (Exception e) {
            if (running) status = "Erro no acelerometro: " + e.getMessage();
        } finally {
            closeReader(reader);
            if (process != null) process.destroy();
            if (accelProcess == process) accelProcess = null;
        }
    }

    private static int parseHexValue(String hex) {
        return (int) Long.parseLong(hex, 16);
    }

    private synchronized void finishCalibrationIfReady() {
        if (calibrated) return;

        long elapsedMs =
                (SystemClock.elapsedRealtimeNanos() - calibrationStartNs) / 1_000_000L;

        if (elapsedMs < CALIBRATION_MS) return;

        if (countX == 0 || countY == 0 || countZ == 0) {
            status = "Calibracao incompleta: aguardando RX/RY/RZ";
            return;
        }

        biasX = (float) (sumX / countX);
        biasY = (float) (sumY / countY);
        biasZ = (float) (sumZ / countZ);

        calibrated = true;
        status = "Calibrado; enviando orientacao";
    }

    private void sendOrientation() {
        DatagramSocket socket = null;

        try {
            socket = new DatagramSocket();
            socket.setSoTimeout(100);
            InetAddress destination = InetAddress.getByName(TARGET_IP);

            byte[] packetData = new byte[PACKET_SIZE];
            ByteBuffer packet = ByteBuffer.wrap(packetData)
                    .order(ByteOrder.LITTLE_ENDIAN);

            long lastUpdateNs = SystemClock.elapsedRealtimeNanos();

            while (running) {
                long nowNs = SystemClock.elapsedRealtimeNanos();
                float dt = (nowNs - lastUpdateNs) / 1_000_000_000f;
                lastUpdateNs = nowNs;

                if (calibrated && dt > 0f && dt <= MAX_INTEGRATION_DT) {
                    updateOrientation(dt);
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

    private synchronized void updateOrientation(float dt) {
        // Mapeamento do driver Linux:
        // RX = yaw, RY = roll, RZ = pitch.
        float rawWx = (ry - biasY) / GYRO_UNITS_PER_DPS;
        float rawWy = (rz - biasZ) / GYRO_UNITS_PER_DPS;
        float rawWz = (rx - biasX) / GYRO_UNITS_PER_DPS;

        filteredWx += (rawWx - filteredWx) * FILTER_ALPHA;
        filteredWy += (rawWy - filteredWy) * FILTER_ALPHA;
        filteredWz += (rawWz - filteredWz) * FILTER_ALPHA;

        float wx = applyDeadZone(filteredWx) * DEG_TO_RAD;
        float wy = applyDeadZone(filteredWy) * DEG_TO_RAD;
        float wz = applyDeadZone(filteredWz) * DEG_TO_RAD;

        float speed = (float) Math.sqrt(wx * wx + wy * wy + wz * wz);
        if (speed < 0.00001f) return;

        float halfAngle = speed * dt * 0.5f;
        float sinHalf = (float) Math.sin(halfAngle);
        float scale = sinHalf / speed;

        float dw = (float) Math.cos(halfAngle);
        float dx = wx * scale;
        float dy = wy * scale;
        float dz = wz * scale;

        // q = q * deltaQ (integracao da velocidade angular no referencial local).
        float nw = qW * dw - qX * dx - qY * dy - qZ * dz;
        float nx = qW * dx + qX * dw + qY * dz - qZ * dy;
        float ny = qW * dy - qX * dz + qY * dw + qZ * dx;
        float nz = qW * dz + qX * dy - qY * dx + qZ * dw;

        float norm = (float) Math.sqrt(
                nw * nw + nx * nx + ny * ny + nz * nz);

        if (Float.isNaN(norm) || Float.isInfinite(norm) || norm < 0.000001f) {
            return;
        }

        qW = nw / norm;
        qX = nx / norm;
        qY = ny / norm;
        qZ = nz / norm;
    }

    private static float applyDeadZone(float value) {
        return Math.abs(value) < DEAD_ZONE_DPS ? 0f : value;
    }

    private void writePacket(ByteBuffer packet, InetAddress destination,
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

        while (packet.position() < 45) packet.put((byte) 0);
        packet.put((byte) 0);

        DatagramPacket datagram = new DatagramPacket(
                packet.array(), packet.array().length,
                destination, TARGET_PORT);
        socket.send(datagram);
    }

    private static void closeReader(BufferedReader reader) {
        if (reader == null) return;
        try {
            reader.close();
        } catch (Exception ignored) {
        }
    }

    @Override
    public synchronized void stopReading() {
        running = false;

        destroyProcess(motionProcess);
        destroyProcess(accelProcess);

        if (discoveryThread != null) discoveryThread.interrupt();
        if (motionThread != null) motionThread.interrupt();
        if (accelThread != null) accelThread.interrupt();
        if (orientationThread != null) orientationThread.interrupt();

        motionProcess = null;
        accelProcess = null;
        status = "Parado";
    }

    private static void destroyProcess(Process process) {
        if (process == null) return;
        try {
            process.destroy();
            process.getInputStream().close();
        } catch (Exception ignored) {
        }
    }

    @Override
    public String getLatest() {
        return String.format(
                Locale.US,
                "RX=%d RY=%d RZ=%d | AX=%d AY=%d AZ=%d | "
                        + "QW=%.5f QX=%.5f QY=%.5f QZ=%.5f | %s",
                rx, ry, rz, ax, ay, az,
                qW, qX, qY, qZ, status);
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
