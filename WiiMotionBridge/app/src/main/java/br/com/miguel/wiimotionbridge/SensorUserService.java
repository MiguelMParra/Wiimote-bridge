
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

    private static final float FILTER_ALPHA = 0.25f;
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

        noiseX = noiseY = noiseZ = MIN_DEADZONE;

        filteredX = filteredY = filteredZ = 0;

        qW = 1;
        qX = qY = qZ = 0;

        calibrationDone = false;
        calibrationStartMs = 0;

        motionStatus = "Procurando controles...";
        udpStatus = "UDP: aguardando calibração";

        for (int i = 0; i < 3; i++) {
            calibrationSums[i] = 0;
            calibrationSquares[i] = 0;
            calibrationCounts[i] = 0;
        }

        discoveryThread = new Thread(this::discoverDevices);
        discoveryThread.start();

        orientationThread = new Thread(this::orientationLoop);
        orientationThread.start();
    }

    private void discoverDevices() {
        String motionPath = null;
        String accelPath = null;

        while (running && (motionPath == null || accelPath == null)) {

            if (motionPath == null) {
                motionPath = findDevice(
                        "Nintendo Wii Remote Motion Plus"
                );
            }

            if (accelPath == null) {
                accelPath = findDevice(
                        "Nintendo Wii Remote Accelerometer"
                );
            }

            if (motionPath == null || accelPath == null) {
                motionStatus = "Procurando MotionPlus e acelerômetro...";

                try {
                    Thread.sleep(1000);
                } catch (InterruptedException e) {
                    return;
                }
            }
        }

        if (!running) return;

        motionStatus = "Sensores encontrados";

        startMotionReader(motionPath);
        startAccelReader(accelPath);
    }

    private String findDevice(String expectedName) {
        Process process = null;

        try {
            process = new ProcessBuilder(
                    "/system/bin/getevent",
                    "-lp"
            ).redirectErrorStream(true).start();

            BufferedReader reader = new BufferedReader(
                    new InputStreamReader(process.getInputStream())
            );

            String currentPath = null;
            String line;

            Pattern devicePattern = Pattern.compile(
                    "add device \\d+:\\s*(/dev/input/event\\d+)"
            );

            while (running && (line = reader.readLine()) != null) {

                Matcher deviceMatcher = devicePattern.matcher(line);

                if (deviceMatcher.find()) {
                    currentPath = deviceMatcher.group(1);
                }

                if (line.contains("name:") &&
                        line.contains(expectedName) &&
                        currentPath != null) {

                    process.destroy();
                    return currentPath;
                }
            }

        } catch (Exception e) {
            // Tenta novamente
        } finally {
            if (process != null) {
                process.destroy();
            }
        }

        return null;
    }

    private void startMotionReader(String path) {
        motionThread = new Thread(() -> readLoop(path, true));
        motionThread.start();
    }

    private void startAccelReader(String path) {
        accelThread = new Thread(() -> readLoop(path, false));
        accelThread.start();
    }

    private void readLoop(String path, boolean isMotion) {
        Process process = null;

        try {
            process = new ProcessBuilder(
                    "/system/bin/getevent",
                    "-lt",
                    path
            ).redirectErrorStream(true).start();

            if (isMotion) {
                motionProcess = process;
                calibrationStartMs = SystemClock.elapsedRealtime();
                motionStatus = "Calibrando: mantenha parado";
            } else {
                accelProcess = process;
            }

            BufferedReader reader = new BufferedReader(
                    new InputStreamReader(process.getInputStream())
            );

            String line;

            while (running && (line = reader.readLine()) != null) {

                Matcher matcher = axisPattern.matcher(line);

                if (!matcher.find()) continue;

                String axis = matcher.group(1);
                String hexValue = matcher.group(2);

                int value;

                try {
                    value = (int) Long.parseLong(hexValue, 16);
                } catch (NumberFormatException e) {
                    continue;
                }

                if (isMotion) {
                    updateMotion(axis, value);
                } else {
                    updateAccel(axis, value);
                }
            }

        } catch (Exception e) {
            if (running) {
                motionStatus = "Erro ao ler sensor";
            }
        } finally {
            if (process != null) {
                process.destroy();
            }
        }
    }

    private synchronized void updateMotion(String axis, int value) {

        if (value < -AXIS_LIMIT || value > AXIS_LIMIT) {
            return;
        }

        int index;

        switch (axis) {
            case "RX":
                rx = value;
                index = 0;
                break;

            case "RY":
                ry = value;
                index = 1;
                break;

            case "RZ":
                rz = value;
                index = 2;
                break;

            default:
                return;
        }

        long now = SystemClock.elapsedRealtime();

        if (!calibrationDone) {

            calibrationSums[index] += value;
            calibrationSquares[index] += (double) value * value;
            calibrationCounts[index]++;

            if (now - calibrationStartMs >= CALIBRATION_TIME_MS) {
                finishCalibration();
            }

            return;
        }

        float corrected;

        switch (index) {
            case 0:
                corrected = value - biasX;
                filteredX = applyFilter(
                        corrected, filteredX, noiseX
                );
                break;

            case 1:
                corrected = value - biasY;
                filteredY = applyFilter(
                        corrected, filteredY, noiseY
                );
                break;

            case 2:
                corrected = value - biasZ;
                filteredZ = applyFilter(
                        corrected, filteredZ, noiseZ
                );
                break;
        }
    }

    private float applyFilter(
            float value,
            float previous,
            float noise
    ) {

        if (Math.abs(value) <= noise) {
            value = 0;
        }

        return previous + FILTER_ALPHA * (value - previous);
    }

    private void finishCalibration() {

        if (calibrationDone) return;

        float[] biases = new float[3];
        float[] noises = new float[3];

        for (int i = 0; i < 3; i++) {

            if (calibrationCounts[i] > 0) {

                double mean =
                        calibrationSums[i] / calibrationCounts[i];

                double meanSquare =
                        calibrationSquares[i] / calibrationCounts[i];

                double variance = Math.max(
                        0, meanSquare - mean * mean
                );

                double deviation = Math.sqrt(variance);

                biases[i] = (float) mean;

                noises[i] = Math.max(
                        MIN_DEADZONE,
                        Math.min(
                                MAX_DEADZONE,
                                (float) (deviation * NOISE_MULTIPLIER)
                        )
                );

            } else {
                biases[i] = 0;
                noises[i] = MIN_DEADZONE;
            }
        }

        biasX = biases[0];
        biasY = biases[1];
        biasZ = biases[2];

        noiseX = noises[0];
        noiseY = noises[1];
        noiseZ = noises[2];

        filteredX = 0;
        filteredY = 0;
        filteredZ = 0;

        qW = 1;
        qX = qY = qZ = 0;

        calibrationDone = true;
        motionStatus = "Calibração concluída";
    }

    private void updateAccel(String axis, int value) {

        switch (axis) {
            case "RX":
                ax = value;
                break;

            case "RY":
                ay = value;
                break;

            case "RZ":
                az = value;
                break;
        }
    }

    
private void orientationLoop() {

    DatagramSocket socket = null;

    try {
        socket = new DatagramSocket();
        InetAddress address = InetAddress.getByName(TARGET_IP);

        byte[] packetData = new byte[PACKET_SIZE];

        ByteBuffer buffer = ByteBuffer.wrap(packetData)
                .order(ByteOrder.LITTLE_ENDIAN);

        DatagramPacket packet = new DatagramPacket(
                packetData,
                packetData.length,
                address,
                TARGET_PORT
        );

        short sequence = 0;
        boolean orientationStarted = false;
        boolean gravityReferenceSet = false;

        long lastUpdateNs = 0;

        float w = 1f;
        float x = 0f;
        float y = 0f;
        float z = 0f;

        // Referência inicial da gravidade
        float gravityRefX = 0f;
        float gravityRefY = 0f;
        float gravityRefZ = 0f;

        final float ACCEL_CORRECTION = 2.0f;

        while (running) {

            if (!calibrationDone) {
                Thread.sleep(10);
                continue;
            }

            long now = SystemClock.elapsedRealtimeNanos();

            if (!orientationStarted) {
                lastUpdateNs = now;
                orientationStarted = true;
            } else {

                float dt = (now - lastUpdateNs) / 1_000_000_000f;
                lastUpdateNs = now;

                dt = Math.max(0f, Math.min(dt, 0.05f));

                // Giroscópio: mapeamento dos eixos
                float wx = (filteredY / GYRO_UNITS_PER_DPS) * DEG_TO_RAD;
                float wy = (filteredZ / GYRO_UNITS_PER_DPS) * DEG_TO_RAD;
                float wz = (filteredX / GYRO_UNITS_PER_DPS) * DEG_TO_RAD;

                // Acelerômetro no referencial do controle:
                // AZ = roll, AY = pitch, AX = eixo restante
                float accelX = az;
                float accelY = ay;
                float accelZ = ax;

                float accelMagnitude = (float) Math.sqrt(
                        accelX * accelX +
                        accelY * accelY +
                        accelZ * accelZ
                );

                if (accelMagnitude > 50f) {

                    float measuredX = accelX / accelMagnitude;
                    float measuredY = accelY / accelMagnitude;
                    float measuredZ = accelZ / accelMagnitude;

                    // Captura a gravidade na posição inicial
                    if (!gravityReferenceSet) {

                        gravityRefX = measuredX;
                        gravityRefY = measuredY;
                        gravityRefZ = measuredZ;

                        gravityReferenceSet = true;

                    } else {

                        // Gravidade prevista pelo quaternion atual
                        float predictedX =
                                (1f - 2f * (y * y + z * z)) * gravityRefX
                                + 2f * (x * y + w * z) * gravityRefY
                                + 2f * (x * z - w * y) * gravityRefZ;

                        float predictedY =
                                2f * (x * y - w * z) * gravityRefX
                                + (1f - 2f * (x * x + z * z)) * gravityRefY
                                + 2f * (y * z + w * x) * gravityRefZ;

                        float predictedZ =
                                2f * (x * z + w * y) * gravityRefX
                                + 2f * (y * z - w * x) * gravityRefY
                                + (1f - 2f * (x * x + y * y)) * gravityRefZ;

                        // Só corrige quando a aceleração está próxima
                        // da gravidade de referência
                        float magnitudeRatio = accelMagnitude /
                                Math.max(1f, 500f);

                        if (magnitudeRatio > 0.5f &&
                                magnitudeRatio < 1.5f) {

                            // Erro entre gravidade medida e prevista
                            float errorX =
                                    measuredY * predictedZ -
                                    measuredZ * predictedY;

                            float errorY =
                                    measuredZ * predictedX -
                                    measuredX * predictedZ;

                            float errorZ =
                                    measuredX * predictedY -
                                    measuredY * predictedX;

                            // Correção complementar do giroscópio
                            wx += ACCEL_CORRECTION * errorX;
                            wy += ACCEL_CORRECTION * errorY;
                            wz += ACCEL_CORRECTION * errorZ;
                        }
                    }
                }

                // Integração do quaternion
                float halfDt = 0.5f * dt;

                float oldW = w;
                float oldX = x;
                float oldY = y;
                float oldZ = z;

                w += (-oldX * wx - oldY * wy - oldZ * wz) * halfDt;

                x += (oldW * wx + oldY * wz - oldZ * wy) * halfDt;

                y += (oldW * wy + oldZ * wx - oldX * wz) * halfDt;

                z += (oldW * wz + oldX * wy - oldY * wx) * halfDt;

                // Normalização
                float norm = (float) Math.sqrt(
                        w * w + x * x + y * y + z * z
                );

                if (norm > 0.000001f) {
                    w /= norm;
                    x /= norm;
                    y /= norm;
                    z /= norm;
                }
            }

            qW = w;
            qX = x;
            qY = y;
            qZ = z;

            // Pacote KBQ1 de 46 bytes para o StormVR
            buffer.clear();

            buffer.putInt(PACKET_MAGIC);
            buffer.putShort(sequence++);
            buffer.putShort((short) 0);
            buffer.putShort((short) 2048);
            buffer.putShort((short) 2048);

            buffer.putFloat(w);
            buffer.putFloat(x);
            buffer.putFloat(y);
            buffer.putFloat(z);

            buffer.position(45);
            buffer.put((byte) 0);

            socket.send(packet);

            udpStatus = "UDP: enviando para StormVR";

            Thread.sleep(10);
        }

    } catch (InterruptedException e) {
        Thread.currentThread().interrupt();

    } catch (Exception e) {
        if (running) {
            udpStatus = "UDP: erro - " + e.getMessage();
        }

    } finally {
        if (socket != null) {
            socket.close();
        }
    }
}


    @Override
    public String getLatest() {

        String calibrationInfo;

        if (calibrationDone) {

            calibrationInfo = String.format(
                    Locale.US,

                    "BIAS RX: %.1f | RY: %.1f | RZ: %.1f\n" +
                    "RUIDO RX: %.1f | RY: %.1f | RZ: %.1f",

                    biasX, biasY, biasZ,
                    noiseX, noiseY, noiseZ
            );

        } else {
            calibrationInfo =
                    "CALIBRANDO... mantenha o controle parado";
        }

        return String.format(
                Locale.US,

                "STATUS: %s\n" +
                "%s\n\n" +

                "MOTIONPLUS (RAW)\n" +
                "RX: %d\n" +
                "RY: %d\n" +
                "RZ: %d\n\n" +

                "MOTIONPLUS (FILTRADO)\n" +
                "RX: %.2f\n" +
                "RY: %.2f\n" +
                "RZ: %.2f\n\n" +

                "ACELEROMETRO\n" +
                "AX: %d\n" +
                "AY: %d\n" +
                "AZ: %d\n\n" +

                "QUATERNION\n" +
                "W: %.4f\n" +
                "X: %.4f\n" +
                "Y: %.4f\n" +
                "Z: %.4f\n\n" +

                "%s",

                motionStatus,
                udpStatus,

                rx, ry, rz,

                filteredX, filteredY, filteredZ,

                ax, ay, az,

                qW, qX, qY, qZ,

                calibrationInfo
        );
    }

    @Override
    public synchronized void stopReading() {

        running = false;

        if (motionProcess != null) {
            motionProcess.destroy();
            motionProcess = null;
        }

        if (accelProcess != null) {
            accelProcess.destroy();
            accelProcess = null;
        }

        if (discoveryThread != null) {
            discoveryThread.interrupt();
            discoveryThread = null;
        }

        if (orientationThread != null) {
            orientationThread.interrupt();
            orientationThread = null;
        }

        motionStatus = "Leitura parada";
        udpStatus = "UDP: parado";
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
