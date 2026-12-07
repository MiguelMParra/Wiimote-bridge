
package br.com.miguel.wiimotionbridge;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

public class SensorUserService extends ISensorService.Stub {

    private static final Pattern AXIS = Pattern.compile(
        "EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)"
    );

    private volatile boolean reading = false;
    private volatile String latest = "Aguardando sensores...";

    private Process motionProcess;
    private Process accelProcess;

    private volatile int rx, ry, rz;
    private volatile int ax, ay, az;

    private final int[] min = {Integer.MAX_VALUE, Integer.MAX_VALUE, Integer.MAX_VALUE};
    private final int[] max = {Integer.MIN_VALUE, Integer.MIN_VALUE, Integer.MIN_VALUE};

    private String findDevice(String expectedName) throws Exception {
        Process p = new ProcessBuilder(
            "/system/bin/getevent", "-lp"
        ).redirectErrorStream(true).start();

        BufferedReader reader = new BufferedReader(
            new InputStreamReader(p.getInputStream())
        );

        String line;
        String currentPath = null;

        while ((line = reader.readLine()) != null) {
            if (line.startsWith("add device")) {
                currentPath = line.substring(
                    line.indexOf(":") + 2
                ).trim();
            }

            if (line.contains("name:") && line.contains(expectedName)) {
                reader.close();
                p.destroy();
                return currentPath;
            }
        }

        reader.close();
        p.destroy();
        return null;
    }

    private void resetCalibration() {
        synchronized (min) {
            for (int i = 0; i < 3; i++) {
                min[i] = Integer.MAX_VALUE;
                max[i] = Integer.MIN_VALUE;
            }
        }
    }

    private void updateCalibration(String axis, int value) {
        int index = axis.equals("RX") ? 0 : axis.equals("RY") ? 1 : 2;

        synchronized (min) {
            if (value < min[index]) min[index] = value;
            if (value > max[index]) max[index] = value;
        }
    }

    private String calibrationText() {
        synchronized (min) {
            String[] names = {"RX", "RY", "RZ"};
            StringBuilder result = new StringBuilder();

            for (int i = 0; i < 3; i++) {
                result.append(names[i])
                    .append(": mínimo ")
                    .append(min[i] == Integer.MAX_VALUE ? "--" : min[i])
                    .append(" | máximo ")
                    .append(max[i] == Integer.MIN_VALUE ? "--" : max[i])
                    .append("\n");
            }

            return result.toString();
        }
    }

    private void updateDisplay() {
        latest =
            "MOTIONPLUS\n" +
            "RX: " + rx + "\n" +
            "RY: " + ry + "\n" +
            "RZ: " + rz + "\n\n" +
            "ACELERÔMETRO\n" +
            "AX: " + ax + "\n" +
            "AY: " + ay + "\n" +
            "AZ: " + az + "\n\n" +
            "CALIBRAÇÃO MOTIONPLUS\n" +
            calibrationText();
    }

    @Override
    public synchronized void startReading() {
        if (reading) return;

        try {
            resetCalibration();

            String motion = findDevice(
                "Nintendo Wii Remote Motion Plus"
            );

            String accel = findDevice(
                "Nintendo Wii Remote Accelerometer"
            );

            if (motion == null || accel == null) {
                latest = "Sensores não encontrados.\nMotionPlus: "
                    + motion + "\nAcelerômetro: " + accel;
                return;
            }

            motionProcess = new ProcessBuilder(
                "/system/bin/getevent", "-lt", motion
            ).redirectErrorStream(true).start();

            accelProcess = new ProcessBuilder(
                "/system/bin/getevent", "-lt", accel
            ).redirectErrorStream(true).start();

            reading = true;

            latest = "Sensores encontrados!\nMotionPlus: "
                + motion + "\nAcelerômetro: " + accel;

            Thread motionThread = new Thread(
                () -> readLoop(motionProcess, true)
            );

            Thread accelThread = new Thread(
                () -> readLoop(accelProcess, false)
            );

            motionThread.start();
            accelThread.start();

        } catch (Exception e) {
            stopReading();
            latest = "Erro: " + e;
        }
    }

    private void readLoop(Process process, boolean isMotion) {
        try (BufferedReader reader = new BufferedReader(
            new InputStreamReader(process.getInputStream())
        )) {
            String line;

            while (reading && (line = reader.readLine()) != null) {
                Matcher matcher = AXIS.matcher(line);

                if (!matcher.find()) continue;

                int value = (int) Long.parseLong(
                    matcher.group(2), 16
                );

                String axis = matcher.group(1);

                if (isMotion) {
                    switch (axis) {
                        case "RX": rx = value; break;
                        case "RY": ry = value; break;
                        case "RZ": rz = value; break;
                    }

                    updateCalibration(axis, value);

                } else {
                    switch (axis) {
                        case "RX": ax = value; break;
                        case "RY": ay = value; break;
                        case "RZ": az = value; break;
                    }
                }

                updateDisplay();
            }

        } catch (Exception e) {
            if (reading) latest += "\nErro: " + e.getMessage();
        }
    }

    @Override
    public synchronized void stopReading() {
        reading = false;

        if (motionProcess != null) {
            motionProcess.destroy();
            motionProcess = null;
        }

        if (accelProcess != null) {
            accelProcess.destroy();
            accelProcess = null;
        }

        latest = "Leitura parada.\n\nCALIBRAÇÃO MOTIONPLUS\n"
            + calibrationText();
    }

    @Override
    public String getLatest() {
        return latest;
    }

    @Override
    public void destroy() {
        stopReading();
        System.exit(0);
    }

    @Override
    public void exit() {
        destroy();
    }
}
