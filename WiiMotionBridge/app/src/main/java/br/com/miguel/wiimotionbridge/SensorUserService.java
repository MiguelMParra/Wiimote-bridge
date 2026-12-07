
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

    private Thread motionThread;
    private Thread accelThread;

    private volatile int rx = 0, ry = 0, rz = 0;
    private volatile int ax = 0, ay = 0, az = 0;

    private void updateDisplay() {
        latest =
            "MOTIONPLUS (event15)\n" +
            "RX: " + rx + "\n" +
            "RY: " + ry + "\n" +
            "RZ: " + rz + "\n\n" +
            "ACELERÔMETRO (event12)\n" +
            "AX: " + ax + "\n" +
            "AY: " + ay + "\n" +
            "AZ: " + az;
    }

    @Override
    public synchronized void startReading() {
        if (reading) return;

        reading = true;

        try {
            motionProcess = new ProcessBuilder(
                "/system/bin/getevent", "-lt",
                "/dev/input/event15"
            ).redirectErrorStream(true).start();

            accelProcess = new ProcessBuilder(
                "/system/bin/getevent", "-lt",
                "/dev/input/event12"
            ).redirectErrorStream(true).start();

            motionThread = new Thread(
                () -> readLoop(motionProcess, true),
                "WiiMotion-MotionPlus"
            );

            accelThread = new Thread(
                () -> readLoop(accelProcess, false),
                "WiiMotion-Accelerometer"
            );

            motionThread.start();
            accelThread.start();

            latest = "Lendo MotionPlus e acelerômetro...";

        } catch (Exception e) {
            stopReading();
            latest = "Erro ao iniciar sensores: " + e;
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
            if (reading) {
                latest += "\nErro: " + e.getMessage();
            }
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

        latest = "Leitura parada.";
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
