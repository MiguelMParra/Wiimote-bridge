package br.com.miguel.wiimotionbridge;

import android.os.RemoteException;
import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

/** Runs as shell through Shizuku UserService and reads the Wii Remote MotionPlus event node. */
public class SensorUserService extends ISensorService.Stub {
    private static final Pattern AXIS = Pattern.compile("EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)");
    private volatile boolean reading = false;
    private volatile String latest = "Aguardando leitura dos sensores...";
    private Process process;
    private Thread worker;

    @Override
    public synchronized void startReading() {
        if (reading) return;
        try {
            process = new ProcessBuilder("/system/bin/getevent", "-lt", "/dev/input/event15")
                    .redirectErrorStream(true).start();
            reading = true;
            latest = "Leitura iniciada. Mova o Wii Remote.";
            worker = new Thread(() -> readLoop(), "WiiMotion-getevent");
            worker.start();
        } catch (Exception e) {
            reading = false;
            latest = "Falha ao iniciar getevent: " + e;
        }
    }

    private void readLoop() {
        int rx = 0, ry = 0, rz = 0;
        try (BufferedReader reader = new BufferedReader(new InputStreamReader(process.getInputStream()))) {
            String line;
            while (reading && (line = reader.readLine()) != null) {
                Matcher matcher = AXIS.matcher(line);
                if (!matcher.find()) continue;
                int value = (int) Long.parseLong(matcher.group(2), 16);
                switch (matcher.group(1)) {
                    case "RX": rx = value; break;
                    case "RY": ry = value; break;
                    case "RZ": rz = value; break;
                }
                latest = "RX: " + rx + "\nRY: " + ry + "\nRZ: " + rz;
            }
            if (reading) latest = "A leitura foi encerrada pelo sistema.";
        } catch (Exception e) {
            latest = "Erro durante a leitura: " + e;
        } finally {
            reading = false;
        }
    }

    @Override
    public synchronized void stopReading() {
        reading = false;
        if (process != null) {
            process.destroy();
            process = null;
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
