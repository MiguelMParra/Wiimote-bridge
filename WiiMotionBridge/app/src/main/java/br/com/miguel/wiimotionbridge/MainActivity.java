package br.com.miguel.wiimotionbridge;

import android.app.Activity;
import android.os.Bundle;
import android.content.pm.PackageManager;
import android.graphics.Typeface;
import android.view.Gravity;
import android.view.View;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.util.Locale;
import java.util.regex.Matcher;
import java.util.regex.Pattern;

import rikka.shizuku.Shizuku;

public class MainActivity extends Activity {
    private static final int REQUEST_CODE = 731;
    private static final Pattern AXIS = Pattern.compile("EV_ABS\\s+ABS_(RX|RY|RZ)\\s+([0-9a-fA-F]+)");
    private TextView status;
    private TextView values;
    private Process sensorProcess;
    private volatile boolean reading = false;
    private volatile int rx, ry, rz;
    private final Shizuku.OnRequestPermissionResultListener permissionListener = (requestCode, grantResult) -> {
        if (requestCode == REQUEST_CODE) {
            runOnUiThread(() -> setStatus(grantResult == PackageManager.PERMISSION_GRANTED
                    ? "Permissão Shizuku concedida. Pode testar a leitura."
                    : "Permissão Shizuku negada."));
        }
    };

    @Override public void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        Shizuku.addRequestPermissionResultListener(permissionListener);
        buildUi();
        updateShizukuStatus();
    }

    private void buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setPadding(28, 36, 28, 28);
        root.setBackgroundColor(0xFFF4F7FA);

        TextView title = new TextView(this);
        title.setText("WiiMotion Bridge");
        title.setTextSize(26);
        title.setTypeface(null, Typeface.BOLD);
        title.setTextColor(0xFF102A43);
        root.addView(title);

        TextView intro = new TextView(this);
        intro.setText("Etapa 1 — teste de leitura do giroscópio MotionPlus.\nConecte o Wii Remote antes de iniciar.");
        intro.setTextSize(15);
        intro.setTextColor(0xFF334E68);
        intro.setPadding(0, 12, 0, 20);
        root.addView(intro);

        Button permission = new Button(this);
        permission.setText("Autorizar pelo Shizuku");
        permission.setOnClickListener(v -> requestShizukuPermission());
        root.addView(permission);

        Button start = new Button(this);
        start.setText("Iniciar leitura dos sensores");
        start.setOnClickListener(v -> startReading());
        root.addView(start);

        Button stop = new Button(this);
        stop.setText("Parar leitura");
        stop.setOnClickListener(v -> stopReading());
        root.addView(stop);

        status = new TextView(this);
        status.setTextSize(14);
        status.setTextColor(0xFF486581);
        status.setPadding(0, 18, 0, 18);
        root.addView(status);

        values = new TextView(this);
        values.setText("RX: —\nRY: —\nRZ: —");
        values.setTextSize(22);
        values.setTypeface(Typeface.MONOSPACE, Typeface.BOLD);
        values.setTextColor(0xFF102A43);
        values.setPadding(0, 20, 0, 20);
        root.addView(values);

        TextView note = new TextView(this);
        note.setText("Este primeiro teste só mostra os valores brutos. Ainda não envia comandos ao StormVR.");
        note.setTextSize(13);
        note.setTextColor(0xFF627D98);
        root.addView(note);

        ScrollView scroll = new ScrollView(this);
        scroll.addView(root);
        setContentView(scroll);
    }

    private void updateShizukuStatus() {
        if (!Shizuku.pingBinder()) {
            setStatus("Shizuku não está ativo. Inicie-o e volte aqui.");
        } else if (Shizuku.checkSelfPermission() == PackageManager.PERMISSION_GRANTED) {
            setStatus("Shizuku ativo e autorizado. UID: " + Shizuku.getUid());
        } else {
            setStatus("Shizuku ativo, mas falta autorizar este aplicativo.");
        }
    }

    private void requestShizukuPermission() {
        if (!Shizuku.pingBinder()) {
            setStatus("Shizuku não está ativo. Inicie-o primeiro.");
            return;
        }
        if (Shizuku.checkSelfPermission() == PackageManager.PERMISSION_GRANTED) {
            setStatus("Permissão já concedida. UID: " + Shizuku.getUid());
        } else {
            Shizuku.requestPermission(REQUEST_CODE);
        }
    }

    private void startReading() {
        if (reading) return;
        if (!Shizuku.pingBinder()) {
            setStatus("Shizuku não está ativo."); return;
        }
        if (Shizuku.checkSelfPermission() != PackageManager.PERMISSION_GRANTED) {
            setStatus("Toque primeiro em Autorizar pelo Shizuku."); return;
        }
        try {
            sensorProcess = Shizuku.newProcess(new String[]{"sh", "-c", "getevent -lt /dev/input/event15"}, null, null);
            reading = true;
            setStatus("Lendo /dev/input/event15 — mova o Wii Remote.");
            Thread worker = new Thread(() -> {
                try (BufferedReader reader = new BufferedReader(new InputStreamReader(sensorProcess.getInputStream()))) {
                    String line;
                    while (reading && (line = reader.readLine()) != null) {
                        Matcher m = AXIS.matcher(line);
                        if (m.find()) {
                            int value = (int) Long.parseLong(m.group(2), 16);
                            synchronized (this) {
                                switch (m.group(1)) {
                                    case "RX": rx = value; break;
                                    case "RY": ry = value; break;
                                    case "RZ": rz = value; break;
                                }
                            }
                            runOnUiThread(() -> values.setText(String.format(Locale.US,
                                    "RX: %d\nRY: %d\nRZ: %d", rx, ry, rz)));
                        }
                    }
                } catch (Exception e) {
                    runOnUiThread(() -> setStatus("Erro na leitura: " + e.getMessage()));
                }
                reading = false;
            }, "WiiMotionSensorReader");
            worker.start();
        } catch (Exception e) {
            reading = false;
            setStatus("Não foi possível iniciar getevent: " + e.getMessage());
        }
    }

    private void stopReading() {
        reading = false;
        if (sensorProcess != null) {
            sensorProcess.destroy();
            sensorProcess = null;
        }
        setStatus("Leitura parada.");
    }

    private void setStatus(String text) {
        if (status != null) status.setText(text);
    }

    @Override protected void onDestroy() {
        stopReading();
        Shizuku.removeRequestPermissionResultListener(permissionListener);
        super.onDestroy();
    }
}
