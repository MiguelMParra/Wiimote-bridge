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
