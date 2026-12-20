import com.fazecast.jSerialComm.SerialPort;
import com.fazecast.jSerialComm.SerialPortInvalidPortException;

import java.io.BufferedReader;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.concurrent.TimeUnit;

public class Ld19Reader {

    private static final int BAUD_RATE = 921600;
    private static final int PACKET_SIZE = 47;
    private static final byte HEADER_BYTE = 0x54;
    private static final byte VER_LEN_BYTE = 0x2C; // 12 Messpunkte pro Paket
    private static final int POINTS_PER_PACKET = 12;

    private static final int MIN_LENGTH_MM = 5;
    private static final int MIN_INTENSITY = 40; // 0 to 255 Intensity

    private static String PORT_NAME = "/dev/ttyUSB#";
    private SerialPort serialPort = null;

    // Zwischengespeicherte Konsolengröße für schnelles, flackerfreies Neuzeichnen
    private int cachedCols = 80;
    private int cachedRows = 24;
    private int lastRenderedWidth = -1;
    private int lastRenderedHeight = -1;
    private long lastSizeCheckMs = 0;

    public record LidarPoint(double angleDeg, int distanceMm, int intensity) {}

    // Opens the first of up to five candidate serial ports and starts reading.
    public boolean init() {

        for(int i = 0; i < 5; i++) {

            String port_name = PORT_NAME.replace("#", ""+i);
            this.serialPort = createPort(port_name);
            try {
                if (this.serialPort.openPort()) {
                    PORT_NAME = port_name;
                    break; // First working port found, so use this one
                }
            } catch (SerialPortInvalidPortException ignored) {}

        }

        if (!this.serialPort.isOpen()) {
            System.err.println("Konnte keinen Port öffnen! Terminating...");
            return false;
        }

        Runtime.getRuntime().addShutdownHook(new Thread(() -> {
            System.out.println("\nBeende und schließe Port: " + PORT_NAME);
            this.serialPort.closePort();
        }));

        System.out.println("Verbunden mit " + PORT_NAME + ". Lese Messwerte... (Strg+C zum Beenden)");
        return true;

    }

    // Creates and configures one serial port for reading at the lidar's baud rate.
    public SerialPort createPort(String port_name) {

        SerialPort port = SerialPort.getCommPort(port_name);
        port.setBaudRate(BAUD_RATE);
        port.setNumDataBits(8);
        port.setNumStopBits(SerialPort.ONE_STOP_BIT);
        port.setParity(SerialPort.NO_PARITY);
        port.setComPortTimeouts(SerialPort.TIMEOUT_READ_SEMI_BLOCKING, 100, 0);

        return port;

    }

    // Continuously reads the serial port, extracts full packets and feeds out valid points.
    public void startReadout() {

        // Ringpuffer bzw. dynamischer Puffer für eingehende Bytes
        List<Byte> buffer = new ArrayList<>(4096);
        byte[] readChunk = new byte[512];

        int dataFetches = 0;
        int ANALYSE_THRESHOLD = 360/POINTS_PER_PACKET+10;

        while (!Thread.currentThread().isInterrupted()) {
            //System.out.println(" ----- ");
            int bytesRead = this.serialPort.readBytes(readChunk, readChunk.length);
            if (bytesRead > 0) {
                for (int i = 0; i < bytesRead; i++) {
                    //System.out.printf("%02X ", readChunk[i] & 0xFF);
                    buffer.add(readChunk[i]);
                }
            }

            while (buffer.size() >= PACKET_SIZE) {
                if (buffer.get(0) != HEADER_BYTE) {
                    buffer.remove(0);
                    continue;
                }
                if (buffer.get(1) != VER_LEN_BYTE) {
                    buffer.remove(0);
                    continue;
                }

                byte[] packet = new byte[PACKET_SIZE];
                for (int i = 0; i < PACKET_SIZE; i++) {
                    packet[i] = buffer.get(i);
                }
                buffer.subList(0, PACKET_SIZE).clear();

                for (LidarPoint pt : parsePacket(packet)) {
                    if (pt.distanceMm() > 0) {
                        this.saveLidarPoint(pt);
                        //System.out.printf("Winkel: %6.2f° | Distanz: %5d mm | Intensität: %3d%n", pt.angleDeg(), pt.distanceMm(), pt.intensity());
                    }else {
                        //System.out.printf(" ?ERROR? Winkel: %6.2f° | Distanz: %5d mm | Intensität: %3d%n", pt.angleDeg(), pt.distanceMm(), pt.intensity());
                    }
                }
                dataFetches++;

                if(dataFetches >= ANALYSE_THRESHOLD) {
                    dataFetches = 0;
                    this.doDataDisplay();
                }
            }
        }
    }

    // Keeps the latest point for each angle so the radar shows a single value per direction.
    private HashMap<Integer, LidarPoint> dataPoints = new HashMap<>();

    // Stores a point, replacing any earlier entry at the same rounded angle (0..359).
    private void saveLidarPoint(LidarPoint pt) {
        int angle_int = Math.toIntExact(Math.round(pt.angleDeg())) % 360;
        this.dataPoints.put(angle_int, pt);
    }

    // Queries the current terminal dimensions at most once per second.
    private void updateTerminalSize() {
        long now = System.currentTimeMillis();
        if (now - this.lastSizeCheckMs < 1000) {
            return;
        }
        this.lastSizeCheckMs = now;

        try {
            Process p = new ProcessBuilder("sh", "-c", "stty size < /dev/tty")
                    .redirectError(ProcessBuilder.Redirect.DISCARD)
                    .start();
            try (BufferedReader reader = new BufferedReader(new InputStreamReader(p.getInputStream()))) {
                String line = reader.readLine();
                p.waitFor(200, TimeUnit.MILLISECONDS);
                if (line != null && !line.isBlank()) {
                    String[] parts = line.trim().split("\\s+");
                    if (parts.length == 2) {
                        int rows = Integer.parseInt(parts[0]);
                        int cols = Integer.parseInt(parts[1]);
                        if (rows >= 10 && cols >= 20) {
                            this.cachedRows = rows;
                            this.cachedCols = cols;
                            return;
                        }
                    }
                }
            }
        } catch (Exception ignored) {
            // Fallback auf Umgebungsvariablen / Standardwerte
        }

        try {
            String colsEnv = System.getenv("COLUMNS");
            String rowsEnv = System.getenv("LINES");
            if (colsEnv != null && rowsEnv != null) {
                int cols = Integer.parseInt(colsEnv.trim());
                int rows = Integer.parseInt(rowsEnv.trim());
                if (rows >= 10 && cols >= 20) {
                    this.cachedCols = cols;
                    this.cachedRows = rows;
                }
            }
        } catch (NumberFormatException ignored) {
        }
    }

    // Renders the collected points as a full-console ASCII radar surrounded by a '#' border.
    private void doDataDisplay() {
        if (this.dataPoints.isEmpty()) {
            return;
        }

        // Durchschnittliche Distanz aller Punkte als Referenzradius (maxLength) berechnen
        long sum = 0;
        for (LidarPoint pt : this.dataPoints.values()) {
            sum += pt.distanceMm();
        }
        int maxLength = (int) Math.round((double) sum / this.dataPoints.size());
        if (maxLength <= 0) {
            return;
        }

        this.updateTerminalSize();

        // 1 Zeichen/Zeile Puffer verhindert automatisches Umbrechen oder Scrollen am Terminal-Rand
        int width = Math.max(21, this.cachedCols - 1);
        int height = Math.max(11, this.cachedRows - 1);

        int centerX = width / 2;
        int centerY = height / 2;

        // Maximaler Radius innerhalb des '#'-Rahmens (Indizes 1 .. width-2 bzw. 1 .. height-2)
        double radiusX = Math.min(centerX - 1, (width - 2) - centerX);
        double radiusY = Math.min(centerY - 1, (height - 2) - centerY);

        double scaleX = radiusX / (double) maxLength;
        double scaleY = radiusY / (double) maxLength;

        char[][] display = new char[height][width];
        for (int y = 0; y < height; y++) {
            for (int x = 0; x < width; x++) {
                display[y][x] = ' ';
            }
        }

        // Messpunkte von Polar- (Winkel, Distanz) in Kartesische Koordinaten (X, Y) umrechnen
        for (LidarPoint pt : this.dataPoints.values()) {
            double rad = Math.toRadians(pt.angleDeg());

            // 0° zeigt nach oben (12 Uhr), Drehung im Uhrzeigersinn, skaliert auf volle Breite & Höhe
            int x = centerX + (int) Math.round((pt.distanceMm() * scaleX) * Math.sin(rad));
            int y = centerY - (int) Math.round((pt.distanceMm() * scaleY) * Math.cos(rad));

            if (x >= 1 && x < width - 1 && y >= 1 && y < height - 1) {
                display[y][x] = '*';
            }
        }

        // LiDAR selbst in der Mitte markieren
        display[centerY][centerX] = '+';

        // Rahmen aus '#' um den gesamten Anzeigebereich zeichnen
        for (int x = 0; x < width; x++) {
            display[0][x] = '#';
            display[height - 1][x] = '#';
        }
        for (int y = 0; y < height; y++) {
            display[y][0] = '#';
            display[y][width - 1] = '#';
        }

        // Status-Info direkt in den oberen Rahmen einbetten
        String header = String.format(" LiDAR Radar | Ø: %d mm | Punkte: %d | %dx%d ",
                maxLength, this.dataPoints.size(), width, height);
        int maxHeaderLen = width - 4;
        if (header.length() > maxHeaderLen) {
            header = header.substring(0, Math.max(0, maxHeaderLen));
        }
        for (int i = 0; i < header.length(); i++) {
            display[0][2 + i] = header.charAt(i);
        }

        // Alles in einem Rutsch ausgeben; Bildschirm nur komplett leeren, wenn sich die Größe geändert hat
        StringBuilder sb = new StringBuilder(width * height + 32);
        if (width != this.lastRenderedWidth || height != this.lastRenderedHeight) {
            sb.append("\033[H\033[2J");
            this.lastRenderedWidth = width;
            this.lastRenderedHeight = height;
        } else {
            sb.append("\033[H");
        }

        for (int y = 0; y < height; y++) {
            sb.append(display[y]);
            if (y < height - 1) {
                sb.append('\n');
            }
        }

        System.out.print(sb.toString());
        System.out.flush();
    }

    // Converts one raw 47-byte lidar packet into up to 12 (angle, distance, intensity) points.
    private List<LidarPoint> parsePacket(byte[] packet) {

        List<LidarPoint> points = new ArrayList<>(POINTS_PER_PACKET);
        if (packet.length != PACKET_SIZE || packet[0] != HEADER_BYTE || packet[1] != VER_LEN_BYTE) {
            return points;
        }

        // Little-Endian Werte auslesen (unsigned short -> int)
        int startRaw = Short.toUnsignedInt(ByteBuffer.wrap(packet, 4, 2).order(ByteOrder.LITTLE_ENDIAN).getShort());
        int endRaw = Short.toUnsignedInt(ByteBuffer.wrap(packet, 42, 2).order(ByteOrder.LITTLE_ENDIAN).getShort());

        double startAngle = startRaw / 100.0;
        double endAngle = endRaw / 100.0;

        // Überlauf von 360 Grad auf 0 Grad berücksichtigen
        double angleDiff = (endAngle - startAngle) % 360.0;
        if (angleDiff < 0) {
            angleDiff += 360.0;
        }
        double angleStep = angleDiff / (POINTS_PER_PACKET - 1);

        for (int i = 0; i < POINTS_PER_PACKET; i++) {
            int offset = 6 + (i * 3);
            int distanceMm = Short.toUnsignedInt(ByteBuffer.wrap(packet, offset, 2).order(ByteOrder.LITTLE_ENDIAN).getShort());
            int intensity = Byte.toUnsignedInt(packet[offset + 2]);

            double angleDeg = (startAngle + (i * angleStep)) % 360.0;

            if(distanceMm > MIN_LENGTH_MM && intensity > MIN_INTENSITY) {
                points.add(new LidarPoint(angleDeg, distanceMm, intensity));
            }
        }

        return points;
    }

}