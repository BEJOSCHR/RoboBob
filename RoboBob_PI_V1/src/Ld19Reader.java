import com.fazecast.jSerialComm.SerialPort;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;

public class Ld19Reader {

    private static final int BAUD_RATE = 921600;
    private static final int PACKET_SIZE = 47;
    private static final byte HEADER_BYTE = 0x54;
    private static final byte VER_LEN_BYTE = 0x2C; // 12 Messpunkte pro Paket
    private static final int POINTS_PER_PACKET = 12;

    private static final String PORT_NAME = "/dev/ttyUSB1";
    private SerialPort serialPort = null;

    public record LidarPoint(double angleDeg, int distanceMm, int intensity) {}

    public boolean init() {

        this.serialPort = SerialPort.getCommPort(PORT_NAME);
        this.serialPort.setBaudRate(BAUD_RATE);
        this.serialPort.setNumDataBits(8);
        this.serialPort.setNumStopBits(SerialPort.ONE_STOP_BIT);
        this.serialPort.setParity(SerialPort.NO_PARITY);
        this.serialPort.setComPortTimeouts(SerialPort.TIMEOUT_READ_SEMI_BLOCKING, 100, 0);

        if (!this.serialPort.openPort()) {
            System.err.println("Konnte Port nicht öffnen: " + PORT_NAME);
            return false;
        }

        Runtime.getRuntime().addShutdownHook(new Thread(() -> {
            System.out.println("\nBeende und schließe Port: " + PORT_NAME);
            this.serialPort.closePort();
        }));

        System.out.println("Verbunden mit " + PORT_NAME + ". Lese Messwerte... (Strg+C zum Beenden)");
        return true;

    }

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
                    this.doDataAnalysation();
                }
            }
        }
    }

    private HashMap<Integer, LidarPoint> dataPoints = new HashMap<>();

    private void saveLidarPoint(LidarPoint pt) {

        int angle_int = Math.toIntExact(Math.round(pt.angleDeg));
        if(this.dataPoints.containsKey(angle_int)) {
            this.dataPoints.replace(angle_int, pt);
        }
        this.dataPoints.put(angle_int, pt);

    }

    private void doDataAnalysation() {

        System.out.println("DOING ANALYSATION");

        for(int angle = 0 ; angle < 360 ; angle++) {
            int distance = 0, intensity = 0;
            if(this.dataPoints.containsKey(angle)) {
                LidarPoint pt = this.dataPoints.get(angle);
                distance = pt.distanceMm;
                intensity = pt.intensity;
            }
            System.out.println(angle + " | " + distance + " mm    (Intensity: " + intensity + ")");
        }

        /*try {
            Thread.sleep(2000);
        } catch (InterruptedException e) {
            System.out.println(" > Sleep failure...");
        }*/

    }

    private List<LidarPoint> parsePacket(byte[] packet) {

        List<LidarPoint> points = new ArrayList<>(POINTS_PER_PACKET);
        if (packet.length != PACKET_SIZE || packet[0] != HEADER_BYTE || packet[1] != VER_LEN_BYTE) {
            return points;
        }

        // Little-Endian Werte auslesen (unsigned short -> int)
        int startRaw = Short.toUnsignedInt(
                ByteBuffer.wrap(packet, 4, 2).order(ByteOrder.LITTLE_ENDIAN).getShort()
        );
        int endRaw = Short.toUnsignedInt(
                ByteBuffer.wrap(packet, 42, 2).order(ByteOrder.LITTLE_ENDIAN).getShort()
        );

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
            int distanceMm = Short.toUnsignedInt(
                    ByteBuffer.wrap(packet, offset, 2).order(ByteOrder.LITTLE_ENDIAN).getShort()
            );
            int intensity = Byte.toUnsignedInt(packet[offset + 2]);

            double angleDeg = (startAngle + (i * angleStep)) % 360.0;
            points.add(new LidarPoint(angleDeg, distanceMm, intensity));
        }

        return points;
    }

}