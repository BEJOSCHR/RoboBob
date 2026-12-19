


public class Main {

    private static Ld19Reader lidarReader;

    public static void main(String[] args) {

        System.out.println(" # STARTUP # ");

        lidarReader = new Ld19Reader();
        boolean initalised = lidarReader.init();
        if(initalised) {
            lidarReader.startReadout(); //Takes control over thread
        }else {
            System.out.println(" # STARTUP FAILURE # ");
        }

    }



}