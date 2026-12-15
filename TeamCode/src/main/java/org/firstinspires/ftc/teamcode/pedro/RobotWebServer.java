package org.firstinspires.ftc.teamcode.pedro;
import fi.iki.elonen.NanoHTTPD;
import java.io.IOException;
public class RobotWebServer extends NanoHTTPD {
    private String liveData = "";

    public RobotWebServer(int port) throws IOException {
        super(port);
        start(NanoHTTPD.SOCKET_READ_TIMEOUT, false);
    }

    public void updateData(String newData) {
        this.liveData += newData;
    }

    @Override
    public Response serve(IHTTPSession session) {
        String html = "<html><body><h1>FTC Live Robot Data</h1><p>" + liveData + "</p></body></html>";
        return newFixedLengthResponse(html);
    }
}
