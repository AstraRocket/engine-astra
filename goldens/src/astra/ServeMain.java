package astra;

import api.JsonLite;
import api.OpenRocketEngine;
import java.io.BufferedInputStream;
import java.io.BufferedOutputStream;
import java.io.DataInputStream;
import java.io.DataOutputStream;
import java.io.EOFException;
import java.io.IOException;
import java.lang.reflect.InvocationTargetException;
import java.lang.reflect.Method;
import java.net.InetAddress;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.List;
import java.util.Locale;

/**
 * engine-java's facade on the JVM, answering a host's calls over a socket, so the host's tests can drive OpenRocket as
 * desktop runs it. Nothing is substituted: the JVM's own math, engine-java's own facade.
 *
 * <p>Argument: the port on this machine the host listens on. Each request is a length and that many bytes of JSON,
 * {@code [method, [arguments]]}; a number JSON cannot write (NaN, an infinity, -0) comes as its text. Each answer is a
 * kind ('s' text, 'n' number, 'b' boolean, 'v' nothing, 'e' the exception thrown), a length and that many bytes. It ends
 * when the host closes the socket.
 */
public final class ServeMain {
    private ServeMain() {
    }

    public static void main(String[] args) throws IOException {
        // The answers' texts are the same whatever machine records them.
        Locale.setDefault(Locale.US);
        try (Socket socket = new Socket(InetAddress.getLoopbackAddress(), Integer.parseInt(args[0]))) {
            socket.setTcpNoDelay(true);
            DataInputStream in = new DataInputStream(new BufferedInputStream(socket.getInputStream()));
            DataOutputStream out = new DataOutputStream(new BufferedOutputStream(socket.getOutputStream()));
            while (true) {
                byte[] request;
                try {
                    request = in.readNBytes(in.readInt());
                } catch (EOFException closed) {
                    return;
                }
                answer(new String(request, StandardCharsets.UTF_8), out);
                out.flush();
            }
        }
    }

    private static void answer(String request, DataOutputStream out) throws IOException {
        char kind;
        String text;
        try {
            List<?> call = (List<?>) JsonLite.parse(request);
            Object result = invoke((String) call.get(0), (List<?>) call.get(1));
            kind = result == null ? 'v' : result instanceof String ? 's' : result instanceof Boolean ? 'b' : 'n';
            text = String.valueOf(result);
        } catch (InvocationTargetException e) {
            kind = 'e';
            // Its message alone, as the TeaVM builds throw it.
            String message = e.getCause().getMessage();
            text = message == null ? e.getCause().toString() : message;
        } catch (ReflectiveOperationException | RuntimeException e) {
            kind = 'e';
            text = "the bridge failed: " + e;
        }
        byte[] bytes = text.getBytes(StandardCharsets.UTF_8);
        out.writeByte(kind);
        out.writeInt(bytes.length);
        out.write(bytes);
    }

    private static Object invoke(String name, List<?> given) throws ReflectiveOperationException {
        for (Method method : OpenRocketEngine.class.getMethods()) {
            if (method.getName().equals(name) && method.getParameterCount() == given.size()) {
                Class<?>[] types = method.getParameterTypes();
                Object[] values = new Object[types.length];
                for (int i = 0; i < values.length; i++) {
                    values[i] = convert(given.get(i), types[i]);
                }
                return method.invoke(null, values);
            }
        }
        throw new NoSuchMethodException(name + " of " + given.size() + " arguments");
    }

    private static Object convert(Object v, Class<?> type) {
        if (type == double.class) {
            return number(v);
        }
        if (type == int.class) {
            return ((Number) v).intValue();
        }
        if (type == double[].class) {
            return ((List<?>) v).stream().mapToDouble(ServeMain::number).toArray();
        }
        return v;
    }

    private static double number(Object v) {
        return v instanceof String text ? Double.parseDouble(text) : ((Number) v).doubleValue();
    }
}
