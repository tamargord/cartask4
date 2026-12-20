package io.github.tamargord.apex;

import java.io.*;
import java.net.*;
import java.nio.charset.StandardCharsets;
import java.util.*;

final class Discovery {
    static String remoteAddress(String number) {
        if (!number.matches("[0-9]{7}")) return null;
        int id = Integer.parseInt(number);
        if (id >= (1 << 22)) return null;
        return "100." + (64 + (id >> 16)) + "." + ((id >> 8) & 255) + "." + (id & 255) + ":8080";
    }

    static Map<String,String> find() throws IOException {
        Map<String,String> results = new LinkedHashMap<>();
        Set<InetAddress> targets = new HashSet<>();
        targets.add(InetAddress.getByName("255.255.255.255"));
        for (NetworkInterface net : Collections.list(NetworkInterface.getNetworkInterfaces())) {
            for (InterfaceAddress addr : net.getInterfaceAddresses()) {
                if (addr.getBroadcast() != null && addr.getAddress().isSiteLocalAddress())
                    targets.add(addr.getBroadcast());
            }
        }
        try (DatagramSocket socket = new DatagramSocket()) {
            socket.setBroadcast(true);
            socket.setSoTimeout(250);
            byte[] query = "APEX-RC-FIND-2".getBytes(StandardCharsets.US_ASCII);
            for (int round = 0; round < 3; round++) {
                for (InetAddress address : targets) {
                    try {
                        socket.send(new DatagramPacket(query, query.length, address, 38080));
                    } catch (IOException ignored) { }
                }
                long until = System.nanoTime() + 600000000L;
                while (System.nanoTime() < until) {
                    DatagramPacket reply = new DatagramPacket(new byte[64], 64);
                    try { socket.receive(reply); }
                    catch (SocketTimeoutException timeout) { continue; }
                    String msg = new String(reply.getData(), 0, reply.getLength(), StandardCharsets.US_ASCII);
                    if (reply.getPort() == 38080 && reply.getAddress().isSiteLocalAddress()
                            && msg.matches("APEX-RC-2 [0-9]{1,5} APEX-[A-F0-9]{6}")) {
                        results.put(msg.split(" ")[2], reply.getAddress().getHostAddress() + ":" + msg.split(" ")[1]);
                    }
                }
                if (!results.isEmpty()) break;
            }
        }
        return results;
    }

    static String pair(String host, String code) throws IOException {
        String base = "http://" + host + "/";
        HttpURLConnection conn = (HttpURLConnection) new URL(base + "pair").openConnection(Proxy.NO_PROXY);
        try {
            conn.setInstanceFollowRedirects(false);
            conn.setConnectTimeout(3000);
            conn.setReadTimeout(3000);
            conn.setRequestMethod("POST");
            conn.setRequestProperty("X-Pair-Code", code);
            if (conn.getResponseCode() == 403) return null;
            if (conn.getResponseCode() != 200 || conn.getContentLength() != 24) throw new IOException();
            byte[] key = new byte[24];
            try (DataInputStream in = new DataInputStream(conn.getInputStream())) {
                in.readFully(key);
            }
            String token = new String(key, StandardCharsets.US_ASCII);
            if (!token.matches("[a-zA-Z0-9_-]{24}")) throw new IOException();
            return base + "#" + token;
        } finally { conn.disconnect(); }
    }
}
