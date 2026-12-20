package io.github.tamargord.apex;

import android.app.Activity;
import android.os.Bundle;
import android.view.*;
import android.webkit.*;
import android.widget.*;
import java.net.URI;
import android.net.nsd.*;
import java.util.concurrent.*;

public class MainActivity extends Activity {
    private WebView dashboard;
    private LinearLayout root;
    private boolean remote;
    private int screen;
    private int dp(int x) { return Math.round(x * getResources().getDisplayMetrics().density); }

    @Override public void onCreate(Bundle state) {
        super.onCreate(state);
        root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(0xff101315);
        root.setOnApplyWindowInsetsListener((view, insets) -> {
            view.setPadding(insets.getSystemWindowInsetLeft(), insets.getSystemWindowInsetTop(),
                    insets.getSystemWindowInsetRight(), insets.getSystemWindowInsetBottom());
            return insets;
        });
        setContentView(root);
        remote = getPreferences(MODE_PRIVATE).getBoolean("remote", false);
        connectScreen();
    }

    private void connectScreen() {
        int current = ++screen;
        root.removeAllViews();
        if (dashboard != null) {
            dashboard.destroy();
            dashboard = null;
        }
        ScrollView scroll = new ScrollView(this);
        root.addView(scroll);
        LinearLayout form = new LinearLayout(this);
        form.setOrientation(LinearLayout.VERTICAL);
        form.setPadding(dp(24), dp(44), dp(24), dp(24));
        scroll.addView(form);
        TextView title = new TextView(this);
        title.setText("///  APEX RC");
        title.setTextSize(30);
        title.setTextColor(0xffc7fa55);
        form.addView(title);
        TextView help = new TextView(this);
        Button toggle = new Button(this);
        toggle.setText(remote ? "Switch to nearby Wi-Fi" : "Use mobile data / different Wi-Fi");
        toggle.setOnClickListener(v -> {
            remote = !remote;
            connectScreen();
        });
        form.addView(toggle);
        help.setText(remote ? "\nRemote · Tailscale\n\nConnect Tailscale on both devices and run Start APEX Remote on the laptop. Enter its device number and pairing code.\n" :
                "\nJoin the laptop's private Wi-Fi and start the APEX server. Match the dashboard name and enter its code.\n");
        help.setTextSize(17);
        form.addView(help);
        TextView status = new TextView(this);
        status.setTextColor(0xffc7fa55);
        form.addView(status);
        String[] selected = new String[1];
        EditText number = new EditText(this);
        number.setHint("7-digit device number");
        number.setInputType(android.text.InputType.TYPE_CLASS_NUMBER);
        number.setFilters(new android.text.InputFilter[]{new android.text.InputFilter.LengthFilter(7)});
        number.setText(getPreferences(MODE_PRIVATE).getString("device", ""));
        if (remote) form.addView(number);
        EditText pin = new EditText(this);
        pin.setHint("6-digit laptop code");
        pin.setInputType(android.text.InputType.TYPE_CLASS_NUMBER);
        pin.setFilters(new android.text.InputFilter[]{new android.text.InputFilter.LengthFilter(6)});
        form.addView(pin);
        Button connect = new Button(this);
        connect.setText("Connect");
        connect.setBackgroundColor(0xffc7fa55);
        connect.setTextColor(0xff101315);
        form.addView(connect);
        Button search = new Button(this);
        search.setText("Search again");
        if (!remote) form.addView(search);
        search.setOnClickListener(v -> {
            status.setText("Looking for APEX on Wi-Fi...");
            search.setEnabled(false);
            connect.setEnabled(false);
            selected[0] = null;
            new Thread(() -> {
                java.util.Map<String,String> found = new java.util.LinkedHashMap<>();
                try { found.putAll(Discovery.find()); }
                catch (java.io.IOException | SecurityException ignored) { }
                if (found.isEmpty()) {
                    runOnUiThread(() -> status.setText("Checking for nearby dashboards..."));
                    try { findNearby(found); }
                    catch (InterruptedException e) { return; }
                    catch (RuntimeException ignored) { }
                }
                runOnUiThread(() -> {
                    if (current != screen || isDestroyed() || isFinishing()) return;
                    search.setEnabled(true);
                    String[] names = found.keySet().toArray(new String[0]);
                    if (names.length == 0) {
                        status.setText("No dashboard found. Check that the server is running and both devices share a private Wi-Fi network. Tap Search again.");
                        return;
                    }
                    android.content.DialogInterface.OnClickListener choose = (dialog, i) -> {
                        selected[0] = found.get(names[i]);
                        status.setText(names[i] + " found");
                        connect.setEnabled(true);
                        pin.requestFocus();
                    };
                    if (names.length == 1) choose.onClick(null, 0);
                    else {
                        status.setText("Select your dashboard");
                        new android.app.AlertDialog.Builder(this).setTitle("Select your dashboard")
                            .setItems(names, choose).show();
                    }
                });
            }).start();
        });
        connect.setOnClickListener(v -> {
            String device = number.getText().toString();
            String address = remote ? Discovery.remoteAddress(device) : selected[0];
            if (remote && address == null) {
                number.setError("Check the seven digits shown on the laptop.");
                return;
            }
            if (remote && !vpnConnected()) {
                status.setText("Connect Tailscale on this phone first.");
                return;
            }
            String code = pin.getText().toString();
            if (address == null || !valid("http://" + address + "/#000000000000000000000000")) {
                status.setText("Dashboard unavailable. Tap Search again.");
                return;
            }
            if (!code.matches("[0-9]{6}")) {
                pin.setError("Enter six digits.");
                return;
            }
            connect.setEnabled(false);
            search.setEnabled(false);
            status.setText("Connecting...");
            toggle.setEnabled(false);
            number.setEnabled(false);
            new Thread(() -> {
                try {
                    String result = Discovery.pair(address, code);
                    runOnUiThread(() -> {
                        if (current != screen || isDestroyed() || isFinishing()) return;
                        if (result != null && valid(result)) {
                            getPreferences(MODE_PRIVATE).edit().putBoolean("remote", remote)
                                .putString("device", device).apply();
                            open(result);
                        }
                        else status.setText("Check the code. After 5 failed attempts wait one minute.");
                    });
                } catch (java.io.IOException | SecurityException error) {
                    runOnUiThread(() -> status.setText(remote ?
                        "Check Tailscale on both devices, the device number and the remote server." :
                        "Check Wi-Fi and tap Search again."));
                } finally {
                    runOnUiThread(() -> {
                        connect.setEnabled(true);
                        search.setEnabled(true);
                        toggle.setEnabled(true);
                        number.setEnabled(true);
                    });
                }
            }).start();
        });
        if (!remote) search.performClick();
    }

    private boolean vpnConnected() {
        android.net.ConnectivityManager cm = getSystemService(android.net.ConnectivityManager.class);
        android.net.Network active = cm.getActiveNetwork();
        if (active == null) return false;
        android.net.NetworkCapabilities caps = cm.getNetworkCapabilities(active);
        if (caps == null || !caps.hasTransport(android.net.NetworkCapabilities.TRANSPORT_VPN)) return false;
        android.net.LinkProperties links = cm.getLinkProperties(active);
        if (links == null) return false;
        for (android.net.LinkAddress link : links.getLinkAddresses()) {
            byte[] ip = link.getAddress().getAddress();
            if (ip.length == 4 && ip[0] == 100 && (ip[1] & 0xc0) == 64) return true;
        }
        return false;
    }
    // Android serializes service resolution on older phones. Run off the UI thread.
    private void findNearby(java.util.Map<String,String> found) throws InterruptedException {
        NsdManager nsd = getSystemService(NsdManager.class);
        BlockingQueue<NsdServiceInfo> pending = new LinkedBlockingQueue<>(32);
        NsdManager.DiscoveryListener listener = new NsdManager.DiscoveryListener() {
            public void onServiceFound(NsdServiceInfo info) {
                if (info.getServiceName().matches("APEX-[A-F0-9]{6}")) pending.offer(info);
            }
            public void onDiscoveryStarted(String type) {}
            public void onDiscoveryStopped(String type) {}
            public void onServiceLost(NsdServiceInfo info) {}
            public void onStartDiscoveryFailed(String type, int error) {}
            public void onStopDiscoveryFailed(String type, int error) {}
        };
        nsd.discoverServices("_apexrc._tcp.", NsdManager.PROTOCOL_DNS_SD, listener);
        try {
            long deadline = android.os.SystemClock.elapsedRealtime() + 4500;
            while (android.os.SystemClock.elapsedRealtime() < deadline) {
                NsdServiceInfo service = pending.poll(500, TimeUnit.MILLISECONDS);
                if (service == null) {
                    if (!found.isEmpty()) break;
                    continue;
                }
                BlockingQueue<String> result = new LinkedBlockingQueue<>(1);
                nsd.resolveService(service, new NsdManager.ResolveListener() {
                    public void onResolveFailed(NsdServiceInfo info, int error) { result.offer(""); }
                    public void onServiceResolved(NsdServiceInfo info) {
                        java.net.InetAddress ip = info.getHost();
                        result.offer(ip instanceof java.net.Inet4Address && ip.isSiteLocalAddress()
                            ? ip.getHostAddress() + ":" + info.getPort() : "");
                    }
                });
                String endpoint = result.poll(2, TimeUnit.SECONDS);
                if (endpoint != null && !endpoint.isEmpty()) found.put(service.getServiceName(), endpoint);
            }
        } finally {
            nsd.stopServiceDiscovery(listener);
        }
    }
    private boolean valid(String value) {
        try {
            URI uri = URI.create(value);
            String host = uri.getHost();
            if (host == null || !host.matches("[0-9]+([.][0-9]+){3}")) return false;
            String[] parts = host.split("[.]");
            for (String part : parts)
                if (Integer.parseInt(part) > 255 || (part.length() > 1 && part.startsWith("0"))) return false;
            int second = Integer.parseInt(parts[1]);
            boolean local = host.startsWith("10.") || host.startsWith("192.168.") ||
                    (host.startsWith("172.") && second >= 16 && second <= 31);
            boolean allowed = remote ? host.startsWith("100.") && second >= 64 && second <= 127 : local;
            return allowed && uri.getPort() > 0 && uri.getPort() <= 65535 &&
                    value.matches("http://[0-9.]+:[0-9]+/#[a-zA-Z0-9_-]{24}");
        } catch (IllegalArgumentException e) { return false; }
    }

    private void open(String url) {
        root.removeAllViews();
        dashboard = new WebView(this);
        root.addView(dashboard, -1, -1);
        WebSettings settings = dashboard.getSettings();
        settings.setAllowFileAccess(false);
        settings.setAllowContentAccess(false);
        settings.setJavaScriptEnabled(true);
        settings.setCacheMode(WebSettings.LOAD_NO_CACHE);
        dashboard.setWebChromeClient(new WebChromeClient());
        final String origin = url.substring(0, url.indexOf('#'));
        dashboard.setWebViewClient(new WebViewClient() {
            @Override public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
                return true;
            }
            @Override public WebResourceResponse shouldInterceptRequest(WebView view, WebResourceRequest request) {
                String target = request.getUrl().toString();
                if (target.startsWith(origin) || target.startsWith("data:image/")) return null;
                return new WebResourceResponse("text/plain", "UTF-8", null);
            }
            @Override public void onReceivedError(WebView view, WebResourceRequest request, WebResourceError error) {
                if (request.isForMainFrame()) {
                    Toast.makeText(MainActivity.this, "Check Wi-Fi and the laptop server.", Toast.LENGTH_LONG).show();
                    connectScreen();
                }
            }
        });
        dashboard.loadUrl(url);
    }

    @Override public void onBackPressed() {
        if (dashboard == null) super.onBackPressed();
        else connectScreen();
    }
    @Override protected void onPause() {
        if (dashboard != null) dashboard.onPause();
        super.onPause();
    }
    @Override protected void onResume() {
        super.onResume();
        if (dashboard != null) dashboard.onResume();
    }
}
