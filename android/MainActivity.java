package io.github.tamargord.apex;

import android.app.Activity;
import android.os.Bundle;
import android.view.*;
import android.webkit.*;
import android.widget.*;
import java.net.URI;

public class MainActivity extends Activity {
    private WebView dashboard;
    private LinearLayout root;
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
        connectScreen();
    }

    private void connectScreen() {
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
        help.setText("\nJoin the laptop's private Wi-Fi and start the APEX server. Check the laptop address before pairing.\n");
        help.setTextSize(17);
        form.addView(help);
        TextView status = new TextView(this);
        status.setTextColor(0xffc7fa55);
        form.addView(status);
        EditText host = new EditText(this);
        host.setSingleLine(true);
        host.setInputType(android.text.InputType.TYPE_CLASS_TEXT | android.text.InputType.TYPE_TEXT_VARIATION_URI);
        host.setHint("Laptop IP address");
        form.addView(host);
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
        form.addView(search);
        search.setOnClickListener(v -> {
            status.setText("Looking for APEX on Wi-Fi...");
            search.setEnabled(false);
            connect.setEnabled(false);
            host.setEnabled(false);
            host.setText("");
            new Thread(() -> {
                java.util.Set<String> found = new java.util.LinkedHashSet<>();
                try { found.addAll(Discovery.find()); }
                catch (java.io.IOException | SecurityException ignored) { }
                runOnUiThread(() -> {
                    if (isDestroyed() || isFinishing()) return;
                    search.setEnabled(true);
                    connect.setEnabled(true);
                    host.setEnabled(true);
                    if (found.size() == 1) {
                        host.setText(found.iterator().next());
                        status.setText("Laptop found. Enter the code below.");
                        pin.requestFocus();
                    } else if (found.isEmpty()) {
                        status.setText("No laptop found. Retry or type its Wi-Fi IP below.");
                    } else {
                        status.setText("Select your laptop");
                        String[] options = found.toArray(new String[0]);
                        new android.app.AlertDialog.Builder(this).setTitle("Select your laptop")
                            .setItems(options, (dialog, i) -> host.setText(options[i])).show();
                    }
                });
            }).start();
        });
        connect.setOnClickListener(v -> {
            String input = host.getText().toString().trim();
            String address = input.contains(":") ? input : input + ":8080";
            String code = pin.getText().toString();
            if (!valid("http://" + address + "/#000000000000000000000000")) {
                host.setError("Enter a private Wi-Fi IP address.");
                return;
            }
            if (!code.matches("[0-9]{6}")) {
                pin.setError("Enter six digits.");
                return;
            }
            connect.setEnabled(false);
            search.setEnabled(false);
            status.setText("Connecting...");
            new Thread(() -> {
                try {
                    String result = Discovery.pair(address, code);
                    runOnUiThread(() -> {
                        if (isDestroyed() || isFinishing()) return;
                        if (result != null && valid(result)) open(result);
                        else status.setText("Check the code. After 5 failed attempts wait one minute.");
                    });
                } catch (java.io.IOException | SecurityException error) {
                    runOnUiThread(() -> status.setText("Check the Wi-Fi address and restart the laptop server."));
                } finally {
                    runOnUiThread(() -> {
                        connect.setEnabled(true);
                        search.setEnabled(true);
                    });
                }
            }).start();
        });
        search.performClick();
    }
    static boolean valid(String value) {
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
            return local && uri.getPort() > 0 && uri.getPort() <= 65535 &&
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
