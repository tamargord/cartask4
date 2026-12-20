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
        help.setText("\nConnect to your laptop\n\nJoin the same private Wi-Fi and start the APEX server. Paste the full link printed on your laptop, including the # key.\n");
        help.setTextSize(17);
        form.addView(help);
        EditText link = new EditText(this);
        link.setSingleLine(true);
        link.setInputType(android.text.InputType.TYPE_CLASS_TEXT | android.text.InputType.TYPE_TEXT_VARIATION_URI);
        link.setHint("http://192.168...:8080/#...");
        form.addView(link);
        Button connect = new Button(this);
        connect.setText("Open dashboard");
        connect.setBackgroundColor(0xffc7fa55);
        connect.setTextColor(0xff101315);
        form.addView(connect);
        connect.setOnClickListener(v -> {
            String value = link.getText().toString().trim();
            if (valid(value)) open(value);
            else link.setError("Enter the full private Wi-Fi link from your laptop.");
        });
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
