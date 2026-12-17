package dev.irmsk.paceforge;

import android.app.Activity;
import android.content.Intent;
import android.graphics.Color;
import android.net.Uri;
import android.os.Build;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.View;
import android.view.ViewGroup;
import android.webkit.JavascriptInterface;
import android.webkit.WebResourceRequest;
import android.webkit.WebSettings;
import android.webkit.WebView;
import android.webkit.WebViewClient;
import android.widget.LinearLayout;
import android.widget.TextView;

import java.io.File;
import java.io.IOException;
import java.net.InetSocketAddress;
import java.net.ServerSocket;
import java.net.Socket;

/** 唯一的活动：起本地服务，等端口通了把控制台塞进 WebView。 */
public final class MainActivity extends Activity {
    private WebView web;
    private TextView status;
    private int port;
    private final Handler ui = new Handler(Looper.getMainLooper());

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        // 控制台是长时间盯着的页面，别让屏幕自己灭。
        getWindow().addFlags(android.view.WindowManager.LayoutParams.FLAG_KEEP_SCREEN_ON);
        port = pickFreePort();
        buildUi();
        startForegroundService(new Intent(this, ServerService.class)
                .putExtra(ServerService.EXTRA_PORT, port));
        waitForServer();
    }

    private void buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        status = new TextView(this);
        status.setText("正在启动本地服务 127.0.0.1:" + port + " …");
        status.setPadding(48, 48, 48, 48);
        web = new WebView(this);
        web.setVisibility(View.GONE);
        WebSettings settings = web.getSettings();
        settings.setJavaScriptEnabled(true);
        settings.setDomStorageEnabled(true);
        settings.setDatabaseEnabled(true);
        settings.setAllowFileAccess(false);
        // 页面换肤时通过 pfShell.setTheme 同步系统栏，别让顶部留一条对不上的色带。
        web.addJavascriptInterface(new ShellBridge(), "pfShell");
        web.setWebViewClient(
                new WebViewClient() {
                    @Override
                    public boolean shouldOverrideUrlLoading(WebView view, WebResourceRequest request) {
                        Uri uri = request.getUrl();
                        String host = uri.getHost();
                        if (host == null || "127.0.0.1".equals(host) || "localhost".equals(host)) {
                            return false;
                        }
                        // 页脚的作者/项目链接走系统浏览器，不能把控制台顶掉。
                        openExternal(uri);
                        return true;
                    }
                });
        root.addView(status, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        root.addView(web, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.MATCH_PARENT));
        setContentView(root);
    }

    private void waitForServer() {
        new Thread(() -> {
            boolean up = false;
            for (int i = 0; i < 240 && !up; i++) {
                try (Socket probe = new Socket()) {
                    probe.connect(new InetSocketAddress("127.0.0.1", port), 300);
                    up = true;
                } catch (IOException notYet) {
                    try {
                        Thread.sleep(500);
                    } catch (InterruptedException stop) {
                        return;
                    }
                }
            }
            boolean ready = up;
            ui.post(() -> {
                if (ready) {
                    status.setVisibility(View.GONE);
                    web.setVisibility(View.VISIBLE);
                    web.loadUrl("http://127.0.0.1:" + port + "/");
                } else {
                    status.setText("本地服务没起来。日志："
                            + new File(getFilesDir(), "server.log").getAbsolutePath()
                            + "\n\n" + readTail(new File(getFilesDir(), "server.log"), 4000));
                }
            });
        }, "server-probe").start();
    }

    /** 页脚外链：交给系统浏览器，失败就算了，不能崩控制台。 */
    private void openExternal(Uri uri) {
        try {
            startActivity(new Intent(Intent.ACTION_VIEW, uri));
        } catch (Exception ignored) {
            // 设备上没有浏览器时保持页面不动。
        }
    }

    /** 页面主题变化时同步系统栏底色与图标明暗（浅色主题用深色图标）。 */
    private void applyBars(boolean dark) {
        getWindow().setStatusBarColor(Color.parseColor(dark ? "#080B14" : "#F3F5FC"));
        getWindow().setNavigationBarColor(Color.parseColor(dark ? "#080B14" : "#F3F5FC"));
        int flags = dark
                ? 0
                : View.SYSTEM_UI_FLAG_LIGHT_STATUS_BAR | View.SYSTEM_UI_FLAG_LIGHT_NAVIGATION_BAR;
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.O) {
            flags = dark ? 0 : View.SYSTEM_UI_FLAG_LIGHT_STATUS_BAR;
        }
        getWindow().getDecorView().setSystemUiVisibility(flags);
    }

    /** 注入到页面的 window.pfShell；方法运行在 WebView 的 JS 线程，切回 UI 线程再改窗口。 */
    public final class ShellBridge {
        @JavascriptInterface
        public void setTheme(String theme) {
            ui.post(() -> applyBars("dark".equals(theme)));
        }
    }

    /** 失败时把日志尾巴直接摊在屏幕上，省得为了看一行错误去连 adb。 */
    private static String readTail(File file, int limit) {
        try (java.io.RandomAccessFile raf = new java.io.RandomAccessFile(file, "r")) {
            long length = raf.length();
            int size = (int) Math.min(length, limit);
            byte[] tail = new byte[size];
            raf.seek(length - size);
            raf.readFully(tail);
            return new String(tail, java.nio.charset.StandardCharsets.UTF_8);
        } catch (IOException e) {
            return "(读不到日志: " + e + ")";
        }
    }

    /** 让内核挑一个空闲端口，避免和别的应用抢 9999。 */
    private int pickFreePort() {
        try (ServerSocket socket = new ServerSocket(0)) {
            return socket.getLocalPort();
        } catch (IOException e) {
            return 9999;
        }
    }

    @Override
    public void onBackPressed() {
        if (web != null && web.canGoBack()) {
            web.goBack();
        } else {
            moveTaskToBack(true);
        }
    }
}
