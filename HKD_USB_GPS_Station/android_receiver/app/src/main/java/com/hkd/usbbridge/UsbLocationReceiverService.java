package com.hkd.usbbridge;

import android.app.Notification;
import android.app.NotificationChannel;
import android.app.NotificationManager;
import android.app.Service;
import android.content.Intent;
import android.content.pm.ServiceInfo;
import android.location.Location;
import android.location.LocationManager;
import android.os.Build;
import android.os.Bundle;
import android.os.IBinder;
import android.os.PowerManager;
import android.os.SystemClock;

import androidx.core.app.NotificationCompat;

import org.json.JSONObject;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.InputStreamReader;
import java.io.OutputStreamWriter;
import java.net.InetAddress;
import java.net.ServerSocket;
import java.net.Socket;
import java.nio.charset.StandardCharsets;
import java.util.Locale;
import java.util.Random;
import java.util.concurrent.atomic.AtomicBoolean;
import java.util.concurrent.atomic.AtomicLong;

/**
 * 极简 USB 本地回环定位接收服务 (v4.6)
 * - 严格绑定 127.0.0.1:19888，仅允许电脑 USB/无线 ADB forward 隧道接入
 * - 内置 PARTIAL_WAKE_LOCK 防止锁屏 CPU 休眠导致定位断流
 * - 严格校验坐标合法性（拦截 NaN / 越界值），支持数据线热插拔秒级顶号重连
 * - 严格遵循 Android 原生 GPS / Network ProviderProperties 差异化特征
 */
public class UsbLocationReceiverService extends Service {

    public static final int USB_PORT = 19888;
    public static final String ACTION_BRIDGE_STATUS = "com.hkd.usbbridge.STATUS";
    public static final String ACTION_RELEASE_MOCK = "com.hkd.usbbridge.ACTION_RELEASE_MOCK";
    public static final String EXTRA_STATUS_TEXT = "status_text";
    public static final String EXTRA_PACKET_COUNT = "packet_count";

    private static final String CHANNEL_ID = "UsbLocationBridgeChannel";
    private static final int CLIENT_SO_TIMEOUT_MS = 15000;
    private static final AtomicBoolean SERVICE_RUNNING = new AtomicBoolean(false);
    private static final AtomicLong PACKET_COUNTER = new AtomicLong(0);
    private static volatile String lastStatusText = "等待启动（无需无障碍权限、无需悬浮窗权限）";

    private LocationManager locationManager;
    private PowerManager.WakeLock wakeLock;
    private final Random random = new Random();
    private volatile ServerSocket serverSocket;
    private volatile Socket activeClientSocket;
    private Thread serverThread;
    private volatile boolean providersReady = false;

    public static boolean isRunning() {
        return SERVICE_RUNNING.get();
    }

    public static long getPacketCount() {
        return PACKET_COUNTER.get();
    }

    public static String getLastStatusText() {
        return lastStatusText;
    }

    @Override
    public void onCreate() {
        super.onCreate();
        locationManager = (LocationManager) getSystemService(LOCATION_SERVICE);
        createNotificationChannel();
        Notification notification = new NotificationCompat.Builder(this, CHANNEL_ID)
                .setContentTitle("运动定位数据同步服务")
                .setContentText("等待电脑 USB 控制台接入 (端口 19888)")
                .setSmallIcon(android.R.drawable.ic_menu_mylocation)
                .setOngoing(true)
                .build();
        try {
            if (Build.VERSION.SDK_INT >= 29) {
                startForeground(201, notification, ServiceInfo.FOREGROUND_SERVICE_TYPE_LOCATION);
            } else {
                startForeground(201, notification);
            }
        } catch (Exception e) {
            broadcastStatus("前台定位服务启动受限，请先打开本应用主界面授予位置权限后再点启动");
            stopSelf();
            return;
        }
        acquireWakeLock();
        SERVICE_RUNNING.set(true);
        startLoopbackServer();
    }

    private void acquireWakeLock() {
        try {
            PowerManager pm = (PowerManager) getSystemService(POWER_SERVICE);
            if (pm != null) {
                wakeLock = pm.newWakeLock(PowerManager.PARTIAL_WAKE_LOCK, "hkd:UsbGpsBridgeWakeLock");
                wakeLock.setReferenceCounted(false);
                wakeLock.acquire(2 * 60 * 60 * 1000L); // 最长 2 小时安全兜底超时
            }
        } catch (Exception ignored) {
        }
    }

    private void releaseWakeLock() {
        try {
            if (wakeLock != null && wakeLock.isHeld()) {
                wakeLock.release();
            }
        } catch (Exception ignored) {
        }
    }

    @Override
    public int onStartCommand(Intent intent, int flags, int startId) {
        if (intent != null && ACTION_RELEASE_MOCK.equals(intent.getAction())) {
            releaseMockProviders();
            broadcastStatus("已手动释放模拟定位源，手机已恢复真实 GPS");
        }
        return START_STICKY;
    }

    private void startLoopbackServer() {
        serverThread = new Thread(() -> {
            try {
                ServerSocket ss = new ServerSocket(USB_PORT, 4, InetAddress.getByName("127.0.0.1"));
                ss.setReuseAddress(true);
                serverSocket = ss;
                broadcastStatus("USB 通道监听中 (127.0.0.1:" + USB_PORT + ")");

                while (SERVICE_RUNNING.get() && !ss.isClosed()) {
                    Socket incoming = ss.accept();
                    Socket old = activeClientSocket;
                    activeClientSocket = incoming;
                    if (old != null && !old.isClosed()) {
                        try {
                            old.close();
                        } catch (Exception ignored) {
                        }
                    }
                    Thread clientThread = new Thread(() -> handlePcClient(incoming), "UsbGpsClientWorker");
                    clientThread.start();
                }
            } catch (Exception e) {
                if (SERVICE_RUNNING.get()) {
                    broadcastStatus("USB 监听异常: " + e.getMessage());
                }
            }
        }, "UsbGpsBridgeServer");
        serverThread.start();
    }

    private void handlePcClient(Socket client) {
        try (Socket s = client) {
            s.setSoTimeout(CLIENT_SO_TIMEOUT_MS);
            BufferedReader reader = new BufferedReader(
                    new InputStreamReader(s.getInputStream(), StandardCharsets.UTF_8));
            BufferedWriter writer = new BufferedWriter(
                    new OutputStreamWriter(s.getOutputStream(), StandardCharsets.UTF_8));

            broadcastStatus("电脑 USB 总控台已接入");
            String line;
            while (SERVICE_RUNNING.get() && activeClientSocket == s && (line = reader.readLine()) != null) {
                line = line.trim();
                if (line.isEmpty()) continue;

                JSONObject ack = new JSONObject();
                try {
                    JSONObject obj = new JSONObject(line);
                    String cmd = obj.optString("cmd", "");

                    if ("ping".equals(cmd)) {
                        String err = ensureMockProviders();
                        if (err != null) {
                            ack.put("ok", false);
                            ack.put("msg", err);
                        } else {
                            ack.put("ok", true);
                            ack.put("msg", "PONG_READY");
                        }
                    } else if ("loc".equals(cmd)) {
                        String err = ensureMockProviders();
                        if (err != null) {
                            ack.put("ok", false);
                            ack.put("msg", err);
                        } else {
                            injectDualProviders(obj);
                            long cnt = PACKET_COUNTER.incrementAndGet();
                            ack.put("ok", true);
                            ack.put("msg", "OK#" + cnt);
                            if (cnt % 3 == 1) {
                                broadcastStatus(String.format(
                                        Locale.CHINA,
                                        "USB 同步中 | 帧 #%d | %.2fm/s",
                                        cnt, obj.optDouble("speed", 0.0)));
                            }
                        }
                    } else if ("stop".equals(cmd)) {
                        releaseMockProviders();
                        ack.put("ok", true);
                        ack.put("msg", "RELEASED");
                        broadcastStatus("电脑已停止推送，定位源已释放");
                    } else {
                        ack.put("ok", false);
                        ack.put("msg", "UNKNOWN_CMD");
                    }
                } catch (SecurityException se) {
                    providersReady = false;
                    ack.put("ok", false);
                    ack.put("msg", "未在开发者选项中将本应用设为【模拟位置信息应用】");
                    broadcastStatus("权限被拒：请在开发者选项选中本应用作为模拟位置应用");
                } catch (Exception ex) {
                    ack.put("ok", false);
                    ack.put("msg", ex.getMessage());
                }

                writer.write(ack.toString());
                writer.write('\n');
                writer.flush();
            }
        } catch (Exception ignored) {
        } finally {
            if (activeClientSocket == client) {
                activeClientSocket = null;
                broadcastStatus("电脑 USB 连接已断开，等待重新接入");
            }
        }
    }

    private synchronized String ensureMockProviders() {
        if (providersReady) return null;
        try {
            registerSingleProvider("gps", false, true, false, false, true, true, true, 1, 1);
            registerSingleProvider("network", true, false, true, false, false, false, false, 1, 2);
            providersReady = true;
            return null;
        } catch (SecurityException se) {
            providersReady = false;
            return "未开启模拟位置权限：请在开发者选项中将【USB定位接收器】设为模拟位置信息应用";
        } catch (Exception e) {
            providersReady = false;
            return "注册定位源失败: " + e.getMessage();
        }
    }

    private void registerSingleProvider(
            String provider,
            boolean requiresNetwork,
            boolean requiresSatellite,
            boolean requiresCell,
            boolean hasMonetaryCost,
            boolean supportsAltitude,
            boolean supportsSpeed,
            boolean supportsBearing,
            int powerRequirement,
            int accuracy) {
        try {
            locationManager.removeTestProvider(provider);
        } catch (Exception ignored) {
        }
        try {
            locationManager.addTestProvider(
                    provider,
                    requiresNetwork,
                    requiresSatellite,
                    requiresCell,
                    hasMonetaryCost,
                    supportsAltitude,
                    supportsSpeed,
                    supportsBearing,
                    powerRequirement,
                    accuracy);
        } catch (IllegalArgumentException ignored) {
        }
        locationManager.setTestProviderEnabled(provider, true);
    }

    private void injectDualProviders(JSONObject obj) {
        double lat = obj.optDouble("lat", Double.NaN);
        double lng = obj.optDouble("lng", Double.NaN);
        if (Double.isNaN(lat) || Double.isNaN(lng) || lat < -90.0 || lat > 90.0 || lng < -180.0 || lng > 180.0) {
            throw new IllegalArgumentException("无效经纬度载荷");
        }
        double alt = obj.optDouble("alt", 61.5);
        float speed = (float) obj.optDouble("speed", 2.85);
        float bearing = (float) obj.optDouble("bearing", 90.0);
        float acc = (float) obj.optDouble("acc", 1.8);
        int sats = obj.optInt("sats", 12);

        long now = System.currentTimeMillis();
        long elapsedNanos = SystemClock.elapsedRealtimeNanos();

        Location gps = new Location("gps");
        gps.setLatitude(lat);
        gps.setLongitude(lng);
        gps.setAltitude(alt);
        gps.setSpeed(speed);
        gps.setBearing(bearing);
        gps.setAccuracy(acc);
        gps.setTime(now);
        gps.setElapsedRealtimeNanos(elapsedNanos);
        if (Build.VERSION.SDK_INT >= 26) {
            gps.setSpeedAccuracyMetersPerSecond(0.15f + random.nextFloat() * 0.1f);
            gps.setBearingAccuracyDegrees(3.5f + random.nextFloat() * 2.0f);
            gps.setVerticalAccuracyMeters(1.2f + random.nextFloat() * 0.6f);
        }
        Bundle extras = new Bundle();
        extras.putInt("satellites", sats);
        gps.setExtras(extras);
        locationManager.setTestProviderLocation("gps", gps);

        Location net = new Location("network");
        net.setLatitude(lat + (random.nextDouble() - 0.5) * 2.2e-6);
        net.setLongitude(lng + (random.nextDouble() - 0.5) * 2.2e-6);
        net.setAccuracy(8.5f + random.nextFloat() * 4.5f);
        net.setTime(now);
        net.setElapsedRealtimeNanos(elapsedNanos);
        locationManager.setTestProviderLocation("network", net);
    }

    private synchronized void releaseMockProviders() {
        providersReady = false;
        String[] providers = new String[]{"gps", "network"};
        for (String p : providers) {
            try {
                locationManager.setTestProviderEnabled(p, false);
                locationManager.removeTestProvider(p);
            } catch (Exception ignored) {
            }
        }
    }

    private void broadcastStatus(String text) {
        lastStatusText = text;
        Intent i = new Intent(ACTION_BRIDGE_STATUS);
        i.setPackage(getPackageName());
        i.putExtra(EXTRA_STATUS_TEXT, text);
        i.putExtra(EXTRA_PACKET_COUNT, PACKET_COUNTER.get());
        sendBroadcast(i);
    }

    private void createNotificationChannel() {
        if (Build.VERSION.SDK_INT >= 26) {
            NotificationChannel ch = new NotificationChannel(
                    CHANNEL_ID, "运动定位数据同步", NotificationManager.IMPORTANCE_LOW);
            NotificationManager nm = getSystemService(NotificationManager.class);
            if (nm != null) nm.createNotificationChannel(ch);
        }
    }

    @Override
    public void onDestroy() {
        SERVICE_RUNNING.set(false);
        releaseMockProviders();
        releaseWakeLock();
        try {
            if (activeClientSocket != null) activeClientSocket.close();
        } catch (Exception ignored) {
        }
        try {
            if (serverSocket != null) serverSocket.close();
        } catch (Exception ignored) {
        }
        super.onDestroy();
    }

    @Override
    public IBinder onBind(Intent intent) {
        return null;
    }
}
