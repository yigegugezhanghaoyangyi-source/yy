package com.hkd.usbbridge;

import android.Manifest;
import android.content.BroadcastReceiver;
import android.content.Context;
import android.content.Intent;
import android.content.IntentFilter;
import android.content.pm.PackageManager;
import android.os.Build;
import android.os.Bundle;
import android.provider.Settings;
import android.widget.Button;
import android.widget.TextView;
import android.widget.Toast;

import androidx.appcompat.app.AppCompatActivity;

import java.util.ArrayList;
import java.util.List;

public class MainActivity extends AppCompatActivity {

    private TextView tvStatus;
    private Button btnToggle;

    private final BroadcastReceiver statusReceiver = new BroadcastReceiver() {
        @Override
        public void onReceive(Context context, Intent intent) {
            String msg = intent.getStringExtra(UsbLocationReceiverService.EXTRA_STATUS_TEXT);
            long cnt = intent.getLongExtra(UsbLocationReceiverService.EXTRA_PACKET_COUNT, 0);
            if (msg != null) {
                tvStatus.setText("状态: " + msg + "\n已接收电脑帧数: " + cnt);
            }
            refreshButton();
        }
    };

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);

        tvStatus = findViewById(R.id.tv_status);
        btnToggle = findViewById(R.id.btn_toggle_service);
        Button btnDev = findViewById(R.id.btn_dev_options);
        Button btnRelease = findViewById(R.id.btn_release_mock);

        requestNeededPermissions();

        btnDev.setOnClickListener(v -> {
            try {
                startActivity(new Intent(Settings.ACTION_APPLICATION_DEVELOPMENT_SETTINGS));
                Toast.makeText(this, "请开启【USB调试】并将【USB定位接收器】设为模拟位置信息应用", Toast.LENGTH_LONG).show();
            } catch (Exception e) {
                Toast.makeText(this, "请先在设置-关于手机中连续点击版本号开启开发者选项", Toast.LENGTH_LONG).show();
            }
        });

        btnRelease.setOnClickListener(v -> {
            Intent rel = new Intent(this, UsbLocationReceiverService.class);
            rel.setAction(UsbLocationReceiverService.ACTION_RELEASE_MOCK);
            if (UsbLocationReceiverService.isRunning()) {
                startService(rel);
            } else {
                tvStatus.setText("状态: 服务未运行，真实 GPS 正常");
            }
            Toast.makeText(this, "已发送释放模拟定位源指令（恢复真实 GPS）", Toast.LENGTH_SHORT).show();
        });

        btnToggle.setOnClickListener(v -> {
            if (!hasLocationPermission()) {
                requestNeededPermissions();
                Toast.makeText(this, "请先授予位置权限（Android 14 前台服务必需）", Toast.LENGTH_SHORT).show();
                return;
            }
            Intent svc = new Intent(this, UsbLocationReceiverService.class);
            if (UsbLocationReceiverService.isRunning()) {
                stopService(svc);
                tvStatus.setText("状态: 服务已停止");
            } else {
                if (Build.VERSION.SDK_INT >= Build.VERSION_CODES.O) {
                    startForegroundService(svc);
                } else {
                    startService(svc);
                }
                tvStatus.setText("状态: 正在启动 USB 监听 (端口 19888)...");
            }
            btnToggle.postDelayed(this::refreshButton, 200);
        });
    }

    @Override
    protected void onResume() {
        super.onResume();
        IntentFilter filter = new IntentFilter(UsbLocationReceiverService.ACTION_BRIDGE_STATUS);
        if (Build.VERSION.SDK_INT >= 33) {
            registerReceiver(statusReceiver, filter, Context.RECEIVER_NOT_EXPORTED);
        } else {
            registerReceiver(statusReceiver, filter);
        }
        tvStatus.setText("状态: " + UsbLocationReceiverService.getLastStatusText()
                + "\n已接收电脑帧数: " + UsbLocationReceiverService.getPacketCount());
        refreshButton();
    }

    @Override
    protected void onPause() {
        super.onPause();
        try {
            unregisterReceiver(statusReceiver);
        } catch (Exception ignored) {
        }
    }

    private void refreshButton() {
        boolean running = UsbLocationReceiverService.isRunning();
        btnToggle.setText(running ? "停止 USB 接收服务" : "启动 USB 接收服务 (端口 19888)");
    }

    private boolean hasLocationPermission() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.M) return true;
        return checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) == PackageManager.PERMISSION_GRANTED
                || checkSelfPermission(Manifest.permission.ACCESS_COARSE_LOCATION) == PackageManager.PERMISSION_GRANTED;
    }

    private void requestNeededPermissions() {
        if (Build.VERSION.SDK_INT < Build.VERSION_CODES.M) return;
        List<String> list = new ArrayList<>();
        if (checkSelfPermission(Manifest.permission.ACCESS_FINE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            list.add(Manifest.permission.ACCESS_FINE_LOCATION);
        }
        if (checkSelfPermission(Manifest.permission.ACCESS_COARSE_LOCATION) != PackageManager.PERMISSION_GRANTED) {
            list.add(Manifest.permission.ACCESS_COARSE_LOCATION);
        }
        if (Build.VERSION.SDK_INT >= 33
                && checkSelfPermission(Manifest.permission.POST_NOTIFICATIONS) != PackageManager.PERMISSION_GRANTED) {
            list.add(Manifest.permission.POST_NOTIFICATIONS);
        }
        if (!list.isEmpty()) {
            requestPermissions(list.toArray(new String[0]), 101);
        }
    }
}
