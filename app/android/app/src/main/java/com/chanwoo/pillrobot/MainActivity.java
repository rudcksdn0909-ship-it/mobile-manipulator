package com.chanwoo.pillrobot;

import android.app.Activity;
import android.app.AlertDialog;
import android.content.SharedPreferences;
import android.os.Bundle;
import android.os.Handler;
import android.os.Looper;
import android.view.MotionEvent;
import android.view.View;
import android.view.inputmethod.EditorInfo;
import android.widget.Button;
import android.widget.EditText;
import android.widget.ProgressBar;
import android.widget.Switch;
import android.widget.TextView;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.ByteArrayOutputStream;
import java.io.InputStream;
import java.io.OutputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;
import java.util.concurrent.atomic.AtomicBoolean;

/**
 * 약통 전달 로봇 조작 앱.
 * 노트북에서 도는 app_bridge.py 에 HTTP로 요청을 보낸다. 로봇과 직접 통신하지 않는다.
 */
public class MainActivity extends Activity {

    private static final int PORT = 8080;
    private static final int POLL_MS = 1000;
    private static final int DRIVE_MS = 150;       // 조종 값을 다시 보내는 간격. 브리지는 0.4초 동안 안 오면 멈춘다
    private static final double LIN = 0.08;        // m/s
    private static final double ANG = 0.40;        // rad/s

    private static final String[] STEPS = {
            "GO_SHELF", "ALIGN", "PICK", "BACKOFF", "SEARCH", "APPROACH", "HANDOVER", "HOME"};
    private static final String[] STEP_TEXT = {
            "선반으로 이동 중", "선반 앞에서 정렬 중", "약통 집는 중", "뒤로 물러나는 중",
            "사람 찾는 중", "사람에게 가는 중", "약통 건네는 중", "대기 위치로 복귀 중"};

    private final ExecutorService io = Executors.newSingleThreadExecutor();
    private final ExecutorService driveIo = Executors.newSingleThreadExecutor();
    private final Handler ui = new Handler(Looper.getMainLooper());
    private final AtomicBoolean pollBusy = new AtomicBoolean(false);
    private final AtomicBoolean driveBusy = new AtomicBoolean(false);

    private volatile String host = "";
    private volatile double driveLin = 0, driveAng = 0;
    private boolean driving = false;
    private boolean connected = false;
    private boolean resumed = false;

    private EditText etHost;
    private TextView tvConn, tvState, tvStateSub, tvLog;
    private ProgressBar progress;
    private Button btnYellow, btnBlack;
    private Switch swManual;
    private View manualBox;
    private SharedPreferences prefs;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);
        prefs = getSharedPreferences("pill", MODE_PRIVATE);

        etHost = findViewById(R.id.etHost);
        tvConn = findViewById(R.id.tvConn);
        tvState = findViewById(R.id.tvState);
        tvStateSub = findViewById(R.id.tvStateSub);
        tvLog = findViewById(R.id.tvLog);
        progress = findViewById(R.id.progress);
        btnYellow = findViewById(R.id.btnYellow);
        btnBlack = findViewById(R.id.btnBlack);
        swManual = findViewById(R.id.swManual);
        manualBox = findViewById(R.id.manualBox);

        host = prefs.getString("host", "10.213.233.5");
        etHost.setText(host);
        findViewById(R.id.btnConnect).setOnClickListener(v -> applyHost());
        etHost.setOnEditorActionListener((v, actionId, e) -> {
            if (actionId == EditorInfo.IME_ACTION_DONE) applyHost();
            return false;
        });

        btnYellow.setOnClickListener(v -> askOrder("yellow", btnYellow.getText().toString()));
        btnBlack.setOnClickListener(v -> askOrder("black", btnBlack.getText().toString()));
        findViewById(R.id.btnCancel).setOnClickListener(v -> {
            stopDrive();
            post("/cancel", new JSONObject());
        });

        swManual.setOnCheckedChangeListener((b, on) -> {
            manualBox.setVisibility(on ? View.VISIBLE : View.GONE);
            if (!on) stopDrive();
        });
        hold(R.id.btnFwd, LIN, 0);
        hold(R.id.btnBack, -LIN, 0);
        hold(R.id.btnLeft, 0, ANG);
        hold(R.id.btnRight, 0, -ANG);
        findViewById(R.id.btnStop).setOnClickListener(v -> stopDrive());

        arm(R.id.btnPoseHome, "home", "기본");
        arm(R.id.btnPoseLook, "look", "선반 보기");
        arm(R.id.btnPoseSearch, "search", "사람 찾기");
        arm(R.id.btnPoseHandover, "handover", "건네기");
        grip(R.id.btnGripOpen, "open", "열기");
        grip(R.id.btnGripClose, "close", "닫기");
    }

    @Override
    protected void onResume() {
        super.onResume();
        resumed = true;
        ui.post(pollTask);
    }

    @Override
    protected void onPause() {
        super.onPause();
        resumed = false;
        ui.removeCallbacks(pollTask);
        stopDrive();
    }

    @Override
    protected void onDestroy() {
        super.onDestroy();
        io.shutdownNow();
        driveIo.shutdownNow();
    }

    // ---------------------------------------------------------------- 연결

    private void applyHost() {
        host = etHost.getText().toString().trim();
        prefs.edit().putString("host", host).apply();
        etHost.clearFocus();
        tvConn.setText("연결 확인 중…");
        ui.removeCallbacks(pollTask);
        ui.post(pollTask);
    }

    private final Runnable pollTask = new Runnable() {
        @Override
        public void run() {
            if (!resumed) return;
            if (pollBusy.compareAndSet(false, true)) {
                io.execute(() -> {
                    JSONObject st = null;
                    String err = null;
                    try {
                        st = call("GET", "/status", null, 1500);
                    } catch (Exception e) {
                        err = e.getClass().getSimpleName();
                    }
                    final JSONObject fst = st;
                    final String ferr = err;
                    ui.post(() -> {
                        pollBusy.set(false);
                        showStatus(fst, ferr);
                    });
                });
            }
            ui.postDelayed(this, POLL_MS);
        }
    };

    private void showStatus(JSONObject st, String err) {
        if (st == null) {
            connected = false;
            tvConn.setText("연결 안 됨 (" + host + ":" + PORT + ")  노트북에서 app_bridge.py 가 켜져 있는지, 같은 Wi-Fi인지 확인");
            tvConn.setTextColor(0xFFC0392B);
            tvState.setText("—");
            tvStateSub.setText("");
            progress.setProgress(0);
            return;
        }
        connected = true;
        boolean ready = st.optBoolean("mission_ready", false);
        tvConn.setText(ready ? "연결됨 · 미션 노드 준비됨" : "연결됨 · 미션 노드가 꺼져 있음");
        tvConn.setTextColor(ready ? 0xFF2E7D32 : 0xFFB26A00);

        JSONArray items = st.optJSONArray("items");
        if (items != null) {
            for (int i = 0; i < items.length(); i++) {
                JSONObject it = items.optJSONObject(i);
                if (it == null) continue;
                String id = it.optString("id");
                String name = it.optString("name");
                if (name.isEmpty()) continue;
                if ("yellow".equals(id)) btnYellow.setText(name);
                if ("black".equals(id)) btnBlack.setText(name);
            }
        }

        String state = st.optString("state", "UNKNOWN");
        String last = st.optString("last_result", "");
        String item = st.optString("last_item", "");
        int step = -1;
        for (int i = 0; i < STEPS.length; i++) if (STEPS[i].equals(state)) step = i;

        String sub = item.isEmpty() ? "" : "요청: " + item;
        if (step >= 0) {
            tvState.setText(STEP_TEXT[step]);
            progress.setProgress(step + 1);
            sub = (step + 1) + " / " + STEPS.length + " 단계" + (sub.isEmpty() ? "" : " · " + sub);
        } else {
            switch (state) {
                case "DONE": tvState.setText("전달 완료"); progress.setProgress(STEPS.length); break;
                case "FAILED": tvState.setText("실패"); break;
                case "ABORTED": tvState.setText("중단됨"); break;
                case "STARTING": tvState.setText("준비 중"); progress.setProgress(0); break;
                case "IDLE":
                    tvState.setText("대기 중");
                    if ("DONE".equals(last)) { sub = "지난 요청: 전달 완료" + (item.isEmpty() ? "" : " (" + item + ")"); progress.setProgress(STEPS.length); }
                    else if ("FAILED".equals(last)) { sub = "지난 요청: 실패" + (item.isEmpty() ? "" : " (" + item + ")"); progress.setProgress(0); }
                    else if ("ABORTED".equals(last)) { sub = "지난 요청: 중단됨"; progress.setProgress(0); }
                    else { sub = ""; progress.setProgress(0); }
                    break;
                default: tvState.setText("상태를 아직 못 받음"); progress.setProgress(0); break;
            }
        }
        tvStateSub.setText(sub);

        JSONObject job = st.optJSONObject("job");
        if (job != null && !job.optString("name").isEmpty()) {
            if (job.optBoolean("running")) {
                tvLog.setText(job.optString("name") + " 실행 중…");
            } else if (!job.isNull("ok")) {
                String out = job.optString("output");
                tvLog.setText(job.optString("name") + (job.optBoolean("ok") ? " 완료" : " 실패") + (out.isEmpty() ? "" : "\n" + out));
            }
        }
    }

    // ---------------------------------------------------------------- 요청

    private void askOrder(String id, String name) {
        confirm(name + "을(를) 가져오게 할까?", "로봇이 움직인다. 주변에 걸리는 것이 없는지 확인한다.",
                () -> post("/order", json("item", id)));
    }

    private void arm(int viewId, String pose, String label) {
        findViewById(viewId).setOnClickListener(v ->
                confirm("팔을 '" + label + "' 자세로 움직일까?", "팔 주변에 손이나 물건이 없는지 확인한다.",
                        () -> post("/arm", json("pose", pose))));
    }

    private void grip(int viewId, String cmd, String label) {
        findViewById(viewId).setOnClickListener(v -> post("/grip", json("cmd", cmd)));
    }

    private void confirm(String title, String msg, Runnable yes) {
        new AlertDialog.Builder(this)
                .setTitle(title)
                .setMessage(msg)
                .setPositiveButton("실행", (d, w) -> yes.run())
                .setNegativeButton("아니오", null)
                .show();
    }

    private void post(String path, JSONObject body) {
        tvLog.setText("보내는 중…");
        io.execute(() -> {
            String msg;
            try {
                JSONObject r = call("POST", path, body, 3000);
                msg = r.optString("msg", r.optBoolean("ok") ? "보냈다" : "거절됨");
            } catch (Exception e) {
                msg = "보내지 못했다 (연결 확인): " + e.getClass().getSimpleName();
            }
            final String m = msg;
            ui.post(() -> tvLog.setText(m));
        });
    }

    // ---------------------------------------------------------------- 바퀴 조종

    private void hold(int viewId, double lin, double ang) {
        findViewById(viewId).setOnTouchListener((v, e) -> {
            switch (e.getActionMasked()) {
                case MotionEvent.ACTION_DOWN:
                    v.setPressed(true);
                    driveLin = lin;
                    driveAng = ang;
                    if (!driving) {
                        driving = true;
                        ui.post(driveTask);
                    }
                    return true;
                case MotionEvent.ACTION_UP:
                case MotionEvent.ACTION_CANCEL:
                    v.setPressed(false);
                    stopDrive();
                    return true;
                default:
                    return true;
            }
        });
    }

    private final Runnable driveTask = new Runnable() {
        @Override
        public void run() {
            if (!driving) return;
            sendDrive(driveLin, driveAng, false);
            ui.postDelayed(this, DRIVE_MS);
        }
    };

    private void stopDrive() {
        boolean was = driving;
        driving = false;
        driveLin = 0;
        driveAng = 0;
        ui.removeCallbacks(driveTask);
        if (was) sendDrive(0, 0, true);
    }

    /** must = true 면 앞 요청이 안 끝났어도 줄을 세워 반드시 보낸다 (정지 명령). */
    private void sendDrive(double lin, double ang, boolean must) {
        if (!must && !driveBusy.compareAndSet(false, true)) return;
        driveIo.execute(() -> {
            String msg = null;
            try {
                JSONObject b = new JSONObject();
                b.put("lin", lin);
                b.put("ang", ang);
                JSONObject r = call("POST", "/drive", b, 800);
                if (!r.optBoolean("ok")) msg = r.optString("msg");
            } catch (Exception e) {
                msg = "조종 값을 보내지 못했다 (연결 확인)";
            } finally {
                if (!must) driveBusy.set(false);
            }
            if (msg != null && !msg.isEmpty()) {
                final String m = msg;
                ui.post(() -> tvLog.setText(m));
            }
        });
    }

    // ---------------------------------------------------------------- HTTP

    private static JSONObject json(String k, String v) {
        JSONObject o = new JSONObject();
        try {
            o.put(k, v);
        } catch (Exception ignored) {
        }
        return o;
    }

    private JSONObject call(String method, String path, JSONObject body, int timeoutMs) throws Exception {
        URL url = new URL("http://" + host + ":" + PORT + path);
        HttpURLConnection c = (HttpURLConnection) url.openConnection();
        try {
            c.setConnectTimeout(timeoutMs);
            c.setReadTimeout(timeoutMs);
            c.setRequestMethod(method);
            if (body != null) {
                byte[] data = body.toString().getBytes(StandardCharsets.UTF_8);
                c.setDoOutput(true);
                c.setRequestProperty("Content-Type", "application/json; charset=utf-8");
                c.setFixedLengthStreamingMode(data.length);
                try (OutputStream o = c.getOutputStream()) {
                    o.write(data);
                }
            }
            int code = c.getResponseCode();
            InputStream in = code < 400 ? c.getInputStream() : c.getErrorStream();
            ByteArrayOutputStream buf = new ByteArrayOutputStream();
            if (in != null) {
                byte[] tmp = new byte[4096];
                int n;
                while ((n = in.read(tmp)) > 0) buf.write(tmp, 0, n);
                in.close();
            }
            return new JSONObject(new String(buf.toByteArray(), StandardCharsets.UTF_8));
        } finally {
            c.disconnect();
        }
    }
}
