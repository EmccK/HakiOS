package com.hakios.switchios;

import android.app.Activity;
import android.app.AlertDialog;
import android.graphics.Color;
import android.graphics.Typeface;
import android.graphics.drawable.GradientDrawable;
import android.os.Bundle;
import android.util.TypedValue;
import android.view.Gravity;
import android.view.View;
import android.view.ViewGroup;
import android.widget.Button;
import android.widget.LinearLayout;
import android.widget.ScrollView;
import android.widget.TextView;

import java.io.BufferedReader;
import java.io.DataOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.InputStreamReader;
import java.nio.ByteBuffer;
import java.nio.ByteOrder;
import java.nio.charset.StandardCharsets;
import java.security.MessageDigest;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.concurrent.ExecutorService;
import java.util.concurrent.Executors;

public class MainActivity extends Activity {
    private static final String BASE_DIR = "/data/adb/hakios";
    private static final String DUALBOOT_IMG = BASE_DIR + "/pandora-v62-dualboot.img";
    private static final String DUALBOOT_SHA = BASE_DIR + "/pandora-v62-dualboot.img.sha256";
    private static final String STOCK_HEAD = BASE_DIR + "/boot_b.stock.head.img";
    private static final String STOCK_HEAD_SHA = BASE_DIR + "/boot_b.stock.head.sha256";
    private static final String BOOTBK_HDR_TMP = BASE_DIR + "/bootbk.hdr.bin";

    private static final String BOOT_DEV = "/dev/block/by-name/boot_b";
    private static final String DARWIN_DEV = "/dev/block/by-name/darwin";
    private static final long BOOT_SIZE = 100663296L;
    private static final long BOOT_BLOCKS = 24576L;
    private static final long BOOT_START_LBA = 362062L;
    private static final long BOOT_END_LBA = 386637L;
    private static final long DARWIN_PAYLOAD_BLOCK = 2010000L;
    private static final long DARWIN_BOOTBK_BLOCK = 2020000L;
    private static final int RESTORE_BLOCKS = 795; // 3,256,320 B (exact size of pandora-v62-dualboot.img)
    private static final int RESTORE_BYTES = RESTORE_BLOCKS * 4096;
    private static final int XNUP_OFFSET = 4096 + 176 + 3145728;

    private final ExecutorService executor = Executors.newSingleThreadExecutor();

    private TextView statusBadge;
    private TextView tvSlot;
    private TextView tvPayload;
    private TextView tvBootB;
    private TextView tvBackup;
    private TextView tvDualImg;
    private TextView tvLog;
    private Button btnSwitch;
    private Button btnBackup;
    private Button btnRestore;
    private Button btnFastboot;
    private Button btnRefresh;

    private volatile boolean busy = false;
    private volatile boolean rootOk = false;
    private volatile boolean slotOk = false;
    private volatile boolean payloadOk = false;
    private volatile boolean dualImgOk = false;
    private volatile boolean bootIsStock = false;
    private volatile boolean bootIsXnus = false;
    private volatile boolean backupOk = false;

    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        getWindow().setStatusBarColor(Color.parseColor("#0B0F17"));
        getWindow().setNavigationBarColor(Color.parseColor("#0B0F17"));
        buildUi();
        appendLog("App 已启动（v2.0 双向免电脑版），正在检查状态…");
        refreshStatus();
    }

    @Override
    protected void onDestroy() {
        executor.shutdownNow();
        super.onDestroy();
    }

    private void buildUi() {
        LinearLayout root = new LinearLayout(this);
        root.setOrientation(LinearLayout.VERTICAL);
        root.setBackgroundColor(Color.parseColor("#0B0F17"));
        final int padH = dp(20);
        final int padV = dp(18);
        root.setPadding(padH, padV, padH, padV);
        root.setOnApplyWindowInsetsListener((v, insets) -> {
            int top = insets.getSystemWindowInsetTop();
            int bottom = insets.getSystemWindowInsetBottom();
            v.setPadding(padH, padV + top, padH, padV + bottom);
            return insets;
        });

        ScrollView scroll = new ScrollView(this);
        scroll.setFillViewport(true);
        LinearLayout content = new LinearLayout(this);
        content.setOrientation(LinearLayout.VERTICAL);
        scroll.addView(content, new ViewGroup.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, ViewGroup.LayoutParams.WRAP_CONTENT));
        root.addView(scroll, new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, 0, 1f));

        // Header
        LinearLayout header = new LinearLayout(this);
        header.setOrientation(LinearLayout.HORIZONTAL);
        header.setGravity(Gravity.CENTER_VERTICAL);
        header.setPadding(0, dp(2), 0, dp(10));

        LinearLayout titleBox = new LinearLayout(this);
        titleBox.setOrientation(LinearLayout.VERTICAL);
        titleBox.addView(makeText("切换 iOS", 26, "#F5F7FA", true));
        titleBox.addView(makeText("HakiOS v2.0 · 双向免电脑 (pandora)", 13, "#8A96A8", false));
        header.addView(titleBox, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));

        statusBadge = makeText("检查中", 12, "#FBBF24", true);
        statusBadge.setPadding(dp(12), dp(6), dp(12), dp(6));
        statusBadge.setBackground(roundRect("#1F2937", 999, "#374151"));
        header.addView(statusBadge);
        content.addView(header);

        // Status Card
        LinearLayout card = makeCard();
        card.addView(makeText("当前状态", 14, "#9CA3AF", true));
        addSpacer(card, 8);
        tvSlot = addRow(card, "启动槽位");
        tvPayload = addRow(card, "darwin payload");
        tvDualImg = addRow(card, "自启引导镜像");
        tvBootB = addRow(card, "boot_b 当前");
        tvBackup = addRow(card, "BOOTBK01 备份");
        content.addView(card);
        addSpacer(content, 12);

        // Primary action
        btnSwitch = makeButton("一键切换到 iOS", "#0A84FF", "#FFFFFF", 52);
        btnSwitch.setOnClickListener(v -> onSwitchClicked());
        content.addView(btnSwitch);
        addSpacer(content, 10);

        btnBackup = makeButton("仅更新原厂 boot_b 备份到 darwin", "#1E293B", "#E2E8F0", 44);
        btnBackup.setOnClickListener(v -> onBackupClicked());
        content.addView(btnBackup);
        addSpacer(content, 8);

        LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        btnRestore = makeButton("还原 boot_b", "#2A1B20", "#FCA5A5", 44);
        btnRestore.setOnClickListener(v -> onRestoreClicked());
        btnFastboot = makeButton("重启到 Fastboot", "#1F2937", "#CBD5E1", 44);
        btnFastboot.setOnClickListener(v -> onFastbootClicked());
        LinearLayout.LayoutParams lpLeft = new LinearLayout.LayoutParams(0, dp(44), 1f);
        lpLeft.rightMargin = dp(6);
        LinearLayout.LayoutParams lpRight = new LinearLayout.LayoutParams(0, dp(44), 1f);
        lpRight.leftMargin = dp(6);
        row.addView(btnRestore, lpLeft);
        row.addView(btnFastboot, lpRight);
        content.addView(row);
        addSpacer(content, 8);

        btnRefresh = makeButton("刷新状态", "#111827", "#94A3B8", 40);
        btnRefresh.setOnClickListener(v -> refreshStatus());
        content.addView(btnRefresh);
        addSpacer(content, 10);

        // Safety note
        LinearLayout noteCard = makeCard();
        noteCard.setBackground(roundRect("#111A2B", 14, "#1E3A5F"));
        noteCard.addView(makeText("工作原理（安全不碰 Magisk / recovery_b）", 13, "#93C5FD", true));
        addSpacer(noteCard, 4);
        noteCard.addView(makeText(
                "1. 点击切换时，先备份原厂 boot_b 前 3.11 MiB（不动 AVB 与 init_boot_b/Magisk）到 darwin 预留区并校验 SHA-256。\n"
                        + "2. 再临时写入 3.11 MiB 自启引导镜像到 boot_b 并重启。\n"
                        + "3. loader.efi 读入 iOS 后，自动把原厂 boot_b 还原并回读校验——之后在 iOS 里重启会自动回到原版 Android。",
                11, "#CBD5E1", false));
        content.addView(noteCard);
        addSpacer(content, 10);

        // Log panel
        LinearLayout logCard = makeCard();
        logCard.addView(makeText("执行日志", 13, "#9CA3AF", true));
        addSpacer(logCard, 6);
        tvLog = makeText("", 11, "#D1D5DB", false);
        tvLog.setTypeface(Typeface.MONOSPACE);
        tvLog.setTextIsSelectable(true);
        logCard.addView(tvLog);
        content.addView(logCard);

        setContentView(root);
        updateButtonStates();
    }

    private void onSwitchClicked() {
        if (busy) return;
        if (!rootOk) {
            showInfo("未获得 Root 权限", "请在 Magisk 中授权 Root 后刷新状态。");
            return;
        }
        if (!slotOk || !payloadOk || !dualImgOk) {
            showInfo("前提条件未满足", "请确保：\n• 启动槽位为 _b\n• darwin payload 就绪\n• " + DUALBOOT_IMG + " 就绪");
            return;
        }
        new AlertDialog.Builder(this)
                .setTitle("一键切换到 iOS？")
                .setMessage("将按顺序执行：\n"
                        + "1. 自动备份/核验原厂 boot_b 前 3.11 MiB 到 darwin (BOOTBK01)\n"
                        + "2. 临时写入自启引导镜像到 boot_b 前 795 块（不动 AVB / recovery_b / Magisk）\n"
                        + "3. 回读校验 SHA-256 通过后自动重启进 iOS\n\n"
                        + "进入 iOS 前 loader.efi 会自动把原厂 boot_b 还原回去，以后重启自动回 Android。")
                .setPositiveButton("立即切换", (d, w) -> doSwitchToIos())
                .setNegativeButton("取消", null)
                .show();
    }

    private void onBackupClicked() {
        if (busy) return;
        if (!rootOk || !slotOk || !bootIsStock) {
            showInfo("无法备份", "当前必须在 _b 槽位且 boot_b 为原厂 ANDROID! 镜像时才允许备份。");
            return;
        }
        new AlertDialog.Builder(this)
                .setTitle("更新原厂 boot_b 备份？")
                .setMessage("将读取当前 boot_b 前 795 块（3.11 MiB）写入 darwin 块 2,020,000..2,020,795 并校验 SHA-256。")
                .setPositiveButton("开始备份", (d, w) -> runBackupOnly())
                .setNegativeButton("取消", null)
                .show();
    }

    private void onRestoreClicked() {
        if (busy) return;
        if (!rootOk || !backupOk) {
            showInfo("无有效备份", "未找到本地有效原厂 boot_b 头部备份。");
            return;
        }
        new AlertDialog.Builder(this)
                .setTitle("还原原厂 boot_b？")
                .setMessage("将把 " + STOCK_HEAD + " 写回 boot_b 前 795 块并回读校验 SHA-256。")
                .setPositiveButton("确认还原", (d, w) -> restoreBootB())
                .setNegativeButton("取消", null)
                .show();
    }

    private void onFastbootClicked() {
        if (busy) return;
        if (!rootOk) {
            showInfo("未获得 Root 权限", "请先授予 Root 权限。");
            return;
        }
        new AlertDialog.Builder(this)
                .setTitle("重启到 Fastboot？")
                .setMessage("将执行 reboot bootloader（调试备用）。")
                .setPositiveButton("重启", (d, w) -> runSimpleTask("重启到 Fastboot", "reboot bootloader", false))
                .setNegativeButton("取消", null)
                .show();
    }

    private void refreshStatus() {
        if (busy) return;
        setBusy(true);
        executor.execute(() -> {
            String script = ""
                    + "SLOT=$(getprop ro.boot.slot_suffix)\n"
                    + "echo SLOT=$SLOT\n"
                    + "if [ -e " + DARWIN_DEV + " ]; then\n"
                    + "  PMG=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + DARWIN_PAYLOAD_BLOCK + " count=1 2>/dev/null | dd bs=1 count=4 2>/dev/null)\n"
                    + "  BMG=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + DARWIN_BOOTBK_BLOCK + " count=1 2>/dev/null | dd bs=1 count=8 2>/dev/null)\n"
                    + "  echo PAY_MAGIC=$PMG\n"
                    + "  echo BK_MAGIC=$BMG\n"
                    + "else\n"
                    + "  echo PAY_MAGIC=NONE\n"
                    + "  echo BK_MAGIC=NONE\n"
                    + "fi\n"
                    + "if [ -f " + DUALBOOT_IMG + " ]; then\n"
                    + "  DSZ=$(wc -c < " + DUALBOOT_IMG + " | tr -d ' ')\n"
                    + "  DMG=$(dd if=" + DUALBOOT_IMG + " bs=1 skip=" + XNUP_OFFSET + " count=4 2>/dev/null)\n"
                    + "  echo DUAL_SIZE=$DSZ\n"
                    + "  echo DUAL_MAGIC=$DMG\n"
                    + "else\n"
                    + "  echo DUAL_SIZE=0\n"
                    + "  echo DUAL_MAGIC=NONE\n"
                    + "fi\n"
                    + "if [ -e " + BOOT_DEV + " ]; then\n"
                    + "  BSZ=$(blockdev --getsize64 " + BOOT_DEV + " 2>/dev/null || echo 0)\n"
                    + "  BM=$(dd if=" + BOOT_DEV + " bs=1 count=8 2>/dev/null)\n"
                    + "  BX=$(dd if=" + BOOT_DEV + " bs=1 skip=" + XNUP_OFFSET + " count=4 2>/dev/null)\n"
                    + "  echo BOOT_SIZE=$BSZ\n"
                    + "  echo BOOT_MAGIC=$BM\n"
                    + "  echo BOOT_XNUP=$BX\n"
                    + "else\n"
                    + "  echo BOOT_SIZE=0\n"
                    + "  echo BOOT_MAGIC=NONE\n"
                    + "  echo BOOT_XNUP=NONE\n"
                    + "fi\n"
                    + "if [ -f " + STOCK_HEAD + " ]; then echo STK_SIZE=$(wc -c < " + STOCK_HEAD + " | tr -d ' '); else echo STK_SIZE=0; fi\n";
            ExecResult res = runSu(script);
            runOnUiThread(() -> {
                if (res.exitCode != 0) {
                    rootOk = slotOk = payloadOk = dualImgOk = bootIsStock = bootIsXnus = backupOk = false;
                    tvSlot.setText("未获取 Root");
                    tvPayload.setText("-");
                    tvDualImg.setText("-");
                    tvBootB.setText("-");
                    tvBackup.setText("-");
                    setBadge("需要 Root", "#FCA5A5", "#3B1D24");
                    appendLog("检查失败：" + res.output.trim());
                } else {
                    rootOk = true;
                    String slot = val(res.output, "SLOT");
                    String payMagic = val(res.output, "PAY_MAGIC");
                    String bkMagic = val(res.output, "BK_MAGIC");
                    long dualSize = parseLong(val(res.output, "DUAL_SIZE"));
                    String dualMagic = val(res.output, "DUAL_MAGIC");
                    long bootSize = parseLong(val(res.output, "BOOT_SIZE"));
                    String bootMagic = val(res.output, "BOOT_MAGIC");
                    String bootXnup = val(res.output, "BOOT_XNUP");
                    long stkSize = parseLong(val(res.output, "STK_SIZE"));

                    slotOk = "_b".equals(slot);
                    payloadOk = "XNUP".equals(payMagic);
                    dualImgOk = dualSize == RESTORE_BYTES && "XNUP".equals(dualMagic);
                    bootIsStock = bootSize == BOOT_SIZE && "ANDROID!".equals(bootMagic);
                    bootIsXnus = "XNUP".equals(bootXnup);
                    backupOk = "BOOTBK01".equals(bkMagic) && stkSize == RESTORE_BYTES;

                    tvSlot.setText(slotOk ? "_b（正确）" : slot);
                    tvSlot.setTextColor(Color.parseColor(slotOk ? "#86EFAC" : "#FCA5A5"));

                    tvPayload.setText(payloadOk ? "就绪 (块 2,010,000)" : "缺失");
                    tvPayload.setTextColor(Color.parseColor(payloadOk ? "#86EFAC" : "#FCA5A5"));

                    tvDualImg.setText(dualImgOk ? "就绪 (3.11 MiB)" : "缺失/异常");
                    tvDualImg.setTextColor(Color.parseColor(dualImgOk ? "#86EFAC" : "#FCA5A5"));

                    if (bootIsStock) {
                        tvBootB.setText("原厂 Android");
                        tvBootB.setTextColor(Color.parseColor("#86EFAC"));
                    } else if (bootIsXnus) {
                        tvBootB.setText("已写 iOS 引导（待重启）");
                        tvBootB.setTextColor(Color.parseColor("#60A5FA"));
                    } else {
                        tvBootB.setText("未知 (" + bootMagic + ")");
                        tvBootB.setTextColor(Color.parseColor("#FCA5A5"));
                    }

                    tvBackup.setText(backupOk ? "已备份并就绪" : ("BOOTBK01".equals(bkMagic) ? "darwin 已有（本地缺）" : "未备份（切换时自动做）"));
                    tvBackup.setTextColor(Color.parseColor(backupOk ? "#86EFAC" : "#FBBF24"));

                    if (slotOk && payloadOk && dualImgOk) {
                        setBadge(backupOk ? "可切换" : "待备份", backupOk ? "#86EFAC" : "#93C5FD", backupOk ? "#143524" : "#172554");
                    } else {
                        setBadge("未就绪", "#FBBF24", "#3B2D10");
                    }
                    appendLog("状态已刷新。");
                }
                setBusy(false);
            });
        });
    }

    private void runBackupOnly() {
        setBusy(true);
        appendLog("开始备份原厂 boot_b 前 795 块到 darwin…");
        executor.execute(() -> {
            String err = ensureBootBackup();
            runOnUiThread(() -> {
                if (err == null) {
                    appendLog("成功：BOOTBK01 备份已写入 darwin 并回读校验通过。");
                } else {
                    appendLog("备份失败：" + err);
                }
                setBusy(false);
                refreshStatus();
            });
        });
    }

    private void doSwitchToIos() {
        setBusy(true);
        appendLog("开始准备一键切换到 iOS…");
        executor.execute(() -> {
            // Step 1: backup current stock boot_b head (only when boot_b is ANDROID!)
            String checkBoot = runSu("dd if=" + BOOT_DEV + " bs=1 count=8 2>/dev/null").output.trim();
            if ("ANDROID!".equals(checkBoot)) {
                String err = ensureBootBackup();
                if (err != null) {
                    final String fErr = err;
                    runOnUiThread(() -> {
                        appendLog("已中止（未修改 boot_b）：" + fErr);
                        setBusy(false);
                    });
                    return;
                }
                runOnUiThread(() -> appendLog("1/3 原厂 boot_b 备份校验通过。"));
            } else {
                String err = verifyExistingBackup();
                if (err != null) {
                    final String fErr = err;
                    runOnUiThread(() -> {
                        appendLog("已中止（boot_b 非原厂且备份异常）：" + fErr);
                        setBusy(false);
                    });
                    return;
                }
                runOnUiThread(() -> appendLog("1/3 boot_b 已是 iOS 引导，已有备份校验通过。"));
            }

            // Step 2: write pandora-v62-dualboot.img to boot_b head and verify SHA-256
            String writeScript = ""
                    + "set -e\n"
                    + "if [ \"$(getprop ro.boot.slot_suffix)\" != \"_b\" ]; then echo '槽位不是 _b'; exit 2; fi\n"
                    + "if [ \"$(wc -c < " + DUALBOOT_IMG + " | tr -d ' ')\" != \"" + RESTORE_BYTES + "\" ]; then echo '引导镜像大小异常'; exit 3; fi\n"
                    + "SRC_SHA=$(sha256sum " + DUALBOOT_IMG + " | awk '{print $1}')\n"
                    + "if [ -f " + DUALBOOT_SHA + " ]; then\n"
                    + "  WANT=$(awk '{print $1}' " + DUALBOOT_SHA + ")\n"
                    + "  if [ \"$SRC_SHA\" != \"$WANT\" ]; then echo '引导镜像 SHA-256 不匹配'; exit 4; fi\n"
                    + "fi\n"
                    + "dd if=" + DUALBOOT_IMG + " of=" + BOOT_DEV + " bs=4096 count=" + RESTORE_BLOCKS + " conv=notrunc,fsync status=none\n"
                    + "READ_SHA=$(dd if=" + BOOT_DEV + " bs=4096 count=" + RESTORE_BLOCKS + " status=none | sha256sum | awk '{print $1}')\n"
                    + "if [ \"$READ_SHA\" != \"$SRC_SHA\" ]; then echo 'boot_b 回读校验失败'; exit 5; fi\n"
                    + "echo OK:$SRC_SHA\n";
            ExecResult wr = runSu(writeScript);
            if (wr.exitCode != 0) {
                runOnUiThread(() -> {
                    appendLog("写入 boot_b 失败：" + wr.output.trim());
                    setBusy(false);
                    refreshStatus();
                });
                return;
            }
            runOnUiThread(() -> appendLog("2/3 自启引导镜像已写入 boot_b 并回读校验通过！"));

            // Step 3: reboot into iOS (loader.efi will restore stock boot_b automatically)
            runOnUiThread(() -> appendLog("3/3 正在重启进入 iOS…"));
            runSu("sync && reboot");
        });
    }

    private String ensureBootBackup() {
        // Verify GPT start/end of boot_b via sysfs (512-byte sectors)
        ExecResult g = runSu("SLOT=$(getprop ro.boot.slot_suffix); "
                + "BSZ=$(blockdev --getsize64 " + BOOT_DEV + "); "
                + "NODE=$(readlink -f " + BOOT_DEV + "); "
                + "BASE=$(basename $NODE); "
                + "ST=$(cat /sys/class/block/$BASE/start); "
                + "SZ=$(cat /sys/class/block/$BASE/size); "
                + "echo \"$SLOT|$BSZ|$ST|$SZ\"");
        if (g.exitCode != 0) return "读取 boot_b 信息失败";
        String[] parts = g.output.trim().split("\\|");
        if (parts.length != 4 || !"_b".equals(parts[0])) return "槽位不是 _b";
        long bsz = parseLong(parts[1]);
        long st512 = parseLong(parts[2]);
        long sz512 = parseLong(parts[3]);
        if (bsz != BOOT_SIZE || st512 / 8 != BOOT_START_LBA || sz512 / 8 != BOOT_BLOCKS) {
            return "boot_b GPT 范围不匹配 (" + st512 / 8 + "+" + sz512 / 8 + ")";
        }

        // Read stock head into STOCK_HEAD and compute SHA-256
        String capScript = ""
                + "set -e\n"
                + "mkdir -p " + BASE_DIR + "\n"
                + "BM=$(dd if=" + BOOT_DEV + " bs=1 count=8 2>/dev/null)\n"
                + "if [ \"$BM\" != \"ANDROID!\" ]; then echo 'NOT_ANDROID'; exit 2; fi\n"
                + "dd if=" + BOOT_DEV + " of=" + STOCK_HEAD + " bs=4096 count=" + RESTORE_BLOCKS + " status=none\n"
                + "sync\n"
                + "sha256sum " + STOCK_HEAD + " | awk '{print $1}'\n";
        ExecResult cap = runSu(capScript);
        if (cap.exitCode != 0) return "截取原厂 boot_b 失败: " + cap.output.trim();
        String shaHex = cap.output.trim();
        if (shaHex.length() != 64) return "原厂 boot_b SHA-256 异常: " + shaHex;

        // Fast path: if darwin already holds identical BOOTBK01 backup, skip rewrite
        ExecResult fast = runSu("H=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + DARWIN_BOOTBK_BLOCK + " count=1 2>/dev/null | dd bs=1 count=8 2>/dev/null); "
                + "S=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + (DARWIN_BOOTBK_BLOCK + 1) + " count=" + RESTORE_BLOCKS + " 2>/dev/null | sha256sum | awk '{print $1}'); "
                + "echo \"$H|$S\"");
        if (fast.exitCode == 0 && ("BOOTBK01|" + shaHex).equals(fast.output.trim())) {
            runSu("echo '" + shaHex + "' > " + STOCK_HEAD_SHA);
            return null;
        }

        // Build exact 4096-byte BOOTBK01 header in Java
        byte[] hdrBytes = new byte[4096];
        ByteBuffer bb = ByteBuffer.wrap(hdrBytes).order(ByteOrder.LITTLE_ENDIAN);
        bb.put("BOOTBK01".getBytes(StandardCharsets.US_ASCII));
        bb.putInt(1);
        bb.putInt(RESTORE_BLOCKS);
        bb.putLong(BOOT_START_LBA);
        bb.putLong(BOOT_END_LBA);
        bb.putLong(BOOT_BLOCKS);
        bb.put(hexToBytes(shaHex));

        File localHdr = new File(getCacheDir(), "bootbk.hdr.bin");
        try (FileOutputStream fos = new FileOutputStream(localHdr)) {
            fos.write(hdrBytes);
        } catch (Exception e) {
            return "生成 BOOTBK01 头失败: " + e.getMessage();
        }
        String localHdrPath = localHdr.getAbsolutePath();
        String writeBk = ""
                + "set -e\n"
                + "cp '" + localHdrPath + "' " + BOOTBK_HDR_TMP + "\n"
                + "chmod 600 " + BOOTBK_HDR_TMP + "\n"
                + "dd if=" + BOOTBK_HDR_TMP + " of=" + DARWIN_DEV + " bs=4096 seek=" + DARWIN_BOOTBK_BLOCK + " count=1 conv=notrunc,fsync status=none\n"
                + "dd if=" + STOCK_HEAD + " of=" + DARWIN_DEV + " bs=4096 seek=" + (DARWIN_BOOTBK_BLOCK + 1) + " count=" + RESTORE_BLOCKS + " conv=notrunc,fsync status=none\n"
                + "RB_HDR=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + DARWIN_BOOTBK_BLOCK + " count=1 status=none | sha256sum | awk '{print $1}')\n"
                + "WH_HDR=$(sha256sum " + BOOTBK_HDR_TMP + " | awk '{print $1}')\n"
                + "if [ \"$RB_HDR\" != \"$WH_HDR\" ]; then echo 'BOOTBK01 头回读不一致'; exit 3; fi\n"
                + "RB_DATA=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + (DARWIN_BOOTBK_BLOCK + 1) + " count=" + RESTORE_BLOCKS + " status=none | sha256sum | awk '{print $1}')\n"
                + "if [ \"$RB_DATA\" != '" + shaHex + "' ]; then echo 'BOOTBK01 数据回读不一致'; exit 4; fi\n"
                + "echo '" + shaHex + "' > " + STOCK_HEAD_SHA + "\n"
                + "rm -f " + BOOTBK_HDR_TMP + "\n";
        ExecResult bk = runSu(writeBk);
        localHdr.delete();
        if (bk.exitCode != 0) return bk.output.trim();
        return null;
    }

    private String verifyExistingBackup() {
        ExecResult r = runSu("set -e\n"
                + "H=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + DARWIN_BOOTBK_BLOCK + " count=1 status=none | dd bs=1 count=8 2>/dev/null)\n"
                + "if [ \"$H\" != \"BOOTBK01\" ]; then echo '无 BOOTBK01 备份'; exit 2; fi\n"
                + "if [ ! -f " + STOCK_HEAD_SHA + " ]; then echo '无本地备份哈希'; exit 3; fi\n"
                + "WANT=$(cat " + STOCK_HEAD_SHA + " | tr -d ' \\n')\n"
                + "GOT=$(dd if=" + DARWIN_DEV + " bs=4096 skip=" + (DARWIN_BOOTBK_BLOCK + 1) + " count=" + RESTORE_BLOCKS + " status=none | sha256sum | awk '{print $1}')\n"
                + "if [ \"$GOT\" != \"$WANT\" ]; then echo '备份 SHA-256 不一致'; exit 4; fi\n");
        return r.exitCode == 0 ? null : r.output.trim();
    }

    private void restoreBootB() {
        String script = ""
                + "set -e\n"
                + "if [ ! -f " + STOCK_HEAD + " ]; then echo '缺少本地备份'; exit 2; fi\n"
                + "WANT=$(sha256sum " + STOCK_HEAD + " | awk '{print $1}')\n"
                + "if [ -f " + STOCK_HEAD_SHA + " ]; then\n"
                + "  REC=$(cat " + STOCK_HEAD_SHA + " | tr -d ' \\n')\n"
                + "  if [ \"$WANT\" != \"$REC\" ]; then echo '本地备份校验损坏'; exit 3; fi\n"
                + "fi\n"
                + "dd if=" + STOCK_HEAD + " of=" + BOOT_DEV + " bs=4096 count=" + RESTORE_BLOCKS + " conv=notrunc,fsync status=none\n"
                + "GOT=$(dd if=" + BOOT_DEV + " bs=4096 count=" + RESTORE_BLOCKS + " status=none | sha256sum | awk '{print $1}')\n"
                + "if [ \"$GOT\" != \"$WANT\" ]; then echo 'boot_b 回读校验失败'; exit 4; fi\n"
                + "echo 'boot_b 已还原为原厂并校验通过。'\n";
        runSimpleTask("还原原厂 boot_b", script, true);
    }

    private void runSimpleTask(String label, String script, boolean refreshAfter) {
        setBusy(true);
        appendLog("开始：" + label + "…");
        executor.execute(() -> {
            ExecResult res = runSu(script);
            runOnUiThread(() -> {
                if (!res.output.trim().isEmpty()) appendLog(res.output.trim());
                appendLog(res.exitCode == 0 ? ("完成：" + label) : ("失败：" + label + " (exit=" + res.exitCode + ")"));
                setBusy(false);
                if (refreshAfter) refreshStatus();
            });
        });
    }

    private ExecResult runSu(String script) {
        StringBuilder sb = new StringBuilder();
        try {
            Process p = new ProcessBuilder("su", "-c", "sh")
                    .redirectErrorStream(true)
                    .start();
            try (DataOutputStream os = new DataOutputStream(p.getOutputStream())) {
                os.write((script + "\nexit\n").getBytes(StandardCharsets.UTF_8));
                os.flush();
            }
            try (BufferedReader br = new BufferedReader(
                    new InputStreamReader(p.getInputStream(), StandardCharsets.UTF_8))) {
                String line;
                while ((line = br.readLine()) != null) {
                    if (sb.length() > 0) sb.append('\n');
                    sb.append(line);
                }
            }
            return new ExecResult(p.waitFor(), sb.toString());
        } catch (Exception e) {
            return new ExecResult(-1, e.getClass().getSimpleName() + ": " + e.getMessage());
        }
    }

    private void setBusy(boolean b) {
        busy = b;
        updateButtonStates();
    }

    private void updateButtonStates() {
        boolean en = !busy;
        btnSwitch.setEnabled(en);
        btnBackup.setEnabled(en && bootIsStock);
        btnRestore.setEnabled(en && backupOk);
        btnFastboot.setEnabled(en);
        btnRefresh.setEnabled(en);
        btnSwitch.setAlpha(en ? ((slotOk && payloadOk && dualImgOk) ? 1f : 0.55f) : 0.4f);
        btnBackup.setAlpha((en && bootIsStock) ? 1f : 0.35f);
        btnRestore.setAlpha((en && backupOk) ? 1f : 0.35f);
        btnFastboot.setAlpha(en ? 1f : 0.4f);
        btnRefresh.setAlpha(en ? 1f : 0.4f);
    }

    private void setBadge(String text, String fg, String bg) {
        statusBadge.setText(text);
        statusBadge.setTextColor(Color.parseColor(fg));
        statusBadge.setBackground(roundRect(bg, 999, fg));
    }

    private void appendLog(String msg) {
        String ts = new SimpleDateFormat("HH:mm:ss", Locale.US).format(new Date());
        String prev = tvLog.getText().toString();
        String line = "[" + ts + "] " + msg;
        String next = prev.isEmpty() ? line : prev + "\n" + line;
        if (next.length() > 4000) next = next.substring(next.length() - 4000);
        tvLog.setText(next);
    }

    private void showInfo(String title, String msg) {
        new AlertDialog.Builder(this)
                .setTitle(title)
                .setMessage(msg)
                .setPositiveButton("知道了", null)
                .show();
    }

    private LinearLayout makeCard() {
        LinearLayout card = new LinearLayout(this);
        card.setOrientation(LinearLayout.VERTICAL);
        card.setPadding(dp(16), dp(12), dp(16), dp(12));
        card.setBackground(roundRect("#141B29", 16, "#243045"));
        return card;
    }

    private TextView addRow(LinearLayout parent, String label) {
        LinearLayout row = new LinearLayout(this);
        row.setOrientation(LinearLayout.HORIZONTAL);
        row.setPadding(0, dp(3), 0, dp(3));
        TextView left = makeText(label, 13, "#94A3B8", false);
        TextView right = makeText("-", 13, "#E5E7EB", true);
        right.setGravity(Gravity.END);
        row.addView(left, new LinearLayout.LayoutParams(dp(120), ViewGroup.LayoutParams.WRAP_CONTENT));
        row.addView(right, new LinearLayout.LayoutParams(0, ViewGroup.LayoutParams.WRAP_CONTENT, 1f));
        parent.addView(row);
        return right;
    }

    private Button makeButton(String text, String bgHex, String fgHex, int heightDp) {
        Button b = new Button(this);
        b.setAllCaps(false);
        b.setText(text);
        b.setTextSize(TypedValue.COMPLEX_UNIT_SP, 14);
        b.setTextColor(Color.parseColor(fgHex));
        b.setTypeface(Typeface.DEFAULT_BOLD);
        b.setSingleLine(true);
        b.setBackground(roundRect(bgHex, 14, "#334155"));
        b.setLayoutParams(new LinearLayout.LayoutParams(
                ViewGroup.LayoutParams.MATCH_PARENT, dp(heightDp)));
        return b;
    }

    private TextView makeText(String text, int sp, String colorHex, boolean bold) {
        TextView tv = new TextView(this);
        tv.setText(text);
        tv.setTextSize(TypedValue.COMPLEX_UNIT_SP, sp);
        tv.setTextColor(Color.parseColor(colorHex));
        if (bold) tv.setTypeface(Typeface.DEFAULT_BOLD);
        return tv;
    }

    private GradientDrawable roundRect(String fillHex, int radiusDp, String strokeHex) {
        GradientDrawable d = new GradientDrawable();
        d.setColor(Color.parseColor(fillHex));
        d.setCornerRadius(dp(radiusDp));
        d.setStroke(dp(1), Color.parseColor(strokeHex));
        return d;
    }

    private void addSpacer(LinearLayout parent, int heightDp) {
        View v = new View(this);
        parent.addView(v, new LinearLayout.LayoutParams(ViewGroup.LayoutParams.MATCH_PARENT, dp(heightDp)));
    }

    private int dp(int v) {
        return Math.round(TypedValue.applyDimension(
                TypedValue.COMPLEX_UNIT_DIP, v, getResources().getDisplayMetrics()));
    }

    private static byte[] hexToBytes(String hex) {
        byte[] out = new byte[hex.length() / 2];
        for (int i = 0; i < out.length; i++) {
            out[i] = (byte) Integer.parseInt(hex.substring(i * 2, i * 2 + 2), 16);
        }
        return out;
    }

    private static String val(String output, String key) {
        String prefix = key + "=";
        for (String line : output.split("\n")) {
            if (line.startsWith(prefix)) return line.substring(prefix.length()).trim();
        }
        return "";
    }

    private static long parseLong(String s) {
        try {
            return Long.parseLong(s.trim());
        } catch (Exception e) {
            return 0L;
        }
    }

    private static class ExecResult {
        final int exitCode;
        final String output;

        ExecResult(int exitCode, String output) {
            this.exitCode = exitCode;
            this.output = output;
        }
    }
}
