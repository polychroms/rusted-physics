package com.polychroms.rustedphysics;

import android.app.Activity;
import android.content.Intent;
import android.net.Uri;
import android.os.Build;
import android.provider.Settings;
import android.widget.Toast;

import org.json.JSONArray;
import org.json.JSONObject;

import java.io.BufferedInputStream;
import java.io.ByteArrayOutputStream;
import java.io.File;
import java.io.FileInputStream;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.InputStream;
import java.net.HttpURLConnection;
import java.net.URL;
import java.nio.charset.StandardCharsets;

/** Checks GitHub Releases for newer Rusted Physics APKs, downloads them, and invokes Android's installer. */
public class ApkUpdater {
    private static final String GITHUB_REPO = "polychroms/rusted-physics";
    private static final String LATEST_API = "https://api.github.com/repos/" + GITHUB_REPO + "/releases/latest";
    private static final String LATEST_WEB = "https://github.com/" + GITHUB_REPO + "/releases/latest";

    private final Activity activity;
    private final String currentVersion;

    private volatile String state = "idle";
    private volatile String latestVersion = "";
    private volatile String tagName = "";
    private volatile String title = "";
    private volatile String notes = "";
    private volatile String htmlUrl = "";
    private volatile String assetName = "";
    private volatile String downloadUrl = "";
    private volatile long assetSize = 0L;
    private volatile long downloadedBytes = 0L;
    private volatile String errorMsg = "";
    private volatile boolean pendingInstallAfterPerm = false;
    private volatile boolean busy = false;

    public ApkUpdater(Activity activity, String currentVersion) {
        this.activity = activity;
        this.currentVersion = normalizeVersion(currentVersion);
    }

    public String getCurrentVersion() {
        return currentVersion;
    }

    public synchronized void checkForUpdates(boolean silentOnError) {
        if (busy) return;
        busy = true;
        state = "checking";
        errorMsg = "";
        new Thread(() -> {
            try {
                ReleaseInfo info = fetchLatestRelease();
                if (compareVersions(info.version, currentVersion) > 0) {
                    tagName = info.tagName;
                    latestVersion = info.version;
                    title = info.title;
                    notes = info.notes;
                    htmlUrl = info.htmlUrl;
                    assetName = info.assetName;
                    downloadUrl = info.downloadUrl;
                    assetSize = info.assetSize;
                    downloadedBytes = 0L;
                    state = "available";
                } else {
                    latestVersion = info.version.isEmpty() ? currentVersion : info.version;
                    state = "up_to_date";
                }
            } catch (Exception e) {
                if (silentOnError) {
                    state = "idle";
                } else {
                    errorMsg = e.getMessage() != null ? e.getMessage() : "Update check failed";
                    state = "error";
                }
            } finally {
                busy = false;
            }
        }, "ApkUpdateCheck").start();
    }

    public synchronized void startDownloadAndInstall() {
        if ("ready".equals(state) || "need_permission".equals(state)) {
            File apk = getUpdateApkFile();
            if (apk.isFile() && apk.length() > 100_000L) {
                launchInstallerOnUiThread();
                return;
            }
        }
        if (busy || downloadUrl == null || downloadUrl.isEmpty()) return;
        busy = true;
        state = "downloading";
        downloadedBytes = 0L;
        errorMsg = "";

        final String urlToFetch = downloadUrl;
        new Thread(() -> {
            HttpURLConnection conn = null;
            try {
                conn = openFollowingRedirects(urlToFetch, 6, 15_000, 120_000);
                int code = conn.getResponseCode();
                if (code < 200 || code >= 300) {
                    throw new IOException("Download failed (HTTP " + code + ")");
                }
                long contentLen = conn.getContentLengthLong();
                if (contentLen > 0) {
                    assetSize = contentLen;
                }

                File dir = new File(activity.getCacheDir(), "updates");
                if (!dir.exists() && !dir.mkdirs()) {
                    throw new IOException("Cannot create update cache directory");
                }
                File partFile = new File(dir, "update.apk.part");
                File finalFile = getUpdateApkFile();

                try (InputStream in = new BufferedInputStream(conn.getInputStream());
                     FileOutputStream out = new FileOutputStream(partFile)) {
                    byte[] buf = new byte[16 * 1024];
                    long total = 0L;
                    int n;
                    while ((n = in.read(buf)) != -1) {
                        out.write(buf, 0, n);
                        total += n;
                        downloadedBytes = total;
                    }
                    out.flush();
                }

                if (partFile.length() < 100_000L || !hasZipMagic(partFile)) {
                    partFile.delete();
                    throw new IOException("Downloaded file is not a valid APK");
                }
                if (finalFile.exists()) {
                    finalFile.delete();
                }
                if (!partFile.renameTo(finalFile)) {
                    throw new IOException("Failed to finalize APK file");
                }

                state = "ready";
                launchInstallerOnUiThread();
            } catch (Exception e) {
                errorMsg = e.getMessage() != null ? e.getMessage() : "APK download failed";
                state = "error";
            } finally {
                if (conn != null) conn.disconnect();
                busy = false;
            }
        }, "ApkUpdateDownload").start();
    }

    public void onActivityResumed() {
        if (pendingInstallAfterPerm) {
            if (Build.VERSION.SDK_INT < 26 || activity.getPackageManager().canRequestPackageInstalls()) {
                pendingInstallAfterPerm = false;
                File apk = getUpdateApkFile();
                if (apk.isFile() && apk.length() > 100_000L) {
                    state = "ready";
                    launchInstallerOnUiThread();
                }
            }
        }
    }

    private void launchInstallerOnUiThread() {
        activity.runOnUiThread(() -> {
            if (Build.VERSION.SDK_INT >= 26 && !activity.getPackageManager().canRequestPackageInstalls()) {
                pendingInstallAfterPerm = true;
                state = "need_permission";
                Toast.makeText(
                        activity,
                        "Enable 'Install unknown apps' for Rusted Physics, then return to install update",
                        Toast.LENGTH_LONG).show();
                try {
                    Intent settings = new Intent(
                            Settings.ACTION_MANAGE_UNKNOWN_APP_SOURCES,
                            Uri.parse("package:" + activity.getPackageName()));
                    activity.startActivity(settings);
                } catch (Exception e) {
                    errorMsg = "Open Settings -> Apps -> Rusted Physics -> Install unknown apps";
                    state = "error";
                }
                return;
            }

            try {
                Intent install = new Intent(Intent.ACTION_VIEW);
                install.setDataAndType(ApkFileProvider.UPDATE_APK_URI, "application/vnd.android.package-archive");
                install.addFlags(Intent.FLAG_GRANT_READ_URI_PERMISSION | Intent.FLAG_ACTIVITY_NEW_TASK);
                activity.startActivity(install);
            } catch (Exception e) {
                errorMsg = "Could not open Android installer: " + e.getMessage();
                state = "error";
            }
        });
    }

    public String toStateJson() {
        try {
            JSONObject obj = new JSONObject();
            obj.put("state", state);
            obj.put("current_version", currentVersion);
            obj.put("latest", latestVersion);
            obj.put("tag_name", tagName);
            obj.put("title", title);
            obj.put("notes", notes);
            obj.put("html_url", htmlUrl);
            obj.put("asset_name", assetName);
            obj.put("asset_size", assetSize);
            obj.put("downloaded", downloadedBytes);
            obj.put("error", errorMsg);
            return obj.toString();
        } catch (Exception e) {
            return "{\"state\":\"idle\"}";
        }
    }

    private File getUpdateApkFile() {
        return new File(new File(activity.getCacheDir(), "updates"), "update.apk");
    }

    private static boolean hasZipMagic(File file) throws IOException {
        byte[] head = new byte[4];
        try (FileInputStream fis = new FileInputStream(file)) {
            if (fis.read(head) < 4) return false;
        }
        return head[0] == 0x50 && head[1] == 0x4B && head[2] == 0x03 && head[3] == 0x04;
    }

    private ReleaseInfo fetchLatestRelease() throws IOException {
        try {
            HttpURLConnection conn = openFollowingRedirects(LATEST_API, 4, 10_000, 15_000);
            try {
                conn.setRequestProperty("Accept", "application/vnd.github+json");
                int code = conn.getResponseCode();
                if (code >= 200 && code < 300) {
                    String body = readUtf8(conn.getInputStream());
                    JSONObject rel = new JSONObject(body);
                    String tag = rel.optString("tag_name", "");
                    if (tag.isEmpty()) {
                        throw new IOException("GitHub release missing tag_name");
                    }
                    String ver = normalizeVersion(tag);
                    JSONArray assets = rel.optJSONArray("assets");
                    String chosenName = "";
                    String chosenUrl = "";
                    long chosenSize = 0L;
                    if (assets != null) {
                        for (int i = 0; i < assets.length(); i++) {
                            JSONObject a = assets.optJSONObject(i);
                            if (a == null) continue;
                            String name = a.optString("name", "");
                            String url = a.optString("browser_download_url", "");
                            if (name.toLowerCase().endsWith(".apk") && !url.isEmpty()) {
                                boolean prefer = chosenName.isEmpty() || name.toLowerCase().contains("universal");
                                if (prefer) {
                                    chosenName = name;
                                    chosenUrl = url;
                                    chosenSize = a.optLong("size", 0L);
                                }
                            }
                        }
                    }
                    if (chosenUrl.isEmpty()) {
                        throw new IOException("No Android APK asset found in release " + tag);
                    }
                    String relTitle = rel.optString("name", "").trim();
                    if (relTitle.isEmpty()) relTitle = "Rusted Physics " + tag;
                    String relHtml = rel.optString("html_url", "");
                    if (relHtml.isEmpty()) {
                        relHtml = "https://github.com/" + GITHUB_REPO + "/releases/tag/" + tag;
                    }
                    return new ReleaseInfo(
                            tag, ver, relTitle, rel.optString("body", "").trim(),
                            relHtml, chosenName, chosenUrl, chosenSize);
                }
            } finally {
                conn.disconnect();
            }
        } catch (Exception ignored) {
            // Fall through to redirect lookup if GitHub API rate-limits anonymous IPs.
        }
        return fetchViaRedirect();
    }

    private ReleaseInfo fetchViaRedirect() throws IOException {
        HttpURLConnection conn = (HttpURLConnection) new URL(LATEST_WEB).openConnection();
        conn.setInstanceFollowRedirects(false);
        conn.setConnectTimeout(10_000);
        conn.setReadTimeout(15_000);
        conn.setRequestProperty("User-Agent", "RustedPhysics/" + currentVersion);
        try {
            int code = conn.getResponseCode();
            String loc = conn.getHeaderField("Location");
            if (code >= 300 && code < 400 && loc != null) {
                int idx = loc.lastIndexOf("/tag/");
                if (idx >= 0) {
                    String tag = loc.substring(idx + 5).split("[?#]")[0].trim();
                    if (!tag.isEmpty()) {
                        String ver = normalizeVersion(tag);
                        String apkName = "Rusted_Physics-" + ver + "-universal.apk";
                        String url = "https://github.com/" + GITHUB_REPO + "/releases/download/" + tag + "/" + apkName;
                        String html = "https://github.com/" + GITHUB_REPO + "/releases/tag/" + tag;
                        return new ReleaseInfo(tag, ver, "Rusted Physics " + tag, "", html, apkName, url, 0L);
                    }
                }
            }
            throw new IOException("Could not reach GitHub Releases (HTTP " + code + ")");
        } finally {
            conn.disconnect();
        }
    }

    private HttpURLConnection openFollowingRedirects(
            String urlStr, int maxHops, int connectMs, int readMs) throws IOException {
        String current = urlStr;
        for (int hop = 0; hop <= maxHops; hop++) {
            HttpURLConnection conn = (HttpURLConnection) new URL(current).openConnection();
            conn.setInstanceFollowRedirects(false);
            conn.setConnectTimeout(connectMs);
            conn.setReadTimeout(readMs);
            conn.setRequestProperty("User-Agent", "RustedPhysics/" + currentVersion);
            int code = conn.getResponseCode();
            if (code == 301 || code == 302 || code == 303 || code == 307 || code == 308) {
                String loc = conn.getHeaderField("Location");
                conn.disconnect();
                if (loc == null || loc.isEmpty()) {
                    throw new IOException("Redirect without Location header");
                }
                current = new URL(new URL(current), loc).toString();
                continue;
            }
            return conn;
        }
        throw new IOException("Too many redirects while contacting GitHub");
    }

    private static String readUtf8(InputStream in) throws IOException {
        try (InputStream src = in; ByteArrayOutputStream out = new ByteArrayOutputStream()) {
            byte[] buf = new byte[8192];
            int n;
            while ((n = src.read(buf)) != -1) {
                out.write(buf, 0, n);
            }
            return new String(out.toByteArray(), StandardCharsets.UTF_8);
        }
    }

    static String normalizeVersion(String v) {
        if (v == null) return "";
        String s = v.trim();
        while (s.startsWith("v") || s.startsWith("V")) {
            s = s.substring(1);
        }
        return s;
    }

    static int compareVersions(String a, String b) {
        String[] pa = normalizeVersion(a).split("[^0-9]+");
        String[] pb = normalizeVersion(b).split("[^0-9]+");
        int n = Math.max(pa.length, pb.length);
        for (int i = 0; i < n; i++) {
            long da = (i < pa.length && !pa[i].isEmpty()) ? parseLongSafe(pa[i]) : 0L;
            long db = (i < pb.length && !pb[i].isEmpty()) ? parseLongSafe(pb[i]) : 0L;
            if (da != db) {
                return Long.compare(da, db);
            }
        }
        return 0;
    }

    private static long parseLongSafe(String s) {
        try {
            return Long.parseLong(s);
        } catch (NumberFormatException e) {
            return 0L;
        }
    }

    private static final class ReleaseInfo {
        final String tagName;
        final String version;
        final String title;
        final String notes;
        final String htmlUrl;
        final String assetName;
        final String downloadUrl;
        final long assetSize;

        ReleaseInfo(
                String tagName, String version, String title, String notes,
                String htmlUrl, String assetName, String downloadUrl, long assetSize) {
            this.tagName = tagName;
            this.version = version;
            this.title = title;
            this.notes = notes;
            this.htmlUrl = htmlUrl;
            this.assetName = assetName;
            this.downloadUrl = downloadUrl;
            this.assetSize = assetSize;
        }
    }
}
