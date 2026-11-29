package org.firstinspires.ftc.teamcode.subsystems;

import android.os.Environment;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import org.firstinspires.ftc.teamcode.Constants;

/**
 * Writes rows to a CSV file on the Control Hub: /sdcard/FIRST/data/<name>_<run#>[_<label>].csv
 * e.g. shooter_007_2300burst.csv. The run number counts up by itself (the Control Hub clock
 * is often wrong, so dates aren't used). Set Constants.LOG_LABEL in Dashboard before a run
 * to tag the file, e.g. "2300burst" or "feed07".
 *
 * Copy it to a laptop with Android Studio's Device Explorer, or with:
 *   adb connect 192.168.43.1:5555
 *   adb pull /sdcard/FIRST/data/
 *
 * Never throws: if the file can't be written, logging just stops and the robot keeps running.
 */
public class CsvLogger {

    private static final String FOLDER = "FIRST/data";
    private static final int FLUSH_EVERY_ROWS = 50; // save to disk often so a crash loses little

    private BufferedWriter writer;
    private String path = "(not open)";
    private int rows = 0;

    public CsvLogger(String name, String header) {
        try {
            File dir = new File(Environment.getExternalStorageDirectory(), FOLDER);
            //noinspection ResultOfMethodCallIgnored
            dir.mkdirs();
            String label = cleanLabel(Constants.LOG_LABEL);
            File file = new File(dir, String.format("%s_%03d%s.csv",
                    name, nextRunNumber(dir, name), label.isEmpty() ? "" : "_" + label));
            writer = new BufferedWriter(new FileWriter(file));
            path = file.getAbsolutePath();
            writer.write(header);
            writer.newLine();
        } catch (IOException e) {
            writer = null;
            path = "ERROR: " + e.getMessage();
        }
    }

    /** 1 + the highest run number already used by files named <name>_NNN... in dir. */
    private static int nextRunNumber(File dir, String name) {
        int max = 0;
        File[] files = dir.listFiles();
        if (files != null) {
            String prefix = name + "_";
            for (File f : files) {
                String n = f.getName();
                // Must be exactly 3 digits followed by '.' or '_' (skips old date-named files)
                if (!n.startsWith(prefix) || n.length() < prefix.length() + 4) continue;
                char after = n.charAt(prefix.length() + 3);
                if (after != '.' && after != '_') continue;
                try {
                    max = Math.max(max, Integer.parseInt(n.substring(prefix.length(), prefix.length() + 3)));
                } catch (NumberFormatException ignored) {
                    // older date-named files, skip
                }
            }
        }
        return max + 1;
    }

    /** Keep only letters, digits, '-' and '_' so the label is a safe file name. */
    private static String cleanLabel(String label) {
        if (label == null) return "";
        return label.trim().replaceAll("[^A-Za-z0-9_-]", "");
    }

    /** Write one row. Values are joined with commas. */
    public void log(Object... values) {
        if (writer == null) return;
        try {
            StringBuilder line = new StringBuilder();
            for (int i = 0; i < values.length; i++) {
                if (i > 0) line.append(',');
                line.append(values[i]);
            }
            writer.write(line.toString());
            writer.newLine();
            rows++;
            if (rows % FLUSH_EVERY_ROWS == 0) writer.flush();
        } catch (IOException e) {
            close();
            path = "ERROR: " + e.getMessage();
        }
    }

    public void close() {
        if (writer == null) return;
        try {
            writer.close();
        } catch (IOException ignored) {
        }
        writer = null;
    }

    public String getPath() { return path; }
    public int getRows() { return rows; }
}
