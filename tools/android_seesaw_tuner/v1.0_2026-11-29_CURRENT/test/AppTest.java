// =============================================================================================
//  ELC275 DRONE PROJECT  -  Ethan DiMeo
//  File    : tools/android_seesaw_tuner/v1.0_2026-11-29_CURRENT/test/AppTest.java
//  What    : PC (JVM) test of the Seesaw Tuner app 1.0: run parser, time axis, staircase target, 2-motor mixer and
//            commands, on REAL seesaw firmware 2.0 output
//  Date    : 2026-11-29
//  Run     : sh run_test.sh (after the seesaw v2.0 host_tests/run_tests.sh)
//  METHODS: check(), read(), main()
//  Every method below has a '// ---- name()' title line with what it does.

// JVM test of the Seesaw Tuner app 1.0 against REAL seesaw firmware 2.0 output (files written by the
// seesaw's host_tests/run_tests.sh into fw_out): run parsing, time axis, the staircase target of a
// sequence, the two-motor mixer, the sequence / adjust commands. No phone needed.
package edu.dtcc.elc275.seesaw;   // same package: tests the app's own (package-private) methods
import java.nio.file.*;
import java.util.*;

public class AppTest {
    static int fails = 0;
    // ---- check() ----------------------------------------------------------------------------
    //      Prints PASS or FAIL for one check.
    static void check(boolean c, String m) { System.out.println((c ? "PASS  " : "FAIL  ") + m); if (!c) fails++; }

    static class Run { String[] begin; int total, got; float[] a, u; List<String> rd = new ArrayList<>(); }
    // ---- read() -----------------------------------------------------------------------------
    //      Reads one firmware output file: RUN_BEGIN and every RD line into the arrays.
    static Run read(Path p) throws Exception {
        Run r = new Run();
        for (String s : Files.readAllLines(p)) {
            String[] f = s.split(",");
            if (f[0].equals("RUN_BEGIN")) { r.begin = f; r.total = Integer.parseInt(f[1]); r.a = new float[r.total]; r.u = new float[r.total]; }
            else if (f[0].equals("RD") && r.begin != null) { r.got += MainActivity.parseRd(f, r.total, r.a, r.u); r.rd.add(s); }
        }
        return r;
    }

    // ---- main() -----------------------------------------------------------------------------
    //      Runs the checks on the seesaw firmware's own output: sequence and step test runs,
    //      the staircase vs the firmware's targets, the mixer vs its ESC pulses, the commands.
    public static void main(String[] args) throws Exception {
        Path dir = Paths.get(args[0]);

        // 1. a sequence from the phone: kind 2, every 4th sample, the angles in RUN_BEGIN
        Run q = read(dir.resolve("phone_seesaw_seq.txt"));
        String[] b = q.begin;
        check(b != null && b.length == 23 && b[14].equals("4") && b[15].equals("2") && b[16].equals("2000") && b[17].equals("5"),
              "sequence RUN_BEGIN: 23 fields, dec 4, kind 2, 2000 ms, 5 angles");
        float[] ang = new float[5];
        for (int i = 0; i < 5; i++) ang[i] = Float.parseFloat(b[18 + i]);
        check(Arrays.equals(ang, new float[]{0, 15, -15, 10, 0}) && q.total == 512 && q.got == 512, "angles 0 / 15 / -15 / 10 / 0, all 512 points received");
        List<Integer> nums = new ArrayList<>();
        for (String s : q.rd) { String[] f = s.split(","); for (int i = 2; i < f.length; i++) nums.add(Integer.parseInt(f[i])); }
        boolean ok = nums.size() == 2 * 512;
        for (int k = 0; ok && k < 512; k++) ok = q.a[k] == nums.get(2 * k) / 10f && q.u[k] == nums.get(2 * k + 1);
        check(ok, "every point's beam angle (0.1 deg) and RC (us) in the right place");
        int pre = Integer.parseInt(b[2]);
        float[] t = MainActivity.runTimes(512, pre, 4);
        check(pre == 12 && Math.abs(t[12]) < 1e-6 && Math.abs(t[13] - 0.016f) < 1e-6 && Math.abs(t[0] + 0.192f) < 1e-6,
              "time axis: point 12 is t = 0 (the first step), 16 ms apart, starts at -0.192 s");
        float[] sp = MainActivity.runTargets(512, pre, 4, 2, 0, 15, 2000, ang);
        // the PC recording of the same sequence has the firmware's own target for every 4 ms sample
        List<Float> pcSp = new ArrayList<>();
        for (String s : Files.readAllLines(dir.resolve("pc_seesaw_seq.txt"))) {
            String[] f = s.split(",");
            if (f[0].equals("D") && f.length == 11) pcSp.add(Float.parseFloat(f[3]));
        }
        ok = pcSp.size() == 2050;
        for (int j = 0; ok && j < 512; j++) ok = sp[j] == pcSp.get(2 + 4 * j);          // point j = sample 2 + 4 j
        check(ok, "staircase target of all 512 points = the firmware's target at the same 4 ms sample (PC recording)");
        // the beam really followed: last 0.2 s of each step within 1 deg (physics test data)
        float[] want = {15, -15, 10, 0};
        ok = true;
        for (int s = 0; s < 4; s++) {
            float sum = 0; int n = 0;
            for (int j = 0; j < 512; j++) if (t[j] > (s + 1) * 2.0f - 0.2f && t[j] < (s + 1) * 2.0f) { sum += q.a[j]; n++; }
            ok &= n > 5 && Math.abs(sum / n - want[s]) < 1.0f;
        }
        check(ok, "on the graph: the beam reaches 15, -15, 10, 0 by the end of each 2 s step");
        float[][] m = MainActivity.motors2(1500, q.u, 512);
        int end = pre; while (end < 512 && t[end] < 2.0f - 1e-6f) end++;
        String met = MainActivity.metrics(t, q.a, m[0], m[1], pre, end, 0, 15);
        check(met.contains("rise 10-90%") && met.contains("overshoot") && end == 12 + 125, "sequence numbers are for the first step (0 -> 15): " + met.replace('\n', ' '));

        // 2. a step test from the phone: kind 0, every 2nd sample
        Run st = read(dir.resolve("phone_seesaw_step.txt"));
        check(st.begin != null && st.begin.length == 16 && st.begin[14].equals("2") && st.begin[15].equals("0") && st.total == 400 && st.got == 400,
              "step test RUN_BEGIN: 16 fields, dec 2, kind 0, 400 points received");
        float[] ts = MainActivity.runTimes(400, 25, 2);
        float[] sps = MainActivity.runTargets(400, 25, 2, 0, 0, 10, 0, null);
        check(Math.abs(ts[25]) < 1e-6 && Math.abs(ts[26] - 0.008f) < 1e-6 && sps[24] == 0 && sps[25] == 10, "step test: point 25 = t 0, 8 ms apart, target 0 -> 10");
        float[][] ms = MainActivity.motors2(1500, st.u, 400);
        String ms2 = MainActivity.metrics(ts, st.a, ms[0], ms[1], 25, 400, 0, 10);
        check(ms2.contains("rise 10-90%") && !ms2.contains("not settled"), "step test numbers: " + ms2.replace('\n', ' '));

        // 3. the phone's mixer vs the firmware's ESC pulses (PC recording: RC = P + I + D, no lean offset)
        int n = 0, bad = 0;
        for (String s : Files.readAllLines(dir.resolve("pc_seesaw_step.txt"))) {
            String[] f = s.split(",");
            if (!f[0].equals("D") || f.length != 11) continue;
            float e1 = Float.parseFloat(f[4]), e2 = Float.parseFloat(f[8]);
            float rc = Float.parseFloat(f[5]) + Float.parseFloat(f[6]) + Float.parseFloat(f[7]);
            if (Math.abs(rc) > 499) continue;
            float[][] mm = MainActivity.motors2(1500, new float[]{rc}, 1);
            if (Math.abs(mm[0][0] - e1) > 1.01f || Math.abs(mm[1][0] - e2) > 1.01f) bad++;
            n++;
        }
        check(n > 500 && bad == 0, "phone mixer ESC 1 = T + RC, ESC 2 = T - RC matches the firmware on " + n + " real samples (1 us rounding)");

        // 4. commands
        StringBuilder why = new StringBuilder();
        float[] a = MainActivity.parseAngles("0, 15, -15, 10, 0", why);
        check(a != null && a.length == 5 && MainActivity.seqCommand(2000, a).equals("Q,2000,0,15,-15,10,0"), "sequence command Q,2000,0,15,-15,10,0");
        check(MainActivity.parseAngles("0 12.5;-20", new StringBuilder()).length == 3, "angles split at commas, spaces or ;");
        why.setLength(0); check(MainActivity.parseAngles("0, 30", why) == null && why.toString().contains("-25 to +25"), "30 deg refused (posts at 30)");
        why.setLength(0); check(MainActivity.parseAngles("0,1,2,3,4,5", why) == null && why.toString().contains("at most 5"), "6 angles refused");
        why.setLength(0); check(MainActivity.parseAngles("7", why) == null && why.toString().contains("at least 2"), "1 angle refused");
        check(MainActivity.seqStepMs(2f, 5) == 2000 && MainActivity.seqStepMs(8f, 5) == 3750 && MainActivity.seqStepMs(0.1f, 3) == 500,
              "step time: 2 s kept; 4 steps x 8 s held to 3750 ms (15 s phone limit); at least 500 ms");
        check(MainActivity.seqTarget(2000, a, -1) == 0 && MainActivity.seqTarget(2000, a, 0) == 15 && MainActivity.seqTarget(2000, a, 499) == 15
              && MainActivity.seqTarget(2000, a, 500) == -15 && MainActivity.seqTarget(2000, a, 99999) == 0, "staircase: same step samples as tuner.c (every ms / 4)");
        int[] o = {0, 300, -7};
        o[1] = MainActivity.clampAdj(o[1]);
        check(MainActivity.offsetCommand(o).equals("O,200,-7"), "motor adjust: O,left,right, held at +/-200 us");
        check(MainActivity.powerUpGains("+1.0000", "+0.0000", "+0.0000") && !MainActivity.powerUpGains("+4.0000", "+1.5000", "+0.8000"),
              "power-up gains (1, 0, 0) recognised (only then does the phone send its saved gains)");
        check(MainActivity.angleList(a).equals("0 / 15 / -15 / 10 / 0") && MainActivity.trimNum("+4.0480").equals("4.048"), "labels: 0 / 15 / -15 / 10 / 0, 4.048");
        System.out.println(fails == 0 ? "\nall passed" : "\n" + fails + " failure(s)");
        System.exit(fails == 0 ? 0 : 1);
    }
}
