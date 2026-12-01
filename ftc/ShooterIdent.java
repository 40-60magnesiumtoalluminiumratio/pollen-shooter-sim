package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.Locale;

/**
 * Shooter system identification for the pollen shooter sim.
 *
 * Measures, for each shooter wheel on its own (the other wheel coasts):
 *   - motor back-EMF / torque constant ke = kt (V·s/rad = N·m/A) and winding resistance R
 *   - friction (loss) torque vs speed, from steady free-running at several powers
 *   - moment of inertia J of wheel + adapter + hub + motor rotor, three independent ways:
 *       1. spin-up vs coast-down acceleration at the same speed (friction cancels)
 *       2. coast-down deceleration ÷ friction torque
 *       3. spin-up time constant (t63) × (ke²/R + viscous friction)
 * and prints the numbers to type into the sim's "Motors and feed" section:
 *   inertia per side (g·cm²), motor free speed @12 V, stall torque @12 V, friction torque.
 *
 * Each wheel takes about a minute (mostly waiting for the coast-down).
 * Every sample is also written to /sdcard/FIRST/shooter_ident.csv.
 *
 * SAFETY: take every ball out of the shooter, keep the gate closed and the intake off,
 * keep hands clear. The wheels run up to full speed (~6000 rpm). Use a charged battery.
 */
@TeleOp(name = "Shooter Ident (sim params)", group = "Debug")
public class ShooterIdent extends LinearOpMode {

    // ---- match your robot config ----
    static final String[] MOTOR_NAMES = {"shootermotor1", "shootermotor2"};
    static final DcMotorSimple.Direction[] DIRECTIONS = {DcMotorSimple.Direction.REVERSE, DcMotorSimple.Direction.FORWARD};
    static final double TICKS_PER_REV = 28.0;          // bare REV HD Hex encoder
    // ---- test plan ----
    static final double[] STEADY_POWERS = {0.25, 0.4, 0.55, 0.7, 0.85, 1.0};
    static final double SETTLE_S = 3.0, AVERAGE_S = 0.6, SPINUP_S = 4.0, COAST_MAX_S = 25.0, COAST_STOP_RPM = 1200;
    static final double NOMINAL_V = 12.0;

    private List<LynxModule> hubs;
    private VoltageSensor battery;
    private final StringBuilder csv = new StringBuilder("motor,phase,t_s,rpm,amps,volts,power\n");

    @Override
    public void runOpMode() {
        hubs = hardwareMap.getAll(LynxModule.class);
        for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.MANUAL);
        battery = hardwareMap.voltageSensor.iterator().next();

        DcMotorEx[] motors = new DcMotorEx[MOTOR_NAMES.length];
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.get(DcMotorEx.class, MOTOR_NAMES[i]);
            motors[i].setDirection(DIRECTIONS[i]);
            motors[i].setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);   // raw power, encoder still reads
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motors[i].setPower(0);
        }

        telemetry.addLine("SHOOTER IDENT — wheels will spin to FULL speed.");
        telemetry.addLine("Remove ALL balls, keep the gate closed and the intake off, hands clear.");
        telemetry.addLine("Use a charged battery. Each wheel takes about a minute.");
        telemetry.addLine("Press START, then A to test each motor (B skips it).");
        telemetry.update();
        waitForStart();

        Analysis.Result[] results = new Analysis.Result[motors.length];
        for (int i = 0; i < motors.length && opModeIsActive(); i++) {
            telemetry.addData("Next", "%s — A to run, B to skip", MOTOR_NAMES[i]);
            showResults(results);
            telemetry.update();
            boolean run = waitForAorB();
            if (!opModeIsActive()) break;
            if (run) results[i] = identify(i, motors[i]);
        }
        for (DcMotorEx m : motors) m.setPower(0);
        String file = saveCsv();

        while (opModeIsActive()) {
            telemetry.addLine("Done. Type these into the sim (Motors and feed):");
            showResults(results);
            telemetry.addData("Raw log", file);
            telemetry.update();
            idle();
        }
    }

    // ------------------------------------------------------------ one motor
    private Analysis.Result identify(int idx, DcMotorEx motor) {
        String name = MOTOR_NAMES[idx];
        List<double[]> steady = new ArrayList<>();     // {w rad/s, amps, appliedVolts}
        List<double[]> coast = new ArrayList<>();      // {t, w}
        List<double[]> spin = new ArrayList<>();       // {t, w, amps, volts}

        // 1. steady free-running at several powers
        for (double p : STEADY_POWERS) {
            if (!opModeIsActive()) return null;
            motor.setPower(p);
            status(name, String.format(Locale.US, "steady %.2f power: settling", p));
            pause(SETTLE_S);
            double sw = 0, si = 0, sv = 0; int n = 0;
            long start = System.nanoTime();
            while (opModeIsActive() && secondsSince(start) < AVERAGE_S) {
                refresh();
                double w = omega(motor), a = motor.getCurrent(CurrentUnit.AMPS), v = battery.getVoltage();
                sw += w; si += a; sv += v; n++;
                log(name, "steady", secondsSince(start), w, a, v, p);
            }
            if (n > 0) steady.add(new double[]{sw / n, si / n, p * sv / n});
        }

        // 2. coast-down from full speed (power 0, FLOAT)
        status(name, "coast-down");
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
        motor.setPower(0);
        long start = System.nanoTime();
        while (opModeIsActive()) {
            refresh();
            double t = secondsSince(start), w = omega(motor);
            coast.add(new double[]{t, w});
            log(name, "coast", t, w, 0, 0, 0);
            if (w < COAST_STOP_RPM * Math.PI / 30 || t > COAST_MAX_S) break;
        }

        // 3. brake to rest, then spin-up at full power from standstill
        stopWheel(motor);
        status(name, "spin-up");
        double vb = battery.getVoltage();
        motor.setPower(1.0);
        start = System.nanoTime();
        int k = 0;
        while (opModeIsActive() && secondsSince(start) < SPINUP_S) {
            refresh();
            double t = secondsSince(start), w = omega(motor), a = motor.getCurrent(CurrentUnit.AMPS);
            if (k++ % 5 == 0) vb = battery.getVoltage();
            spin.add(new double[]{t, w, a, vb});
            log(name, "spinup", t, w, a, vb, 1.0);
        }
        stopWheel(motor);

        return Analysis.analyze(steady, coast, spin);
    }

    // ------------------------------------------------------------ helpers
    private void stopWheel(DcMotorEx motor) {
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0);
        long start = System.nanoTime();
        while (opModeIsActive() && secondsSince(start) < 4) { refresh(); if (omega(motor) < 3) break; idle(); }
        pause(0.4);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    private double omega(DcMotorEx m) { return Math.abs(m.getVelocity()) / TICKS_PER_REV * 2 * Math.PI; }
    private void refresh() { for (LynxModule hub : hubs) hub.clearBulkCache(); }
    private static double secondsSince(long t0) { return (System.nanoTime() - t0) / 1e9; }
    private void pause(double s) { long t0 = System.nanoTime(); while (opModeIsActive() && secondsSince(t0) < s) idle(); }

    private boolean waitForAorB() {
        while (opModeIsActive()) {
            if (gamepad1.a) { while (opModeIsActive() && gamepad1.a) idle(); return true; }
            if (gamepad1.b) { while (opModeIsActive() && gamepad1.b) idle(); return false; }
            idle();
        }
        return false;
    }

    private void status(String name, String what) {
        telemetry.addData("Testing", name);
        telemetry.addData("Step", what);
        telemetry.addLine("Hands clear, wheels at speed!");
        telemetry.update();
    }

    private void log(String motor, String phase, double t, double w, double a, double v, double p) {
        csv.append(String.format(Locale.US, "%s,%s,%.4f,%.1f,%.3f,%.2f,%.2f\n", motor, phase, t, w * 30 / Math.PI, a, v, p));
    }

    private String saveCsv() {
        File f = new File(AppUtil.ROOT_FOLDER, "shooter_ident.csv");
        try (FileWriter fw = new FileWriter(f)) { fw.write(csv.toString()); return f.getAbsolutePath(); }
        catch (IOException e) { return "could not save: " + e.getMessage(); }
    }

    private void showResults(Analysis.Result[] results) {
        for (int i = 0; i < results.length; i++) {
            Analysis.Result r = results[i];
            if (r == null) continue;
            telemetry.addLine("— " + MOTOR_NAMES[i] + " —");
            if (!r.ok) { telemetry.addData("  problem", r.message); continue; }
            telemetry.addData("  Inertia per side", "%.0f g·cm²  (methods agree within %.0f–%.0f)", r.jMedian * 1e7, r.jMin * 1e7, r.jMax * 1e7);
            telemetry.addData("  Motor free speed @12V", "%.0f rpm", r.freeRpm12);
            telemetry.addData("  Stall torque @12V", "%.3f N·m", r.stall12);
            telemetry.addData("  Friction torque", "%.4f N·m (at %.0f rpm)", r.fricAtRef, r.refRpm);
            telemetry.addData("  ke = kt / R", "%.5f V·s/rad / %.2f Ω", r.ke, r.R);
            telemetry.addData("  No-load speed (meas.)", "%.0f rpm @ %.1f V", r.noLoadRpm, r.vbatAtFull);
            telemetry.addData("  Spin-up 0→90%%", "%.0f ms", r.t90 * 1000);
            telemetry.addData("  J estimates", "accel %.0f · coast %.0f · tau %.0f g·cm²", r.jAccel * 1e7, r.jCoast * 1e7, r.jTau * 1e7);
        }
    }

    // ================================================================ math (no SDK, unit-testable)
    public static class Analysis {
        public static class Result {
            public boolean ok; public String message = "";
            public double ke, R, c0, c1, jAccel, jCoast, jTau, jMedian, jMin, jMax;
            public double freeRpm12, stall12, fricAtRef, refRpm, noLoadRpm, vbatAtFull, t90;
        }

        /** steady {w, amps, volts}; coast {t, w}; spin {t, w, amps, volts}. */
        public static Result analyze(List<double[]> steady, List<double[]> coast, List<double[]> spin) {
            Result r = new Result();
            if (steady.size() < 3 || coast.size() < 20 || spin.size() < 20) { r.message = "not enough samples"; return r; }

            // ke and R: least squares on V = R·I + ke·w over steady points + spin-up samples
            double sII = 0, sIW = 0, sWW = 0, sVI = 0, sVW = 0;
            List<double[]> pts = new ArrayList<>(steady);
            for (double[] s : spin) if (s[2] > 0.3) pts.add(new double[]{s[1], s[2], s[3]});
            for (double[] p : pts) { double w = p[0], i = p[1], v = p[2];
                sII += i * i; sIW += i * w; sWW += w * w; sVI += v * i; sVW += v * w; }
            double det = sII * sWW - sIW * sIW;
            if (Math.abs(det) < 1e-9) { r.message = "can't separate R and ke (no current spread)"; return r; }
            r.R = (sVI * sWW - sVW * sIW) / det;
            r.ke = (sII * sVW - sIW * sVI) / det;
            if (r.R <= 0 || r.ke <= 0) { r.message = "bad fit (check current readings)"; return r; }

            // friction torque vs speed from steady points: tau = ke·I = c0 + c1·w
            double[] fit = lineFit(steady, 0, 1);              // amps vs w
            r.c0 = Math.max(0, fit[0] * r.ke); r.c1 = Math.max(0, fit[1] * r.ke);

            double wTop = steady.get(steady.size() - 1)[0];
            r.vbatAtFull = steady.get(steady.size() - 1)[2];
            r.noLoadRpm = wTop * 30 / Math.PI;

            // J by three methods over several speed bins
            List<Double> ja = new ArrayList<>(), jc = new ArrayList<>();
            for (double f : new double[]{0.3, 0.42, 0.54, 0.66, 0.78}) {
                double wc = f * wTop, hw = 0.07 * wTop;
                double aUp = slope(spin, wc, hw), aDn = slope(coast, wc, hw);
                double iUp = meanCurrent(spin, wc, hw);
                if (!Double.isNaN(aUp) && !Double.isNaN(aDn) && !Double.isNaN(iUp) && aUp - aDn > 1e-6)
                    ja.add(r.ke * iUp / (aUp - aDn));
                if (!Double.isNaN(aDn) && aDn < -1e-6)
                    jc.add(-(r.c0 + r.c1 * wc) / aDn);
            }
            r.jAccel = median(ja); r.jCoast = median(jc);
            // final speed of the spin-up = steady full-power speed, scaled to the battery voltage during spin-up
            double vSpin = spin.get(spin.size() - 1)[3];
            double wSS = wTop * (vSpin > 1 && r.vbatAtFull > 1 ? vSpin / r.vbatAtFull : 1), t63 = timeTo(spin, 0.632 * wSS);
            r.t90 = timeTo(spin, 0.9 * wSS);
            r.jTau = Double.isNaN(t63) ? Double.NaN : t63 * (r.ke * r.ke / r.R + r.c1);

            List<Double> all = new ArrayList<>();
            for (double j : new double[]{r.jAccel, r.jCoast, r.jTau}) if (!Double.isNaN(j) && j > 0) all.add(j);
            if (all.isEmpty()) { r.message = "could not estimate inertia"; return r; }
            // best estimate: spin-up vs coast-down (friction cancels); otherwise the median of the others
            r.jMedian = (!Double.isNaN(r.jAccel) && r.jAccel > 0) ? r.jAccel : median(all);
            r.jMin = all.get(0); r.jMax = all.get(0);
            for (double j : all) { r.jMin = Math.min(r.jMin, j); r.jMax = Math.max(r.jMax, j); }

            // what the sim wants (its model: tau = stall·(u − w/wFree) − friction)
            r.freeRpm12 = NOMINAL_V / r.ke * 30 / Math.PI;
            r.stall12 = r.ke * NOMINAL_V / r.R;
            r.refRpm = 4500;
            r.fricAtRef = r.c0 + r.c1 * r.refRpm * Math.PI / 30;
            r.ok = true;
            return r;
        }

        /** least-squares slope of column 1 (w) vs column 0 (t) for samples with |w − wc| < hw. */
        static double slope(List<double[]> s, double wc, double hw) {
            double n = 0, st = 0, sw = 0, stt = 0, stw = 0;
            for (double[] p : s) if (Math.abs(p[1] - wc) < hw) { n++; st += p[0]; sw += p[1]; stt += p[0] * p[0]; stw += p[0] * p[1]; }
            if (n < 4) return Double.NaN;
            double d = n * stt - st * st;
            return Math.abs(d) < 1e-12 ? Double.NaN : (n * stw - st * sw) / d;
        }
        static double meanCurrent(List<double[]> s, double wc, double hw) {
            double n = 0, si = 0;
            for (double[] p : s) if (Math.abs(p[1] - wc) < hw) { n++; si += p[2]; }
            return n < 2 ? Double.NaN : si / n;
        }
        /** y = a + b·x over rows, returns {a, b}. */
        static double[] lineFit(List<double[]> rows, int xi, int yi) {
            double n = rows.size(), sx = 0, sy = 0, sxx = 0, sxy = 0;
            for (double[] p : rows) { sx += p[xi]; sy += p[yi]; sxx += p[xi] * p[xi]; sxy += p[xi] * p[yi]; }
            double b = (n * sxy - sx * sy) / (n * sxx - sx * sx);
            return new double[]{(sy - b * sx) / n, b};
        }
        static double timeTo(List<double[]> s, double w) {
            for (int i = 1; i < s.size(); i++) if (s.get(i)[1] >= w) {
                double[] a = s.get(i - 1), b = s.get(i);
                return a[0] + (b[0] - a[0]) * (w - a[1]) / Math.max(1e-9, b[1] - a[1]);
            }
            return Double.NaN;
        }
        static double median(List<Double> v) {
            if (v.isEmpty()) return Double.NaN;
            Double[] a = v.toArray(new Double[0]); Arrays.sort(a);
            return a.length % 2 == 1 ? a[a.length / 2] : (a[a.length / 2 - 1] + a[a.length / 2]) / 2;
        }
    }
}
