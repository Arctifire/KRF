using System;
using KRF;

/// <summary>
/// Runs a turret's aim loop: BDArmory's lead depends on the gun's own velocity (smoothed the way BDArmory smooths it), the
/// servo turns, and that moves the gun. Checks that the turret settles on a moving target, for several guns, and that a
/// joint which follows every change at once really does shake.
/// </summary>
public static class SmoothTurnTests
{
    private const double Dt = 0.02, Traverse = 90, TargetSpeed = 3, Alpha = 0.92;

    /// <summary>Returns the largest aim error and the average change of speed (degrees/s²) once it should have settled.</summary>
    private static void Run(bool smooth, double reach, double bullet, int servos, int restartEvery, out double error, out double shake)
    {
        SmoothTurn[] turn = new SmoothTurn[servos];
        double[] angle = new double[servos], rate = new double[servos], target = new double[servos];
        for (int j = 0; j < servos; j++) turn[j] = new SmoothTurn();
        double s1 = 0, s2 = 0, last = 0;
        int samples = 0;
        error = shake = 0;
        for (int i = 0; i < 600; i++)
        {
            double speed = 0, sum = 0;
            for (int j = 0; j < servos; j++) { speed += rate[j]; sum += angle[j]; }
            s1 = Alpha * speed * Math.PI / 180 * reach + (1 - Alpha) * s1;
            s2 = Alpha * s1 + (1 - Alpha) * s2;
            double gap = 40 + TargetSpeed * i * Dt - Math.Atan2(2 * s1 - s2, bullet) * 180 / Math.PI - sum;
            for (int j = 0; j < servos; j++)
            {
                double old = target[j];
                target[j] = angle[j] + gap;
                if (smooth && restartEvery > 0 && i % restartEvery == 0) turn[j].Start((float)rate[j]);
                double step = smooth ? turn[j].Step((float)gap, (float)Traverse, (float)Dt)
                    : Math.Max(-Traverse * Dt, Math.Min(Traverse * Dt, old - angle[j]));
                angle[j] += step;
                rate[j] = step / Dt;
            }
            speed = 0;
            for (int j = 0; j < servos; j++) speed += rate[j];
            if (i >= 300) { error = Math.Max(error, Math.Abs(gap)); shake += Math.Abs(speed - last) / Dt; samples++; }
            last = speed;
        }
        shake /= samples;
    }

    public static int Main()
    {
        int failed = 0;
        double[,] guns = { { 0, 800 }, { 2, 800 }, { 5, 800 }, { 8, 500 }, { 6, 150 } }; // metres from the servo, bullet speed
        for (int servos = 1; servos <= 3; servos++)
            for (int g = 0; g < 5; g++)
                foreach (int restart in new int[] { 0, 50 })
                {
                    double was, wasShake, now, nowShake;
                    Run(false, guns[g, 0], guns[g, 1], servos, 0, out was, out wasShake);
                    Run(true, guns[g, 0], guns[g, 1], servos, restart, out now, out nowShake);
                    bool ok = now < 0.1 && nowShake < 5;
                    if (!ok) failed++;
                    Console.WriteLine("{0} {1} servo(s), {2} m, {3} m/s, restart {4}: error {5:F3} deg (at once {6:F3}), shake {7:F1} (at once {8:F0})",
                        ok ? "ok  " : "FAIL", servos, guns[g, 0], guns[g, 1], restart, now, was, nowShake, wasShake);
                }
        Console.WriteLine(failed == 0 ? "all passed" : failed + " failed");
        return failed;
    }
}
