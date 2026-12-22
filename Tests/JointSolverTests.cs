using System;
using System.Globalization;
using System.IO;
using KRF;
using UnityEngine;

/// <summary>
/// Replays snapshots from the PhysX test craft (Tests/PhysX) and checks the plugin's solver gives the same result as the
/// one tested there, leaves no error in any joint, and creates no momentum.
/// </summary>
public static class JointSolverTests
{
    private static string[] words;
    private static int at, failed;

    private static float F() { return float.Parse(words[at++], CultureInfo.InvariantCulture); }
    private static int I() { return int.Parse(words[at++]); }
    private static Vector3 Vec() { return new Vector3(F(), F(), F()); }
    private static Quaternion Quat() { return new Quaternion(F(), F(), F(), F()); }

    private static void Check(string what, double value, double limit)
    {
        bool ok = value <= limit;
        if (!ok) failed++;
        Console.WriteLine((ok ? "ok   " : "FAIL ") + what + " = " + value.ToString("G3"));
    }

    public static int Main(string[] files)
    {
        foreach (string file in files)
        {
            words = File.ReadAllText(file).Split((char[])null, StringSplitOptions.RemoveEmptyEntries);
            at = 0;
            while (at < words.Length) Snapshot(Path.GetFileName(file));
        }
        Check("quarter turn about x", Math.Abs(JointSolver.TwistDeg(new Quaternion(0.70710678f, 0, 0, 0.70710678f), new Vector3(1, 0, 0)) - 90), 0.001);
        Check("same turn, negated", Math.Abs(JointSolver.TwistDeg(new Quaternion(-0.70710678f, 0, 0, -0.70710678f), new Vector3(1, 0, 0)) - 90), 0.001);
        Console.WriteLine(failed == 0 ? "all passed" : failed + " failed");
        return failed;
    }

    private static void Snapshot(string name)
    {
        int n = I(), m = I();
        BodyState[] b = new BodyState[n];
        for (int i = 0; i < n; i++)
        {
            b[i] = new BodyState { mass = F(), position = Vec(), rotation = Quat() };
            b[i].com = new V3(b[i].position);
            b[i].inertia = Sym3.Rotated(Vec(), b[i].rotation);
            b[i].velocity = new V3(Vec());
            b[i].spin = new V3(Vec());
        }
        LinkState[] l = new LinkState[m];
        for (int k = 0; k < m; k++)
        {
            l[k] = new LinkState { a = I(), b = I(), free = I() == 1, anchorA = Vec(), anchorB = Vec(), axisB = Vec(), rest = Quat() };
            l[k].angle = F();
            l[k].rate = F();
            l[k].side = new sbyte[n];
            for (int i = 0; i < n; i++) { int s = I(); l[k].side[i] = (sbyte)(s == 1 ? 1 : s == 0 ? -1 : 0); }
        }
        bool spinning = false;
        foreach (LinkState x in l)
            spinning |= x.free && Math.Abs(V3.Dot(b[x.a].spin - b[x.b].spin, new V3(x.axisB).Rotated(b[x.b].rotation))) > 1;
        V3 p0 = new V3(), p1 = new V3();
        foreach (BodyState x in b) p0 = p0 + x.velocity * x.mass;
        JointSolver.Velocities(b, l, 0.02);
        foreach (BodyState x in b) p1 = p1 + x.velocity * x.mass;
        JointSolver.Positions(b, l);

        double dv = 0, dw = 0, dp = 0, dq = 0, gap = 0, turn = 0;
        for (int i = 0; i < n; i++)
        {
            dv = Math.Max(dv, (b[i].velocity - new V3(Vec())).Length);
            dw = Math.Max(dw, (b[i].spin - new V3(Vec())).Length);
            Vector3 p; Quaternion q;
            JointSolver.Corrected(b[i], out p, out q);
            Vector3 wp = Vec(); Quaternion wq = Quat();
            dp = Math.Max(dp, new V3(p - wp).Length);
            dq = Math.Max(dq, 1 - Math.Abs(q.x * wq.x + q.y * wq.y + q.z * wq.z + q.w * wq.w));
            b[i].position = p; b[i].rotation = q; b[i].com = new V3(p);
        }
        foreach (LinkState x in l)
        {
            V3 a0, o, t, ax;
            JointSolver.Error(b, x, out a0, out o, out t, out ax);
            gap = Math.Max(gap, o.Length); turn = Math.Max(turn, t.Length);
        }
        Check(name + " velocity vs PhysX test", dv, 2e-3);
        Check(name + " spin vs PhysX test", dw, 2e-3);
        Check(name + " position vs PhysX test", dp, 1e-4);
        Check(name + " rotation vs PhysX test", dq, 1e-6);
        Check(name + " joint gap left, m", gap, 1e-3);
        Check(name + " joint turn left, rad", turn, 1e-4);
        if (!spinning) Check(name + " momentum created", (p1 - p0).Length, 1e-6 * (1 + p0.Length));
    }
}
