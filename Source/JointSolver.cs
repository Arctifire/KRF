using System;
using UnityEngine;

namespace KRF
{
    /// <summary>A 3D vector in double precision.</summary>
    public struct V3
    {
        public double x, y, z;
        public V3(double x, double y, double z) { this.x = x; this.y = y; this.z = z; }
        public V3(Vector3 v) { x = v.x; y = v.y; z = v.z; }
        public Vector3 F { get { return new Vector3((float)x, (float)y, (float)z); } }
        public double Length { get { return Math.Sqrt(Dot(this, this)); } }
        public static V3 operator +(V3 a, V3 b) { return new V3(a.x + b.x, a.y + b.y, a.z + b.z); }
        public static V3 operator -(V3 a, V3 b) { return new V3(a.x - b.x, a.y - b.y, a.z - b.z); }
        public static V3 operator *(V3 a, double s) { return new V3(a.x * s, a.y * s, a.z * s); }
        public static double Dot(V3 a, V3 b) { return a.x * b.x + a.y * b.y + a.z * b.z; }
        public static V3 Cross(V3 a, V3 b)
        {
            return new V3(a.y * b.z - a.z * b.y, a.z * b.x - a.x * b.z, a.x * b.y - a.y * b.x);
        }

        /// <summary>Turns this vector by a quaternion.</summary>
        public V3 Rotated(Quaternion q)
        {
            V3 u = new V3(q.x, q.y, q.z), t = Cross(u, this) * 2.0;
            return this + t * q.w + Cross(u, t);
        }
    }

    /// <summary>A symmetric 3x3 matrix, used for inertia.</summary>
    public struct Sym3
    {
        public double xx, yy, zz, xy, xz, yz;

        /// <summary>World inertia of a body with the given principal moments and orientation.</summary>
        public static Sym3 Rotated(Vector3 moments, Quaternion q)
        {
            Sym3 s = new Sym3();
            s.AddOuter(new V3(1, 0, 0).Rotated(q), moments.x);
            s.AddOuter(new V3(0, 1, 0).Rotated(q), moments.y);
            s.AddOuter(new V3(0, 0, 1).Rotated(q), moments.z);
            return s;
        }

        private void AddOuter(V3 a, double k)
        {
            xx += k * a.x * a.x; yy += k * a.y * a.y; zz += k * a.z * a.z;
            xy += k * a.x * a.y; xz += k * a.x * a.z; yz += k * a.y * a.z;
        }

        /// <summary>Adds a body's own inertia and that of its mass at offset d.</summary>
        public void Add(Sym3 own, V3 d, double mass)
        {
            double r2 = V3.Dot(d, d);
            xx += own.xx + mass * (r2 - d.x * d.x);
            yy += own.yy + mass * (r2 - d.y * d.y);
            zz += own.zz + mass * (r2 - d.z * d.z);
            xy += own.xy - mass * d.x * d.y;
            xz += own.xz - mass * d.x * d.z;
            yz += own.yz - mass * d.y * d.z;
        }

        public Sym3 Inverse()
        {
            double a = yy * zz - yz * yz, b = xz * yz - xy * zz, c = xy * yz - xz * yy;
            double k = 1.0 / (xx * a + xy * b + xz * c);
            Sym3 s = new Sym3();
            s.xx = a * k; s.xy = b * k; s.xz = c * k;
            s.yy = (xx * zz - xz * xz) * k; s.zz = (xx * yy - xy * xy) * k; s.yz = (xy * xz - xx * yz) * k;
            return s;
        }

        public static V3 operator *(Sym3 m, V3 v)
        {
            return new V3(m.xx * v.x + m.xy * v.y + m.xz * v.z, m.xy * v.x + m.yy * v.y + m.yz * v.z,
                m.xz * v.x + m.yz * v.y + m.zz * v.z);
        }
    }

    /// <summary>One rigid body: where it is and how it moves now.</summary>
    public class BodyState
    {
        public double mass;
        public Sym3 inertia;
        public Vector3 position;
        public Quaternion rotation;
        public V3 com, velocity, spin;
        /// <summary>The correction found by JointSolver.Positions: a move of the centre of mass, and a turn in radians.</summary>
        public V3 move, turn;
    }

    /// <summary>A joint between body a (carried) and body b (carrying).</summary>
    public class LinkState
    {
        public int a, b;
        /// <summary>The joint's position in each body's own frame, and its axis in b's frame.</summary>
        public Vector3 anchorA, anchorB, axisB;
        /// <summary>a's rotation in b's frame when the angle is zero.</summary>
        public Quaternion rest;
        /// <summary>The angle to hold, in degrees, and how fast it is changing, in radians per second.</summary>
        public float angle;
        public double rate;
        /// <summary>Free to turn about its axis.</summary>
        public bool free;
        /// <summary>For each body: 1 if it is on a's side, -1 if on b's side, 0 if this joint must not push it.</summary>
        public sbyte[] side;
    }

    /// <summary>
    /// Makes joints exact. Everything on each side of a joint is treated as one rigid mass, and an equal and opposite push
    /// between the two masses removes the whole error at once. Each side moves as one piece, so fixing one joint never
    /// disturbs another or bends anything, and no momentum is created.
    ///
    /// Joints that hold their angle must come before free ones in the list. Their pushes stop at free joints, because a
    /// free joint can't pass on a twist, and the free joints are then lined up afterwards.
    /// </summary>
    public static class JointSolver
    {
        // Share of any remaining position error to steer out through velocity on each step.
        private const double Steer = 0.1;
        // Below this speed, in radians per second, a free joint counts as still.
        private const double Spinning = 1.0;

        public static void Velocities(BodyState[] bodies, LinkState[] links, double dt)
        {
            foreach (LinkState l in links) if (l.free) FollowCircle(bodies, l, dt);
            foreach (LinkState l in links) Solve(bodies, l, dt, false);
        }

        /// <summary>Fills in each body's move and turn.</summary>
        public static void Positions(BodyState[] bodies, LinkState[] links)
        {
            foreach (BodyState b in bodies) b.move = b.turn = new V3();
            foreach (LinkState l in links) Solve(bodies, l, 1.0, true);
        }

        // Physics moves each body in a straight line for a whole step, so a spinning blade ends up heading slightly
        // off its circle. Without this, correcting that would act as a brake on the rotor.
        private static void FollowCircle(BodyState[] bodies, LinkState l, double dt)
        {
            BodyState b = bodies[l.b];
            V3 axis = new V3(l.axisB).Rotated(b.rotation), centre = b.com, drift = b.velocity, carried = b.spin;
            double speed = V3.Dot(bodies[l.a].spin - carried, axis);
            if (Math.Abs(speed) < Spinning) return;
            double half = speed * dt * 0.5;
            V3 v = axis * Math.Sin(half);
            Quaternion turn = new Quaternion((float)v.x, (float)v.y, (float)v.z, (float)Math.Cos(half));
            for (int i = 0; i < bodies.Length; i++)
            {
                if (l.side[i] != 1) continue;
                V3 frame = drift + V3.Cross(carried, bodies[i].com - centre);
                bodies[i].velocity = frame + (bodies[i].velocity - frame).Rotated(turn);
            }
        }

        /// <summary>How far a joint is from where it should be. The axis part of the turn is ignored for free joints.</summary>
        public static void Error(BodyState[] bodies, LinkState l, out V3 at, out V3 offset, out V3 turn, out V3 axis)
        {
            BodyState a = bodies[l.a], b = bodies[l.b];
            axis = new V3(l.axisB).Rotated(b.rotation);
            V3 atA = new V3(a.position - b.position) + new V3(l.anchorA).Rotated(a.rotation);
            V3 atB = new V3(l.anchorB).Rotated(b.rotation);
            offset = atA - atB;
            at = new V3(b.position) + atB;

            double half = l.angle * Math.PI / 360.0;
            float s = (float)Math.Sin(half);
            Quaternion twist = new Quaternion(l.axisB.x * s, l.axisB.y * s, l.axisB.z * s, (float)Math.Cos(half));
            Quaternion e = a.rotation * Conj(b.rotation * twist * l.rest);
            double sign = e.w < 0f ? -1.0 : 1.0;
            V3 v = new V3(e.x, e.y, e.z) * sign;
            double sin = v.Length;
            turn = v * (sin > 1e-9 ? 2.0 * Math.Atan2(sin, e.w * sign) / sin : 2.0);
            if (l.free) turn = turn - axis * V3.Dot(turn, axis);
        }

        private struct Group
        {
            public double inverseMass;
            public V3 com;
            public Sym3 inverseInertia;

            public Group(BodyState[] bodies, sbyte[] side, int which)
            {
                double mass = 0;
                com = new V3();
                for (int i = 0; i < bodies.Length; i++)
                {
                    if (side[i] != which) continue;
                    mass += bodies[i].mass;
                    com = com + bodies[i].com * bodies[i].mass;
                }
                com = com * (1.0 / mass);
                Sym3 inertia = new Sym3();
                for (int i = 0; i < bodies.Length; i++)
                    if (side[i] == which) inertia.Add(bodies[i].inertia, bodies[i].com - com, bodies[i].mass);
                inverseMass = 1.0 / mass;
                inverseInertia = inertia.Inverse();
            }
        }

        [ThreadStatic] private static double[,] matrix;

        private static void Solve(BodyState[] bodies, LinkState l, double dt, bool positions)
        {
            V3 at, offset, turn, axis;
            Error(bodies, l, out at, out offset, out turn, out axis);
            BodyState a = bodies[l.a], b = bodies[l.b];
            V3 va = positions ? a.move : a.velocity, wa = positions ? a.turn : a.spin;
            V3 vb = positions ? b.move : b.velocity, wb = positions ? b.turn : b.spin;
            double share = positions ? 1.0 : Steer / dt;
            V3 slip = va + V3.Cross(wa, at - a.com) - vb - V3.Cross(wb, at - b.com) + offset * share;
            V3 twist = wa - wb + turn * share;
            if (!positions && !l.free) twist = twist - axis * l.rate;

            Group ga = new Group(bodies, l.side, 1), gb = new Group(bodies, l.side, -1);
            V3 ra = at - ga.com, rb = at - gb.com;
            V3 u = V3.Cross(Math.Abs(axis.x) < 0.8 ? new V3(1, 0, 0) : new V3(0, 1, 0), axis);
            u = u * (1.0 / u.Length);
            V3[] basis = { new V3(1, 0, 0), new V3(0, 1, 0), new V3(0, 0, 1), u, V3.Cross(axis, u), axis };
            int n = l.free ? 5 : 6;

            // Column k is what a unit push (k < 3) or unit twist (k > 2) along basis k does to the joint.
            double[,] m = matrix ?? (matrix = new double[6, 7]);
            for (int k = 0; k < n; k++)
            {
                V3 push = k < 3 ? basis[k] : new V3(), torque = k < 3 ? new V3() : basis[k];
                V3 sa = ga.inverseInertia * (torque + V3.Cross(ra, push)), sb = gb.inverseInertia * (torque + V3.Cross(rb, push));
                V3 dv = push * (ga.inverseMass + gb.inverseMass) + V3.Cross(sa, ra) + V3.Cross(sb, rb), dw = sa + sb;
                for (int j = 0; j < n; j++) m[j, k] = V3.Dot(basis[j], j < 3 ? dv : dw);
            }
            for (int j = 0; j < n; j++) m[j, n] = -V3.Dot(basis[j], j < 3 ? slip : twist);
            if (!Eliminate(m, n)) return;

            V3 p = new V3(), t = new V3();
            for (int k = 0; k < n; k++)
            {
                if (k < 3) p = p + basis[k] * m[k, n];
                else t = t + basis[k] * m[k, n];
            }
            V3 da = ga.inverseInertia * (t + V3.Cross(ra, p)), db = gb.inverseInertia * (t + V3.Cross(rb, p)) * -1.0;
            V3 pa = p * ga.inverseMass, pb = p * -gb.inverseMass;
            if (!Finite(da) || !Finite(db) || !Finite(pa) || !Finite(pb)) return;
            for (int i = 0; i < bodies.Length; i++)
            {
                if (l.side[i] == 0) continue;
                bool first = l.side[i] == 1;
                BodyState x = bodies[i];
                V3 w = first ? da : db, v = (first ? pa : pb) + V3.Cross(w, x.com - (first ? ga.com : gb.com));
                if (positions) { x.move = x.move + v; x.turn = x.turn + w; }
                else { x.velocity = x.velocity + v; x.spin = x.spin + w; }
            }
        }

        private static bool Finite(V3 v)
        {
            double s = v.x + v.y + v.z;
            return !double.IsNaN(s) && !double.IsInfinity(s);
        }

        private static bool Eliminate(double[,] m, int n)
        {
            for (int i = 0; i < n; i++)
            {
                int pivot = i;
                for (int k = i + 1; k < n; k++) if (Math.Abs(m[k, i]) > Math.Abs(m[pivot, i])) pivot = k;
                if (Math.Abs(m[pivot, i]) < 1e-12) return false;
                for (int k = i; k <= n; k++) { double swap = m[i, k]; m[i, k] = m[pivot, k]; m[pivot, k] = swap; }
                for (int k = 0; k < n; k++)
                {
                    if (k == i) continue;
                    double f = m[k, i] / m[i, i];
                    for (int j = i; j <= n; j++) m[k, j] -= f * m[i, j];
                }
            }
            for (int i = 0; i < n; i++) m[i, n] /= m[i, i];
            return true;
        }

        public static Quaternion Conj(Quaternion q) { return new Quaternion(-q.x, -q.y, -q.z, q.w); }

        /// <summary>A body's new pose after its move and turn.</summary>
        public static void Corrected(BodyState b, out Vector3 position, out Quaternion rotation)
        {
            double angle = b.turn.Length;
            V3 v = b.turn * (angle > 1e-12 ? Math.Sin(angle / 2) / angle : 0.5);
            Quaternion q = new Quaternion((float)v.x, (float)v.y, (float)v.z, (float)Math.Cos(angle / 2));
            V3 arm = new V3(b.position) - b.com;
            position = b.position + (b.move + arm.Rotated(q) - arm).F;
            rotation = Normalised(q * b.rotation);
        }

        private static Quaternion Normalised(Quaternion q)
        {
            float k = 1f / (float)Math.Sqrt(q.x * q.x + q.y * q.y + q.z * q.z + q.w * q.w);
            return new Quaternion(q.x * k, q.y * k, q.z * k, q.w * k);
        }

        /// <summary>How far a rotation turns about an axis, in degrees from -180 to 180.</summary>
        public static float TwistDeg(Quaternion q, Vector3 axis)
        {
            double deg = 2.0 * Math.Atan2(q.x * axis.x + q.y * axis.y + q.z * axis.z, q.w) * 180.0 / Math.PI;
            return (float)(deg > 180.0 ? deg - 360.0 : deg <= -180.0 ? deg + 360.0 : deg);
        }
    }
}
