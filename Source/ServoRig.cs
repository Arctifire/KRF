using System;
using System.Collections.Generic;
using Expansions.Serenity;
using UnityEngine;

namespace KRF
{
    /// <summary>One craft's servos, the parts attached directly to them, and everything those joints carry.</summary>
    public class ServoRig
    {
        private struct Edge
        {
            public int a, b;
            public ServoAngle servo; // null for an ordinary part joint
        }

        /// <summary>
        /// How two bodies fit together, remembered from when they were first seen. Measuring it again on every rebuild
        /// would slowly add up the small errors that physics makes within a step.
        /// </summary>
        public class Fit
        {
            public Rigidbody a, b;
            public Vector3 anchorA, anchorB, axisB;
            public Quaternion rest;
            public float start;
        }

        // Beyond this the parts have been moved on purpose, for example with EVA construction, so measure again.
        private const double MovedDistance = 0.1, MovedTurn = 0.1; // metres, radians

        public readonly Vessel vessel;
        private readonly List<Fit> fits;
        private readonly List<Rigidbody> rigidbodies = new List<Rigidbody>();
        private readonly Dictionary<Rigidbody, int> index = new Dictionary<Rigidbody, int>();
        private readonly List<Edge> edges = new List<Edge>();
        private readonly List<LinkState> links = new List<LinkState>();
        private readonly Dictionary<LinkState, ServoAngle> angles = new Dictionary<LinkState, ServoAngle>();
        private readonly List<ServoAngle> servoAngles = new List<ServoAngle>(); // including those with KRF off
        private readonly HashSet<Part> held = new HashSet<Part>(); // the servos with KRF on
        private readonly BodyState[] bodies;
        private LinkState[] ordered;
        private List<Edge>[] touching; // the edges at each body

        public int Joints { get { return links.Count; } }

        /// <summary>Returns null if the craft has no servos with KRF on.</summary>
        public static ServoRig Create(Vessel v, List<Fit> fits)
        {
            List<BaseServo> servos = v.FindPartModulesImplementing<BaseServo>();
            servos.RemoveAll(delegate(BaseServo s) { return s.part.rb == null || s.part.servoRb == null || s.part.vessel != v; });
            if (!servos.Exists(delegate(BaseServo s) { return ModuleKRF.IsOn(s.part); })) return null;
            ServoRig rig = new ServoRig(v, servos, fits);
            return rig.links.Count == 0 ? null : rig;
        }

        private ServoRig(Vessel v, List<BaseServo> servos, List<Fit> fits)
        {
            vessel = v;
            this.fits = fits;
            // Servo halves go last: they are children of their part in Unity, so they must be placed after it.
            foreach (Part p in v.parts) if (p.rb != null) Add(p.rb);
            foreach (BaseServo s in servos) Add(s.part.servoRb);
            bodies = new BodyState[rigidbodies.Count];
            for (int i = 0; i < bodies.Length; i++) bodies[i] = new BodyState();
            Read();

            HashSet<int> halves = new HashSet<int>();
            foreach (BaseServo s in servos)
            {
                bool on = ModuleKRF.IsOn(s.part);
                if (on)
                {
                    held.Add(s.part);
                    halves.Add(index[s.part.rb]);
                    halves.Add(index[s.part.servoRb]);
                }
                if (s is ModuleRoboticServoPiston) continue; // slides rather than turns, so it is left to KSP
                ConfigurableJoint stock = s.part.servoRb.GetComponent<ConfigurableJoint>();
                if (stock == null) continue;
                Transform hub = s.part.servoRb.transform;
                Edge e = new Edge { a = index[s.part.servoRb], b = index[s.part.rb], servo = new ServoAngle(s, stock) };
                edges.Add(e);
                servoAngles.Add(e.servo);
                // A stock servo still counts when working out what the others carry.
                if (on) angles[Link(e, hub.TransformPoint(stock.anchor), hub.TransformDirection(stock.axis).normalized)] = e.servo;
            }
            foreach (Part p in v.parts)
            {
                if (p.attachJoint == null || p.parent == null || MeantToMove(p, p.parent)) continue;
                ConfigurableJoint j = p.attachJoint.joints.Count == 0 ? null : p.attachJoint.Joint;
                Rigidbody rb = j == null ? null : j.GetComponent<Rigidbody>();
                if (rb == null || j.connectedBody == null || !index.ContainsKey(rb) || !index.ContainsKey(j.connectedBody)) continue;
                Edge e = new Edge { a = index[rb], b = index[j.connectedBody] };
                edges.Add(e);
                if (!halves.Contains(e.a) && !halves.Contains(e.b)) continue;
                // Lock at the servo's own centre.
                Vector3 at = rigidbodies[halves.Contains(e.a) ? e.a : e.b].position;
                Link(e, at, new Vector3(1f, 0f, 0f));
            }
            SplitSides();
        }

        private void Add(Rigidbody rb)
        {
            if (index.ContainsKey(rb)) return;
            index[rb] = rigidbodies.Count;
            rigidbodies.Add(rb);
        }

        private LinkState Link(Edge e, Vector3 at, Vector3 axis)
        {
            BodyState a = bodies[e.a], b = bodies[e.b];
            Rigidbody ra = rigidbodies[e.a], rb = rigidbodies[e.b];
            Fit fit = fits.Find(delegate(Fit f) { return f.a == ra && f.b == rb; });
            LinkState l = null;
            if (fit != null)
            {
                l = FromFit(e, fit);
                V3 where, offset, turn, axisNow;
                JointSolver.Error(bodies, l, out where, out offset, out turn, out axisNow);
                if (offset.Length > MovedDistance || turn.Length > MovedTurn)
                {
                    fits.Remove(fit);
                    fit = null;
                }
            }
            if (fit == null)
            {
                Quaternion toA = JointSolver.Conj(a.rotation), toB = JointSolver.Conj(b.rotation);
                fit = new Fit
                {
                    a = ra, b = rb, anchorA = toA * (at - a.position), anchorB = toB * (at - b.position),
                    axisB = toB * axis, rest = toB * a.rotation, start = e.servo == null ? 0f : e.servo.Now
                };
                fits.Add(fit);
                l = FromFit(e, fit);
            }
            links.Add(l);
            return l;
        }

        private static LinkState FromFit(Edge e, Fit f)
        {
            LinkState l = new LinkState
            {
                a = e.a, b = e.b, anchorA = f.anchorA, anchorB = f.anchorB, axisB = f.axisB, rest = f.rest,
                free = e.servo != null && e.servo.Free
            };
            if (e.servo != null)
            {
                e.servo.start = f.start;
                l.angle = e.servo.Now - f.start;
            }
            return l;
        }

        private static bool MeantToMove(Part a, Part b)
        {
            if (Has<ModuleGrappleNode>(a, b) || Has<LaunchClamp>(a, b)) return true;
            return CanTurn(a) && CanTurn(b);
        }

        private static bool Has<T>(Part a, Part b) where T : class
        {
            return a.FindModuleImplementing<T>() != null || b.FindModuleImplementing<T>() != null;
        }

        private static bool CanTurn(Part p)
        {
            foreach (ModuleDockingNode n in p.FindModulesImplementing<ModuleDockingNode>())
                if (n.canRotate && !n.nodeIsLocked) return true;
            return false;
        }

        // Finds which bodies each joint carries, on each side.
        private void SplitSides()
        {
            if (touching == null)
            {
                touching = new List<Edge>[bodies.Length];
                for (int i = 0; i < touching.Length; i++) touching[i] = new List<Edge>();
                foreach (Edge e in edges) { touching[e.a].Add(e); touching[e.b].Add(e); }
            }
            foreach (LinkState l in links)
            {
                ServoAngle s;
                l.free = angles.TryGetValue(l, out s) && s.Free;
                l.side = new sbyte[bodies.Length];
                Flood(l, l.a, 1);
                Flood(l, l.b, -1);
            }
            List<LinkState> order = new List<LinkState>();
            foreach (LinkState l in links) if (!l.free) order.Add(l);
            foreach (LinkState l in links) if (l.free) order.Add(l);
            ordered = order.ToArray();
        }

        private void Flood(LinkState l, int from, sbyte mark)
        {
            l.side[from] = mark;
            Queue<int> todo = new Queue<int>();
            todo.Enqueue(from);
            while (todo.Count > 0)
            {
                int i = todo.Dequeue();
                foreach (Edge e in touching[i])
                {
                    if (e.a == l.a && e.b == l.b) continue;
                    // A held joint's push must not cross a free one. See JointSolver.
                    if (!l.free && e.servo != null && e.servo.Free) continue;
                    int other = e.a == i ? e.b : e.a;
                    if (l.side[other] != 0) continue;
                    l.side[other] = mark;
                    todo.Enqueue(other);
                }
            }
        }

        public bool Valid
        {
            get
            {
                if (vessel == null || vessel.packed) return false;
                foreach (Rigidbody rb in rigidbodies) if (rb == null || rb.isKinematic) return false;
                foreach (ServoAngle s in servoAngles) if (!s.Valid) return false;
                return true;
            }
        }

        private void Read()
        {
            for (int i = 0; i < bodies.Length; i++)
            {
                Rigidbody rb = rigidbodies[i];
                BodyState b = bodies[i];
                b.mass = rb.mass;
                b.position = rb.position;
                b.rotation = rb.rotation;
                b.com = new V3(rb.worldCenterOfMass);
                b.velocity = new V3(rb.velocity);
                b.spin = new V3(rb.angularVelocity);
                b.inertia = Sym3.Rotated(rb.inertiaTensor, b.rotation * rb.inertiaTensorRotation);
            }
        }

        /// <summary>Sets every servo joint exactly where it should be. Call straight after each physics step.</summary>
        public void Apply(float dt)
        {
            Autostruts.Remove(vessel, held);
            bool changed = false;
            foreach (ServoAngle s in servoAngles) changed |= s.CheckFree();
            foreach (KeyValuePair<LinkState, ServoAngle> kv in angles) kv.Value.Step(kv.Key, dt);
            if (changed) SplitSides();

            Read();
            JointSolver.Velocities(bodies, ordered, dt);
            JointSolver.Positions(bodies, ordered);
            for (int i = 0; i < bodies.Length; i++)
            {
                Rigidbody rb = rigidbodies[i];
                BodyState b = bodies[i];
                Vector3 position;
                Quaternion rotation;
                JointSolver.Corrected(b, out position, out rotation);
                // The transform is what gets drawn, and the rigidbody is what physics uses next.
                rb.transform.SetPositionAndRotation(position, rotation);
                rb.position = position;
                rb.rotation = rotation;
                rb.velocity = b.velocity.F;
                rb.angularVelocity = b.spin.F;
            }
        }
    }
}
