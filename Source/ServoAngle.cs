using System;
using Expansions.Serenity;
using UnityEngine;

namespace KRF
{
    /// <summary>Works out the angle KSP wants a servo to be at.</summary>
    public class ServoAngle
    {
        // Never jump straight to a distant angle, for example just after loading. In degrees per second.
        private const float MinSpeed = 20f, SpeedMargin = 1.5f;

        public readonly BaseServo servo;
        private readonly ConfigurableJoint stock;
        private readonly bool canHold;
        private readonly SmoothTurn turret; // null unless BDArmory aims this servo
        /// <summary>The angle at which the link's rest pose was measured.</summary>
        public float start;
        private float angle, lockedAt;
        private bool wasLocked;

        /// <summary>True while the servo turns freely: rotors, and hinges with no motor or no power.</summary>
        public bool Free { get; private set; }

        public bool Valid { get { return servo != null && stock != null; } }

        public ServoAngle(BaseServo servo, ConfigurableJoint stock)
        {
            this.servo = servo;
            this.stock = stock;
            canHold = servo is ModuleRoboticServoHinge || servo is ModuleRoboticRotationServo;
            if (canHold && IsTurret(servo.part)) turret = new SmoothTurn();
            Free = true;
            Restart();
            CheckFree();
        }

        public float Now { get { return JointSolver.TwistDeg(servo.part.servoRb.transform.localRotation, stock.axis); } }

        /// <summary>Returns true if the servo has just become free or started holding.</summary>
        public bool CheckFree()
        {
            bool locked = canHold && servo.servoIsLocked;
            if (locked && !wasLocked) lockedAt = Now;
            wasLocked = locked;
            // KSP takes the spring out of a servo's joint when it has no motor or no power.
            bool free = !canHold || !locked && stock.angularXDrive.positionSpring <= 0f;
            if (free == Free) return false;
            Free = free;
            Restart();
            return true;
        }

        private void Restart()
        {
            angle = Now;
            if (turret == null) return;
            // Carry on at the speed it already has. Crafts are worked out again often in a battle.
            Rigidbody hub = servo.part.servoRb;
            Vector3 axis = hub.transform.TransformDirection(stock.axis).normalized;
            float rate = Vector3.Dot(hub.angularVelocity - servo.part.rb.angularVelocity, axis) * Mathf.Rad2Deg;
            rate = Mathf.Clamp(rate, -Speed(), Speed());
            turret.Start(rate);
            angle -= rate * Time.fixedDeltaTime; // physics has already made this step's turn
        }

        /// <summary>Steps towards the wanted angle and puts it, measured from the starting angle, into the link.</summary>
        public void Step(LinkState link, float dt)
        {
            if (Free) return;
            if (turret != null)
            {
                if (!wasLocked && servo.servoMotorIsEngaged)
                {
                    float turn = Aim(dt);
                    link.angle = angle - start;
                    link.rate = turn * Mathf.Deg2Rad / dt;
                    return;
                }
                turret.Start(0f);
            }
            // Unity stores a joint's target the opposite way round from the movement it causes.
            float want = wasLocked ? lockedAt : -JointSolver.TwistDeg(stock.targetRotation, new Vector3(1f, 0f, 0f));
            float most = Mathf.Max(MinSpeed, Speed() * SpeedMargin) * dt;
            float step = Mathf.Clamp(Mathf.DeltaAngle(angle, want), -most, most);
            angle += step;
            link.angle = angle - start;
            link.rate = step * Mathf.Deg2Rad / dt;
        }

        // Part of BDArmory. It aims with every servo that has been given a turret number in the editor.
        private static bool IsTurret(Part p)
        {
            if (!p.Modules.Contains("ModuleCustomTurret")) return false;
            BaseField id = p.Modules["ModuleCustomTurret"].Fields["turretID"];
            return id != null && Convert.ToSingle(id.GetValue(id.host)) > 0f;
        }

        // Turns smoothly towards the angle BDArmory asked for, and returns how far it turned.
        private float Aim(float dt)
        {
            float before = angle;
            ModuleRoboticServoHinge hinge = servo as ModuleRoboticServoHinge;
            ModuleRoboticRotationServo rotor = servo as ModuleRoboticRotationServo;
            float want = hinge != null ? hinge.JointTargetAngle : rotor.JointTargetAngle;
            bool allRound = rotor != null && rotor.allowFullRotation;
            float gap = allRound ? Mathf.DeltaAngle(angle, want) : want - angle;
            angle += turret.Step(gap, Speed(), dt);
            if (!allRound)
            {
                // The servo's own limits, turned round in the same way as KSP turns its target round.
                Vector2 soft = hinge != null ? hinge.softMinMaxAngles : rotor.softMinMaxAngles;
                bool flip = hinge != null ? hinge.mirrorRotation : rotor.mirrorRotation != rotor.inverted;
                float offset = hinge != null ? hinge.modelInitialAngle : 0f;
                float min = (flip ? -soft.y : soft.x) - offset;
                float max = (flip ? -soft.x : soft.y) - offset;
                // If it is already outside them, let it come back at its own speed.
                angle = Mathf.Clamp(angle, Mathf.Min(min, before), Mathf.Max(max, before));
            }
            // Keep KSP's own drive at the same angle, so that the stock joint doesn't pull ahead.
            if (hinge != null) hinge.driveTargetAngle = angle;
            else rotor.driveTargetAngle = angle;
            return angle - before;
        }

        private float Speed()
        {
            ModuleRoboticServoHinge hinge = servo as ModuleRoboticServoHinge;
            return hinge != null ? hinge.traverseVelocity : ((ModuleRoboticRotationServo)servo).traverseVelocity;
        }
    }
}
