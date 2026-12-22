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
            angle = Now;
            Free = true;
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
            angle = Now;
            return true;
        }

        /// <summary>Steps towards the wanted angle and puts it, measured from the starting angle, into the link.</summary>
        public void Step(LinkState link, float dt)
        {
            if (Free) return;
            // Unity stores a joint's target the opposite way round from the movement it causes.
            float want = wasLocked ? lockedAt : -JointSolver.TwistDeg(stock.targetRotation, new Vector3(1f, 0f, 0f));
            float most = Mathf.Max(MinSpeed, Speed() * SpeedMargin) * dt;
            float step = Mathf.Clamp(Mathf.DeltaAngle(angle, want), -most, most);
            angle += step;
            link.angle = angle - start;
            link.rate = step * Mathf.Deg2Rad / dt;
        }

        private float Speed()
        {
            ModuleRoboticServoHinge hinge = servo as ModuleRoboticServoHinge;
            return hinge != null ? hinge.traverseVelocity : ((ModuleRoboticRotationServo)servo).traverseVelocity;
        }
    }
}
