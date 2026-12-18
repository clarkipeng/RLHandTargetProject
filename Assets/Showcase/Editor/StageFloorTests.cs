using NUnit.Framework;
using UnityEngine;

namespace Showcase.Editor
{
    public class StageFloorTests
    {
        [TestCase(1f, 0.5f)]
        [TestCase(1f / 27f, 0.5f)]
        [TestCase(1f / 27f, 7f)]
        public void GroundFollowsTheRecordedStandAtEitherSceneScale(float unit, float height)
        {
            var take = new Take();
            var stand = new TakeActor { kind = ActorKind.Prop };
            take.actors.Add(stand);
            float floor = Training.ThrowAgent.FloorY * unit;
            stand.frames.Add(new[] { new PartPose
            {
                position = Vector3.up * (floor + height * unit / 2f),
                scale = new Vector3(4, height, 4) * unit
            } });
            Assert.AreEqual(floor, take.GroundY.Value, 1e-6f);
        }

        [Test]
        public void AnArmAloneHasNoRecordedFloor()
        {
            var take = new Take();
            take.actors.Add(new TakeActor { kind = ActorKind.Arm });
            Assert.IsNull(take.GroundY);
        }

        class LongThrow : ISubject
        {
            public float ArmLength => 1f;
            public Vector3 ArmBase(float t) => Vector3.zero;
            public Vector3 Hand(float t) => Vector3.right;
            public bool Ball(float t, out Vector3 p) { p = Vector3.right * (1f + 2f * t); return true; }
            public bool Target(float t, out Vector3 p) { p = Vector3.right * 3f; return true; }
        }

        [TestCase(-32f, 26f, -0.72f)]
        [TestCase(42f, 13f, -1f)]
        public void AngledWideShotKeepsTargetAndStageInsideMargins(float azimuth, float height, float floor)
        {
            var subject = new ClampedSubject(new LongThrow(), 0f, 1f);
            var shot = new Shot { azimuth = azimuth, height = height, fit = 0.9f };
            const float radius = 4f / 21f;
            var pose = ShotEvaluator.Evaluate(shot, subject, 0, 0, 0, 1, floorY: floor, targetRadius: radius);
            void Check(Vector3 point)
            {
                Vector3 v = Quaternion.Inverse(pose.rotation) * (point - pose.position);
                float halfHeight = v.z * Mathf.Tan(pose.fov * 0.5f * Mathf.Deg2Rad);
                Assert.LessOrEqual(Mathf.Abs(v.y), halfHeight * shot.fit + 1e-5f);
                Assert.LessOrEqual(Mathf.Abs(v.x), halfHeight * shot.fit * 16f / 9f + 1e-5f);
            }
            subject.Target(0, out var center);
            foreach (var edge in new[] { Vector3.left, Vector3.right, Vector3.up, Vector3.down })
                Check(center + pose.rotation * edge * radius);
            for (int i = 0; i < 16; i++)
                Check(Vector3.up * floor + Quaternion.Euler(0, i * 22.5f, 0) * Vector3.right * 0.8f);
        }
    }
}
