using NUnit.Framework;
using UnityEngine;

namespace Training.Editor
{
    public class HitCentralityTests
    {
        [Test]
        public void DirectHitAndGrazeDifferAtTheSameContactPoint()
        {
            var offset = new Vector3(3f, 4f, 0f);
            Assert.AreEqual(1f, ThrowAgent.HitCentrality(offset, -offset, 5f), 1e-6f);
            Assert.AreEqual(0f, ThrowAgent.HitCentrality(offset, Vector3.forward, 5f), 1e-6f);
            Assert.AreEqual(0f, ThrowAgent.HitCentrality(offset, Vector3.zero, 5f));
        }

        [TestCase(1f, 1f, 4f)]
        [TestCase(1f, 100f, 3.8f)]
        [TestCase(1f / 27f, 100f, 4f)]
        public void SameLineScoresEquallyAcrossSpeedsDepthsAndScales(float scale, float speed, float depth)
        {
            var offset = new Vector3(3f, 0f, -depth) * scale;
            Assert.AreEqual(0.4f, ThrowAgent.HitCentrality(offset, Vector3.forward * speed * scale, 5f * scale), 1e-6f);
        }
    }
}
