using NUnit.Framework;
using Parozu.PacejkaPhysics.Unity;
using UnityEngine;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>
    /// Comprueba la conversión de ejes Unity (x derecha, y arriba, z delante, levógiro)
    /// a ejes del neumático (x delante, y derecha, z abajo, dextrógiro).
    /// </summary>
    public class TireAxesTests
    {
        const float Tolerance = 1e-5f;

        static void AssertTire(TireVector actual, float x, float y, float z)
        {
            Assert.That(actual.X, Is.EqualTo(x).Within(Tolerance), "X");
            Assert.That(actual.Y, Is.EqualTo(y).Within(Tolerance), "Y");
            Assert.That(actual.Z, Is.EqualTo(z).Within(Tolerance), "Z");
        }

        static TireVector Cross(TireVector a, TireVector b)
        {
            return new TireVector(a.Y * b.Z - a.Z * b.Y, a.Z * b.X - a.X * b.Z, a.X * b.Y - a.Y * b.X);
        }

        [Test]
        public void FromUnity_MapsBasisVectors()
        {
            AssertTire(TireAxes.FromUnity(Vector3.forward), 1f, 0f, 0f);
            AssertTire(TireAxes.FromUnity(Vector3.right), 0f, 1f, 0f);
            AssertTire(TireAxes.FromUnity(Vector3.up), 0f, 0f, -1f);
        }

        [Test]
        public void ToUnity_IsInverseOfFromUnity()
        {
            var v = new Vector3(1.5f, -2f, 3.25f);
            Assert.That(Vector3.Distance(TireAxes.ToUnity(TireAxes.FromUnity(v)), v), Is.LessThan(Tolerance));
        }

        [Test]
        public void AngularToUnity_IsInverseOfAngularFromUnity()
        {
            var w = new Vector3(0.3f, -1.2f, 2.5f);
            Assert.That(Vector3.Distance(TireAxes.AngularToUnity(TireAxes.AngularFromUnity(w)), w), Is.LessThan(Tolerance));
        }

        [Test]
        public void RollingRightInUnity_IsPositiveRollInTireAxes()
        {
            // En Unity, una rotación negativa alrededor de z (delante) inclina la parte de arriba hacia +x (derecha).
            Vector3 topOfWheel = Quaternion.Euler(0f, 0f, -30f) * Vector3.up;
            Assert.Greater(topOfWheel.x, 0f);

            // Esa misma rotación, como velocidad angular, debe ser positiva alrededor de x en ejes del neumático.
            TireVector roll = TireAxes.AngularFromUnity(new Vector3(0f, 0f, -1f));
            AssertTire(roll, 1f, 0f, 0f);
        }

        [Test]
        public void TurningRightInUnity_IsPositiveYawInTireAxes()
        {
            // En Unity, una rotación positiva alrededor de y lleva el morro (+z) hacia la derecha (+x).
            Vector3 nose = Quaternion.Euler(0f, 30f, 0f) * Vector3.forward;
            Assert.Greater(nose.x, 0f);

            // Con z hacia abajo, girar a la derecha es rotación positiva alrededor de z.
            AssertTire(TireAxes.AngularFromUnity(Vector3.up), 0f, 0f, 1f);
        }

        [Test]
        public void PointVelocity_IsConsistentInBothFrames()
        {
            // v = ω × r debe dar el mismo vector físico calculado en Unity o en ejes del neumático.
            var omega = new Vector3(0.4f, -1.1f, 2.3f);
            var r = new Vector3(-0.7f, 0.25f, 1.9f);

            TireVector expected = TireAxes.FromUnity(Vector3.Cross(omega, r));
            TireVector actual = Cross(TireAxes.AngularFromUnity(omega), TireAxes.FromUnity(r));

            AssertTire(actual, expected.X, expected.Y, expected.Z);
        }
    }
}
