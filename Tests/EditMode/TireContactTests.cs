using NUnit.Framework;
using Parozu.PacejkaPhysics.Unity;
using UnityEngine;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>
    /// Geometría de contacto en ejes de Unity (x derecha, y arriba, z delante), suelo horizontal en y = 0.
    /// </summary>
    public class TireContactTests
    {
        const float Tolerance = 1e-5f;
        static readonly MotorcycleTireGeometry Rear = MotorcycleTirePresets.Rear180_55Geometry;

        static void AssertVector(Vector3 actual, Vector3 expected, string label)
        {
            Assert.That(Vector3.Distance(actual, expected), Is.LessThan(1e-4f), $"{label}: {actual} ≠ {expected}");
        }

        /// <summary>Eje de una rueda inclinada γ a la derecha (rotación alrededor de +z en sentido de Unity: −γ).</summary>
        static Vector3 LeanedAxle(float camberDeg) => Quaternion.Euler(0f, 0f, -camberDeg) * Vector3.right;

        [Test]
        public void UprightWheel_SlightlyCompressed()
        {
            var center = new Vector3(0f, Rear.UnloadedRadiusM - 0.01f, 0f);
            var state = TireContact.Solve(center, Vector3.right, Vector3.zero, Vector3.up, Rear);

            Assert.IsTrue(state.IsInContact);
            Assert.That(state.DeflectionM, Is.EqualTo(0.01f).Within(Tolerance));
            Assert.That(state.CamberAngleRad, Is.EqualTo(0f).Within(Tolerance));
            AssertVector(state.ContactPoint, Vector3.zero, "contacto");
            AssertVector(state.Forward, Vector3.forward, "adelante");
            AssertVector(state.Right, Vector3.right, "derecha");
        }

        [Test]
        public void WheelAboveGround_HasNoContact()
        {
            var center = new Vector3(0f, Rear.UnloadedRadiusM + 0.05f, 0f);
            var state = TireContact.Solve(center, Vector3.right, Vector3.zero, Vector3.up, Rear);
            Assert.IsFalse(state.IsInContact);
            Assert.That(state.DeflectionM, Is.EqualTo(0f));
        }

        [Test]
        public void LeaningRight_GivesPositiveCamber()
        {
            var state = TireContact.Solve(new Vector3(0f, 0.25f, 0f), LeanedAxle(40f), Vector3.zero, Vector3.up, Rear);
            Assert.That(state.CamberAngleRad * Mathf.Rad2Deg, Is.EqualTo(40f).Within(1e-3f));
        }

        [Test]
        public void LeanedWheel_ContactMovesToTheLeanSide_ByCrownRadiusTimesTan()
        {
            // Rueda inclinada 45° a la derecha sin deflexión: el centro está a la altura de Pacejka ec. 11.5.
            float camberDeg = 45f;
            float g = camberDeg * Mathf.Deg2Rad;
            float height = MotorcycleTireContact.WheelCenterHeight(g, 0f, Rear);
            var axle = LeanedAxle(camberDeg);
            var center = new Vector3(0f, height, 0f);

            var state = TireContact.Solve(center, axle, Vector3.zero, Vector3.up, Rear);

            Assert.That(state.DeflectionM, Is.EqualTo(0f).Within(1e-4f), "a esa altura el neumático justo toca el suelo");

            // El plano de la rueda (pasa por el centro, normal = eje) corta al suelo en la línea x = −h·tan γ:
            // con la parte superior a la derecha, la parte inferior del plano queda a la izquierda del centro.
            float planeX = -height * Mathf.Tan(g);
            float offset = state.ContactPoint.x - planeX;
            Assert.That(offset, Is.EqualTo(MotorcycleTireContact.ContactLateralOffset(g, Rear)).Within(1e-4f));
        }

        [Test]
        public void SteeredWheel_ForwardFollowsHeading()
        {
            var axle = Quaternion.Euler(0f, 20f, 0f) * Vector3.right;
            var center = new Vector3(0f, Rear.UnloadedRadiusM - 0.005f, 0f);
            var state = TireContact.Solve(center, axle, Vector3.zero, Vector3.up, Rear);
            AssertVector(state.Forward, Quaternion.Euler(0f, 20f, 0f) * Vector3.forward, "adelante girado 20° a la derecha");
        }

        [Test]
        public void ToTireInput_ProjectsVelocityOnTireAxes()
        {
            var center = new Vector3(0f, Rear.UnloadedRadiusM - 0.01f, 0f);
            var state = TireContact.Solve(center, Vector3.right, Vector3.zero, Vector3.up, Rear);
            var input = state.ToTireInput(new Vector3(1.5f, 0f, 30f), 95f, 1400f, 1f);

            Assert.That(input.ForwardSpeedMps, Is.EqualTo(30f).Within(Tolerance));
            Assert.That(input.LateralSpeedMps, Is.EqualTo(1.5f).Within(Tolerance));
            Assert.That(input.EffectiveRadiusM, Is.EqualTo(state.EffectiveRollingRadiusM));
            Assert.That(input.NormalLoadN, Is.EqualTo(1400f));
        }

        [Test]
        public void ToWorldForce_RebuildsForceFromTireAxes()
        {
            var center = new Vector3(0f, Rear.UnloadedRadiusM - 0.01f, 0f);
            var state = TireContact.Solve(center, Vector3.right, Vector3.zero, Vector3.up, Rear);
            var output = new TireOutput(-500f, 300f, 0f, 0f, false);

            AssertVector(state.ToWorldForce(output, 1400f), new Vector3(300f, 1400f, -500f), "fuerza");
        }

        [Test]
        public void ToWorldAligningMoment_IsAlongTheGroundNormal()
        {
            // Mz > 0 gira la rueda a la derecha: en Unity es rotación positiva alrededor de +y (ver TireAxes).
            var center = new Vector3(0f, Rear.UnloadedRadiusM - 0.01f, 0f);
            var state = TireContact.Solve(center, Vector3.right, Vector3.zero, Vector3.up, Rear);
            var output = new TireOutput(0f, 0f, 0f, 0f, false, 25f, -3f);

            AssertVector(state.ToWorldAligningMoment(output), new Vector3(0f, 25f, 0f), "momento");
            AssertVector(state.ToWorldAligningMoment(output), TireAxes.AngularToUnity(new TireVector(0f, 0f, 25f)), "momento vía TireAxes");
        }

        [Test]
        public void ToWorldAligningMoment_IsZeroOutOfContact()
        {
            var center = new Vector3(0f, Rear.UnloadedRadiusM + 0.01f, 0f);
            var state = TireContact.Solve(center, Vector3.right, Vector3.zero, Vector3.up, Rear);
            var output = new TireOutput(0f, 0f, 0f, 0f, false, 25f, -3f);

            AssertVector(state.ToWorldAligningMoment(output), Vector3.zero, "momento");
        }
    }
}
