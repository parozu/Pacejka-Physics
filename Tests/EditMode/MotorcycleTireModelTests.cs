using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    public class MotorcycleTireModelTests
    {
        const float DegToRad = (float)(Math.PI / 180.0);

        static readonly MotorcycleTireCoefficients[] Presets =
        {
            MotorcycleTirePresets.Front120_70,
            MotorcycleTirePresets.Rear180_55,
            MotorcycleTirePresets.Reference160_70
        };

        static readonly string[] PresetNames = { "120/70", "180/55", "160/70" };

        static TireInput Rolling(float wheelSpeedFactor = 1f, float lateralSpeed = 0f, float camberRad = 0f, float load = 1500f)
        {
            return new TireInput
            {
                NormalLoadN = load,
                ForwardSpeedMps = 30f,
                LateralSpeedMps = lateralSpeed,
                WheelAngularVelocityRadPerSec = 30f / 0.3f * wheelSpeedFactor,
                EffectiveRadiusM = 0.3f,
                CamberAngleRad = camberRad,
                SurfaceFriction = 1f
            };
        }

        #region Convención de signos

        [Test]
        public void Braking_GivesNegativeLongitudinalForce()
        {
            var output = MotorcycleTireModel.EvaluateTire(Rolling(wheelSpeedFactor: 0.9f), MotorcycleTirePresets.Rear180_55);
            Assert.Less(output.LongitudinalForceN, 0f);
        }

        [Test]
        public void Traction_GivesPositiveLongitudinalForce()
        {
            var output = MotorcycleTireModel.EvaluateTire(Rolling(wheelSpeedFactor: 1.1f), MotorcycleTirePresets.Rear180_55);
            Assert.Greater(output.LongitudinalForceN, 0f);
        }

        [Test]
        public void SlidingToTheRight_GivesForceToTheLeft()
        {
            var output = MotorcycleTireModel.EvaluateTire(Rolling(lateralSpeed: 1f), MotorcycleTirePresets.Front120_70);
            Assert.Less(output.SlipAngleRad, 0f);
            Assert.Less(output.LateralForceN, 0f);
        }

        [Test]
        public void LeaningRight_PushesToTheRight()
        {
            var output = MotorcycleTireModel.EvaluateTire(Rolling(camberRad: 30f * DegToRad), MotorcycleTirePresets.Front120_70);
            Assert.Greater(output.LateralForceN, 0f);
        }

        [Test]
        public void LateralForce_IsAntisymmetric_InSlipAndCamber()
        {
            // Modelo simétrico (Sharp et al., 2004, §4): Fy(−α, −γ) = −Fy(α, γ).
            for (int i = 0; i < Presets.Length; i++)
            {
                float a = 3f * DegToRad, g = 25f * DegToRad;
                float fy = MotorcycleTireModel.LateralForcePureSlip(a, g, 1500f, 1f, Presets[i]);
                float fyMirror = MotorcycleTireModel.LateralForcePureSlip(-a, -g, 1500f, 1f, Presets[i]);
                Assert.That(fyMirror, Is.EqualTo(-fy).Within(1e-2f), PresetNames[i]);
            }
        }

        [Test]
        public void ZeroSlipAndCamber_GivesNoForces()
        {
            for (int i = 0; i < Presets.Length; i++)
            {
                Assert.That(MotorcycleTireModel.LongitudinalForcePureSlip(0f, 1500f, 1f, Presets[i]), Is.EqualTo(0f).Within(1e-3f), PresetNames[i]);
                Assert.That(MotorcycleTireModel.LateralForcePureSlip(0f, 0f, 1500f, 1f, Presets[i]), Is.EqualTo(0f).Within(1e-3f), PresetNames[i]);
            }
        }

        #endregion

        #region Reglas de validación

        [Test]
        public void WheelInAir_GivesZeroForcesButKeepsSlips()
        {
            var output = MotorcycleTireModel.EvaluateTire(Rolling(wheelSpeedFactor: 1.2f, load: 0f), MotorcycleTirePresets.Rear180_55);
            Assert.That(output.LongitudinalForceN, Is.EqualTo(0f));
            Assert.That(output.LateralForceN, Is.EqualTo(0f));
            Assert.Greater(output.LongitudinalSlip, 0f);
        }

        [Test]
        public void InvalidRadius_GivesAllZero()
        {
            var input = Rolling(wheelSpeedFactor: 1.2f);
            input.EffectiveRadiusM = 0f;
            var output = MotorcycleTireModel.EvaluateTire(input, MotorcycleTirePresets.Rear180_55);
            Assert.That(output.LongitudinalForceN, Is.EqualTo(0f));
            Assert.That(output.LongitudinalSlip, Is.EqualTo(0f));
        }

        [Test]
        public void ZeroFriction_GivesZeroForces()
        {
            var input = Rolling(wheelSpeedFactor: 0.8f, lateralSpeed: 2f, camberRad: 0.5f);
            input.SurfaceFriction = 0f;
            var output = MotorcycleTireModel.EvaluateTire(input, MotorcycleTirePresets.Rear180_55);
            Assert.That(output.LongitudinalForceN, Is.EqualTo(0f));
            Assert.That(output.LateralForceN, Is.EqualTo(0f));
        }

        [Test]
        public void ForcesNeverExceedTheirPeaks()
        {
            for (int i = 0; i < Presets.Length; i++)
            {
                var c = Presets[i];
                for (float fz = 200f; fz <= 4000f; fz += 200f)
                for (float k = -1f; k <= 1f; k += 0.05f)
                {
                    float fx = MotorcycleTireModel.LongitudinalForcePureSlip(k, fz, 1f, c);
                    Assert.That(Math.Abs(fx), Is.LessThanOrEqualTo(MotorcycleTireModel.LongitudinalPeak(fz, 1f, c) + 1e-2f), PresetNames[i]);
                }
            }
        }

        [Test]
        public void CombinedForces_StayInsideFrictionEllipse()
        {
            var c = MotorcycleTirePresets.Rear180_55;
            var input = Rolling(wheelSpeedFactor: 0.85f, lateralSpeed: 2.5f, camberRad: 0.6f);
            var output = MotorcycleTireModel.EvaluateTire(input, c);

            float nx = output.LongitudinalForceN / MotorcycleTireModel.LongitudinalPeak(input.NormalLoadN, 1f, c);
            float ny = output.LateralForceN / MotorcycleTireModel.LateralPeak(input.NormalLoadN, input.CamberAngleRad, 1f, c);
            Assert.That(nx * nx + ny * ny, Is.LessThanOrEqualTo(1f + 1e-4f));
            Assert.IsTrue(output.IsSaturated);
        }

        #endregion

        #region Restricciones de los coeficientes (Sharp et al., 2004, §4.1–4.2)

        [Test]
        public void Presets_SatisfyPublishedConstraints_InOperatingRange()
        {
            for (int i = 0; i < Presets.Length; i++)
            {
                var c = Presets[i];
                Assert.Less(c.Cy + c.CGamma, 2f, $"{PresetNames[i]}: Cy + Cγ < 2");
                Assert.Greater(c.Cy, 0f, PresetNames[i]);
                Assert.Greater(c.CGamma, 0f, PresetNames[i]);
                Assert.Less(c.EGamma, 1f, PresetNames[i]);

                for (float fz = 200f; fz <= 4000f; fz += 200f)
                {
                    Assert.Greater(MotorcycleTireModel.LongitudinalPeak(fz, 1f, c), 0f, $"{PresetNames[i]}: Dx > 0");
                    Assert.Less(MotorcycleTireModel.LongitudinalCurvature(-0.1f, fz, c), 1f, $"{PresetNames[i]}: Ex < 1 (frenada)");
                    Assert.Less(MotorcycleTireModel.LongitudinalCurvature(0.1f, fz, c), 1f, $"{PresetNames[i]}: Ex < 1 (tracción)");

                    for (float gDeg = -60f; gDeg <= 60f; gDeg += 5f)
                    {
                        float g = gDeg * DegToRad;
                        Assert.Greater(MotorcycleTireModel.LateralPeak(fz, g, 1f, c), 0f, $"{PresetNames[i]}: Dy > 0");
                        Assert.Less(MotorcycleTireModel.LateralCurvature(0.05f, g, c), 1f, $"{PresetNames[i]}: Ey < 1, γ = {gDeg}°");
                        Assert.Less(MotorcycleTireModel.LateralCurvature(-0.05f, g, c), 1f, $"{PresetNames[i]}: Ey < 1, γ = {gDeg}°");
                    }
                }
            }
        }

        [Test]
        public void FrontAndRear_LongitudinalPeak_IsAbout1_33TimesTheLoad()
        {
            // Sharp et al. (2004), §4.5: picos longitudinales ≈ 1,33·Fz en el rango habitual de cargas.
            foreach (var c in new[] { MotorcycleTirePresets.Front120_70, MotorcycleTirePresets.Rear180_55 })
            for (float fz = 500f; fz <= 3000f; fz += 250f)
            {
                Assert.That(MotorcycleTireModel.LongitudinalPeak(fz, 1f, c) / fz, Is.InRange(1.25f, 1.45f));
            }
        }

        [Test]
        public void FrontAndRear_CorneringStiffness_IsWithinCossalterRange()
        {
            // Cossalter (2006), §2.5.4: coeficiente de rigidez de deriva entre 10 y 25 rad⁻¹.
            foreach (var c in new[] { MotorcycleTirePresets.Front120_70, MotorcycleTirePresets.Rear180_55 })
            {
                float fz = c.NominalLoadN;
                float h = 1e-3f;
                float slope = (MotorcycleTireModel.LateralForcePureSlip(h, 0f, fz, 1f, c) - MotorcycleTireModel.LateralForcePureSlip(-h, 0f, fz, 1f, c)) / (2f * h);
                Assert.That(slope / fz, Is.InRange(10f, 25f));
            }
        }

        [Test]
        public void FrictionScale_ScalesPeaksLinearly()
        {
            var c = MotorcycleTirePresets.Rear180_55;
            Assert.That(MotorcycleTireModel.LateralPeak(1600f, 0.3f, 0.5f, c), Is.EqualTo(0.5f * MotorcycleTireModel.LateralPeak(1600f, 0.3f, 1f, c)).Within(1e-2f));
            Assert.That(MotorcycleTireModel.LongitudinalPeak(1600f, 0.5f, c), Is.EqualTo(0.5f * MotorcycleTireModel.LongitudinalPeak(1600f, 1f, c)).Within(1e-2f));
        }

        #endregion
    }
}
