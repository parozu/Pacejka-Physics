using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    public class MagicFormulaTests
    {
        #region Datos de prueba

        static PacejkaCurveParams CreateSampleCurve(float peakD = 1.0f)
        {
            return new PacejkaCurveParams { B = 10f, C = 1.4f, D = peakD, E = 0.3f, Sh = 0f, Sv = 0f };
        }

        static TireParameters CreateSampleTire()
        {
            return new TireParameters
            {
                Longitudinal = new PacejkaCurveParams { B = 10f, C = 1.5f, D = 1f, E = 0.2f },
                Lateral = new PacejkaCurveParams { B = 8f, C = 1.3f, D = 1f, E = 0.1f },
                Camber = new CamberInfluenceParams { ShiftHorizontalPerRad = 0.03f, ShiftVerticalPerRad = 0.35f },
                LoadSensitivity = new LoadSensitivityParams { NominalLoadN = 1200f, PeakLoadSlope = -0.08f }
            };
        }

        // Rueda rodando libre en línea recta a 20 m/s sobre asfalto seco.
        static TireInput CreateFreeRollingInput()
        {
            return new TireInput
            {
                NormalLoadN = 1200f,
                ForwardSpeedMps = 20f,
                LateralSpeedMps = 0f,
                WheelAngularVelocityRadPerSec = 20f / 0.3f,
                EffectiveRadiusM = 0.3f,
                CamberAngleRad = 0f,
                SurfaceFriction = 1f
            };
        }

        #endregion

        #region Evaluate

        [Test]
        public void Evaluate_AtZeroWithZeroShifts_ReturnsZero()
        {
            float y = MagicFormula.Evaluate(0f, CreateSampleCurve(peakD: 1.2f));
            Assert.That(y, Is.EqualTo(0f).Within(1e-5f));
        }

        [Test]
        public void Evaluate_IncreasesWithPositiveSlipBeforePeak()
        {
            var curve = CreateSampleCurve(peakD: 1.0f);
            float ySmall = MagicFormula.Evaluate(0.05f, curve);
            float yLarger = MagicFormula.Evaluate(0.12f, curve);

            Assert.Greater(ySmall, 0f);
            Assert.Greater(yLarger, ySmall);
        }

        #endregion

        #region Deslizamientos

        [Test]
        public void ComputeLongitudinalSlip_PositiveWhenWheelSpinsFasterThanGround()
        {
            // Rueda de 0.30 m a 100 rad/s -> 30 m/s en la rueda frente a 20 m/s en el suelo => +0.5
            float kappa = MagicFormula.ComputeLongitudinalSlip(100f, 0.30f, 20f);
            Assert.That(kappa, Is.EqualTo(0.5f).Within(1e-4f));
        }

        [Test]
        public void ComputeLongitudinalSlip_NearZeroSpeed_DoesNotProduceNaNOrInfinity()
        {
            float kappa = MagicFormula.ComputeLongitudinalSlip(0f, 0.30f, 0f);
            Assert.IsFalse(float.IsNaN(kappa));
            Assert.IsFalse(float.IsInfinity(kappa));
            Assert.That(kappa, Is.EqualTo(0f).Within(1e-5f));
        }

        [Test]
        public void ComputeLongitudinalSlip_DefaultOverload_UsesDefaultMinSpeed()
        {
            float withDefault = MagicFormula.ComputeLongitudinalSlip(1f, 0.3f, 0.1f);
            float explicitMin = MagicFormula.ComputeLongitudinalSlip(1f, 0.3f, 0.1f, MagicFormula.DefaultMinSpeedMps);
            Assert.That(withDefault, Is.EqualTo(explicitMin));
        }

        [Test]
        public void ComputeSlipAngleRad_ReturnsExpectedSign()
        {
            // Velocidad lateral positiva con avance positivo -> ángulo negativo (convención provisional)
            float alpha = MagicFormula.ComputeSlipAngleRad(2f, 20f);
            Assert.That(alpha, Is.EqualTo(-MathF.Atan2(2f, 20f)).Within(1e-5f));
        }

        #endregion

        #region Implementación interna

        [Test]
        public void EvaluateLateralWithCamber_ShiftsForceWithPositiveCamber()
        {
            var lateral = CreateSampleCurve(peakD: 1000f);
            var camber = new CamberInfluenceParams { ShiftHorizontalPerRad = 0.05f, ShiftVerticalPerRad = 0.4f };

            float fyZeroCamber = MagicFormula.EvaluateLateralWithCamber(0f, 0f, 1500f, lateral, camber);
            float fyPositiveCamber = MagicFormula.EvaluateLateralWithCamber(0f, 0.5f, 1500f, lateral, camber);

            Assert.That(fyZeroCamber, Is.EqualTo(0f).Within(1e-4f));
            Assert.Greater(fyPositiveCamber, 0f);
        }

        [Test]
        public void ClampToFrictionEllipse_OutsideCircle_ScalesToLimitAndSaturates()
        {
            float fx = 900f, fy = 900f;
            MagicFormula.ClampToFrictionEllipse(ref fx, ref fy, 1000f, 1000f, out bool saturated);

            Assert.That(MathF.Sqrt(fx * fx + fy * fy), Is.EqualTo(1000f).Within(1e-2f));
            Assert.IsTrue(saturated);
        }

        [Test]
        public void ClampToFrictionEllipse_InsideEllipse_LeavesForcesUntouched()
        {
            float fx = 300f, fy = 200f;
            MagicFormula.ClampToFrictionEllipse(ref fx, ref fy, 1000f, 500f, out bool saturated);

            Assert.That(fx, Is.EqualTo(300f));
            Assert.That(fy, Is.EqualTo(200f));
            Assert.IsFalse(saturated);
        }

        [Test]
        public void ClampToFrictionEllipse_UsesSeparateLimitsPerAxis()
        {
            // Elipse con Fx,max = 1000 y Fy,max = 500: una fuerza lateral pura de 800 se recorta a 500.
            float fx = 0f, fy = 800f;
            MagicFormula.ClampToFrictionEllipse(ref fx, ref fy, 1000f, 500f, out bool saturated);

            Assert.That(fy, Is.EqualTo(500f).Within(1e-3f));
            Assert.IsTrue(saturated);
        }

        #endregion

        #region EvaluateTire

        [Test]
        public void EvaluateTire_FreeRollingStraight_ProducesNoForces()
        {
            var output = MagicFormula.EvaluateTire(CreateFreeRollingInput(), CreateSampleTire());

            Assert.That(output.LongitudinalForceN, Is.EqualTo(0f).Within(1e-2f));
            Assert.That(output.LateralForceN, Is.EqualTo(0f).Within(1e-2f));
            Assert.IsFalse(output.IsSaturated);
        }

        [Test]
        public void EvaluateTire_Braking_ProducesNegativeLongitudinalForce()
        {
            var input = CreateFreeRollingInput();
            input.WheelAngularVelocityRadPerSec *= 0.9f; // la rueda gira más lenta que el suelo

            var output = MagicFormula.EvaluateTire(input, CreateSampleTire());

            Assert.Less(output.LongitudinalSlip, 0f);
            Assert.Less(output.LongitudinalForceN, 0f);
        }

        [Test]
        public void EvaluateTire_ReturnsSameSlipsAsPublicHelpers()
        {
            var input = CreateFreeRollingInput();
            input.LateralSpeedMps = 1.5f;
            input.WheelAngularVelocityRadPerSec *= 1.05f;

            var output = MagicFormula.EvaluateTire(input, CreateSampleTire());

            float expectedKappa = MagicFormula.ComputeLongitudinalSlip(input.WheelAngularVelocityRadPerSec, input.EffectiveRadiusM, input.ForwardSpeedMps);
            float expectedAlpha = MagicFormula.ComputeSlipAngleRad(input.LateralSpeedMps, input.ForwardSpeedMps);

            Assert.That(output.LongitudinalSlip, Is.EqualTo(expectedKappa));
            Assert.That(output.SlipAngleRad, Is.EqualTo(expectedAlpha));
        }

        [Test]
        public void EvaluateTire_LargeCombinedSlip_StaysInsideEllipseAndSaturates()
        {
            var tire = CreateSampleTire();
            tire.Lateral.D = 0.8f; // el neumático agarra menos de lado que en frenada

            var input = CreateFreeRollingInput();
            input.WheelAngularVelocityRadPerSec *= 0.7f; // frenada fuerte
            input.LateralSpeedMps = 3f;                  // y deriva grande

            var output = MagicFormula.EvaluateTire(input, tire);

            float peak = MagicFormula.ComputePeakForce(input.NormalLoadN, input.SurfaceFriction, tire.LoadSensitivity);
            float nx = output.LongitudinalForceN / (peak * tire.Longitudinal.D);
            float ny = output.LateralForceN / (peak * tire.Lateral.D);

            Assert.That(nx * nx + ny * ny, Is.LessThanOrEqualTo(1f + 1e-4f));
            Assert.IsTrue(output.IsSaturated);
        }

        [Test]
        public void EvaluateTire_WheelInAir_ReturnsZeroForcesButKeepsSlips()
        {
            var input = CreateFreeRollingInput();
            input.NormalLoadN = 0f;
            input.WheelAngularVelocityRadPerSec *= 1.2f;

            var output = MagicFormula.EvaluateTire(input, CreateSampleTire());

            Assert.That(output.LongitudinalForceN, Is.EqualTo(0f));
            Assert.That(output.LateralForceN, Is.EqualTo(0f));
            Assert.Greater(output.LongitudinalSlip, 0f);
            Assert.IsFalse(output.IsSaturated);
        }

        [Test]
        public void EvaluateTire_InvalidRadius_ReturnsAllZero()
        {
            var input = CreateFreeRollingInput();
            input.EffectiveRadiusM = 0f;

            var output = MagicFormula.EvaluateTire(input, CreateSampleTire());

            Assert.That(output.LongitudinalForceN, Is.EqualTo(0f));
            Assert.That(output.LateralForceN, Is.EqualTo(0f));
            Assert.That(output.LongitudinalSlip, Is.EqualTo(0f));
            Assert.That(output.SlipAngleRad, Is.EqualTo(0f));
        }

        [Test]
        public void EvaluateTire_NegativeFriction_IsTreatedAsZero()
        {
            var input = CreateFreeRollingInput();
            input.SurfaceFriction = -1f;
            input.LateralSpeedMps = 2f;
            input.CamberAngleRad = 0.5f;

            var output = MagicFormula.EvaluateTire(input, CreateSampleTire());

            Assert.That(output.LongitudinalForceN, Is.EqualTo(0f));
            Assert.That(output.LateralForceN, Is.EqualTo(0f));
        }

        #endregion
    }
}
