using System;
using NUnit.Framework;
using Parozu.PacejkaPhysics;


namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    public class MagicFormulaTests
    {
        static PacejkaCurveParams CreateSampleCurve(float peakD = 1.0f)
        {
            return new PacejkaCurveParams
            {
                B = 10f,
                C = 1.4f,
                D = peakD,
                E = 0.3f,
                Sh = 0f,
                Sv = 0f
            };
        }

        [Test]
        public void Evaluate_AtZeroWithZeroShifts_ReturnsZero()
        {
            var curve = CreateSampleCurve(peakD: 1.2f);
            float y = MagicFormula.Evaluate(0f, curve);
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

        [Test]
        public void ComputeLongitudinalSlip_PositiveWhenWheelSpinsFasterThanGround()
        {
            // Rueda de 0.30 m girando a 100 rad/s -> 30 m/s en rueda vs 20 m/s en suelo => +0.5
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
        public void ComputeSlipAngleRad_ReturnsExpectedSign()
        {
            // Velocidad lateral positiva con avance positivo -> angulo negativo segun la convencion actual
            float alpha = MagicFormula.ComputeSlipAngleRad(2f, 20f);
            float expected = -MathF.Atan2(2f, 20f);

            Assert.That(alpha, Is.EqualTo(expected).Within(1e-5f));
        }

        [Test]
        public void EvaluateLateralWithCamber_ShiftsForceWithPositiveCamber()
        {
            var baseLateral = CreateSampleCurve(peakD: 1000f);
            var camber = new CamberInfluenceParams
            {
                ShiftHorizontalPerRad = 0.05f,
                ShiftVerticalPerRad = 0.4f, // Empuje lateral por inclinacion
                BaseShiftHorizontal = 0f,
                BaseShiftVertical = 0f
            };

            float fyZeroCamber = MagicFormula.EvaluateLateralWithCamber(0f, 0f, 1500f, baseLateral, camber);
            float fyPositiveCamber = MagicFormula.EvaluateLateralWithCamber(0f, 0.5f, 1500f, baseLateral, camber);

            Assert.That(fyZeroCamber, Is.EqualTo(0f).Within(1e-4f));
            Assert.Greater(fyPositiveCamber, 0f);
        }

        [Test]
        public void CombineForcesEllipse_ClampsCombinedMagnitudeToLimit()
        {
            float maxForce = 1000f;
            var result = MagicFormula.CombineForcesEllipse(900f, 900f, maxForce);

            float magnitude = MathF.Sqrt(
                result.LongitudinalFx * result.LongitudinalFx +
                result.LateralFy * result.LateralFy);

            Assert.That(magnitude, Is.LessThanOrEqualTo(maxForce + 1e-3f));
            Assert.That(magnitude, Is.EqualTo(maxForce).Within(1e-2f));
        }
    }
}

