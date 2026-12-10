using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>Momento autoalineante y resistencia a la rodadura de <see cref="MotorcycleTireModel"/>.</summary>
    public class MotorcycleTireMomentTests
    {
        const float DegToRad = (float)(Math.PI / 180.0);

        static readonly MotorcycleTireCoefficients Front = MotorcycleTirePresets.Front120_70;
        static readonly MotorcycleTireCoefficients Rear = MotorcycleTirePresets.Rear180_55;

        static TireInput Rolling(float speed = 30f, float wheelSpeedFactor = 1f, float load = 1500f)
        {
            return new TireInput
            {
                NormalLoadN = load,
                ForwardSpeedMps = speed,
                WheelAngularVelocityRadPerSec = speed / 0.3f * wheelSpeedFactor,
                EffectiveRadiusM = 0.3f,
                SurfaceFriction = 1f
            };
        }

        #region Momento autoalineante

        [Test]
        public void PositiveSlipAngle_GivesNegativeAligningMoment()
        {
            // El rastro neumático hace que Mz se oponga a la deriva (Pacejka, 2006, Fig. 11.32; Cossalter, 2006, §2.6).
            foreach (var tire in new[] { Front, Rear, MotorcycleTirePresets.Reference160_70 })
            {
                Assert.Less(MotorcycleTireModel.AligningMomentPureSlip(3f * DegToRad, 0f, 1500f, 1f, tire), 0f);
            }
        }

        [Test]
        public void WithoutCamber_AligningMomentIsOddInSlipAngle()
        {
            float plus = MotorcycleTireModel.AligningMomentPureSlip(4f * DegToRad, 0f, 2000f, 1f, Front);
            float minus = MotorcycleTireModel.AligningMomentPureSlip(-4f * DegToRad, 0f, 2000f, 1f, Front);
            Assert.That(minus, Is.EqualTo(-plus).Within(1e-4f));
        }

        [Test]
        public void ResidualMoment_FollowsTheCamberSign()
        {
            // Sin deriva solo queda el momento residual del camber: q_Dz8 > 0 da Mz > 0 inclinado a la derecha
            // (Sharp et al., 2004, Figs. 10 y 11).
            foreach (var tire in new[] { Front, Rear })
            {
                Assert.Greater(MotorcycleTireModel.AligningMomentPureSlip(0f, 30f * DegToRad, 2400f, 1f, tire), 0f);
                Assert.Less(MotorcycleTireModel.AligningMomentPureSlip(0f, -30f * DegToRad, 2400f, 1f, tire), 0f);
            }
        }

        [Test]
        public void AligningMomentConstraints_HoldInOperatingRange()
        {
            // Sharp et al. (2004), §4.3: B_t > 0, C_t > 0 y E_t < 1. Fz = 200–4000 N, γ = ±60°, α = ±45°.
            foreach (var tire in new[] { Front, Rear })
            {
                Assert.Greater(tire.QCz1, 0f);
                for (float fz = 200f; fz <= 4000f; fz += 200f)
                {
                    for (float gammaDeg = -60f; gammaDeg <= 60f; gammaDeg += 5f)
                    {
                        float bt = MotorcycleTireModel.TrailStiffness(fz, gammaDeg * DegToRad, tire);
                        Assert.Greater(bt, 0f, $"B_t con Fz = {fz} N, γ = {gammaDeg}°");
                        for (float alphaDeg = -45f; alphaDeg <= 45f; alphaDeg += 5f)
                        {
                            float et = MotorcycleTireModel.TrailCurvature(alphaDeg * DegToRad, fz, gammaDeg * DegToRad, bt, tire);
                            Assert.Less(et, 1f, $"E_t con Fz = {fz} N, γ = {gammaDeg}°, α = {alphaDeg}°");
                        }
                    }
                }
            }
        }

        [Test]
        public void Reference160_70_TrailCurvature_ExceedsOneAbove2_3kN()
        {
            // Documenta la probable errata de la tabla III para el 160/70: E_t = −3,9247 + 10,809·df_z supera 1 hacia 2,33 kN.
            var tire = MotorcycleTirePresets.Reference160_70;
            Assert.Less(MotorcycleTireModel.TrailCurvature(0f, 2200f, 0f, MotorcycleTireModel.TrailStiffness(2200f, 0f, tire), tire), 1f);
            Assert.Greater(MotorcycleTireModel.TrailCurvature(0f, 2500f, 0f, MotorcycleTireModel.TrailStiffness(2500f, 0f, tire), tire), 1f);
        }

        [Test]
        public void EvaluateTire_ReturnsThePureSlipMoments()
        {
            var input = Rolling();
            input.LateralSpeedMps = -1.5f;
            input.CamberAngleRad = 20f * DegToRad;
            var output = MotorcycleTireModel.EvaluateTire(input, Front);

            float mz = MotorcycleTireModel.AligningMomentPureSlip(output.SlipAngleRad, input.CamberAngleRad, input.NormalLoadN, 1f, Front);
            float my = MotorcycleTireModel.RollingResistanceMoment(input.NormalLoadN, input.ForwardSpeedMps,
                input.WheelAngularVelocityRadPerSec * input.EffectiveRadiusM, input.EffectiveRadiusM, Front);
            Assert.That(output.AligningMomentNm, Is.EqualTo(mz));
            Assert.That(output.RollingResistanceMomentNm, Is.EqualTo(my));
        }

        [Test]
        public void NoLoad_GivesNoMoments()
        {
            var output = MotorcycleTireModel.EvaluateTire(Rolling(load: 0f), Front);
            Assert.That(output.AligningMomentNm, Is.EqualTo(0f));
            Assert.That(output.RollingResistanceMomentNm, Is.EqualTo(0f));
        }

        [Test]
        public void GenericMagicFormula_GivesNoMoments()
        {
            var output = MagicFormula.EvaluateTire(Rolling(), new TireParameters());
            Assert.That(output.AligningMomentNm, Is.EqualTo(0f));
            Assert.That(output.RollingResistanceMomentNm, Is.EqualTo(0f));
        }

        #endregion

        #region Resistencia a la rodadura

        [Test]
        public void RollingResistance_OpposesTheSpin()
        {
            Assert.Less(MotorcycleTireModel.EvaluateTire(Rolling(speed: 20f), Rear).RollingResistanceMomentNm, 0f);
            Assert.Greater(MotorcycleTireModel.EvaluateTire(Rolling(speed: -20f), Rear).RollingResistanceMomentNm, 0f);
        }

        [Test]
        public void RollingResistance_VanishesWithTheWheelStopped()
        {
            var input = Rolling(speed: 1f, wheelSpeedFactor: 0f);
            Assert.That(MotorcycleTireModel.EvaluateTire(input, Rear).RollingResistanceMomentNm, Is.EqualTo(0f));
        }

        [Test]
        public void RollingResistance_IsCoefficientTimesLoadTimesRadius()
        {
            // A 30 m/s el factor de suavizado vale (2/π)·atan(300) ≈ 0,998.
            float my = MotorcycleTireModel.RollingResistanceMoment(1500f, 30f, 30f, 0.3f, Rear);
            float expected = -MotorcycleTireModel.RollingResistanceCoefficient(30f, Rear) * 1500f * 0.3f;
            Assert.That(my, Is.EqualTo(expected).Within(Math.Abs(expected) * 0.003f));
        }

        [Test]
        public void RollingResistanceCoefficient_MatchesCooperFormula()
        {
            // Cossalter (2006), §2.3: f_w = 0,0085 + 0,018/p + 1,59·10⁻⁶·V²/p, V en km/h y p en bar, hasta 165 km/h.
            // Presiones mínimas de Michelin en MotoGP: 1,80 bar delante y 1,68 bar detrás.
            AssertCooper(Front, 1.80f);
            AssertCooper(Rear, 1.68f);
        }

        static void AssertCooper(in MotorcycleTireCoefficients tire, float pressureBar)
        {
            for (float kmh = 0f; kmh <= 165f; kmh += 5f)
            {
                float cooper = 0.0085f + 0.018f / pressureBar + 1.59e-6f / pressureBar * kmh * kmh;
                float model = MotorcycleTireModel.RollingResistanceCoefficient(kmh / 3.6f, tire);
                Assert.That(model, Is.EqualTo(cooper).Within(0.08f * cooper), $"{kmh} km/h, {pressureBar} bar");
            }
        }

        #endregion

        [Test]
        public void RollingResistance_IsHeldConstantAboveFitRange()
        {
            // v0.8.1: el ajuste a Cooper llega a 165 km/h; por encima f_r no se extrapola.
            foreach (var c in new[] { MotorcycleTirePresets.Front120_70, MotorcycleTirePresets.Rear180_55 })
            {
                float atLimit = MotorcycleTireModel.RollingResistanceCoefficient(165f / 3.6f, c);
                Assert.That(MotorcycleTireModel.RollingResistanceCoefficient(360f / 3.6f, c), Is.EqualTo(atLimit).Within(1e-6));
                Assert.That(MotorcycleTireModel.RollingResistanceCoefficient(-300f / 3.6f, c), Is.EqualTo(atLimit).Within(1e-6));
                Assert.Less(MotorcycleTireModel.RollingResistanceCoefficient(100f / 3.6f, c), atLimit);

                var unlimited = c;
                unlimited.RollingResistanceMaxSpeedMps = 0f;
                Assert.Greater(MotorcycleTireModel.RollingResistanceCoefficient(360f / 3.6f, unlimited), 0.3f);
            }
        }
    }
}
