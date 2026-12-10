using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>
    /// Deslizamiento combinado (Sharp et al., 2004, §4.4, ec. 23–31) frente a las medidas del 160/70 de Pacejka (2006),
    /// Fig. 11.31, y la predicción de M<sub>z</sub> de Sharp et al., Fig. 15.
    /// </summary>
    public class MotorcycleCombinedSlipTests
    {
        const float DegToRad = (float)(Math.PI / 180.0);
        const float Load = 3000f;

        static readonly MotorcycleTireCoefficients Reference = MotorcycleTirePresets.Reference160_70;
        static readonly MotorcycleTireCoefficients[] AllPresets =
            { MotorcycleTirePresets.Front120_70, MotorcycleTirePresets.Rear180_55, MotorcycleTirePresets.Reference160_70 };

        static readonly float[] Kappas = { -0.03f, -0.06f, -0.1f, -0.15f, -0.25f, -0.4f, -0.6f, -0.8f, -1.0f };

        // Ajuste MF de Pacejka (2006), Fig. 11.31, 160/70 a 3 kN y γ = 0, digitalizado de la figura vectorial (kN).
        // Las medidas quedan a 0,03–0,16 kN RMS de estas curvas.
        static readonly (int alphaDeg, double[] fx)[] PacejkaFx =
        {
            (-8, new[] { -0.935, -1.498, -1.954, -2.303, -2.576, -2.604, -2.493, -2.385, -2.294 }),
            (-5, new[] { -1.275, -1.989, -2.491, -2.774, -2.872, -2.748, -2.559, -2.422, -2.319 }),
            (-2, new[] { -1.821, -2.683, -3.111, -3.220, -3.086, -2.843, -2.600, -2.439, -2.336 }),
            (0, new[] { -1.937, -2.811, -3.211, -3.278, -3.111, -2.847, -2.604, -2.443, -2.336 }),
            (2, new[] { -2.111, -3.001, -3.352, -3.352, -3.151, -2.864, -2.609, -2.443, -2.336 }),
        };

        static readonly (int alphaDeg, double[] fy)[] PacejkaFy =
        {
            (-8, new[] { -2.857, -2.619, -2.242, -1.783, -1.168, -0.720, -0.449, -0.309, -0.234 }),
            (-5, new[] { -2.316, -2.083, -1.728, -1.334, -0.842, -0.488, -0.286, -0.193, -0.132 }),
            (-2, new[] { -1.113, -0.981, -0.790, -0.575, -0.329, -0.152, -0.063, -0.025, -0.002 }),
            (0, new[] { 0.007, 0.025, 0.052, 0.081, 0.119, 0.128, 0.128, 0.119, 0.110 }),
            (2, new[] { 1.117, 1.030, 0.894, 0.737, 0.557, 0.412, 0.310, 0.259, 0.221 }),
        };

        static TireInput Input(float kappa, float alphaRad, float load, float camber = 0f, float speed = 30f)
        {
            return new TireInput
            {
                NormalLoadN = load,
                ForwardSpeedMps = speed,
                LateralSpeedMps = -speed * MathF.Tan(alphaRad),
                WheelAngularVelocityRadPerSec = speed * (1f + kappa) / 0.3f,
                EffectiveRadiusM = 0.3f,
                CamberAngleRad = camber,
                SurfaceFriction = 1f
            };
        }

        #region Funciones de pérdida

        [Test]
        public void Weights_AreOneWithoutTheOtherSlip()
        {
            foreach (var c in AllPresets)
            {
                foreach (float x in new[] { -1f, -0.2f, 0f, 0.1f, 0.5f })
                {
                    Assert.That(MotorcycleTireModel.LongitudinalWeight(x, 0f, c), Is.EqualTo(1.0).Within(1e-6));
                    Assert.That(MotorcycleTireModel.LateralWeight(0f, x, c), Is.EqualTo(1.0).Within(1e-6));
                }
            }
        }

        [Test]
        public void Weights_StayBetweenZeroAndOne_AndDecreaseWithTheOtherSlip()
        {
            foreach (var c in AllPresets)
            {
                float previousX = 1f, previousY = 1f;
                for (int i = 1; i <= 90; i++)
                {
                    float alpha = 0.5f * i * DegToRad;
                    float kappa = -i / 90f;
                    float gx = MotorcycleTireModel.LongitudinalWeight(-0.1f, alpha, c);
                    float gy = MotorcycleTireModel.LateralWeight(kappa, 3f * DegToRad, c);
                    Assert.That(gx, Is.InRange(0.0, 1.0));
                    Assert.That(gy, Is.InRange(0.0, 1.0));
                    Assert.LessOrEqual(gx, previousX + 1e-6f);
                    Assert.LessOrEqual(gy, previousY + 1e-6f);
                    previousX = gx;
                    previousY = gy;
                }
            }
        }

        [Test]
        public void LongitudinalWeight_IsClampedAtLargeSlipAngles()
        {
            // Con los coeficientes de Sharp, cos[C_xα·atan(B_xα·α)] se haría negativo por encima de ≈ 23°: la deriva no debe invertir F_x.
            float raw = MathF.Cos(Reference.CxAlpha * MathF.Atan(Reference.RBx1 * 40f * DegToRad));
            Assert.Less(raw, 0f);
            Assert.That(MotorcycleTireModel.LongitudinalWeight(0f, 40f * DegToRad, Reference), Is.EqualTo(0.0).Within(1e-9));
            Assert.LessOrEqual(MotorcycleTireModel.LongitudinalForceCombined(-0.1f, 40f * DegToRad, Load, 1f, Reference), 0f);
        }

        [Test]
        public void WithoutCombinedSlipData_WeightsAreOne()
        {
            var c = MotorcycleTirePresets.Rear180_55;
            c.RBx1 = 0f;
            c.RBy1 = 0f;
            Assert.That(MotorcycleTireModel.LongitudinalWeight(-0.2f, 0.1f, c), Is.EqualTo(1.0).Within(1e-6));
            Assert.That(MotorcycleTireModel.LateralWeight(-0.2f, 0.1f, c), Is.EqualTo(1.0).Within(1e-6));
        }

        #endregion

        #region Validación de las fuerzas

        [Test]
        public void LongitudinalForce_MatchesPacejkaFigure1131()
        {
            foreach (var (alphaDeg, fx) in PacejkaFx)
            {
                double sum = 0;
                for (int i = 0; i < Kappas.Length; i++)
                {
                    double model = MotorcycleTireModel.LongitudinalForceCombined(Kappas[i], alphaDeg * DegToRad, Load, 1f, Reference) / 1000.0;
                    sum += (model - fx[i]) * (model - fx[i]);
                }

                Assert.That(Math.Sqrt(sum / Kappas.Length), Is.LessThan(0.16), $"α = {alphaDeg}°");
            }
        }

        [Test]
        public void LateralForce_MatchesPacejkaFigure1131()
        {
            foreach (var (alphaDeg, fy) in PacejkaFy)
            {
                double sum = 0;
                for (int i = 0; i < Kappas.Length; i++)
                {
                    double model = MotorcycleTireModel.LateralForceCombined(Kappas[i], alphaDeg * DegToRad, 0f, Load, 1f, Reference) / 1000.0;
                    sum += (model - fy[i]) * (model - fy[i]);
                }

                Assert.That(Math.Sqrt(sum / Kappas.Length), Is.LessThan(0.16), $"α = {alphaDeg}°");
            }
        }

        [Test]
        public void LateralForceLoss_IsStrongestNearRBy3()
        {
            // Sharp et al. (2004), ec. (26): B_yκ es máximo en α = r_By3 = −3,4°. Con el signo contrario el ajuste
            // a la Fig. 11.31 empeora de 0,09 a 0,26 kN RMS, lo que confirma la convención de signos.
            float atShift = MotorcycleTireModel.LateralWeight(-0.1f, Reference.RBy3, Reference);
            float opposite = MotorcycleTireModel.LateralWeight(-0.1f, -Reference.RBy3, Reference);
            Assert.Less(atShift, opposite);
        }

        #endregion

        #region Momento autoalineante

        [Test]
        public void ZeroLongitudinalSlip_MatchesPureSlipModel()
        {
            foreach (var c in AllPresets)
            {
                foreach (float alphaDeg in new[] { -8f, -2f, 0f, 3f })
                {
                    foreach (float camberDeg in new[] { 0f, 20f, -40f })
                    {
                        float a = alphaDeg * DegToRad, g = camberDeg * DegToRad;
                        float pure = MotorcycleTireModel.AligningMomentPureSlip(a, g, 1500f, 1f, c);
                        float combined = MotorcycleTireModel.AligningMomentCombined(0f, a, g, 1500f, 1f, c);
                        Assert.That(combined, Is.EqualTo(pure).Within(1e-4 + 1e-5 * Math.Abs(pure)));
                        Assert.That(MotorcycleTireModel.LateralForceCombined(0f, a, g, 1500f, 1f, c),
                            Is.EqualTo(MotorcycleTireModel.LateralForcePureSlip(a, g, 1500f, 1f, c)).Within(1e-3));
                    }
                }
            }
        }

        [Test]
        public void AligningMoment_ReproducesSharpFigure15()
        {
            // Sharp et al. (2004), Fig. 15: 160/70 a 3 kN y γ = 0. Con la E_t de la tabla III a 3 kN (E_t > 1, ver v0.6.0) no se
            // puede reproducir; con E_t = −0,29 constante, la figura sale con 0,06 N·m RMS. Valores leídos de la figura (N·m).
            var c = Reference;
            c.QEz1 = -0.29f;
            c.QEz2 = 0f;

            foreach (var (alphaDeg, peak, minimum) in new[] { (-2, 34.6, -7.7), (-5, 30.6, -16.4), (-8, 6.9, -22.4) })
            {
                float a = alphaDeg * DegToRad;
                Assert.That(MotorcycleTireModel.AligningMomentCombined(0f, a, 0f, Load, 1f, c), Is.EqualTo(peak).Within(0.5), $"α = {alphaDeg}°");

                float lowest = float.MaxValue, at = 0f;
                for (float kappa = -0.4f; kappa <= 0f; kappa += 0.001f)
                {
                    float mz = MotorcycleTireModel.AligningMomentCombined(kappa, a, 0f, Load, 1f, c);
                    if (mz < lowest) { lowest = mz; at = kappa; }
                }

                Assert.That(lowest, Is.EqualTo(minimum).Within(0.6), $"α = {alphaDeg}°");
                Assert.That(at, Is.InRange(-0.17, -0.11), $"α = {alphaDeg}°");
            }
        }

        [Test]
        public void AligningMoment_IsSymmetricInLongitudinalSlip_WithoutCamber()
        {
            // Fig. 15 de Sharp et al.: simétrica en κ (G_yκ y α_t,eq solo dependen de κ²).
            foreach (float kappa in new[] { 0.05f, 0.15f, 0.5f })
            {
                float braking = MotorcycleTireModel.AligningMomentCombined(-kappa, -5f * DegToRad, 0f, Load, 1f, Reference);
                float driving = MotorcycleTireModel.AligningMomentCombined(kappa, -5f * DegToRad, 0f, Load, 1f, Reference);
                Assert.That(braking, Is.EqualTo(driving).Within(1e-4));
            }
        }

        #endregion

        #region EvaluateTire

        [Test]
        public void EvaluateTire_UsesCombinedSlip()
        {
            foreach (var c in AllPresets)
            {
                var input = Input(-0.1f, 5f * DegToRad, 1500f, 30f * DegToRad);
                TireOutput output = MotorcycleTireModel.EvaluateTire(input, c);
                float kappa = output.LongitudinalSlip, alpha = output.SlipAngleRad;

                Assert.That(output.LongitudinalForceN, Is.EqualTo(MotorcycleTireModel.LongitudinalForceCombined(kappa, alpha, 1500f, 1f, c)).Within(1e-3));
                Assert.That(output.LateralForceN, Is.EqualTo(MotorcycleTireModel.LateralForceCombined(kappa, alpha, 30f * DegToRad, 1500f, 1f, c)).Within(1e-3));
                Assert.That(output.AligningMomentNm, Is.EqualTo(MotorcycleTireModel.AligningMomentCombined(kappa, alpha, 30f * DegToRad, 1500f, 1f, c)).Within(1e-4));

                // Frenar y derivar a la vez da menos fuerza en cada dirección que por separado.
                Assert.Less(MathF.Abs(output.LongitudinalForceN), MathF.Abs(MotorcycleTireModel.LongitudinalForcePureSlip(kappa, 1500f, 1f, c)));
            }
        }

        [Test]
        public void IsSaturated_WhenEitherPureCurveIsPastItsPeak()
        {
            var c = MotorcycleTirePresets.Rear180_55;
            Assert.IsFalse(MotorcycleTireModel.EvaluateTire(Input(-0.02f, 1f * DegToRad, 1500f), c).IsSaturated);
            Assert.IsTrue(MotorcycleTireModel.EvaluateTire(Input(-0.5f, 1f * DegToRad, 1500f), c).IsSaturated);

            // Con C_y < 1 (los tres neumáticos de Sharp) F_y0(α) sin camber no tiene pico: crece hasta su asíntota.
            // El pico lateral aparece al sumar el camber: a 50° de inclinación, con unos 6° de deriva.
            Assert.IsFalse(MotorcycleTireModel.EvaluateTire(Input(0f, 25f * DegToRad, 1500f), c).IsSaturated);
            Assert.IsFalse(MotorcycleTireModel.EvaluateTire(Input(0f, 1f * DegToRad, 1500f, 50f * DegToRad), c).IsSaturated);
            Assert.IsTrue(MotorcycleTireModel.EvaluateTire(Input(0f, 8f * DegToRad, 1500f, 50f * DegToRad), c).IsSaturated);
        }

        [Test]
        public void WithRelaxation_LongitudinalLossUsesTransientSlipAngle()
        {
            // Primer paso tras un escalón de deriva: α′ ≈ 0,24·α, así que F_x pierde mucho menos que en régimen estacionario.
            var c = MotorcycleTirePresets.Rear180_55;
            var input = Input(-0.08f, 6f * DegToRad, 1500f, 0f, 100f / 3.6f);
            var state = new TireRelaxationState();
            TireOutput first = MotorcycleTireModel.EvaluateTire(input, c, ref state, 0.002f);
            TireOutput steady = MotorcycleTireModel.EvaluateTire(input, c);
            float pure = MotorcycleTireModel.LongitudinalForcePureSlip(first.LongitudinalSlip, 1500f, 1f, c);

            Assert.That(first.LongitudinalForceN,
                Is.EqualTo(MotorcycleTireModel.LongitudinalWeight(first.LongitudinalSlip, state.TransientSlipAngleRad, c) * pure).Within(1e-3));
            Assert.Greater(MathF.Abs(first.LongitudinalForceN), MathF.Abs(steady.LongitudinalForceN));
        }

        #endregion
    }
}
