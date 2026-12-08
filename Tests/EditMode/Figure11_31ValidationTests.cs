using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>
    /// Validación de <see cref="MotorcycleTireModel"/> con el juego <see cref="MotorcycleTirePresets.Reference160_70"/>
    /// (Sharp, Evangelou y Limebeer, 2004, tablas I y II) frente a las curvas "MF-fit" del neumático 160/70 ZR17 de
    /// Pacejka (2006), Fig. 11.31, pág. 584.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Los puntos de referencia se han extraído de los trazados vectoriales del PDF del libro: cada curva continua
    /// "MF-fit" se ha leído calibrando los ejes con las marcas de graduación e interpolando en los valores de abscisa indicados.
    /// Unidades: α y γ en grados, κ adimensional, fuerzas en kN.
    /// </para>
    /// <para>
    /// Tolerancias: 0,20 kN por punto y 0,11 kN de error cuadrático medio por curva. Las diferencias se deben a que
    /// el artículo identifica un neumático simétrico (sin desplazamientos S<sub>H</sub>, S<sub>V</sub>), mientras que
    /// el ajuste del libro conserva el pequeño desplazamiento de las medidas (≈ −0,05 kN a α = 0).
    /// </para>
    /// </remarks>
    public class Figure11_31ValidationTests
    {
        const float PointToleranceKN = 0.20f;
        const float RmsToleranceKN = 0.11f;
        const float DegToRad = (float)(Math.PI / 180.0);

        static readonly MotorcycleTireCoefficients Tire = MotorcycleTirePresets.Reference160_70;

        // Fig. 11.31, arriba a la izquierda: Fy frente a α, γ = 0, Fz = 1000, 2000 y 3000 N.
        static readonly float[,] LateralGamma0Fz1000 = { { -8f, -1.15f }, { -6f, -1.093f }, { -4f, -0.928f }, { -2f, -0.567f }, { 0f, -0.012f }, { 2f, 0.522f }, { 4f, 0.88f }, { 6f, 1.042f }, { 8f, 1.127f } };
        static readonly float[,] LateralGamma0Fz2000 = { { -8f, -2.162f }, { -6f, -1.991f }, { -4f, -1.643f }, { -2f, -0.968f }, { 0f, -0.031f }, { 2f, 0.888f }, { 4f, 1.549f }, { 6f, 1.907f }, { 8f, 2.098f } };
        static readonly float[,] LateralGamma0Fz3000 = { { -8f, -2.975f }, { -6f, -2.676f }, { -4f, -2.12f }, { -2f, -1.19f }, { 0f, -0.05f }, { 2f, 1.107f }, { 4f, 1.988f }, { 6f, 2.547f }, { 8f, 2.849f } };

        // Fig. 11.31, arriba a la derecha: Fy frente a α, Fz = 3000 N, γ = −30 … 5°.
        static readonly float[,] LateralFz3000GammaMinus30 = { { -8f, -3.282f }, { -6f, -3.23f }, { -4f, -3.007f }, { -2f, -2.454f }, { 0f, -1.449f }, { 2f, -0.289f }, { 4f, 0.698f }, { 6f, 1.331f }, { 8f, 1.714f } };
        static readonly float[,] LateralFz3000GammaMinus20 = { { -8f, -3.282f }, { -6f, -3.116f }, { -4f, -2.747f }, { -2f, -2.005f }, { 0f, -0.91f }, { 2f, 0.266f }, { 4f, 1.235f }, { 6f, 1.853f }, { 8f, 2.224f } };
        static readonly float[,] LateralFz3000GammaMinus15 = { { -8f, -3.227f }, { -6f, -3.016f }, { -4f, -2.577f }, { -2f, -1.777f }, { 0f, -0.661f }, { 2f, 0.527f }, { 4f, 1.465f }, { 6f, 2.075f }, { 8f, 2.433f } };
        static readonly float[,] LateralFz3000GammaMinus10 = { { -8f, -3.156f }, { -6f, -2.901f }, { -4f, -2.422f }, { -2f, -1.567f }, { 0f, -0.433f }, { 2f, 0.745f }, { 4f, 1.676f }, { 6f, 2.254f }, { 8f, 2.6f } };
        static readonly float[,] LateralFz3000GammaMinus5 = { { -8f, -3.069f }, { -6f, -2.801f }, { -4f, -2.275f }, { -2f, -1.388f }, { 0f, -0.22f }, { 2f, 0.925f }, { 4f, 1.839f }, { 6f, 2.401f }, { 8f, 2.731f } };
        static readonly float[,] LateralFz3000Gamma0 = { { -8f, -2.982f }, { -6f, -2.687f }, { -4f, -2.128f }, { -2f, -1.211f }, { 0f, -0.045f }, { 2f, 1.098f }, { 4f, 1.986f }, { 6f, 2.532f }, { 8f, 2.845f } };
        static readonly float[,] LateralFz3000Gamma5 = { { -8f, -2.884f }, { -6f, -2.558f }, { -4f, -1.981f }, { -2f, -1.045f }, { 0f, 0.122f }, { 2f, 1.268f }, { 4f, 2.132f }, { 6f, 2.646f }, { 8f, 2.943f } };

        // Fig. 11.31, centro a la izquierda: Fx frente a κ (frenada), γ = 0, α = 0, Fz = 1000, 2000 y 3000 N.
        static readonly float[,] LongitudinalFz1000 = { { -1f, -0.824f }, { -0.8f, -0.871f }, { -0.6f, -0.927f }, { -0.4f, -1.025f }, { -0.3f, -1.086f }, { -0.2f, -1.159f }, { -0.15f, -1.192f }, { -0.1f, -1.156f }, { -0.05f, -0.899f }, { -0.02f, -0.451f } };
        static readonly float[,] LongitudinalFz2000 = { { -1f, -1.616f }, { -0.8f, -1.687f }, { -0.6f, -1.806f }, { -0.4f, -1.976f }, { -0.3f, -2.102f }, { -0.2f, -2.249f }, { -0.15f, -2.302f }, { -0.1f, -2.27f }, { -0.05f, -1.847f }, { -0.02f, -0.972f } };
        static readonly float[,] LongitudinalFz3000 = { { -1f, -2.335f }, { -0.8f, -2.443f }, { -0.6f, -2.606f }, { -0.4f, -2.858f }, { -0.3f, -3.032f }, { -0.2f, -3.249f }, { -0.15f, -3.346f }, { -0.1f, -3.34f }, { -0.05f, -2.827f }, { -0.02f, -1.535f } };

        static void AssertCurve(float[,] reference, Func<float, float> modelKN, string label)
        {
            int n = reference.GetLength(0);
            double sumSq = 0.0;
            for (int i = 0; i < n; i++)
            {
                float x = reference[i, 0];
                float error = modelKN(x) - reference[i, 1];
                Assert.That(Math.Abs(error), Is.LessThanOrEqualTo(PointToleranceKN), $"{label}: error de {error:0.000} kN en x = {x}");
                sumSq += error * error;
            }

            double rms = Math.Sqrt(sumSq / n);
            Assert.That(rms, Is.LessThanOrEqualTo(RmsToleranceKN), $"{label}: error cuadrático medio {rms:0.000} kN");
        }

        static Func<float, float> Lateral(float camberDeg, float fz) =>
            alphaDeg => MotorcycleTireModel.LateralForcePureSlip(alphaDeg * DegToRad, camberDeg * DegToRad, fz, 1f, Tire) / 1000f;

        static Func<float, float> Longitudinal(float fz) =>
            kappa => MotorcycleTireModel.LongitudinalForcePureSlip(kappa, fz, 1f, Tire) / 1000f;

        [Test]
        public void LateralForce_Camber0_Fz1000_MatchesFigure11_31() => AssertCurve(LateralGamma0Fz1000, Lateral(0f, 1000f), "Fy, γ = 0, Fz = 1000 N");

        [Test]
        public void LateralForce_Camber0_Fz2000_MatchesFigure11_31() => AssertCurve(LateralGamma0Fz2000, Lateral(0f, 2000f), "Fy, γ = 0, Fz = 2000 N");

        [Test]
        public void LateralForce_Camber0_Fz3000_MatchesFigure11_31() => AssertCurve(LateralGamma0Fz3000, Lateral(0f, 3000f), "Fy, γ = 0, Fz = 3000 N");

        [Test]
        public void LateralForce_Fz3000_CamberMinus30_MatchesFigure11_31() => AssertCurve(LateralFz3000GammaMinus30, Lateral(-30f, 3000f), "Fy, Fz = 3000 N, γ = -30°");

        [Test]
        public void LateralForce_Fz3000_CamberMinus20_MatchesFigure11_31() => AssertCurve(LateralFz3000GammaMinus20, Lateral(-20f, 3000f), "Fy, Fz = 3000 N, γ = -20°");

        [Test]
        public void LateralForce_Fz3000_CamberMinus15_MatchesFigure11_31() => AssertCurve(LateralFz3000GammaMinus15, Lateral(-15f, 3000f), "Fy, Fz = 3000 N, γ = -15°");

        [Test]
        public void LateralForce_Fz3000_CamberMinus10_MatchesFigure11_31() => AssertCurve(LateralFz3000GammaMinus10, Lateral(-10f, 3000f), "Fy, Fz = 3000 N, γ = -10°");

        [Test]
        public void LateralForce_Fz3000_CamberMinus5_MatchesFigure11_31() => AssertCurve(LateralFz3000GammaMinus5, Lateral(-5f, 3000f), "Fy, Fz = 3000 N, γ = -5°");

        [Test]
        public void LateralForce_Fz3000_Camber0_MatchesFigure11_31() => AssertCurve(LateralFz3000Gamma0, Lateral(0f, 3000f), "Fy, Fz = 3000 N, γ = 0°");

        [Test]
        public void LateralForce_Fz3000_Camber5_MatchesFigure11_31() => AssertCurve(LateralFz3000Gamma5, Lateral(5f, 3000f), "Fy, Fz = 3000 N, γ = 5°");

        [Test]
        public void LongitudinalForce_Fz1000_MatchesFigure11_31() => AssertCurve(LongitudinalFz1000, Longitudinal(1000f), "Fx, Fz = 1000 N");

        [Test]
        public void LongitudinalForce_Fz2000_MatchesFigure11_31() => AssertCurve(LongitudinalFz2000, Longitudinal(2000f), "Fx, Fz = 2000 N");

        [Test]
        public void LongitudinalForce_Fz3000_MatchesFigure11_31() => AssertCurve(LongitudinalFz3000, Longitudinal(3000f), "Fx, Fz = 3000 N");

    }
}
