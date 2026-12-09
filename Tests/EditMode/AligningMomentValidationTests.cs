using System;
using NUnit.Framework;

namespace Parozu.PacejkaPhysics.Tests.EditMode
{
    /// <summary>
    /// Validación de <see cref="MotorcycleTireModel.AligningMomentPureSlip"/> con los coeficientes publicados (Sharp, Evangelou y
    /// Limebeer, 2004, tabla III) frente a las figuras del libro y del artículo.
    /// </summary>
    /// <remarks>
    /// <para>
    /// <b>160/70 frente a Pacejka (2006), Fig. 11.32</b> (pág. 585): curvas "MF-fit" extraídas de los trazados vectoriales del PDF,
    /// con γ = 0 y F<sub>z</sub> = 1000 y 2000 N. La curva de 3000 N y las de camber (todas a 3000 N) no se usan: con los q<sub>Ez</sub>
    /// publicados E<sub>t</sub> supera 1 por encima de ≈ 2,3 kN (probable errata de la tabla III). El ajuste del libro conserva el
    /// desplazamiento de las medidas (≈ +2 N·m a α = 0) y el del artículo es simétrico, de ahí las tolerancias:
    /// 4 N·m por punto y 3 N·m RMS.
    /// </para>
    /// <para>
    /// <b>120/70 y 180/55 frente a Sharp et al. (2004), Figs. 10 y 11</b>: figuras rasterizadas. Se digitalizaron las curvas finas
    /// (el ajuste del artículo) donde no hay medidas encima (β = −0,18 y −0,15) y donde las curvas están separadas
    /// (γ = 0, 10 y 20°). Tolerancia: 2,5 N·m por punto (≈ 3,5 píxeles de la figura).
    /// </para>
    /// </remarks>
    public class AligningMomentValidationTests
    {
        const float DegToRad = (float)(Math.PI / 180.0);

        static void AssertCurve(float[,] reference, Func<float, float> model, float pointTolerance, float rmsTolerance, string label)
        {
            int n = reference.GetLength(0);
            double sumSq = 0.0;
            for (int i = 0; i < n; i++)
            {
                float error = model(reference[i, 0]) - reference[i, 1];
                Assert.That(Math.Abs(error), Is.LessThanOrEqualTo(pointTolerance), $"{label}: error de {error:0.00} N·m en x = {reference[i, 0]}");
                sumSq += error * error;
            }

            Assert.That(Math.Sqrt(sumSq / n), Is.LessThanOrEqualTo(rmsTolerance), $"{label}: error cuadrático medio");
        }

        // ── Pacejka (2006), Fig. 11.32, arriba a la izquierda: Mz [N·m] frente a α [°], γ = 0 ─────────────────────

        static readonly float[,] Fig11_32Fz1000 = { { -8f, -0.48f }, { -6f, 1.73f }, { -4f, 4.54f }, { -2f, 5.84f }, { 0f, 0.87f }, { 2f, -4.4f }, { 4f, -3.54f }, { 6f, -0.97f }, { 8f, 1.06f } };
        static readonly float[,] Fig11_32Fz2000 = { { -8f, -0.61f }, { -6f, 7.76f }, { -4f, 17.26f }, { -2f, 19.8f }, { 0f, 2.27f }, { 2f, -15.86f }, { 4f, -14.75f }, { 6f, -6.55f }, { 8f, 0.85f } };

        static Func<float, float> Reference160(float fz) =>
            alphaDeg => MotorcycleTireModel.AligningMomentPureSlip(alphaDeg * DegToRad, 0f, fz, 1f, MotorcycleTirePresets.Reference160_70);

        [Test]
        public void Reference160_70_Fz1000_MatchesFigure11_32() => AssertCurve(Fig11_32Fz1000, Reference160(1000f), 4f, 3f, "160/70, 1000 N");

        [Test]
        public void Reference160_70_Fz2000_MatchesFigure11_32() => AssertCurve(Fig11_32Fz2000, Reference160(2000f), 4f, 3f, "160/70, 2000 N");

        // ── Sharp et al. (2004), Figs. 10 y 11: Mz [N·m] frente a β [rad], puntos {β, γ [°], Mz} ────────────────

        static readonly float[,] Fig10Fz2400 = { { -0.18f, 0f, 24.8f }, { -0.15f, 0f, 29.8f }, { -0.18f, 10f, 35.2f }, { -0.15f, 10f, 42.8f }, { -0.18f, 20f, 43.8f }, { -0.15f, 20f, 52.1f } };
        static readonly float[,] Fig10Fz3200 = { { -0.18f, 0f, 48.5f }, { -0.15f, 0f, 58.5f }, { -0.18f, 10f, 66.1f }, { -0.15f, 10f, 76.8f }, { -0.18f, 20f, 79.3f }, { -0.15f, 20f, 90.8f } };
        static readonly float[,] Fig11Fz2400 = { { -0.18f, 0f, 12.8f }, { -0.15f, 0f, 22.8f }, { -0.18f, 10f, 28.6f }, { -0.15f, 10f, 39.4f }, { -0.18f, 20f, 40.4f }, { -0.15f, 20f, 50.9f } };
        static readonly float[,] Fig11Fz3200 = { { -0.18f, 0f, 22.5f }, { -0.15f, 0f, 39.0f }, { -0.18f, 10f, 48.3f }, { -0.15f, 10f, 64.9f }, { -0.18f, 20f, 67.7f }, { -0.15f, 20f, 84.3f } };

        static void AssertPoints(float[,] reference, float fz, in MotorcycleTireCoefficients tire, string label)
        {
            for (int i = 0; i < reference.GetLength(0); i++)
            {
                float beta = reference[i, 0], gammaDeg = reference[i, 1];
                float model = MotorcycleTireModel.AligningMomentPureSlip(beta, gammaDeg * DegToRad, fz, 1f, tire);
                Assert.That(model, Is.EqualTo(reference[i, 2]).Within(2.5f), $"{label}: β = {beta}, γ = {gammaDeg}°");
            }
        }

        [Test]
        public void Front120_70_MatchesSharpFigure10()
        {
            AssertPoints(Fig10Fz2400, 2400f, MotorcycleTirePresets.Front120_70, "120/70, 2400 N");
            AssertPoints(Fig10Fz3200, 3200f, MotorcycleTirePresets.Front120_70, "120/70, 3200 N");
        }

        [Test]
        public void Rear180_55_MatchesSharpFigure11()
        {
            AssertPoints(Fig11Fz2400, 2400f, MotorcycleTirePresets.Rear180_55, "180/55, 2400 N");
            AssertPoints(Fig11Fz3200, 3200f, MotorcycleTirePresets.Rear180_55, "180/55, 3200 N");
        }
    }
}
