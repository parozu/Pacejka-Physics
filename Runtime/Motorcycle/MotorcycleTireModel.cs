using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Fórmula Mágica para neumáticos de moto: fuerzas en deslizamiento puro con camber grande.
    /// Funciones puras y deterministas.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Ecuaciones de Sharp, Evangelou y Limebeer (2004), §4.1–4.2, ec. (1)–(13), equivalentes a
    /// Pacejka (2006), §11.6.1, ec. 11.E9–11.E32 sin desplazamientos (neumático simétrico).
    /// Validadas frente a Pacejka (2006), Fig. 11.31 (ver <c>Documentation~/MotorcycleTireModel.md</c>).
    /// </para>
    /// <para>
    /// Convención "SAE adaptada" (ver <see cref="TireInput"/>). <see cref="TireInput.SurfaceFriction"/> actúa como
    /// factor de escala λ<sub>μ</sub> sobre los picos D<sub>x</sub> y D<sub>y</sub>, relativo a la superficie de ensayo (1 = asfalto de ensayo).
    /// </para>
    /// <para>
    /// Deslizamiento combinado provisional: F<sub>x0</sub> y F<sub>y0</sub> se limitan a la elipse
    /// (F<sub>x</sub>/D<sub>x</sub>)² + (F<sub>y</sub>/D<sub>y</sub>)² ≤ 1. Se sustituirá por las funciones de pérdida del artículo (§4.4) en la v0.8.0.
    /// </para>
    /// </remarks>
    public static class MotorcycleTireModel
    {
        const float Epsilon = 1e-6f;

        /// <summary>
        /// Calcula Fx y Fy de un neumático de moto a partir del estado de la rueda.
        /// </summary>
        /// <returns>
        /// Fuerzas limitadas por la elipse de fricción, con κ y α. Mismas reglas de validación que
        /// <see cref="MagicFormula.EvaluateTire"/>: radio ≤ 0 → todo a 0; carga ≤ 0 → fuerzas a 0 (κ y α se mantienen);
        /// fricción negativa → 0.
        /// </returns>
        public static TireOutput EvaluateTire(in TireInput input, in MotorcycleTireCoefficients coefficients)
        {
            if (input.EffectiveRadiusM <= 0f)
            {
                return default;
            }

            float kappa = MagicFormula.ComputeLongitudinalSlip(input.WheelAngularVelocityRadPerSec, input.EffectiveRadiusM, input.ForwardSpeedMps);
            float alpha = MagicFormula.ComputeSlipAngleRad(input.LateralSpeedMps, input.ForwardSpeedMps);

            float fz = input.NormalLoadN;
            float lambdaMu = MathF.Max(0f, input.SurfaceFriction);

            if (fz <= 0f || lambdaMu <= 0f)
            {
                return new TireOutput(0f, 0f, kappa, alpha, false);
            }

            float fx = LongitudinalForcePureSlip(kappa, fz, lambdaMu, coefficients);
            float fy = LateralForcePureSlip(alpha, input.CamberAngleRad, fz, lambdaMu, coefficients);

            float maxFx = LongitudinalPeak(fz, lambdaMu, coefficients);
            float maxFy = LateralPeak(fz, input.CamberAngleRad, lambdaMu, coefficients);
            MagicFormula.ClampToFrictionEllipse(ref fx, ref fy, maxFx, maxFy, out bool saturated);

            return new TireOutput(fx, fy, kappa, alpha, saturated);
        }

        /// <summary>
        /// Fuerza longitudinal en deslizamiento longitudinal puro, F<sub>x0</sub> (N). Ec. (1)–(6); Pacejka 11.E9–11.E16.
        /// </summary>
        /// <param name="longitudinalSlip">κ (adimensional).</param>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="frictionScale">λ<sub>μ</sub>: escala del pico respecto a la superficie de ensayo. Si es ≤ 0 devuelve 0.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LongitudinalForcePureSlip(float longitudinalSlip, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
        {
            if (normalLoadN <= 0f || frictionScale <= 0f)
            {
                return 0f;
            }

            float fz = normalLoadN;
            float dfz = NormalizedLoadIncrement(fz, c);

            float dx = LongitudinalPeak(fz, frictionScale, c);
            float ex = MathF.Min(LongitudinalCurvature(longitudinalSlip, fz, c), 1f);
            float kx = fz * (c.PKx1 + c.PKx2 * dfz) * MathF.Exp(c.PKx3 * dfz);
            float bx = kx / MathF.Max(Epsilon, c.Cx * dx);

            return dx * MathF.Sin(c.Cx * MathF.Atan(Shape(bx * longitudinalSlip, ex)));
        }

        /// <summary>
        /// Fuerza lateral en deriva pura con camber, F<sub>y0</sub> (N). Ec. (7)–(13); Pacejka 11.E19–11.E32.
        /// </summary>
        /// <param name="slipAngleRad">α (rad).</param>
        /// <param name="camberAngleRad">γ (rad), positivo inclinado a la derecha.</param>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="frictionScale">λ<sub>μ</sub>: escala del pico respecto a la superficie de ensayo. Si es ≤ 0 devuelve 0.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LateralForcePureSlip(float slipAngleRad, float camberAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
        {
            if (normalLoadN <= 0f || frictionScale <= 0f)
            {
                return 0f;
            }

            float fz = normalLoadN;
            float g = camberAngleRad;
            float g2 = g * g;
            float dfz = NormalizedLoadIncrement(fz, c);
            float fz0 = MathF.Max(Epsilon, c.NominalLoadN);

            float dy = LateralPeak(fz, g, frictionScale, c);
            float ey = MathF.Min(LateralCurvature(slipAngleRad, g, c), 1f);

            float kya = c.PKy1 * fz0 * MathF.Sin(c.PKy2 * MathF.Atan(fz / ((c.PKy3 + c.PKy4 * g2) * fz0))) / (1f + c.PKy5 * g2);
            float by = kya / MathF.Max(Epsilon, c.Cy * dy);

            float kyg = (c.PKy6 + c.PKy7 * dfz) * fz;
            float bg = kyg / MathF.Max(Epsilon, c.CGamma * dy);
            float eg = MathF.Min(c.EGamma, 1f);

            float slipPart = c.Cy * MathF.Atan(Shape(by * slipAngleRad, ey));
            float camberPart = c.CGamma * MathF.Atan(Shape(bg * g, eg));

            return dy * MathF.Sin(slipPart + camberPart);
        }

        /// <summary>Pico longitudinal D<sub>x</sub> = λ<sub>μ</sub>·(p<sub>Dx1</sub> + p<sub>Dx2</sub>·df<sub>z</sub>)·F<sub>z</sub> (N), ec. (3).</summary>
        internal static float LongitudinalPeak(float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
        {
            float dfz = NormalizedLoadIncrement(normalLoadN, c);
            return MathF.Max(0f, frictionScale * (c.PDx1 + c.PDx2 * dfz) * normalLoadN);
        }

        /// <summary>Pico lateral D<sub>y</sub> = λ<sub>μ</sub>·F<sub>z</sub>·p<sub>Dy1</sub>·exp(p<sub>Dy2</sub>·df<sub>z</sub>)/(1 + p<sub>Dy3</sub>·γ²) (N), ec. (8).</summary>
        internal static float LateralPeak(float normalLoadN, float camberAngleRad, float frictionScale, in MotorcycleTireCoefficients c)
        {
            float dfz = NormalizedLoadIncrement(normalLoadN, c);
            float denominator = MathF.Max(Epsilon, 1f + c.PDy3 * camberAngleRad * camberAngleRad);
            return MathF.Max(0f, frictionScale * normalLoadN * c.PDy1 * MathF.Exp(c.PDy2 * dfz) / denominator);
        }

        /// <summary>
        /// Curvatura longitudinal E<sub>x</sub> sin limitar, ec. (4): (p<sub>Ex1</sub> + p<sub>Ex2</sub>·df<sub>z</sub> + p<sub>Ex3</sub>·df<sub>z</sub>²)·(1 − p<sub>Ex4</sub>·sgn κ).
        /// El modelo la limita a ≤ 1.
        /// </summary>
        internal static float LongitudinalCurvature(float longitudinalSlip, float normalLoadN, in MotorcycleTireCoefficients c)
        {
            float dfz = NormalizedLoadIncrement(normalLoadN, c);
            return (c.PEx1 + c.PEx2 * dfz + c.PEx3 * dfz * dfz) * (1f - c.PEx4 * MathF.Sign(longitudinalSlip));
        }

        /// <summary>
        /// Curvatura lateral E<sub>y</sub> sin limitar, ec. (9): p<sub>Ey1</sub> + p<sub>Ey2</sub>·γ² + p<sub>Ey4</sub>·γ·sgn α.
        /// El modelo la limita a ≤ 1.
        /// </summary>
        internal static float LateralCurvature(float slipAngleRad, float camberAngleRad, in MotorcycleTireCoefficients c)
        {
            return c.PEy1 + c.PEy2 * camberAngleRad * camberAngleRad + c.PEy4 * camberAngleRad * MathF.Sign(slipAngleRad);
        }

        /// <summary>Incremento normalizado de carga df<sub>z</sub> = (F<sub>z</sub> − F<sub>z0</sub>)/F<sub>z0</sub>, ec. (1).</summary>
        internal static float NormalizedLoadIncrement(float normalLoadN, in MotorcycleTireCoefficients c)
        {
            float fz0 = MathF.Max(Epsilon, c.NominalLoadN);
            return (normalLoadN - fz0) / fz0;
        }

        /// <summary>Argumento de la Fórmula Mágica: B·x − E·(B·x − atan(B·x)).</summary>
        static float Shape(float bx, float e) => bx - e * (bx - MathF.Atan(bx));
    }
}
