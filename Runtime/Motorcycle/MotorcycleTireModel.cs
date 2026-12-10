using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Fórmula Mágica para neumáticos de moto: fuerzas, momento autoalineante y resistencia a la rodadura en
    /// deslizamiento puro y combinado con camber grande, con relajación lateral opcional. Funciones puras y deterministas.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Ecuaciones de Sharp, Evangelou y Limebeer (2004), §4.1–4.4, ec. (1)–(31), equivalentes a
    /// Pacejka (2006), §11.6.1, ec. 11.E9–11.E77 sin desplazamientos (neumático simétrico).
    /// Resistencia a la rodadura con la forma de Pacejka (2006), ec. 9.231.
    /// Validación en <c>Documentation~/MotorcycleTireModel.md</c>.
    /// </para>
    /// <para>
    /// Los momentos se refieren al punto de contacto real del neumático toroidal, así que no hay término s·F<sub>x</sub>
    /// (Sharp et al., 2004, §4.4.3) ni momento de vuelco M<sub>x</sub> (§3).
    /// </para>
    /// <para>
    /// Convención "SAE adaptada" (ver <see cref="TireInput"/>). <see cref="TireInput.SurfaceFriction"/> actúa como
    /// factor de escala λ<sub>μ</sub> sobre los picos D<sub>x</sub> y D<sub>y</sub>, relativo a la superficie de ensayo (1 = asfalto de ensayo).
    /// </para>
    /// <para>
    /// Deslizamiento combinado (v0.8.0): F<sub>x</sub> = G<sub>xα</sub>·F<sub>x0</sub> y F<sub>y</sub> = G<sub>yκ</sub>·F<sub>y0</sub>, con las funciones de pérdida
    /// de Sharp et al. (2004), ec. (23)–(26), y M<sub>z</sub> combinado, ec. (27)–(31). No hay elipse de fricción.
    /// </para>
    /// </remarks>
    public static class MotorcycleTireModel
    {
        const float Epsilon = 1e-6f;

        /// <summary>
        /// Velocidad de rodadura por debajo de la cual la resistencia a la rodadura se anula de forma suave (m/s):
        /// M<sub>y</sub> se multiplica por (2/π)·atan(V<sub>r</sub>/V<sub>s</sub>), como el arctan de Pacejka (2006), ec. 4.E70.
        /// Evita que el momento cambie de signo de golpe con la rueda parada.
        /// </summary>
        public const float RollingResistanceSmoothingSpeedMps = 0.1f;

        /// <summary>
        /// Calcula Fx y Fy de un neumático de moto a partir del estado de la rueda.
        /// </summary>
        /// <returns>
        /// Fuerzas y momentos en deslizamiento combinado, con κ y α. Mismas reglas de validación que
        /// <see cref="MagicFormula.EvaluateTire"/>: radio ≤ 0 → todo a 0; carga ≤ 0 → fuerzas a 0 (κ y α se mantienen);
        /// fricción negativa → 0.
        /// </returns>
        public static TireOutput EvaluateTire(in TireInput input, in MotorcycleTireCoefficients coefficients)
        {
            if (input.EffectiveRadiusM <= 0f)
            {
                return default;
            }

            float alpha = MagicFormula.ComputeSlipAngleRad(input.LateralSpeedMps, input.ForwardSpeedMps);
            return Evaluate(input, coefficients, alpha);
        }

        /// <summary>
        /// Calcula fuerzas y momentos con relajación lateral: avanza el estado de la rueda un paso
        /// (<see cref="MotorcycleTireRelaxation.Step"/>) y evalúa la Fórmula Mágica con el ángulo de deriva transitorio α′.
        /// </summary>
        /// <remarks>
        /// <para>
        /// Pacejka (2006), §7.2.2, ec. 7.21–7.24: F<sub>y</sub> y M<sub>z</sub> se calculan con α′ y el camber actual
        /// (sin retraso, Sharp et al., 2004, §4.8). F<sub>x</sub> y M<sub>y</sub> no cambian. La deriva ya no necesita velocidad mínima;
        /// κ sigue usando <see cref="MagicFormula.DefaultMinSpeedMps"/>.
        /// </para>
        /// <para>
        /// <see cref="TireOutput.SlipAngleRad"/> devuelve α′. Llama a este método una sola vez por rueda y paso de física.
        /// Sin datos de relajación (<see cref="MotorcycleTireCoefficients.CarcassCompliance0"/> = 0) equivale a
        /// <see cref="EvaluateTire(in TireInput, in MotorcycleTireCoefficients)"/>.
        /// </para>
        /// </remarks>
        /// <param name="input">Estado de la rueda en este paso.</param>
        /// <param name="coefficients">Coeficientes del neumático.</param>
        /// <param name="relaxation">Estado de relajación de esta rueda; se actualiza.</param>
        /// <param name="deltaTimeS">Paso de tiempo (s), normalmente <c>Time.fixedDeltaTime</c>.</param>
        public static TireOutput EvaluateTire(in TireInput input, in MotorcycleTireCoefficients coefficients, ref TireRelaxationState relaxation, float deltaTimeS)
        {
            if (input.EffectiveRadiusM <= 0f)
            {
                return default;
            }

            float alpha = MotorcycleTireRelaxation.Step(ref relaxation, input, coefficients, deltaTimeS);
            return Evaluate(input, coefficients, alpha);
        }

        /// <summary>
        /// Rigidez de deriva K<sub>yα</sub> (N/rad), ec. (10): p<sub>Ky1</sub>·F<sub>z0</sub>·sin[p<sub>Ky2</sub>·atan{F<sub>z</sub>/((p<sub>Ky3</sub> + p<sub>Ky4</sub>·γ²)·F<sub>z0</sub>)}]/(1 + p<sub>Ky5</sub>·γ²).
        /// </summary>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="camberAngleRad">γ (rad).</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float CorneringStiffness(float normalLoadN, float camberAngleRad, in MotorcycleTireCoefficients c)
        {
            if (normalLoadN <= 0f)
            {
                return 0f;
            }

            float g2 = camberAngleRad * camberAngleRad;
            float fz0 = MathF.Max(Epsilon, c.NominalLoadN);
            return c.PKy1 * fz0 * MathF.Sin(c.PKy2 * MathF.Atan(normalLoadN / ((c.PKy3 + c.PKy4 * g2) * fz0))) / (1f + c.PKy5 * g2);
        }

        static TireOutput Evaluate(in TireInput input, in MotorcycleTireCoefficients coefficients, float alpha)
        {
            float kappa = MagicFormula.ComputeLongitudinalSlip(input.WheelAngularVelocityRadPerSec, input.EffectiveRadiusM, input.ForwardSpeedMps);

            float fz = input.NormalLoadN;
            float lambdaMu = MathF.Max(0f, input.SurfaceFriction);

            if (fz <= 0f || lambdaMu <= 0f)
            {
                return new TireOutput(0f, 0f, kappa, alpha, false);
            }

            // Deslizamiento combinado, Sharp et al. (2004), ec. (23)–(31): cada fuerza pura se multiplica por su función de pérdida.
            float gamma = input.CamberAngleRad;
            float fx = LongitudinalForceCombined(kappa, alpha, fz, lambdaMu, coefficients);
            float fy = LateralForceCombined(kappa, alpha, gamma, fz, lambdaMu, coefficients);
            bool saturated = IsPastPeak(kappa, alpha, gamma, fz, lambdaMu, coefficients);

            float mz = AligningMomentCombined(kappa, alpha, gamma, fz, lambdaMu, coefficients);
            float my = RollingResistanceMoment(fz, input.ForwardSpeedMps, input.WheelAngularVelocityRadPerSec * input.EffectiveRadiusM,
                input.EffectiveRadiusM, coefficients);

            return new TireOutput(fx, fy, kappa, alpha, saturated, mz, my);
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

            return LongitudinalPeak(normalLoadN, frictionScale, c) * MathF.Sin(LongitudinalArgument(longitudinalSlip, normalLoadN, frictionScale, c));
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

            return LateralPeak(normalLoadN, camberAngleRad, frictionScale, c)
                * MathF.Sin(LateralArgument(slipAngleRad, camberAngleRad, normalLoadN, frictionScale, c));
        }

        /// <summary>
        /// Momento autoalineante en deriva pura con camber, M<sub>z0</sub> (N·m). Ec. (14)–(22); Pacejka 11.E33–11.E47.
        /// </summary>
        /// <remarks>
        /// M<sub>z0</sub> = −t·F<sub>y0,γ=0</sub> + M<sub>zr0</sub>: el rastro neumático t multiplica la fuerza lateral sin camber
        /// y el momento residual M<sub>zr0</sub> recoge el efecto del camber. λ<sub>μ</sub> actúa como en Pacejka (11.E41, 11.E46,
        /// 11.E47): divide B<sub>t</sub> y el término q<sub>Bz9</sub> de B<sub>r</sub>, y multiplica D<sub>r</sub>.
        /// </remarks>
        /// <param name="slipAngleRad">α (rad).</param>
        /// <param name="camberAngleRad">γ (rad), positivo inclinado a la derecha.</param>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="frictionScale">λ<sub>μ</sub>. Si es ≤ 0 devuelve 0.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float AligningMomentPureSlip(float slipAngleRad, float camberAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
            => AligningMomentCombined(0f, slipAngleRad, camberAngleRad, normalLoadN, frictionScale, c);

        /// <summary>
        /// Rigidez longitudinal K<sub>xκ</sub> = F<sub>z</sub>·(p<sub>Kx1</sub> + p<sub>Kx2</sub>·df<sub>z</sub>)·exp(p<sub>Kx3</sub>·df<sub>z</sub>) (N), ec. (5).
        /// </summary>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LongitudinalSlipStiffness(float normalLoadN, in MotorcycleTireCoefficients c)
        {
            if (normalLoadN <= 0f)
            {
                return 0f;
            }

            float dfz = NormalizedLoadIncrement(normalLoadN, c);
            return normalLoadN * (c.PKx1 + c.PKx2 * dfz) * MathF.Exp(c.PKx3 * dfz);
        }

        /// <summary>
        /// Función de pérdida de F<sub>x</sub> por la deriva, G<sub>xα</sub> = cos[C<sub>xα</sub>·atan(B<sub>xα</sub>·α)] con
        /// B<sub>xα</sub> = r<sub>Bx1</sub>·cos[atan(r<sub>Bx2</sub>·κ)]. Ec. (23)–(24); Pacejka (2006), 4.E50–4.E57.
        /// </summary>
        /// <remarks>
        /// Se limita a ≥ 0 para que la deriva nunca invierta F<sub>x</sub>: con los coeficientes de Sharp ocurriría por encima de ≈ 23°.
        /// Con r<sub>Bx1</sub> = 0 vale 1 (sin pérdida).
        /// </remarks>
        /// <param name="longitudinalSlip">κ.</param>
        /// <param name="slipAngleRad">α (rad).</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LongitudinalWeight(float longitudinalSlip, float slipAngleRad, in MotorcycleTireCoefficients c)
        {
            float b = c.RBx1 * MathF.Cos(MathF.Atan(c.RBx2 * longitudinalSlip));
            return MathF.Max(0f, MathF.Cos(c.CxAlpha * MathF.Atan(b * slipAngleRad)));
        }

        /// <summary>
        /// Función de pérdida de F<sub>y</sub> por el deslizamiento longitudinal, G<sub>yκ</sub> = cos[C<sub>yκ</sub>·atan(B<sub>yκ</sub>·κ)] con
        /// B<sub>yκ</sub> = r<sub>By1</sub>·cos[atan{r<sub>By2</sub>·(α − r<sub>By3</sub>)}]. Ec. (25)–(26); Pacejka (2006), 4.E58–4.E67.
        /// </summary>
        /// <remarks>Se limita a ≥ 0. Con r<sub>By1</sub> = 0 vale 1 (sin pérdida).</remarks>
        /// <param name="longitudinalSlip">κ.</param>
        /// <param name="slipAngleRad">α (rad).</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LateralWeight(float longitudinalSlip, float slipAngleRad, in MotorcycleTireCoefficients c)
        {
            float b = c.RBy1 * MathF.Cos(MathF.Atan(c.RBy2 * (slipAngleRad - c.RBy3)));
            return MathF.Max(0f, MathF.Cos(c.CyKappa * MathF.Atan(b * longitudinalSlip)));
        }

        /// <summary>Fuerza longitudinal en deslizamiento combinado, F<sub>x</sub> = G<sub>xα</sub>·F<sub>x0</sub> (N). Ec. (23).</summary>
        /// <param name="longitudinalSlip">κ.</param>
        /// <param name="slipAngleRad">α (rad).</param>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="frictionScale">λ<sub>μ</sub>. Si es ≤ 0 devuelve 0.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LongitudinalForceCombined(float longitudinalSlip, float slipAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
            => LongitudinalWeight(longitudinalSlip, slipAngleRad, c) * LongitudinalForcePureSlip(longitudinalSlip, normalLoadN, frictionScale, c);

        /// <summary>Fuerza lateral en deslizamiento combinado, F<sub>y</sub> = G<sub>yκ</sub>·F<sub>y0</sub> (N). Ec. (25).</summary>
        /// <param name="longitudinalSlip">κ.</param>
        /// <param name="slipAngleRad">α (rad).</param>
        /// <param name="camberAngleRad">γ (rad), positivo inclinado a la derecha.</param>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="frictionScale">λ<sub>μ</sub>. Si es ≤ 0 devuelve 0.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LateralForceCombined(float longitudinalSlip, float slipAngleRad, float camberAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
            => LateralWeight(longitudinalSlip, slipAngleRad, c) * LateralForcePureSlip(slipAngleRad, camberAngleRad, normalLoadN, frictionScale, c);

        /// <summary>
        /// Momento autoalineante en deslizamiento combinado, M<sub>z</sub> (N·m). Ec. (27)–(31); Pacejka (2006), 11.E71–11.E77 sin el término s·F<sub>x</sub>.
        /// </summary>
        /// <remarks>
        /// <para>
        /// M<sub>z</sub> = −t(α<sub>t,eq</sub>)·F<sub>y,γ=0</sub> + M<sub>zr</sub>(α<sub>r,eq</sub>), con F<sub>y,γ=0</sub> = G<sub>yκ</sub>·F<sub>y0,γ=0</sub> y las derivas
        /// equivalentes α<sub>t,eq</sub> = √(α² + (K<sub>xκ</sub>κ/K<sub>yα,γ=0</sub>)²)·sgn α y
        /// α<sub>r,eq</sub> = √((α + S<sub>Hr</sub>)² + (K<sub>xκ</sub>κ/K<sub>yα,γ=0</sub>)²)·sgn(α + S<sub>Hr</sub>). Con κ = 0 es M<sub>z0</sub>.
        /// </para>
        /// <para>
        /// Como Sharp et al. (2004), se omite s·F<sub>x</sub>: los momentos se toman en el punto de contacto real. Al frenar fuerte, las
        /// medidas del 160/70 (Pacejka, 2006, Fig. 11.32) muestran un M<sub>z</sub> que el modelo no reproduce; ver la documentación.
        /// </para>
        /// </remarks>
        /// <param name="longitudinalSlip">κ.</param>
        /// <param name="slipAngleRad">α (rad).</param>
        /// <param name="camberAngleRad">γ (rad), positivo inclinado a la derecha.</param>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="frictionScale">λ<sub>μ</sub>. Si es ≤ 0 devuelve 0.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float AligningMomentCombined(float longitudinalSlip, float slipAngleRad, float camberAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
        {
            if (normalLoadN <= 0f || frictionScale <= 0f)
            {
                return 0f;
            }

            float fz = normalLoadN;
            float a = slipAngleRad;
            float g = camberAngleRad;
            float dfz = NormalizedLoadIncrement(fz, c);
            float fz0 = MathF.Max(Epsilon, c.NominalLoadN);
            float r0 = c.AligningMomentReferenceRadiusM;
            float cosAlpha = 1f / MathF.Sqrt(1f + a * a);

            // Deslizamiento longitudinal expresado como deriva equivalente, ec. (30)–(31).
            float slipRatio = LongitudinalSlipStiffness(fz, c) * longitudinalSlip / MathF.Max(Epsilon, CorneringStiffness(fz, 0f, c));
            float slipRatio2 = slipRatio * slipRatio;
            float alphaT = MathF.Sqrt(a * a + slipRatio2) * MathF.Sign(a);

            // Rastro neumático, ec. (15), (18)–(20), (27).
            float bt = TrailStiffness(fz, g, c) / frictionScale;
            float ct = c.QCz1;
            float dt = fz * (r0 / fz0) * (c.QDz1 + c.QDz2 * dfz) * (1f + c.QDz3 * MathF.Abs(g) + c.QDz4 * g * g);
            float et = MathF.Min(TrailCurvature(a, fz, g, bt, c), 1f);
            float trail = dt * MathF.Cos(ct * MathF.Atan(Shape(bt * alphaT, et))) * cosAlpha;
            float fyNoCamber = LateralForceCombined(longitudinalSlip, a, 0f, fz, frictionScale, c);

            // Momento residual, ec. (16), (17), (21), (22), (29), (31).
            LateralShape(g, fz, frictionScale, c, out float by, out float cy);
            float br = c.QBz9 / frictionScale + c.QBz10 * by * cy;
            float shr = (c.QHz3 + c.QHz4 * dfz) * g;
            float alphaR = MathF.Sqrt((a + shr) * (a + shr) + slipRatio2) * MathF.Sign(a + shr);
            float dr = fz * r0 * ((c.QDz8 + c.QDz9 * dfz) * g + (c.QDz10 + c.QDz11 * dfz) * g * MathF.Abs(g)) * cosAlpha * frictionScale;
            float residual = dr * MathF.Cos(MathF.Atan(br * alphaR));

            return -trail * fyNoCamber + residual;
        }

        /// <summary>
        /// Coeficiente de resistencia a la rodadura f<sub>r</sub> = q<sub>sy1</sub> + q<sub>sy3</sub>|V/V<sub>0</sub>| + q<sub>sy4</sub>(V/V<sub>0</sub>)⁴
        /// (adimensional). Pacejka (2006), ec. 9.231. La fuerza de resistencia es f<sub>r</sub>·F<sub>z</sub> (Cossalter, 2006, §2.3).
        /// Por encima de <see cref="MotorcycleTireCoefficients.RollingResistanceMaxSpeedMps"/> se mantiene constante.
        /// </summary>
        /// <param name="forwardSpeedMps">V<sub>x</sub> (m/s).</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float RollingResistanceCoefficient(float forwardSpeedMps, in MotorcycleTireCoefficients c)
        {
            float speed = MathF.Abs(forwardSpeedMps);
            if (c.RollingResistanceMaxSpeedMps > 0f)
            {
                speed = MathF.Min(speed, c.RollingResistanceMaxSpeedMps);
            }

            float v = speed / MathF.Max(Epsilon, c.ReferenceSpeedMps);
            float v2 = v * v;
            return c.QSy1 + c.QSy3 * v + c.QSy4 * v2 * v2;
        }

        /// <summary>
        /// Momento de resistencia a la rodadura sobre el eje de la rueda (N·m), con el signo de <see cref="TireOutput.RollingResistanceMomentNm"/>:
        /// M<sub>y</sub> = −f<sub>r</sub>·F<sub>z</sub>·R<sub>e</sub>·(2/π)·atan(V<sub>r</sub>/V<sub>s</sub>).
        /// </summary>
        /// <param name="normalLoadN">F<sub>z</sub> (N). Si es ≤ 0 devuelve 0.</param>
        /// <param name="forwardSpeedMps">V<sub>x</sub> (m/s), para f<sub>r</sub>.</param>
        /// <param name="rollingSpeedMps">V<sub>r</sub> = Ω·R<sub>e</sub> (m/s), para el sentido.</param>
        /// <param name="effectiveRadiusM">R<sub>e</sub> (m): brazo de la fuerza de resistencia.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float RollingResistanceMoment(float normalLoadN, float forwardSpeedMps, float rollingSpeedMps, float effectiveRadiusM, in MotorcycleTireCoefficients c)
        {
            if (normalLoadN <= 0f || effectiveRadiusM <= 0f)
            {
                return 0f;
            }

            float direction = 2f / MathF.PI * MathF.Atan(rollingSpeedMps / RollingResistanceSmoothingSpeedMps);
            return -RollingResistanceCoefficient(forwardSpeedMps, c) * normalLoadN * effectiveRadiusM * direction;
        }

        /// <summary>Rigidez del rastro B<sub>t</sub> sin λ<sub>μ</sub>, ec. (18).</summary>
        internal static float TrailStiffness(float normalLoadN, float camberAngleRad, in MotorcycleTireCoefficients c)
        {
            float dfz = NormalizedLoadIncrement(normalLoadN, c);
            float g = camberAngleRad;
            return (c.QBz1 + c.QBz2 * dfz) * (1f + c.QBz5 * MathF.Abs(g) + c.QBz6 * g * g);
        }

        /// <summary>
        /// Curvatura del rastro E<sub>t</sub> sin limitar, ec. (20): (q<sub>Ez1</sub> + q<sub>Ez2</sub>·df<sub>z</sub>)·{1 + q<sub>Ez5</sub>·γ·(2/π)·atan(B<sub>t</sub>·C<sub>t</sub>·α)}.
        /// El modelo la limita a ≤ 1. <c>trailStiffness</c> es B<sub>t</sub> ya escalado con λ<sub>μ</sub>.
        /// </summary>
        internal static float TrailCurvature(float slipAngleRad, float normalLoadN, float camberAngleRad, float trailStiffness, in MotorcycleTireCoefficients c)
        {
            float dfz = NormalizedLoadIncrement(normalLoadN, c);
            float bt = trailStiffness;
            return (c.QEz1 + c.QEz2 * dfz) * (1f + c.QEz5 * camberAngleRad * (2f / MathF.PI) * MathF.Atan(bt * c.QCz1 * slipAngleRad));
        }

        /// <summary>B<sub>y</sub> y C<sub>y</sub> de la fuerza lateral con camber (para B<sub>r</sub>, ec. 21).</summary>
        static void LateralShape(float camberAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c,
            out float by, out float cy)
        {
            float dy = LateralPeak(normalLoadN, camberAngleRad, frictionScale, c);
            float kya = CorneringStiffness(normalLoadN, camberAngleRad, c);
            cy = c.Cy;
            by = kya / MathF.Max(Epsilon, cy * dy);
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

        /// <summary>Argumento del seno de F<sub>x0</sub>: C<sub>x</sub>·atan(B<sub>x</sub>κ − E<sub>x</sub>(B<sub>x</sub>κ − atan B<sub>x</sub>κ)).</summary>
        static float LongitudinalArgument(float longitudinalSlip, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
        {
            float dx = LongitudinalPeak(normalLoadN, frictionScale, c);
            float ex = MathF.Min(LongitudinalCurvature(longitudinalSlip, normalLoadN, c), 1f);
            float bx = LongitudinalSlipStiffness(normalLoadN, c) / MathF.Max(Epsilon, c.Cx * dx);
            return c.Cx * MathF.Atan(Shape(bx * longitudinalSlip, ex));
        }

        /// <summary>Argumento del seno de F<sub>y0</sub>: parte de deriva más parte de camber, ec. (7).</summary>
        static float LateralArgument(float slipAngleRad, float camberAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
        {
            float g = camberAngleRad;
            float dfz = NormalizedLoadIncrement(normalLoadN, c);
            float dy = LateralPeak(normalLoadN, g, frictionScale, c);
            float ey = MathF.Min(LateralCurvature(slipAngleRad, g, c), 1f);
            float by = CorneringStiffness(normalLoadN, g, c) / MathF.Max(Epsilon, c.Cy * dy);

            float kyg = (c.PKy6 + c.PKy7 * dfz) * normalLoadN;
            float bg = kyg / MathF.Max(Epsilon, c.CGamma * dy);
            float eg = MathF.Min(c.EGamma, 1f);

            return c.Cy * MathF.Atan(Shape(by * slipAngleRad, ey)) + c.CGamma * MathF.Atan(Shape(bg * g, eg));
        }

        /// <summary>
        /// <c>true</c> si alguna de las dos curvas puras ha pasado su pico: |argumento del seno| &gt; π/2. Es el límite de adherencia
        /// en esa dirección; más allá, aumentar el deslizamiento reduce la fuerza.
        /// </summary>
        /// <remarks>
        /// Con C<sub>y</sub> &lt; 1, como en los tres neumáticos de Sharp et al. (2004), F<sub>y0</sub>(α) sin camber no tiene pico y nunca
        /// se marca como saturada; con camber sí (a 50° de inclinación, el trasero pasa el pico con unos 6° de deriva).
        /// </remarks>
        internal static bool IsPastPeak(float longitudinalSlip, float slipAngleRad, float camberAngleRad, float normalLoadN, float frictionScale, in MotorcycleTireCoefficients c)
        {
            if (normalLoadN <= 0f || frictionScale <= 0f)
            {
                return false;
            }

            const float halfPi = 0.5f * MathF.PI;
            return MathF.Abs(LongitudinalArgument(longitudinalSlip, normalLoadN, frictionScale, c)) > halfPi
                || MathF.Abs(LateralArgument(slipAngleRad, camberAngleRad, normalLoadN, frictionScale, c)) > halfPi;
        }

        /// <summary>Argumento de la Fórmula Mágica: B·x − E·(B·x − atan(B·x)).</summary>
        static float Shape(float bx, float e) => bx - e * (bx - MathF.Atan(bx));
    }
}
