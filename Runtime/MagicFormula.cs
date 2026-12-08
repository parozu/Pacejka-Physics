using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Modelo de neumático basado en la Fórmula Mágica de Pacejka.
    /// Todas las funciones son puras y deterministas: no guardan estado y no reservan memoria.
    /// </summary>
    /// <remarks>
    /// Convención de ejes y signos: "SAE adaptada" de Pacejka (2006), Apéndice 1
    /// (x delante, y derecha, z abajo). Ver <see cref="TireInput"/> y <see cref="TireOutput"/>.
    /// </remarks>
    public static class MagicFormula
    {
        /// <summary>
        /// Velocidad mínima (m/s) usada como denominador de κ y α para evitar divisiones por cero
        /// y para que la simulación sea estable cerca del reposo.
        /// </summary>
        /// <remarks>
        /// Con integración explícita del vehículo, la rigidez del neumático frente a la velocidad, K/V<sub>min</sub>,
        /// debe cumplir aproximadamente Δt·ΣK/(V<sub>min</sub>·m<sub>ef</sub>) &lt; 1. Para una moto de 240 kg a 500 Hz
        /// (ΣK ≈ 62 kN, m<sub>ef</sub> ≈ 93 kg contando el cabeceo) hace falta V<sub>min</sub> &gt; 1,3 m/s; se usa 2 m/s.
        /// Es un tratamiento provisional: el comportamiento a baja velocidad con longitudes de relajación
        /// (Pacejka, 2006, §8.6) llegará en la v0.7.0.
        /// </remarks>
        public const float DefaultMinSpeedMps = 2f;

        const float Epsilon = 1e-5f;

        #region API pública

        /// <summary>
        /// Calcula las fuerzas de un neumático a partir del estado de la rueda y sus parámetros.
        /// </summary>
        /// <param name="input">Estado de la rueda en este paso de simulación.</param>
        /// <param name="parameters">Parámetros del neumático.</param>
        /// <returns>
        /// Fuerzas Fx y Fy limitadas por la elipse de fricción, junto con κ y α calculados.
        /// Si <see cref="TireInput.EffectiveRadiusM"/> ≤ 0 devuelve todo a 0.
        /// Si <see cref="TireInput.NormalLoadN"/> ≤ 0 (rueda en el aire) devuelve las fuerzas a 0
        /// pero mantiene κ y α para telemetría.
        /// </returns>
        /// <remarks>
        /// Pasos: (1) κ y α; (2) fuerza pico μ·Fz·(1 + p_D·dfz); (3) Fx = MF(κ) y Fy = MF(α) con camber;
        /// (4) limitación por la elipse (Fx/Fx,max)² + (Fy/Fy,max)² ≤ 1, con
        /// Fx,max = pico·Longitudinal.D y Fy,max = pico·Lateral.D.
        /// </remarks>
        public static TireOutput EvaluateTire(in TireInput input, in TireParameters parameters)
        {
            if (input.EffectiveRadiusM <= 0f)
            {
                return default;
            }

            float kappa = ComputeLongitudinalSlip(input.WheelAngularVelocityRadPerSec, input.EffectiveRadiusM, input.ForwardSpeedMps);
            float alpha = ComputeSlipAngleRad(input.LateralSpeedMps, input.ForwardSpeedMps);

            if (input.NormalLoadN <= 0f)
            {
                return new TireOutput(0f, 0f, kappa, alpha, false);
            }

            float peak = ComputePeakForce(input.NormalLoadN, input.SurfaceFriction, parameters.LoadSensitivity);
            float maxFx = peak * MathF.Max(0f, parameters.Longitudinal.D);
            float maxFy = peak * MathF.Max(0f, parameters.Lateral.D);

            var longitudinalCurve = parameters.Longitudinal;
            longitudinalCurve.D = maxFx;

            var lateralCurve = parameters.Lateral;
            lateralCurve.D = maxFy;

            float fx = Evaluate(kappa, longitudinalCurve);
            float fy = EvaluateLateralWithCamber(alpha, input.CamberAngleRad, input.NormalLoadN, lateralCurve, parameters.Camber);

            ClampToFrictionEllipse(ref fx, ref fy, maxFx, maxFy, out bool saturated);

            return new TireOutput(fx, fy, kappa, alpha, saturated);
        }

        /// <summary>
        /// Evalúa la Fórmula Mágica: y = D·sin(C·atan(B·x' − E·(B·x' − atan(B·x')))) + Sv, con x' = x + Sh.
        /// </summary>
        /// <param name="x">Entrada: κ (adimensional) para Fx o α (rad) para Fy.</param>
        /// <param name="curve">Coeficientes de la curva. Aquí D está en las unidades de la salida.</param>
        /// <returns>Salida y, en las unidades de <see cref="PacejkaCurveParams.D"/>.</returns>
        /// <remarks>Pacejka (2006), §4.3.1.</remarks>
        public static float Evaluate(float x, in PacejkaCurveParams curve)
        {
            float bx = curve.B * (x + curve.Sh);
            float inner = bx - curve.E * (bx - MathF.Atan(bx));
            return curve.D * MathF.Sin(curve.C * MathF.Atan(inner)) + curve.Sv;
        }

        /// <summary>
        /// Calcula el deslizamiento longitudinal κ = (ω·Re − Vx) / max(|Vx|, <see cref="DefaultMinSpeedMps"/>).
        /// </summary>
        /// <param name="wheelAngularVelocityRadPerSec">Velocidad angular de la rueda ω (rad/s).</param>
        /// <param name="effectiveRadiusM">Radio efectivo de rodadura Re (m).</param>
        /// <param name="forwardSpeedMps">Velocidad de avance Vx (m/s).</param>
        /// <returns>κ (adimensional). Positivo al traccionar, negativo al frenar.</returns>
        /// <remarks>Pacejka (2006), §2.2, ec. 2.5. Con la rueda bloqueada (ω = 0), κ = −1.</remarks>
        public static float ComputeLongitudinalSlip(float wheelAngularVelocityRadPerSec, float effectiveRadiusM, float forwardSpeedMps)
        {
            return ComputeLongitudinalSlip(wheelAngularVelocityRadPerSec, effectiveRadiusM, forwardSpeedMps, DefaultMinSpeedMps);
        }

        /// <summary>
        /// Calcula el deslizamiento longitudinal κ = (ω·Re − Vx) / max(|Vx|, <paramref name="minSpeedMps"/>).
        /// </summary>
        /// <param name="wheelAngularVelocityRadPerSec">Velocidad angular de la rueda ω (rad/s).</param>
        /// <param name="effectiveRadiusM">Radio efectivo de rodadura Re (m).</param>
        /// <param name="forwardSpeedMps">Velocidad de avance Vx (m/s).</param>
        /// <param name="minSpeedMps">Velocidad mínima del denominador (m/s). Valores &lt; 1e-3 se elevan a 1e-3.</param>
        /// <returns>κ (adimensional). Positivo al traccionar, negativo al frenar.</returns>
        public static float ComputeLongitudinalSlip(float wheelAngularVelocityRadPerSec, float effectiveRadiusM, float forwardSpeedMps, float minSpeedMps)
        {
            float wheelLinearSpeed = wheelAngularVelocityRadPerSec * effectiveRadiusM;
            float denominator = MathF.Max(MathF.Abs(forwardSpeedMps), MathF.Max(1e-3f, minSpeedMps));
            return (wheelLinearSpeed - forwardSpeedMps) / denominator;
        }

        /// <summary>
        /// Calcula el ángulo de deriva α = −atan(Vy / max(|Vx|, <see cref="DefaultMinSpeedMps"/>)).
        /// </summary>
        /// <param name="lateralSpeedMps">Velocidad lateral Vy (m/s).</param>
        /// <param name="forwardSpeedMps">Velocidad de avance Vx (m/s).</param>
        /// <returns>α (rad).</returns>
        /// <remarks>Pacejka (2006), §2.2, ec. 2.10 (convención "SAE adaptada"): Vy &gt; 0 hacia la derecha da α &lt; 0.</remarks>
        public static float ComputeSlipAngleRad(float lateralSpeedMps, float forwardSpeedMps)
        {
            return ComputeSlipAngleRad(lateralSpeedMps, forwardSpeedMps, DefaultMinSpeedMps);
        }

        /// <summary>
        /// Calcula el ángulo de deriva α = −atan(Vy / max(|Vx|, <paramref name="minSpeedMps"/>)).
        /// </summary>
        /// <param name="lateralSpeedMps">Velocidad lateral Vy (m/s).</param>
        /// <param name="forwardSpeedMps">Velocidad de avance Vx (m/s).</param>
        /// <param name="minSpeedMps">Velocidad mínima del denominador (m/s). Valores &lt; 1e-3 se elevan a 1e-3.</param>
        /// <returns>α (rad).</returns>
        public static float ComputeSlipAngleRad(float lateralSpeedMps, float forwardSpeedMps, float minSpeedMps)
        {
            float denominator = MathF.Max(MathF.Abs(forwardSpeedMps), MathF.Max(1e-3f, minSpeedMps));
            return -MathF.Atan2(lateralSpeedMps, denominator);
        }

        #endregion

        #region Implementación interna (visible solo para el paquete y sus tests)

        /// <summary>Fuerza pico μ·Fz·(1 + p_D·dfz), limitada a un mínimo del 10 % de μ·Fz.</summary>
        internal static float ComputePeakForce(float normalLoadN, float surfaceFriction, in LoadSensitivityParams load)
        {
            float fz = MathF.Max(0f, normalLoadN);
            float mu = MathF.Max(0f, surfaceFriction);
            float fz0 = MathF.Max(1e-3f, load.NominalLoadN);

            float dfz = (fz - fz0) / fz0;
            float loadMultiplier = MathF.Max(0.1f, 1f + load.PeakLoadSlope * dfz);

            return mu * fz * loadMultiplier;
        }

        /// <summary>
        /// Fuerza lateral con el efecto del camber: desplaza Sh y añade a Sv el empuje Fz·(S_Vy0 + S_Vyγ·γ).
        /// </summary>
        internal static float EvaluateLateralWithCamber(float slipAngleRad, float camberAngleRad, float normalLoadN, in PacejkaCurveParams lateralCurve, in CamberInfluenceParams camber)
        {
            float fz = MathF.Max(0f, normalLoadN);

            var shifted = lateralCurve;
            shifted.Sh = lateralCurve.Sh + camber.BaseShiftHorizontal + camber.ShiftHorizontalPerRad * camberAngleRad;
            shifted.Sv = lateralCurve.Sv + fz * (camber.BaseShiftVertical + camber.ShiftVerticalPerRad * camberAngleRad);

            return Evaluate(slipAngleRad, shifted);
        }

        /// <summary>
        /// Limita (fx, fy) a la elipse (fx/maxFx)² + (fy/maxFy)² ≤ 1 escalando ambas componentes por igual.
        /// Si un límite es 0, esa componente se anula y la otra se limita a su máximo.
        /// </summary>
        internal static void ClampToFrictionEllipse(ref float fx, ref float fy, float maxFx, float maxFy, out bool saturated)
        {
            bool noFx = maxFx <= Epsilon;
            bool noFy = maxFy <= Epsilon;

            if (noFx || noFy)
            {
                saturated = (noFx && fx != 0f) || (noFy && fy != 0f);
                fx = noFx ? 0f : Clamp(fx, maxFx, ref saturated);
                fy = noFy ? 0f : Clamp(fy, maxFy, ref saturated);
                return;
            }

            float nx = fx / maxFx;
            float ny = fy / maxFy;
            float magnitudeSq = nx * nx + ny * ny;

            if (magnitudeSq > 1f)
            {
                float scale = 1f / MathF.Sqrt(magnitudeSq);
                fx *= scale;
                fy *= scale;
                saturated = true;
            }
            else
            {
                saturated = false;
            }
        }

        static float Clamp(float value, float max, ref bool saturated)
        {
            if (value > max) { saturated = true; return max; }
            if (value < -max) { saturated = true; return -max; }
            return value;
        }

        #endregion
    }
}
