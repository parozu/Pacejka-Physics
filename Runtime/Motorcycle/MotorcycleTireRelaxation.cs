using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Relajación lateral de un neumático de moto: la fuerza y el momento por deriva aparecen con retraso, cuando la
    /// rueda ha rodado una distancia del orden de la longitud de relajación σ. Funciones puras y deterministas.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Modelo semi-no lineal de un punto de contacto de Pacejka (2006), §7.2.1–7.2.2: la deflexión lateral de la carcasa
    /// v<sub>α</sub> cumple dv<sub>α</sub>/dt + |V<sub>x</sub>|·v<sub>α</sub>/σ<sub>α</sub> = −V<sub>sy</sub> (ec. 7.7) y la
    /// Fórmula Mágica se evalúa con el ángulo transitorio tan α′ = v<sub>α</sub>/σ<sub>α</sub>.
    /// </para>
    /// <para>
    /// Longitud de relajación de Sharp, Evangelou y Limebeer (2004), §4.8: σ<sub>α</sub> = K<sub>yα</sub>·(a<sub>0</sub> + a<sub>1</sub>·V + a<sub>2</sub>·V²),
    /// con K<sub>yα</sub> de la ec. (10). Solo se retrasa la deriva: el camber genera fuerza sin retraso (§4.8).
    /// </para>
    /// <para>
    /// Baja velocidad (Pacejka, 2006, ec. 7.25, 7.26 y 8.128): por debajo de <see cref="LowSpeedThresholdMps"/> la deflexión
    /// se congela si supera la del pico de fuerza y sigue creciendo, y se añade un amortiguamiento −k<sub>V,low</sub>·V<sub>sy</sub>
    /// que se desvanece con un coseno. Con la moto parada el neumático es un muelle lateral C<sub>Fy</sub> = 1/a<sub>0</sub>.
    /// No hace falta velocidad mínima para α.
    /// </para>
    /// <para>
    /// Integración: solución exacta de la ec. 7.7 con las entradas constantes durante el paso, estable con cualquier paso de tiempo.
    /// </para>
    /// </remarks>
    public static class MotorcycleTireRelaxation
    {
        const float Epsilon = 1e-6f;

        /// <summary>
        /// Velocidad V<sub>low</sub> (m/s) por debajo de la cual actúan el limitador y el amortiguamiento de baja velocidad.
        /// Valor de Pacejka (2006), §8.6, Fig. 8.31 y 8.32.
        /// </summary>
        public const float LowSpeedThresholdMps = 2.5f;

        /// <summary>Longitud de relajación mínima σ<sub>min</sub> (m), para cargas muy bajas. Pacejka (2006), tabla 8.4.</summary>
        public const float MinRelaxationLengthM = 0.02f;

        /// <summary>
        /// Factor A sobre la deriva del pico α<sub>sl</sub> = 3·D<sub>y</sub>/K<sub>yα</sub> a partir de la cual actúa el limitador
        /// (Pacejka, 2006, ec. 7.25 y 8.112: "se sugiere el valor 1").
        /// </summary>
        public const float PeakSlipFactor = 1f;

        /// <summary><c>true</c> si los coeficientes tienen datos de relajación (a<sub>0</sub> &gt; 0).</summary>
        public static bool HasRelaxationData(in MotorcycleTireCoefficients c) => c.CarcassCompliance0 > 0f;

        /// <summary>
        /// Rigidez lateral de la carcasa a nivel del suelo C<sub>Fy</sub> = 1/(a<sub>0</sub> + a<sub>1</sub>·V + a<sub>2</sub>·V²) (N/m).
        /// Devuelve 0 sin datos de relajación.
        /// </summary>
        /// <param name="speedMps">Velocidad de avance V (m/s); se usa |V|.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LateralCarcassStiffness(float speedMps, in MotorcycleTireCoefficients c)
        {
            float compliance = Compliance(speedMps, c);
            return compliance > 0f ? 1f / compliance : 0f;
        }

        /// <summary>
        /// Longitud de relajación lateral σ<sub>α</sub> = K<sub>yα</sub>·(a<sub>0</sub> + a<sub>1</sub>·V + a<sub>2</sub>·V²) (m),
        /// limitada inferiormente a <see cref="MinRelaxationLengthM"/>. Sharp et al. (2004), §4.8. Devuelve 0 sin datos de relajación.
        /// </summary>
        /// <param name="normalLoadN">F<sub>z</sub> (N).</param>
        /// <param name="camberAngleRad">γ (rad): K<sub>yα</sub> depende de γ (ec. 10).</param>
        /// <param name="speedMps">Velocidad de avance V (m/s); se usa |V|.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        public static float LateralRelaxationLength(float normalLoadN, float camberAngleRad, float speedMps, in MotorcycleTireCoefficients c)
        {
            if (!HasRelaxationData(c))
            {
                return 0f;
            }

            float kya = MotorcycleTireModel.CorneringStiffness(normalLoadN, camberAngleRad, c);
            return MathF.Max(MinRelaxationLengthM, kya * Compliance(speedMps, c));
        }

        /// <summary>
        /// Amortiguamiento de baja velocidad k<sub>V,low</sub> = ½·k<sub>V,low0</sub>·(1 + cos(π·|V<sub>x</sub>|/V<sub>low</sub>)) (N·s/m)
        /// si |V<sub>x</sub>| &lt; V<sub>low</sub>, y 0 por encima. Pacejka (2006), ec. 8.128.
        /// </summary>
        public static float LowSpeedDamping(float forwardSpeedMps, in MotorcycleTireCoefficients c)
        {
            float speed = MathF.Abs(forwardSpeedMps);
            if (speed >= LowSpeedThresholdMps)
            {
                return 0f;
            }

            return 0.5f * MathF.Max(0f, c.LowSpeedDampingNsPerM) * (1f + MathF.Cos(MathF.PI * speed / LowSpeedThresholdMps));
        }

        /// <summary>
        /// Avanza la deflexión lateral un paso y devuelve el ángulo de deriva transitorio α′ (rad) que hay que pasar a la Fórmula Mágica.
        /// </summary>
        /// <remarks>
        /// <para>
        /// v<sub>α</sub>(t+Δt) = v<sub>α</sub>·e<sup>−kΔt</sup> − V<sub>sy</sub>·(1 − e<sup>−kΔt</sup>)/k con k = |V<sub>x</sub>|/σ<sub>α</sub>;
        /// con V<sub>x</sub> = 0 se reduce a v<sub>α</sub> − V<sub>sy</sub>·Δt. Después
        /// tan α′ = v<sub>α</sub>/σ<sub>α</sub> − (k<sub>V,low</sub>/K<sub>yα</sub>)·V<sub>sy</sub> (ec. 7.26 aplicada a la deriva).
        /// </para>
        /// <para>
        /// Sin carga (F<sub>z</sub> ≤ 0) la carcasa se descarga: la deflexión vuelve a 0. Sin datos de relajación
        /// devuelve la deriva estacionaria de <see cref="MagicFormula.ComputeSlipAngleRad(float, float)"/> y no cambia el estado.
        /// </para>
        /// </remarks>
        /// <param name="state">Estado de la rueda; se actualiza.</param>
        /// <param name="input">Entrada del paso. Usa V<sub>x</sub>, V<sub>y</sub> (= V<sub>sy</sub>), F<sub>z</sub>, γ y λ<sub>μ</sub>.</param>
        /// <param name="c">Coeficientes del neumático.</param>
        /// <param name="deltaTimeS">Paso de tiempo Δt (s). Si es ≤ 0 el estado no avanza.</param>
        public static float Step(ref TireRelaxationState state, in TireInput input, in MotorcycleTireCoefficients c, float deltaTimeS)
        {
            if (!HasRelaxationData(c))
            {
                float steady = MagicFormula.ComputeSlipAngleRad(input.LateralSpeedMps, input.ForwardSpeedMps);
                state.TransientSlipAngleRad = steady;
                return steady;
            }

            float fz = input.NormalLoadN;
            if (fz <= 0f)
            {
                state = default;
                return 0f;
            }

            float gamma = input.CamberAngleRad;
            float speed = MathF.Abs(input.ForwardSpeedMps);
            float vsy = input.LateralSpeedMps;
            float sigma = LateralRelaxationLength(fz, gamma, speed, c);
            float kya = MathF.Max(Epsilon, MotorcycleTireModel.CorneringStiffness(fz, gamma, c));
            float v = state.LateralDeflectionM;

            // Limitador de baja velocidad, ec. 7.25: si la deriva supera la del pico y la deflexión sigue creciendo, se congela.
            bool limited = false;
            if (speed < LowSpeedThresholdMps)
            {
                float peak = MotorcycleTireModel.LateralPeak(fz, gamma, MathF.Max(0f, input.SurfaceFriction), c);
                float peakSlip = PeakSlipFactor * 3f * peak / kya;
                limited = MathF.Abs(v / sigma) > peakSlip && (vsy + speed * v / sigma) * v < 0f;
            }

            if (!limited && deltaTimeS > 0f)
            {
                float rate = speed / sigma;
                float x = rate * deltaTimeS;
                float decay = MathF.Exp(-x);
                float gain = x > 1e-4f ? (1f - decay) / rate : deltaTimeS * (1f - 0.5f * x);
                v = v * decay - vsy * gain;
            }

            float tanAlpha = v / sigma - LowSpeedDamping(speed, c) / kya * vsy;
            float alpha = MathF.Atan(tanAlpha);

            state.LateralDeflectionM = v;
            state.TransientSlipAngleRad = alpha;
            state.RelaxationLengthM = sigma;
            state.IsDeflectionLimited = limited;
            return alpha;
        }

        static float Compliance(float speedMps, in MotorcycleTireCoefficients c)
        {
            float speed = MathF.Abs(speedMps);
            return c.CarcassCompliance0 + c.CarcassCompliance1 * speed + c.CarcassCompliance2 * speed * speed;
        }
    }
}
