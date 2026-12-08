using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Sensibilidad del pico de fuerza a la carga normal:
    /// pico = μ·Fz·(1 + <see cref="PeakLoadSlope"/>·dfz), con dfz = (Fz − Fz0) / Fz0.
    /// </summary>
    /// <remarks>Pacejka (2006), §4.3.2.</remarks>
    [Serializable]
    public struct LoadSensitivityParams
    {
        /// <summary>Carga nominal de referencia Fz0 (N). Debe ser &gt; 0.</summary>
        public float NominalLoadN;

        /// <summary>
        /// Variación relativa del pico con la carga, p_D (adimensional). Normalmente ≤ 0:
        /// el coeficiente de adherencia baja al aumentar la carga.
        /// </summary>
        public float PeakLoadSlope;
    }
}
