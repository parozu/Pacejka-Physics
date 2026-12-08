using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Todos los parámetros de un neumático. Se crea uno por rueda (por ejemplo, delantero y trasero).
    /// </summary>
    [Serializable]
    public struct TireParameters
    {
        /// <summary>Curva de fuerza longitudinal Fx frente al deslizamiento κ. Su D es adimensional.</summary>
        public PacejkaCurveParams Longitudinal;

        /// <summary>Curva de fuerza lateral Fy frente al ángulo de deriva α (rad). Su D es adimensional.</summary>
        public PacejkaCurveParams Lateral;

        /// <summary>Influencia del camber sobre la fuerza lateral.</summary>
        public CamberInfluenceParams Camber;

        /// <summary>Sensibilidad del pico de fuerza a la carga normal.</summary>
        public LoadSensitivityParams LoadSensitivity;
    }
}
