using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Influencia del ángulo de camber γ sobre la fuerza lateral:
    /// desplaza la curva lateral en horizontal y añade un empuje lateral (camber thrust).
    /// </summary>
    /// <remarks>
    /// Modelo lineal simplificado. Se sustituirá por la formulación de moto de Pacejka (2006), §11.6.1, en la v0.4.0.
    /// </remarks>
    [Serializable]
    public struct CamberInfluenceParams
    {
        /// <summary>Desplazamiento horizontal por radián de camber, S_Hyγ (rad/rad).</summary>
        public float ShiftHorizontalPerRad;

        /// <summary>Empuje lateral por radián de camber, normalizado por Fz, S_Vyγ (1/rad).</summary>
        public float ShiftVerticalPerRad;

        /// <summary>Desplazamiento horizontal constante, S_Hy0 (rad).</summary>
        public float BaseShiftHorizontal;

        /// <summary>Desplazamiento vertical constante, normalizado por Fz, S_Vy0 (adimensional).</summary>
        public float BaseShiftVertical;
    }
}
