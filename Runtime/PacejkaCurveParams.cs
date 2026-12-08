using System;

namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Coeficientes de una curva de la Fórmula Mágica:
    /// y(x) = D·sin(C·atan(B·x' − E·(B·x' − atan(B·x')))) + Sv, con x' = x + Sh.
    /// </summary>
    /// <remarks>
    /// Pacejka (2006), §4.3.1. En <see cref="TireParameters"/>, <see cref="D"/> es adimensional:
    /// multiplica la fuerza pico μ·Fz (ver <see cref="MagicFormula.EvaluateTire"/>).
    /// </remarks>
    [Serializable]
    public struct PacejkaCurveParams
    {
        /// <summary>Factor de rigidez.</summary>
        public float B;

        /// <summary>Factor de forma.</summary>
        public float C;

        /// <summary>Factor de pico. Debe ser ≥ 0.</summary>
        public float D;

        /// <summary>Factor de curvatura. Debe ser ≤ 1.</summary>
        public float E;

        /// <summary>Desplazamiento horizontal (mismas unidades que la entrada x).</summary>
        public float Sh;

        /// <summary>Desplazamiento vertical (mismas unidades que la salida y).</summary>
        public float Sv;
    }
}
