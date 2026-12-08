namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Resultado de <see cref="MagicFormula.EvaluateTire"/>. Es inmutable: una vez calculado no se puede modificar.
    /// </summary>
    public readonly struct TireOutput
    {
        /// <summary>Fuerza longitudinal Fx (N). Positiva al traccionar, negativa al frenar.</summary>
        public readonly float LongitudinalForceN;

        /// <summary>Fuerza lateral Fy (N).</summary>
        public readonly float LateralForceN;

        /// <summary>Deslizamiento longitudinal κ usado en el cálculo (adimensional).</summary>
        public readonly float LongitudinalSlip;

        /// <summary>Ángulo de deriva α usado en el cálculo (rad).</summary>
        public readonly float SlipAngleRad;

        /// <summary>
        /// <c>true</c> si la elipse de fricción ha recortado las fuerzas, es decir,
        /// si el neumático está trabajando en su límite de adherencia.
        /// </summary>
        public readonly bool IsSaturated;

        /// <summary>Crea un resultado con todos sus valores.</summary>
        public TireOutput(float longitudinalForceN, float lateralForceN, float longitudinalSlip, float slipAngleRad, bool isSaturated)
        {
            LongitudinalForceN = longitudinalForceN;
            LateralForceN = lateralForceN;
            LongitudinalSlip = longitudinalSlip;
            SlipAngleRad = slipAngleRad;
            IsSaturated = isSaturated;
        }
    }
}
