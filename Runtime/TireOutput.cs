namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Resultado de <see cref="MagicFormula.EvaluateTire"/>. Es inmutable: una vez calculado no se puede modificar.
    /// </summary>
    /// <remarks>
    /// Fuerzas que el suelo ejerce sobre la rueda, en los ejes de contacto "SAE adaptada"
    /// (x delante, y derecha, z abajo). Ver <see cref="TireInput"/> y Pacejka (2006), Apéndice 1.
    /// </remarks>
    public readonly struct TireOutput
    {
        /// <summary>Fuerza longitudinal Fx (N). Positiva al traccionar (κ &gt; 0), negativa al frenar (κ &lt; 0).</summary>
        public readonly float LongitudinalForceN;

        /// <summary>Fuerza lateral Fy (N). Positiva hacia la derecha. Crece con α y con γ.</summary>
        public readonly float LateralForceN;

        /// <summary>
        /// Deslizamiento longitudinal κ = −Vsx / Vx = (Ω·Re − Vx) / Vx (adimensional).
        /// Vale −1 con la rueda bloqueada (Pacejka, 2006, ec. 2.5).
        /// </summary>
        public readonly float LongitudinalSlip;

        /// <summary>Ángulo de deriva α, con tan α = −Vy / Vx (rad) (Pacejka, 2006, ec. 2.10).</summary>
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
