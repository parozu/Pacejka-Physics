namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Resultado de <see cref="MagicFormula.EvaluateTire"/> y <see cref="MotorcycleTireModel"/>.
    /// Es inmutable: una vez calculado no se puede modificar.
    /// </summary>
    /// <remarks>
    /// Fuerzas y momentos que el suelo ejerce sobre la rueda, en los ejes de contacto "SAE adaptada"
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

        /// <summary>
        /// Ángulo de deriva α, con tan α = −Vy / Vx (rad) (Pacejka, 2006, ec. 2.10). Con relajación es el ángulo transitorio α′
        /// con el que se han calculado F<sub>y</sub> y M<sub>z</sub> (ver <see cref="TireRelaxationState"/>).
        /// </summary>
        public readonly float SlipAngleRad;

        /// <summary>
        /// <c>true</c> si el neumático trabaja en su límite de adherencia. En <see cref="MagicFormula"/>, si la elipse de fricción
        /// ha recortado las fuerzas; en <see cref="MotorcycleTireModel"/>, si F<sub>x0</sub>(κ) o F<sub>y0</sub>(α, γ) han pasado su pico.
        /// </summary>
        public readonly bool IsSaturated;

        /// <summary>
        /// Momento autoalineante Mz (N·m) alrededor de la normal al suelo, en el punto de contacto.
        /// Positivo girando a la derecha visto desde arriba (regla de la mano derecha con z hacia abajo).
        /// Con α &gt; 0 es negativo: tiende a reducir la deriva. Solo lo calcula <see cref="MotorcycleTireModel"/>; en otro caso es 0.
        /// </summary>
        public readonly float AligningMomentNm;

        /// <summary>
        /// Momento de resistencia a la rodadura (N·m) sobre el eje de la rueda, con el mismo signo que la velocidad de giro Ω
        /// (positivo en el sentido de rodar hacia delante). Siempre se opone al giro: negativo al rodar hacia delante.
        /// Se suma a los pares de la ecuación de giro de la rueda: I·dΩ/dt = … + M<sub>y</sub>.
        /// Solo lo calcula <see cref="MotorcycleTireModel"/>; en otro caso es 0.
        /// </summary>
        public readonly float RollingResistanceMomentNm;

        /// <summary>Crea un resultado sin momentos.</summary>
        public TireOutput(float longitudinalForceN, float lateralForceN, float longitudinalSlip, float slipAngleRad, bool isSaturated)
            : this(longitudinalForceN, lateralForceN, longitudinalSlip, slipAngleRad, isSaturated, 0f, 0f)
        {
        }

        /// <summary>Crea un resultado con todos sus valores.</summary>
        public TireOutput(float longitudinalForceN, float lateralForceN, float longitudinalSlip, float slipAngleRad, bool isSaturated,
            float aligningMomentNm, float rollingResistanceMomentNm)
        {
            LongitudinalForceN = longitudinalForceN;
            LateralForceN = lateralForceN;
            LongitudinalSlip = longitudinalSlip;
            SlipAngleRad = slipAngleRad;
            IsSaturated = isSaturated;
            AligningMomentNm = aligningMomentNm;
            RollingResistanceMomentNm = rollingResistanceMomentNm;
        }
    }
}
