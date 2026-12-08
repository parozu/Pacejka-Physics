namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Estado de una rueda en un paso de simulación. Lo rellena el vehículo antes de llamar a
    /// <see cref="MagicFormula.EvaluateTire"/>.
    /// </summary>
    /// <remarks>
    /// <para>
    /// Todas las magnitudes se expresan en los <b>ejes de contacto del neumático</b> con la convención
    /// "SAE adaptada" de Pacejka (2006), Apéndice 1 y §2.2: origen en el centro de contacto C,
    /// <b>x hacia delante</b> (a lo largo de la intersección del plano de la rueda con el suelo),
    /// <b>y hacia la derecha</b> (sobre el suelo) y <b>z hacia abajo</b> (normal al suelo).
    /// </para>
    /// <para>
    /// Para pasar vectores desde Unity usa <c>Parozu.PacejkaPhysics.Unity.TireAxes</c>.
    /// </para>
    /// </remarks>
    public struct TireInput
    {
        /// <summary>
        /// Carga normal Fz (N), positiva cuando el suelo empuja la rueda hacia arriba.
        /// Si es ≤ 0, la rueda está en el aire y las fuerzas valen 0.
        /// </summary>
        public float NormalLoadN;

        /// <summary>Velocidad del centro de la rueda hacia delante, Vx (m/s). Positiva al avanzar.</summary>
        public float ForwardSpeedMps;

        /// <summary>
        /// Velocidad del centro de la rueda hacia la <b>derecha</b>, Vy (m/s).
        /// Una rueda que derrapa hacia la derecha tiene Vy &gt; 0, α &lt; 0 y genera Fy &lt; 0.
        /// </summary>
        public float LateralSpeedMps;

        /// <summary>
        /// Velocidad de giro de la rueda, Ω (rad/s). Positiva cuando la rueda rueda hacia delante.
        /// En rodadura libre, Ω·Re = Vx (Pacejka, 2006, ec. 2.2).
        /// </summary>
        public float WheelAngularVelocityRadPerSec;

        /// <summary>Radio efectivo de rodadura Re (m). Si es ≤ 0, la entrada es inválida y las fuerzas valen 0.</summary>
        public float EffectiveRadiusM;

        /// <summary>
        /// Ángulo de camber o inclinación γ (rad) respecto a la normal al suelo.
        /// <b>Positivo cuando la parte superior de la rueda se inclina hacia la derecha</b>
        /// (moto tumbada a la derecha). Un γ positivo genera empuje lateral positivo, hacia la derecha
        /// (Pacejka, 2006, ec. 11.14 y 11.29).
        /// </summary>
        public float CamberAngleRad;

        /// <summary>
        /// Adherencia de la superficie (adimensional). Un valor negativo se trata como 0.
        /// En <see cref="MagicFormula.EvaluateTire"/> es el coeficiente μ absoluto; en
        /// <see cref="MotorcycleTireModel.EvaluateTire"/> es el factor λ<sub>μ</sub> relativo a la superficie de ensayo (1 = referencia).
        /// </summary>
        public float SurfaceFriction;
    }
}
