namespace Parozu.PacejkaPhysics
{
    /// <summary>
    /// Estado de una rueda en un paso de simulación. Lo rellena el vehículo antes de llamar a
    /// <see cref="MagicFormula.EvaluateTire"/>.
    /// </summary>
    /// <remarks>
    /// Las velocidades se expresan en los ejes de la rueda sobre el suelo: "forward" a lo largo
    /// del plano de la rueda y "lateral" perpendicular a él. La convención de signos definitiva
    /// (Pacejka, 2006, Apéndice 1) se fija en la v0.3.0.
    /// </remarks>
    public struct TireInput
    {
        /// <summary>Carga normal Fz (N). Si es ≤ 0, la rueda está en el aire y las fuerzas valen 0.</summary>
        public float NormalLoadN;

        /// <summary>Velocidad del centro de la rueda a lo largo de su plano, Vx (m/s).</summary>
        public float ForwardSpeedMps;

        /// <summary>Velocidad del centro de la rueda perpendicular a su plano, Vy (m/s).</summary>
        public float LateralSpeedMps;

        /// <summary>Velocidad angular de giro de la rueda, ω (rad/s).</summary>
        public float WheelAngularVelocityRadPerSec;

        /// <summary>Radio efectivo de rodadura Re (m). Si es ≤ 0, la entrada es inválida y las fuerzas valen 0.</summary>
        public float EffectiveRadiusM;

        /// <summary>Ángulo de camber o inclinación γ (rad).</summary>
        public float CamberAngleRad;

        /// <summary>Coeficiente de adherencia de la superficie μ (adimensional). Un valor negativo se trata como 0.</summary>
        public float SurfaceFriction;
    }
}
